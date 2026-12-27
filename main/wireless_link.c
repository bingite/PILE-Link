/**
 * @file wireless_link.c
 * @brief ESP-NOW 无线驱动封装实现
 *
 * 初始化流程：esp_wifi_init -> STA 模式 -> 关闭省电 -> 设置信道 -> esp_now_init。
 * 桥接器从 NVS 读取目标 MAC 并添加为 peer；探针在收到连接请求后由协议层添加 peer。
 */
#include "wireless_link.h"

#include <string.h>

#include "chry_ringbuffer.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_now.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include "sdkconfig.h"

/** @brief NVS 命名空间（与工作模式、目标电压共用） */
#define WL_NVS_NAMESPACE "pilelink"
/** @brief 无线信道号的默认值 */
#define WL_CHANNEL_DEFAULT 1U
/** @brief 接收环形缓冲存储区大小（2 的幂） */
#define WL_RX_RING_SIZE 8192U
/** @brief 接收记录头长度：[帧长 2B][RSSI 1B][源 MAC 6B] */
#define WL_RX_REC_HDR_LEN 9U

static const char *TAG = "wl_link";

/** @brief 接收环形缓冲（Wi-Fi 任务写入，主循环读取） */
static chry_ringbuffer_t s_rx_ring;
/** @brief 接收环形缓冲存储区 */
static uint8_t s_rx_ring_pool[WL_RX_RING_SIZE];

/** @brief 无线模式是否已开启 */
static volatile bool s_enabled;
/** @brief 链路是否已建立 */
static volatile bool s_connected;
/** @brief 设备角色 */
static uint8_t s_role;
/** @brief 设备角色是否已判定 */
static bool s_role_decided;
/** @brief 当前信道号 */
static uint8_t s_channel = WL_CHANNEL_DEFAULT;
/** @brief 当前通信对象的 MAC 地址 */
static uint8_t s_peer_mac[ESP_NOW_ETH_ALEN];
/** @brief 是否已设置通信对象 */
static bool s_peer_set;

/** @brief 上一帧是否仍在发送中（发送回调尚未返回） */
static volatile bool s_tx_in_flight;
/** @brief 最近一次发送的结果 */
static volatile bool s_tx_ok;
/** @brief 最近一次收到对端有效帧的时间，单位微秒 */
static volatile int64_t s_last_rx_us;
/** @brief 最近一帧的 RSSI，单位 dBm */
static volatile int8_t s_rssi;
/** @brief 无线收发事件唤醒的任务句柄（主循环，可为 NULL） */
static TaskHandle_t s_wake_task;

/**
 * @brief 在 Wi-Fi 任务上下文唤醒主循环，缩短无线收发结果的轮询延迟
 */
static void wl_wake_main(void)
{
    if (s_wake_task != NULL) {
        (void)xTaskNotifyGive(s_wake_task);
    }
}

/**
 * @brief 从 NVS 读取一个 u8 键
 *
 * @param key_ptr 键名
 * @param value_ptr 输出值
 * @return true 读取成功；false 没有记录
 */
static bool wl_nvs_get_u8(const char *key_ptr, uint8_t *value_ptr)
{
    nvs_handle_t handle;
    bool ok = false;

    if (nvs_open(WL_NVS_NAMESPACE, NVS_READONLY, &handle) == ESP_OK) {
        ok = (nvs_get_u8(handle, key_ptr, value_ptr) == ESP_OK);
        nvs_close(handle);
    }
    return ok;
}

/**
 * @brief ESP-NOW 接收回调（Wi-Fi 任务上下文，只做复制）
 *
 * 每帧记录格式：[帧长 2B][RSSI 1B][源 MAC 6B][帧数据]
 *
 * @param recv_info 接收信息（只在回调内有效）
 * @param data_ptr 接收数据
 * @param data_len 数据长度
 */
static void wl_recv_callback(const esp_now_recv_info_t *recv_info,
                             const uint8_t *data_ptr, int data_len)
{
    uint8_t rec_hdr[WL_RX_REC_HDR_LEN];
    uint8_t rssi;

    if (data_len <= 0 || data_len > (int)ESP_NOW_MAX_DATA_LEN_V2) {
        return;
    }
    if (chry_ringbuffer_get_free(&s_rx_ring) < (uint32_t)data_len + WL_RX_REC_HDR_LEN) {
        return; /* 缓冲不足时丢弃整帧 */
    }

    rssi = (uint8_t)recv_info->rx_ctrl->rssi;
    rec_hdr[0] = (uint8_t)((uint32_t)data_len & 0xFFU);
    rec_hdr[1] = (uint8_t)(((uint32_t)data_len >> 8) & 0xFFU);
    rec_hdr[2] = rssi;
    memcpy(&rec_hdr[3], recv_info->src_addr, ESP_NOW_ETH_ALEN);

    chry_ringbuffer_write(&s_rx_ring, rec_hdr, sizeof(rec_hdr));
    chry_ringbuffer_write(&s_rx_ring, (void *)data_ptr, (uint32_t)data_len);

    /* 立即唤醒主循环处理新帧，不必等满 1 tick 轮询 */
    wl_wake_main();
}

/**
 * @brief ESP-NOW 发送回调（Wi-Fi 任务上下文，只记录结果）
 *
 * @param tx_info 发送信息
 * @param status 发送状态
 */
static void wl_send_callback(const esp_now_send_info_t *tx_info, esp_now_send_status_t status)
{
    (void)tx_info;
    s_tx_ok = (status == ESP_NOW_SEND_SUCCESS);
    s_tx_in_flight = false;

    /* 立即唤醒主循环处理发送结果/推进协议状态机 */
    wl_wake_main();
}

/**
 * @brief 关闭无线模式（停止 ESP-NOW 与 Wi-Fi 并释放资源）
 */
static void wl_stop(void)
{
    s_tx_in_flight = false;
    s_connected = false;
    (void)esp_now_deinit();
    (void)esp_wifi_stop();
    (void)esp_wifi_deinit();
    s_enabled = false;
}

/**
 * @brief 启动无线模式
 *
 * @return esp_err_t ESP_OK 成功；失败时已释放 Wi-Fi 资源
 */
static esp_err_t wl_start(void)
{
    wifi_init_config_t wifi_cfg = WIFI_INIT_CONFIG_DEFAULT();
    uint32_t espnow_version = 0;
    esp_now_peer_info_t peer_info;
    esp_err_t ret;

    chry_ringbuffer_init(&s_rx_ring, s_rx_ring_pool, sizeof(s_rx_ring_pool));
    s_last_rx_us = esp_timer_get_time();
    s_rssi = 0;
    s_connected = false;

    ret = esp_wifi_init(&wifi_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_init failed: %s", esp_err_to_name(ret));
        return ret;
    }
    /* 不把 Wi-Fi 配置写入 NVS */
    ret = esp_wifi_set_storage(WIFI_STORAGE_RAM);
    if (ret == ESP_OK) {
        ret = esp_wifi_set_mode(WIFI_MODE_STA);
    }
    if (ret == ESP_OK) {
        ret = esp_wifi_start();
    }
    if (ret == ESP_OK) {
        /* 关闭省电：未连接 AP 时的省电模式会增加收包延迟 */
        ret = esp_wifi_set_ps(WIFI_PS_NONE);
    }
    if (ret == ESP_OK) {
        ret = esp_wifi_set_channel(s_channel, WIFI_SECOND_CHAN_NONE);
    }
    if (ret == ESP_OK) {
        ret = esp_now_init();
    }
    if (ret == ESP_OK) {
        ret = esp_now_get_version(&espnow_version);
    }
    if ((ret == ESP_OK) && (espnow_version != 2U)) {
        /* 单帧 1470 字节依赖 ESP-NOW v2.0 */
        ESP_LOGE(TAG, "unexpected espnow version: %u", (unsigned)espnow_version);
        ret = ESP_ERR_NOT_SUPPORTED;
    }
    if (ret == ESP_OK) {
        ret = esp_now_register_recv_cb(wl_recv_callback);
    }
    if (ret == ESP_OK) {
        ret = esp_now_register_send_cb(wl_send_callback);
    }
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "wireless start failed: %s", esp_err_to_name(ret));
        (void)esp_now_deinit();
        (void)esp_wifi_stop();
        (void)esp_wifi_deinit();
        return ret;
    }

    /* 桥接器：把 NVS 中的目标 MAC 添加为 peer；探针：收到连接请求后再添加 */
    s_peer_set = false;
    if (s_role == PILE_ROLE_BRIDGE) {
        memset(&peer_info, 0, sizeof(peer_info));
        if (wireless_link_peer_mac_load(peer_info.peer_addr)) {
            peer_info.channel = s_channel;
            peer_info.ifidx = WIFI_IF_STA;
            if (esp_now_add_peer(&peer_info) == ESP_OK) {
                memcpy(s_peer_mac, peer_info.peer_addr, ESP_NOW_ETH_ALEN);
                s_peer_set = true;
            }
        }
    }

    s_enabled = true;
    ESP_LOGI(TAG, "wireless started, role: %s, channel: %u, peer: %s",
             (s_role == PILE_ROLE_BRIDGE) ? "bridge" : "probe", s_channel,
             s_peer_set ? "set" : "none");
    return ESP_OK;
}

void wireless_link_set_wake_task(TaskHandle_t task)
{
    s_wake_task = task;
}

bool wireless_link_is_bridge(void)
{
    return s_role_decided && (s_role == PILE_ROLE_BRIDGE);
}

bool wireless_link_role_is_decided(void)
{
    return s_role_decided;
}

void wireless_link_role_set(uint8_t role)
{
    if (!s_role_decided) {
        s_role = role;
        s_role_decided = true;
    }
}

bool wireless_link_is_enabled(void)
{
    return s_enabled;
}

bool wireless_link_is_ready(void)
{
    return s_enabled && s_connected;
}

esp_err_t wireless_link_set_enable(bool enable)
{
    if (!s_role_decided || (s_role != PILE_ROLE_BRIDGE)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (enable == s_enabled) {
        return ESP_OK;
    }
    if (!enable) {
        wl_stop();
        ESP_LOGI(TAG, "wireless stopped");
        return ESP_OK;
    }
    s_channel = wireless_link_channel_load();
    return wl_start();
}

uint8_t wireless_link_state_get(void)
{
    if (!s_enabled) {
        return WIRELESS_STATE_OFF;
    }
    if (s_connected) {
        return WIRELESS_STATE_CONNECTED;
    }
    if ((s_role == PILE_ROLE_BRIDGE) && !s_peer_set) {
        return WIRELESS_STATE_NO_PEER;
    }
    return WIRELESS_STATE_CONNECTING;
}

void wireless_link_connected_set(bool connected)
{
    if (s_connected == connected) {
        return;
    }
    s_connected = connected;
    if (connected) {
        s_last_rx_us = esp_timer_get_time();
    }
    ESP_LOGI(TAG, "link %s", connected ? "up" : "lost");
}

int8_t wireless_link_rssi_get(void)
{
    return s_rssi;
}

bool wireless_link_peer_mac_load(uint8_t *mac_addr)
{
    nvs_handle_t handle;
    size_t len = ESP_NOW_ETH_ALEN;
    bool ok = false;

    if (nvs_open(WL_NVS_NAMESPACE, NVS_READONLY, &handle) == ESP_OK) {
        ok = (nvs_get_blob(handle, PILE_NVS_KEY_PEER_MAC, mac_addr, &len) == ESP_OK) &&
             (len == ESP_NOW_ETH_ALEN);
        nvs_close(handle);
    }
    return ok;
}

esp_err_t wireless_link_peer_mac_store(const uint8_t *mac_addr)
{
    nvs_handle_t handle;
    esp_err_t ret;

    ret = nvs_open(WL_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (ret != ESP_OK) {
        return ret;
    }
    ret = nvs_set_blob(handle, PILE_NVS_KEY_PEER_MAC, mac_addr, ESP_NOW_ETH_ALEN);
    if (ret == ESP_OK) {
        ret = nvs_commit(handle);
    }
    nvs_close(handle);
    return ret;
}

uint8_t wireless_link_channel_load(void)
{
    uint8_t channel = WL_CHANNEL_DEFAULT;

    (void)wl_nvs_get_u8(PILE_NVS_KEY_CHAN, &channel);
    if ((channel < 1U) || (channel > 13U)) {
        channel = WL_CHANNEL_DEFAULT;
    }
    return channel;
}

esp_err_t wireless_link_peer_set(const uint8_t *mac_addr)
{
    esp_now_peer_info_t peer_info;
    esp_err_t ret;

    /* 对端换了地址时先删除旧的 peer，保证同一时刻只有一个通信对象 */
    if (s_peer_set && (memcmp(s_peer_mac, mac_addr, ESP_NOW_ETH_ALEN) != 0)) {
        (void)esp_now_del_peer(s_peer_mac);
        s_peer_set = false;
    }

    memset(&peer_info, 0, sizeof(peer_info));
    memcpy(peer_info.peer_addr, mac_addr, ESP_NOW_ETH_ALEN);
    peer_info.channel = s_channel;
    peer_info.ifidx = WIFI_IF_STA;
    ret = esp_now_add_peer(&peer_info);
    if ((ret == ESP_OK) || (ret == ESP_ERR_ESPNOW_EXIST)) {
        memcpy(s_peer_mac, mac_addr, ESP_NOW_ETH_ALEN);
        s_peer_set = true;
        return ESP_OK;
    }
    return ret;
}

bool wireless_link_peer_is_set(void)
{
    return s_peer_set;
}

bool wireless_link_peer_mac_get(uint8_t *mac_addr)
{
    if (!s_peer_set) {
        return false;
    }
    memcpy(mac_addr, s_peer_mac, ESP_NOW_ETH_ALEN);
    return true;
}

bool wireless_link_tx_frame(const uint8_t *frame_ptr, uint16_t frame_len)
{
    if (!s_enabled || s_tx_in_flight || (frame_len == 0U) ||
        (frame_len > (uint16_t)ESP_NOW_MAX_DATA_LEN_V2)) {
        return false;
    }
    s_tx_in_flight = true;
    /* peer_addr 为 NULL：发给 peer 列表中的全部 peer（只有一个） */
    if (esp_now_send(NULL, frame_ptr, frame_len) != ESP_OK) {
        s_tx_in_flight = false;
        return false;
    }
    return true;
}

bool wireless_link_tx_is_busy(void)
{
    return s_tx_in_flight;
}

bool wireless_link_tx_result_get(void)
{
    return s_tx_ok;
}

void wireless_link_tx_abort(void)
{
    s_tx_ok = false;
    s_tx_in_flight = false;
}

void wireless_link_rx_keepalive(int8_t rssi)
{
    s_last_rx_us = esp_timer_get_time();
    s_rssi = rssi;
}

bool wireless_link_rx_is_timed_out(int64_t timeout_us)
{
    return (esp_timer_get_time() - s_last_rx_us) > timeout_us;
}

uint16_t wireless_link_rx_pop(uint8_t *frame_ptr, uint16_t frame_size,
                             uint8_t *src_addr, int8_t *rssi_ptr)
{
    uint8_t rec_hdr[WL_RX_REC_HDR_LEN];
    uint16_t frame_len;
    uint32_t used_len;

    used_len = chry_ringbuffer_get_used(&s_rx_ring);
    if (used_len < WL_RX_REC_HDR_LEN) {
        return 0;
    }
    (void)chry_ringbuffer_peek(&s_rx_ring, rec_hdr, sizeof(rec_hdr));
    frame_len = (uint16_t)((uint16_t)rec_hdr[0] | ((uint16_t)rec_hdr[1] << 8));
    /* 接收回调先写记录头再写帧数据：数据尚未全部入队时先不取 */
    if (used_len < (uint32_t)frame_len + WL_RX_REC_HDR_LEN) {
        return 0;
    }
    if (frame_len > frame_size) {
        (void)chry_ringbuffer_drop(&s_rx_ring, WL_RX_REC_HDR_LEN + frame_len);
        return 0;
    }
    (void)chry_ringbuffer_drop(&s_rx_ring, WL_RX_REC_HDR_LEN);
    if (chry_ringbuffer_read(&s_rx_ring, frame_ptr, frame_len) != frame_len) {
        return 0;
    }
    if (src_addr != NULL) {
        memcpy(src_addr, &rec_hdr[3], ESP_NOW_ETH_ALEN);
    }
    if (rssi_ptr != NULL) {
        *rssi_ptr = (int8_t)rec_hdr[2];
    }
    return frame_len;
}
