//! 设备管理线程：持有 WinUSB 句柄，串行处理 UI 下发的命令并回发事件
//!
//! UI 与设备 I/O 解耦：所有 USB 传输都在独立线程执行，
//! 结果通过 mpsc 通道回传，UI 线程永不阻塞。

use std::sync::mpsc::{channel, Receiver, Sender};
use std::thread::JoinHandle;

use crate::protocol::{self, ProtocolError};
use crate::winusb::{WinUsbDevice, WinUsbError};

/// UI 下发的设备命令
#[derive(Debug)]
pub enum Cmd {
    /// 获取设备信息（固件版本 + 当前模式）
    GetInfo,
    /// 切换工作模式（设备将重启）
    SetMode(u8),
    /// 设置目标电压（mV）
    SetVoltage(u16),
    /// 读取目标电压（设定值 + 实测值，mV）
    GetVoltage,
    /// 控制目标复位电平（0=复位，1=释放）
    TargetReset(u8),
    /// 设置探针的 MAC 地址（写入设备 NVS）
    SetPeerMac([u8; protocol::MAC_LEN]),
    /// 查询无线链路状态
    GetLinkStatus,
    /// 开关无线模式（true=开启，false=关闭）
    SetWireless(bool),
    /// 读取本机 Wi-Fi MAC 地址
    GetLocalMac,
    /// 退出线程并释放设备
    Quit,
}

/// 设备线程回发给 UI 的事件
#[derive(Debug)]
pub enum Event {
    /// GET_INFO 成功（固件版本原始值、当前模式码）
    Info { version: u32, mode: u8 },
    /// 模式切换成功（设备将重启）
    ModeSet(u8),
    /// 目标电压（设定值、实测值，mV）
    Voltage { set_mv: u16, meas_mv: u16 },
    /// 目标复位电平设置成功
    ResetSet(u8),
    /// 探针 MAC 地址已写入设备
    PeerMacSet([u8; protocol::MAC_LEN]),
    /// 无线链路状态（状态码、RSSI dBm）
    LinkStatus { state: u8, rssi: i8 },
    /// 无线模式开关已生效（true=已开启）
    WirelessSet(bool),
    /// 本机 Wi-Fi MAC 地址
    LocalMac([u8; protocol::MAC_LEN]),
    /// 命令执行成功（无数据返回的命令）
    Ok,
    /// 操作失败（设备保持连接）
    Failed(String),
    /// 设备已断开（I/O 错误，句柄已释放）
    Disconnected(String),
}

/// 设备工作线程句柄集合
pub struct Worker {
    /// 命令发送端
    pub tx: Sender<Cmd>,
    /// 线程 JoinHandle（退出时 join）
    handle: Option<JoinHandle<()>>,
}

impl Worker {
    /// 请求线程退出并等待其结束（释放 WinUSB 句柄）
    pub fn shutdown(&mut self) {
        let _ = self.tx.send(Cmd::Quit);
        if let Some(h) = self.handle.take() {
            let _ = h.join();
        }
    }
}

impl Drop for Worker {
    fn drop(&mut self) {
        self.shutdown();
    }
}

/// 启动设备工作线程
///
/// * `dev` - 已打开的配置接口设备句柄（移交线程）
/// * `event_tx` - 事件回发通道
pub fn spawn(dev: WinUsbDevice, event_tx: Sender<Event>) -> Worker {
    let (cmd_tx, cmd_rx) = channel::<Cmd>();
    let handle = std::thread::spawn(move || {
        device_thread(dev, cmd_rx, event_tx);
    });
    Worker {
        tx: cmd_tx,
        handle: Some(handle),
    }
}

/// 设备线程主体：串行执行命令，I/O 失败时报告断开并释放句柄
fn device_thread(mut dev: WinUsbDevice, cmd_rx: Receiver<Cmd>, event_tx: Sender<Event>) {
    while let Ok(cmd) = cmd_rx.recv() {
        match cmd {
            Cmd::Quit => break,
            cmd => {
                let event = run_cmd(&mut dev, cmd);
                let dead = matches!(event, Event::Disconnected(_));
                if event_tx.send(event).is_err() {
                    break;
                }
                if dead {
                    /* 句柄已失效：显式释放，后续命令一律报"未连接" */
                    break;
                }
            }
        }
    }
    /* dev 在此 Drop：AbortPipe + WinUsb_Free + CloseHandle */
}

/// 执行单条命令并构造回发事件
fn run_cmd(dev: &mut WinUsbDevice, cmd: Cmd) -> Event {
    match cmd {
        Cmd::Quit => Event::Ok,
        Cmd::GetInfo => match transact(dev, protocol::CMD_GET_INFO, &[]) {
            Ok(payload) => match protocol::parse_info(&payload) {
                Ok((version, mode)) => Event::Info { version, mode },
                Err(e) => Event::Failed(e.to_string()),
            },
            Err(e) => map_io_err(e),
        },
        Cmd::SetMode(mode) => match transact(dev, protocol::CMD_SET_MODE, &[mode]) {
            Ok(_) => Event::ModeSet(mode),
            Err(e) => map_io_err(e),
        },
        Cmd::SetVoltage(mv) => match transact(
            dev,
            protocol::CMD_SET_VOLTAGE,
            &[(mv & 0xFF) as u8, (mv >> 8) as u8],
        ) {
            Ok(_) => Event::Ok,
            Err(e) => map_io_err(e),
        },
        Cmd::GetVoltage => match transact(dev, protocol::CMD_GET_VOLTAGE, &[]) {
            Ok(payload) => match protocol::parse_voltage(&payload) {
                Ok((set_mv, meas_mv)) => Event::Voltage { set_mv, meas_mv },
                Err(e) => Event::Failed(e.to_string()),
            },
            Err(e) => map_io_err(e),
        },
        Cmd::TargetReset(level) => match transact(dev, protocol::CMD_TARGET_RESET, &[level]) {
            Ok(_) => Event::ResetSet(level),
            Err(e) => map_io_err(e),
        },
        Cmd::SetPeerMac(mac_addr) => {
            match transact(dev, protocol::CMD_SET_PEER_MAC, &mac_addr) {
                Ok(_) => Event::PeerMacSet(mac_addr),
                Err(e) => map_io_err(e),
            }
        }
        Cmd::GetLinkStatus => match transact(dev, protocol::CMD_LINK_STATUS, &[]) {
            Ok(payload) => match protocol::parse_link_status(&payload) {
                Ok((state, rssi)) => Event::LinkStatus { state, rssi },
                Err(e) => Event::Failed(e.to_string()),
            },
            Err(e) => map_io_err(e),
        },
        Cmd::SetWireless(enable) => {
            match transact(dev, protocol::CMD_SET_WIRELESS, &[u8::from(enable)]) {
                Ok(_) => Event::WirelessSet(enable),
                Err(e) => map_io_err(e),
            }
        }
        Cmd::GetLocalMac => match transact(dev, protocol::CMD_GET_LOCAL_MAC, &[]) {
            Ok(payload) => match protocol::parse_mac(&payload) {
                Ok(mac_addr) => Event::LocalMac(mac_addr),
                Err(e) => Event::Failed(e.to_string()),
            },
            Err(e) => map_io_err(e),
        },
    }
}

/// 执行一次完整事务：发送请求帧 + 接收响应帧，返回响应负载
fn transact(
    dev: &mut WinUsbDevice,
    cmd: u8,
    payload: &[u8],
) -> Result<Vec<u8>, TransactionError> {
    let request = protocol::encode_request(cmd, payload);
    dev.write(protocol::CFG_OUT_EP, &request)?;

    /* 响应帧最大 8 字节（GET_LOCAL_MAC），512 字节缓冲足够 */
    let mut buf = [0u8; 512];
    let n = dev.read(protocol::CFG_IN_EP, &mut buf)?;
    let payload = protocol::parse_response(&buf[..n])?;
    Ok(payload.to_vec())
}

/// 事务级错误（叠加协议错误与 I/O 错误）
enum TransactionError {
    /// WinUSB I/O 错误
    Io(WinUsbError),
    /// 协议帧错误
    Protocol(ProtocolError),
}

impl std::fmt::Display for TransactionError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            TransactionError::Io(e) => write!(f, "{}", e),
            TransactionError::Protocol(e) => write!(f, "{}", e),
        }
    }
}

impl From<WinUsbError> for TransactionError {
    fn from(e: WinUsbError) -> Self {
        TransactionError::Io(e)
    }
}

impl From<ProtocolError> for TransactionError {
    fn from(e: ProtocolError) -> Self {
        TransactionError::Protocol(e)
    }
}

/// 将事务错误映射为 UI 事件：I/O 失败视为断开，协议错误视为普通失败
fn map_io_err(e: TransactionError) -> Event {
    match e {
        TransactionError::Io(err) => Event::Disconnected(err.to_string()),
        TransactionError::Protocol(err) => Event::Failed(err.to_string()),
    }
}
