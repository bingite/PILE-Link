//! WinUSB 设备枚举与 bulk 管道读写封装
//!
//! 设备端配置接口通过 MSOS2 WinUSB MULTI 描述符注册了
//! 设备接口 GUID `{CDB3B5AD-293B-4663-AA36-1AAE46463776}`（CherryUSB 模板值）。
//! 本模块按该 GUID 枚举当前在线的设备接口路径，并按管道特征
//! （IN 0x84 / OUT 0x03，与固件 protocol.rs 契约一致）识别配置接口。
//! 注意：配置接口的接口编号随模式变化（模式 1 为 3，模式 2 为 4），
//! 不能按编号匹配。

use std::mem::size_of;

use windows::core::{GUID, HRESULT, PCWSTR};
use windows::Win32::Devices::DeviceAndDriverInstallation::{
    CM_Get_Device_Interface_ListW, CM_Get_Device_Interface_List_SizeW,
    CM_GET_DEVICE_INTERFACE_LIST_PRESENT, CR_SUCCESS,
};
use windows::Win32::Devices::Usb::{
    USB_INTERFACE_DESCRIPTOR, WINUSB_INTERFACE_HANDLE, WINUSB_PIPE_INFORMATION, WinUsb_Free,
    WinUsb_GetOverlappedResult, WinUsb_Initialize, WinUsb_QueryInterfaceSettings, WinUsb_QueryPipe,
    WinUsb_ReadPipe, WinUsb_SetPipePolicy, PIPE_TRANSFER_TIMEOUT, WinUsb_AbortPipe, WinUsb_WritePipe,
};
use windows::Win32::Foundation::{CloseHandle, ERROR_IO_PENDING, HANDLE, WAIT_OBJECT_0};
use windows::Win32::Storage::FileSystem::{
    CreateFileW, FILE_ATTRIBUTE_NORMAL, FILE_FLAGS_AND_ATTRIBUTES, FILE_SHARE_MODE, OPEN_EXISTING,
};
use windows::Win32::System::IO::OVERLAPPED;
use windows::Win32::System::Threading::{CreateEventW, WaitForSingleObject, INFINITE};

/// 设备接口 GUID（固件 MSOS2 描述符内嵌的 CherryUSB 模板 GUID）
pub const WINUSB_IFACE_GUID: GUID = GUID {
    data1: 0xCDB3B5AD,
    data2: 0x293B,
    data3: 0x4663,
    data4: [0xAA, 0x36, 0x1A, 0xAE, 0x46, 0x46, 0x37, 0x76],
};

/// GENERIC_READ | GENERIC_WRITE（0x80000000 | 0x40000000）
const GENERIC_RW: u32 = 0xC000_0000;

/// 设备句柄必须以异步方式打开，否则 WinUsb_Initialize 返回 ERROR_INVALID_HANDLE
const FILE_FLAG_OVERLAPPED: FILE_FLAGS_AND_ATTRIBUTES = FILE_FLAGS_AND_ATTRIBUTES(0x4000_0000);

/// WinUSB 底层 I/O 错误
#[derive(Debug)]
pub enum WinUsbError {
    /// 未枚举到任何可用的配置接口设备
    NotFound,
    /// Windows API 调用失败（携带错误描述）
    Api(String),
}

impl std::fmt::Display for WinUsbError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            WinUsbError::NotFound => write!(f, "未找到 PILE-Link 设备（请确认已插入）"),
            WinUsbError::Api(msg) => write!(f, "{}", msg),
        }
    }
}

impl std::error::Error for WinUsbError {}

/// 将 `windows::core::Result` / `BOOL` 失败转换为带 API 名的错误
fn api_err(api: &str, e: windows::core::Error) -> WinUsbError {
    WinUsbError::Api(format!("{} 失败: {}", api, e))
}

/// 判断错误码是否为 I/O 挂起（ERROR_IO_PENDING）
fn is_io_pending(e: &windows::core::Error) -> bool {
    e.code() == HRESULT::from_win32(ERROR_IO_PENDING.0)
}

/// 提交一次 OVERLAPPED 管道传输并阻塞等待完成
///
/// 设备句柄以 `FILE_FLAG_OVERLAPPED` 打开后，管道读写必须携带 OVERLAPPED
/// 结构并等待完成；否则调用会失败或误报完成。
///
/// # 参数
/// - `iface` - WinUSB 接口句柄
/// - `submit` - 执行具体传输的闭包：传入 OVERLAPPED 指针与传输字节数出参
///
/// # 返回
/// 实际传输的字节数
///
/// # Safety
/// 调用方须保证 `iface` 有效且 `submit` 内的缓冲区在等待期间保持有效
unsafe fn wait_transfer(
    iface: WINUSB_INTERFACE_HANDLE,
    submit: impl FnOnce(*const OVERLAPPED, *mut u32) -> windows::core::Result<()>,
) -> Result<usize, WinUsbError> {
    let event = CreateEventW(None, true, false, None)
        .map_err(|e| api_err("CreateEventW", e))?;
    let result = (|| -> Result<usize, WinUsbError> {
        let mut overlapped = OVERLAPPED::default();
        overlapped.hEvent = event;
        let mut transferred = 0u32;

        if let Err(e) = submit(&overlapped, &mut transferred) {
            if !is_io_pending(&e) {
                return Err(api_err("WinUsb 管道传输", e));
            }
            /* I/O 挂起：等待完成（IN 管道已设 300ms 超时策略，不会永久阻塞） */
            if WaitForSingleObject(event, INFINITE) != WAIT_OBJECT_0 {
                return Err(WinUsbError::Api("WaitForSingleObject 失败".into()));
            }
            if let Err(e) =
                WinUsb_GetOverlappedResult(iface, &overlapped, &mut transferred, false)
            {
                return Err(api_err("WinUsb_GetOverlappedResult", e));
            }
        }
        Ok(transferred as usize)
    })();
    let _ = CloseHandle(event);
    result
}

/// 已打开的配置接口设备句柄（文件句柄 + WinUSB 接口句柄）
pub struct WinUsbDevice {
    /// 设备接口文件句柄（CreateFileW 打开）
    file: HANDLE,
    /// WinUSB 接口句柄（对应配置接口）
    iface: WINUSB_INTERFACE_HANDLE,
}

// 句柄为裸指针类型，跨线程 move 由本模块内部管理（单线程使用）
unsafe impl Send for WinUsbDevice {}

impl WinUsbDevice {
    /// 枚举并打开第一个匹配配置接口管道特征的 WinUSB 设备接口
    pub fn open() -> Result<WinUsbDevice, WinUsbError> {
        let mut last_err = WinUsbError::NotFound;
        for path in enum_device_paths() {
            match open_path(&path) {
                Ok(dev) => return Ok(dev),
                Err(e) => last_err = e,
            }
        }
        Err(last_err)
    }

    /// 从 IN 管道读取一帧数据
    ///
    /// * `ep` - 管道 ID（端点地址，如 0x84）
    /// * `buf` - 接收缓冲
    ///
    /// 返回实际接收字节数（受管道路径超时策略限制）
    pub fn read(&self, ep: u8, buf: &mut [u8]) -> Result<usize, WinUsbError> {
        unsafe {
            wait_transfer(self.iface, |ov, n| {
                WinUsb_ReadPipe(self.iface, ep, Some(buf), Some(n), Some(ov))
            })
        }
    }

    /// 向 OUT 管道写入一帧数据
    ///
    /// * `ep` - 管道 ID（端点地址，如 0x03）
    /// * `data` - 待发送数据
    pub fn write(&self, ep: u8, data: &[u8]) -> Result<usize, WinUsbError> {
        unsafe {
            wait_transfer(self.iface, |ov, n| {
                WinUsb_WritePipe(self.iface, ep, data, Some(n), Some(ov))
            })
        }
    }
}

impl Drop for WinUsbDevice {
    fn drop(&mut self) {
        unsafe {
            let _ = WinUsb_AbortPipe(self.iface, protocol::CFG_IN_EP);
            let _ = WinUsb_AbortPipe(self.iface, protocol::CFG_OUT_EP);
            let _ = WinUsb_Free(self.iface);
            let _ = CloseHandle(self.file);
        }
    }
}

use crate::protocol;

/// 枚举 GUID 下全部 PRESENT 设备接口路径（UTF-16 字符串）
fn enum_device_paths() -> Vec<Vec<u16>> {
    let mut paths = Vec::new();
    unsafe {
        let mut len = 0u32;
        let cr = CM_Get_Device_Interface_List_SizeW(
            &mut len,
            &WINUSB_IFACE_GUID,
            PCWSTR::null(),
            CM_GET_DEVICE_INTERFACE_LIST_PRESENT,
        );
        if cr != CR_SUCCESS || len == 0 {
            return paths;
        }

        let mut buf = vec![0u16; len as usize];
        let cr = CM_Get_Device_Interface_ListW(
            &WINUSB_IFACE_GUID,
            PCWSTR::null(),
            &mut buf,
            CM_GET_DEVICE_INTERFACE_LIST_PRESENT,
        );
        if cr != CR_SUCCESS {
            return paths;
        }

        /* 单个 REG_MULTI_SZ 风格列表：以 \0 分隔、双 \0 结尾；
           每个路径必须补回 \0，否则 CreateFileW 会读到越界垃圾 */
        for s in buf.split(|&c| c == 0) {
            if !s.is_empty() {
                let mut path = s.to_vec();
                path.push(0);
                paths.push(path);
            }
        }
    }
    paths
}

/// 打开一条设备接口路径并校验其为配置接口（按管道特征匹配）
fn open_path(path: &[u16]) -> Result<WinUsbDevice, WinUsbError> {
    unsafe {
        let file = CreateFileW(
            PCWSTR(path.as_ptr()),
            GENERIC_RW,
            FILE_SHARE_MODE(0),
            None,
            OPEN_EXISTING,
            FILE_ATTRIBUTE_NORMAL | FILE_FLAG_OVERLAPPED,
            None,
        )
        .map_err(|e| api_err("CreateFileW", e))?;

        let mut iface = WINUSB_INTERFACE_HANDLE::default();
        if let Err(e) = WinUsb_Initialize(file, &mut iface) {
            let _ = CloseHandle(file);
            return Err(api_err("WinUsb_Initialize", e));
        }

        let mut desc = USB_INTERFACE_DESCRIPTOR::default();
        if let Err(e) = WinUsb_QueryInterfaceSettings(iface, 0, &mut desc) {
            let _ = WinUsb_Free(iface);
            let _ = CloseHandle(file);
            return Err(api_err("WinUsb_QueryInterfaceSettings", e));
        }

        if !is_config_interface(iface, &desc) {
            let _ = WinUsb_Free(iface);
            let _ = CloseHandle(file);
            return Err(WinUsbError::NotFound);
        }

        /* 管道读超时 1000ms：设备掉线时避免永久阻塞；
           无线模式下固件转发给探针的命令最长等待 500ms 才回错误响应，超时须大于该值 */
        let timeout: u32 = 1000;
        let _ = WinUsb_SetPipePolicy(
            iface,
            protocol::CFG_IN_EP,
            PIPE_TRANSFER_TIMEOUT,
            size_of::<u32>() as u32,
            &timeout as *const u32 as *const std::ffi::c_void,
        );

        Ok(WinUsbDevice { file, iface })
    }
}

/// 判断接口是否为配置接口（按管道特征匹配：IN 0x84 / OUT 0x03）
///
/// 配置接口的接口编号随固件模式变化（DAP-LINK 模式为 3，FT2232H 模式为 4），
/// 不能按编号匹配；但其管道布局固定不变，且与固件 `protocol.rs`
/// 的端点契约一致，故按管道 ID 识别。
///
/// # 参数
/// - `iface` - WinUSB 接口句柄
/// - `desc` - 该接口的接口描述符（提供端点数量）
///
/// # 返回
/// 同时找到 IN 0x84 与 OUT 0x03 两条管道时返回 true
///
/// # Safety
/// 调用方须保证 `iface` 有效
unsafe fn is_config_interface(
    iface: WINUSB_INTERFACE_HANDLE,
    desc: &USB_INTERFACE_DESCRIPTOR,
) -> bool {
    let mut found_in = false;
    let mut found_out = false;
    for i in 0..desc.bNumEndpoints {
        let mut pipe = WINUSB_PIPE_INFORMATION::default();
        if WinUsb_QueryPipe(iface, 0, i, &mut pipe).is_err() {
            return false;
        }
        if pipe.PipeId == protocol::CFG_IN_EP {
            found_in = true;
        } else if pipe.PipeId == protocol::CFG_OUT_EP {
            found_out = true;
        }
    }
    found_in && found_out
}
