//! 配置接口协议帧编解码（与固件 usb_config_intf.c 对应）
//!
//! 请求帧格式：`[CMD 1B][LEN 1B][PAYLOAD...]`
//! 响应帧格式：`[STATUS 1B][LEN 1B][PAYLOAD...]`

/// 响应状态：成功
pub const STATUS_OK: u8 = 0x00;
/// 响应状态：错误
///
/// 当前 UI 流程仅依赖 STATUS_OK 判定成功，保留以完整对应固件协议定义
#[allow(dead_code)]
pub const STATUS_ERR: u8 = 0x01;

/// 获取设备信息（返回：固件版本 4B 大端 + 当前模式 1B）
pub const CMD_GET_INFO: u8 = 0x01;
/// 设置工作模式（payload: mode 1B），设备自动重启生效
pub const CMD_SET_MODE: u8 = 0x02;
/// 获取当前工作模式（返回：mode 1B）
///
/// 当前 UI 通过 GET_INFO 即可同步获得模式，保留以完整对应固件协议定义
#[allow(dead_code)]
pub const CMD_GET_MODE: u8 = 0x03;
/// 设置目标电压（payload: mV 2B 小端）
pub const CMD_SET_VOLTAGE: u8 = 0x04;
/// 获取目标电压（返回：设定值 2B + 实测值 2B，单位 mV 小端）
pub const CMD_GET_VOLTAGE: u8 = 0x05;
/// 控制目标复位（payload: level 1B，0 复位 / 1 释放）
pub const CMD_TARGET_RESET: u8 = 0x06;

/// 工作模式：DAP-LINK（CMSIS-DAP v2 + CDC + 配置接口）
pub const MODE_DAPLINK: u8 = 1;
/// 工作模式：FT2232H（FTDI JTAG/MPSSE + CDC + 配置接口）
pub const MODE_FT2232: u8 = 2;

/// 配置接口 OUT 端点（bulk）
pub const CFG_OUT_EP: u8 = 0x03;
/// 配置接口 IN 端点（bulk）
pub const CFG_IN_EP: u8 = 0x84;

/// 协议解析错误
#[derive(Debug)]
pub enum ProtocolError {
    /// 响应帧过短（不足 2 字节帧头）
    ShortFrame,
    /// 帧头声明的长度与实际负载不符
    BadLength {
        /// 帧头声明的负载长度
        declared: usize,
        /// 实际收到的负载长度
        actual: usize,
    },
    /// 设备返回错误状态（STATUS_ERR）
    DeviceError(u8),
}

impl std::fmt::Display for ProtocolError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            ProtocolError::ShortFrame => write!(f, "响应帧过短"),
            ProtocolError::BadLength { declared, actual } => {
                write!(f, "响应长度不符（声明 {}，实际 {}）", declared, actual)
            }
            ProtocolError::DeviceError(st) => write!(f, "设备返回错误状态（0x{:02X}）", st),
        }
    }
}

impl std::error::Error for ProtocolError {}

/// 构造一条请求帧：`[CMD][LEN][PAYLOAD...]`
///
/// * `cmd` - 命令码
/// * `payload` - 命令负载（不含帧头）
pub fn encode_request(cmd: u8, payload: &[u8]) -> Vec<u8> {
    let mut frame = Vec::with_capacity(payload.len() + 2);
    frame.push(cmd);
    frame.push(payload.len() as u8);
    frame.extend_from_slice(payload);
    frame
}

/// 解析一条响应帧，返回负载切片
///
/// * `frame` - 响应帧原始字节（`[STATUS][LEN][PAYLOAD...]`）
pub fn parse_response(frame: &[u8]) -> Result<&[u8], ProtocolError> {
    if frame.len() < 2 {
        return Err(ProtocolError::ShortFrame);
    }
    let status = frame[0];
    if status != STATUS_OK {
        return Err(ProtocolError::DeviceError(status));
    }
    let declared = frame[1] as usize;
    let actual = frame.len() - 2;
    if declared > actual {
        return Err(ProtocolError::BadLength { declared, actual });
    }
    Ok(&frame[2..2 + declared])
}

/// 解析 GET_INFO 负载：固件版本 4B（大端）+ 当前模式 1B
///
/// * `payload` - GET_INFO 响应负载（5 字节）
pub fn parse_info(payload: &[u8]) -> Result<(u32, u8), ProtocolError> {
    if payload.len() < 5 {
        return Err(ProtocolError::BadLength {
            declared: 5,
            actual: payload.len(),
        });
    }
    let ver = ((payload[0] as u32) << 24)
        | ((payload[1] as u32) << 16)
        | ((payload[2] as u32) << 8)
        | (payload[3] as u32);
    Ok((ver, payload[4]))
}

/// 解析 GET_VOLTAGE 负载：设定值 2B + 实测值 2B（均 mV 小端）
///
/// * `payload` - GET_VOLTAGE 响应负载（4 字节）
pub fn parse_voltage(payload: &[u8]) -> Result<(u16, u16), ProtocolError> {
    if payload.len() < 4 {
        return Err(ProtocolError::BadLength {
            declared: 4,
            actual: payload.len(),
        });
    }
    let set_mv = (payload[0] as u16) | ((payload[1] as u16) << 8);
    let meas_mv = (payload[2] as u16) | ((payload[3] as u16) << 8);
    Ok((set_mv, meas_mv))
}

/// 将固件版本号（0xMMmmpp）格式化为 "v1.0.0" 形式
///
/// * `ver` - 固件版本原始值
pub fn format_version(ver: u32) -> String {
    format!(
        "v{}.{}.{}",
        (ver >> 24) & 0xFF,
        (ver >> 16) & 0xFF,
        (ver >> 8) & 0xFF
    )
}

/// 将工作模式码格式化为可读名称
///
/// * `mode` - 模式码（1=DAP-LINK，2=FT2232H）
pub fn format_mode(mode: u8) -> &'static str {
    match mode {
        MODE_DAPLINK => "DAP-LINK",
        MODE_FT2232 => "FT2232H",
        _ => "未知",
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn request_roundtrip() {
        let f = encode_request(CMD_SET_VOLTAGE, &[0xDC, 0x05]);
        assert_eq!(f, vec![0x04, 0x02, 0xDC, 0x05]);
    }

    #[test]
    fn response_ok() {
        let p = parse_response(&[0x00, 0x04, 0xDC, 0x05, 0xDC, 0x05]).unwrap();
        assert_eq!(p, &[0xDC, 0x05, 0xDC, 0x05]);
    }

    #[test]
    fn response_err() {
        assert!(matches!(
            parse_response(&[0x01, 0x00]),
            Err(ProtocolError::DeviceError(0x01))
        ));
    }

    #[test]
    fn info_parse() {
        let (ver, mode) = parse_info(&[0x01, 0x00, 0x00, 0x00, 0x01]).unwrap();
        assert_eq!(format_version(ver), "v1.0.0");
        assert_eq!(format_mode(mode), "DAP-LINK");
    }

    #[test]
    fn voltage_parse() {
        let (s, m) = parse_voltage(&[0xDC, 0x05, 0xDC, 0x05]).unwrap();
        assert_eq!(s, 1500);
        assert_eq!(m, 1500);
    }
}
