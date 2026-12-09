//! PILE-Link 复合 USB 调试器上位机入口
//!
//! 功能：设备连接（WinUSB 配置接口）、固件版本/工作模式查看、
//! 模式切换（DAP-LINK ↔ FT2232H）、目标电压设置与测量、目标复位控制、
//! 无线调试（读取本机 MAC、设置探针 MAC、开关无线模式、查看链路状态）。

mod device;
mod protocol;
mod ui;
mod winusb;

fn main() {
    ui::run();
}
