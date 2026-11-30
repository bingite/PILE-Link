//! PILE-Link 复合 USB 调试器上位机入口
//!
//! 功能：设备连接（WinUSB 配置接口）、固件版本/工作模式查看、
//! 模式切换（DAP-LINK ↔ FT2232H）、目标电压设置与测量、目标复位控制。

mod device;
mod protocol;
mod ui;
mod winusb;

fn main() {
    ui::run();
}
