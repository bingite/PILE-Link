//! 主窗口与 UI 交互（Slint 实现）
//!
//! 布局：设备状态 / 固件信息 / 模式切换 / 目标电压 / 目标复位 / 日志。
//! 设备线程经 mpsc 通道回发事件，由转发线程投递至 Slint 事件循环处理；
//! 电压轮询与模式切换重连使用 slint::Timer，UI 线程无阻塞等待。

use std::cell::RefCell;
use std::rc::Rc;
use std::sync::mpsc::{channel, Sender};
use std::time::Duration;

use slint::{ComponentHandle, Timer, TimerMode, Weak};

use crate::device::{self, Cmd, Event, Worker};
use crate::protocol::{self, MODE_DAPLINK, MODE_FT2232};
use crate::winusb::WinUsbDevice;

slint::include_modules!();

/// 电压轮询周期（ms）
const POLL_INTERVAL_MS: u64 = 500;
/// 模式切换后自动重连等待时间（ms）：设备模式切换后重启需要的时间
const RECONNECT_DELAY_MS: u64 = 2500;
/// 日志文本上限（字节数），超出后丢弃最早的行
const LOG_MAX_CHARS: usize = 64 * 1024;

thread_local! {
    /// 主线程全局应用状态：UI 回调、定时器与设备事件处理共享
    static APP: RefCell<Option<Rc<App>>> = RefCell::new(None);
}

/// 应用状态（仅主线程访问）
struct App {
    /// 主窗口弱引用（避免组件与状态互相持有）
    ui: Weak<AppWindow>,
    /// 设备事件发送端（clone 给每次 spawn 的设备线程）
    event_tx: Sender<Event>,
    /// 设备工作线程（含命令发送端）
    worker: RefCell<Option<Worker>>,
    /// 电压自动轮询定时器
    poll_timer: Timer,
    /// 模式切换后自动重连定时器（一次性）
    reconnect_timer: Timer,
}

/// 应用入口：构建界面、注册回调、启动事件转发线程并进入 Slint 事件循环
pub fn run() {
    let (event_tx, event_rx) = channel::<Event>();
    let ui = AppWindow::new().expect("创建主窗口失败");

    let app = Rc::new(App {
        ui: ui.as_weak(),
        event_tx,
        worker: RefCell::new(None),
        poll_timer: Timer::default(),
        reconnect_timer: Timer::default(),
    });
    APP.with(|slot| *slot.borrow_mut() = Some(app.clone()));

    /* ---- UI 回调注册 ---- */
    let a = app.clone();
    ui.on_connect_clicked(move || a.connect());
    let a = app.clone();
    ui.on_disconnect_clicked(move || {
        a.disconnect();
        a.log("[信息] 已断开。");
    });
    let a = app.clone();
    ui.on_apply_mode_clicked(move || {
        let mode = if a
            .ui
            .upgrade()
            .map(|u| u.get_mode_dap())
            .unwrap_or(true)
        {
            MODE_DAPLINK
        } else {
            MODE_FT2232
        };
        a.send(Cmd::SetMode(mode));
    });
    let a = app.clone();
    ui.on_set_voltage_clicked(move || {
        let mv = a
            .ui
            .upgrade()
            .and_then(|u| u.get_voltage_input().trim().parse::<u16>().ok())
            .filter(|&mv| mv <= 6000);
        match mv {
            Some(mv) => a.send(Cmd::SetVoltage(mv)),
            None => a.log("[错误] 电压值无效（0~6000 mV）。"),
        }
    });
    let a = app.clone();
    ui.on_reset_low_clicked(move || a.send(Cmd::TargetReset(0)));
    let a = app.clone();
    ui.on_reset_high_clicked(move || a.send(Cmd::TargetReset(1)));

    /* ---- 设备事件转发线程：阻塞接收并投递至 Slint 事件循环 ---- */
    std::thread::spawn(move || {
        while let Ok(event) = event_rx.recv() {
            let ok = slint::invoke_from_event_loop(move || {
                APP.with(|slot| {
                    if let Some(app) = slot.borrow().as_ref() {
                        app.on_event(event);
                    }
                });
            })
            .is_ok();
            if !ok {
                /* 事件循环已退出 */
                break;
            }
        }
    });

    app.log("PILE-Link 上位机已启动，请连接设备。");
    ui.show().expect("显示主窗口失败");
    if let Err(e) = slint::run_event_loop() {
        eprintln!("事件循环异常退出：{e}");
    }
    /* 窗口关闭后回收设备线程 */
    app.disconnect();
}

impl App {
    /* ================ 连接管理 ================ */

    /// 连接设备：枚举并打开配置接口，启动设备线程，请求设备信息
    fn connect(&self) {
        if self.worker.borrow().is_some() {
            self.disconnect();
        }
        match WinUsbDevice::open() {
            Ok(dev) => {
                *self.worker.borrow_mut() = Some(device::spawn(dev, self.event_tx.clone()));
                self.send(Cmd::GetInfo);
            }
            Err(e) => self.log(&format!("[错误] {e}")),
        }
    }

    /// 断开设备：停止定时器，退出并回收设备线程，复位状态显示
    fn disconnect(&self) {
        self.poll_timer.stop();
        self.reconnect_timer.stop();
        if let Some(mut w) = self.worker.borrow_mut().take() {
            w.shutdown();
        }
        if let Some(ui) = self.ui.upgrade() {
            ui.set_connected(false);
            ui.set_device_state("未连接".into());
        }
    }

    /* ================ 设备事件处理 ================ */

    /// 设备线程事件处理（经转发线程投递，在 Slint 事件循环线程执行）
    fn on_event(&self, event: Event) {
        let ui = match self.ui.upgrade() {
            Some(ui) => ui,
            None => return,
        };
        match event {
            Event::Info { version, mode } => {
                ui.set_connected(true);
                ui.set_device_state("已连接".into());
                let text = format!(
                    "PILE-Link {}（模式：{}）",
                    protocol::format_version(version),
                    protocol::format_mode(mode)
                );
                self.log(&format!("[信息] 已连接：{text}"));
                ui.set_fw_version(text.into());
                let dap = mode == MODE_DAPLINK;
                ui.set_mode_dap(dap);
                ui.set_mode_ft(!dap);
                self.poll_timer.start(
                    TimerMode::Repeated,
                    Duration::from_millis(POLL_INTERVAL_MS),
                    || {
                        APP.with(|slot| {
                            if let Some(app) = slot.borrow().as_ref() {
                                app.send(Cmd::GetVoltage);
                            }
                        })
                    },
                );
            }
            Event::ModeSet(mode) => {
                self.log(&format!(
                    "[信息] 模式已保存为 {}，设备重启中，稍后自动重连……",
                    protocol::format_mode(mode)
                ));
                self.disconnect();
                ui.set_device_state("重启中".into());
                ui.set_fw_version("--".into());
                self.reconnect_timer.start(
                    TimerMode::SingleShot,
                    Duration::from_millis(RECONNECT_DELAY_MS),
                    || {
                        APP.with(|slot| {
                            if let Some(app) = slot.borrow().as_ref() {
                                app.log("[信息] 尝试重新连接……");
                                app.connect();
                            }
                        })
                    },
                );
            }
            Event::Voltage { set_mv, meas_mv } => {
                ui.set_voltage_meas(
                    format!("实测：{meas_mv} mV（设定 {set_mv} mV）").into(),
                );
            }
            Event::ResetSet(level) => {
                self.log(if level == 0 {
                    "[信息] 目标已复位（RESET 拉低）。"
                } else {
                    "[信息] 目标复位已释放。"
                });
            }
            Event::Ok => self.log("[信息] 设置成功。"),
            Event::Failed(msg) => self.log(&format!("[错误] {msg}")),
            Event::Disconnected(msg) => {
                self.poll_timer.stop();
                self.reconnect_timer.stop();
                /* 设备线程已退出，回收句柄 */
                if let Some(mut w) = self.worker.borrow_mut().take() {
                    w.shutdown();
                }
                ui.set_connected(false);
                ui.set_device_state("未连接".into());
                self.log(&format!("[断开] {msg}"));
            }
        }
    }

    /* ================ 辅助方法 ================ */

    /// 向设备线程发送命令（设备未连接时记日志）
    fn send(&self, cmd: Cmd) {
        if let Some(w) = self.worker.borrow().as_ref() {
            if w.tx.send(cmd).is_err() {
                self.log("[错误] 设备线程已退出。");
            }
        } else {
            self.log("[错误] 设备未连接。");
        }
    }

    /// 向日志框追加一行（超过上限时丢弃最早的行）
    fn log(&self, line: &str) {
        if let Some(ui) = self.ui.upgrade() {
            let mut text = ui.get_log_text().to_string();
            if text.len() + line.len() > LOG_MAX_CHARS {
                let mut cut = text.len().saturating_sub(LOG_MAX_CHARS / 2);
                while cut < text.len() && !text.is_char_boundary(cut) {
                    cut += 1;
                }
                if let Some(pos) = text[cut..].find('\n') {
                    cut += pos + 1;
                }
                text.drain(..cut);
            }
            text.push_str(line);
            text.push('\n');
            ui.set_log_text(text.into());
        }
    }
}
