//! 构建脚本：编译 Slint UI 描述文件为 Rust 代码

fn main() {
    slint_build::compile("ui/appwindow.slint").expect("Slint UI 编译失败");
}
