# 第三方组件与许可声明

本项目采用 Apache License 2.0 授权，详见根目录 `LICENSE`。

项目中包含或参考的第三方组件按各自许可证分发，主要说明如下：

| 组件 / 来源 | 许可证 | 说明 |
|---|---|---|
| ESP-IDF | Apache-2.0 | Espressif Systems 提供 |
| ARM CMSIS-DAP | Apache-2.0 | 位于 `local_component/cmsis-dap`，保留 ARM 原始版权和许可证头 |
| CherryDAP | Apache-2.0 | cherry-embedded 项目 |
| CherryUSB | Apache-2.0 | cherry-embedded 项目，作为 managed component 引入 |
| cherryrb | Apache-2.0 | Copyright (c) 2022, Egahp，位于 `local_component/cherryrb` |
| swd-esp | MIT | Copyright (c) 2021, Jackson Ming Hu；相关代码参考/适配自该项目，保留 MIT 许可文本 |
| FT-LINK | 未声明许可证 | `local_component/ftdi-mpsse` 的 MPSSE 解析器移植自 FT-LINK；FT-LINK 仓库未提供明确许可证 |
| Slint | GPL-3.0-only / Slint Royalty-free 2.0 / Slint Software 3.0 | `PILE-LinK-HostComputer` 使用的 Rust GUI 库，按所选许可条款使用 |

swd-esp 的 MIT 许可文本位于 `参考/swd-esp-master/LICENSE`。

> 注意：FT-LINK 仓库当前未声明开源许可证。在取得原作者明确授权或完成独立重写之前，不应将 `local_component/ftdi-mpsse` 中来源于 FT-LINK 的代码作为 Apache-2.0 代码对外分发。
