本包已删除旧版编译输出，避免误烧录旧 hex。
请用 Keil 打开 MW_Proj.uvprojx 后重新 Rebuild。

本次修改源文件：
- Core/Src/app/app_cmd.c
- docs/serial_commands.md

修改重点：
- USART3：完整调试命令口。
- USART1：HMI 专用口，只允许 DR 和 SEQ 整版洗板命令。
