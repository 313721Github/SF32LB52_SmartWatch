# 任务06测试

从本目录运行 Run-Task6.ps1，使用 Windows PowerShell 5.1。脚本在内存编译同目录的 Sw52Task6WinRt.cs，由兼容桥在运行时将 WinRT 异步操作转换为 .NET Task。主脚本通过 COM7 采集设备侧证据，并按已知地址和服务 UUID 发现手表。

每次运行从 Q1 开始并实际执行 P1～P9。回读订阅状态时，脚本无缓存读取 RESULT 和 STATUS 的 0x2902 描述符，使用原始字节 00 00 验证初始和重连状态。串口解析识别任务命令结束标记与 Shell 提示符，提示符之后的异步 SDK 输出可与回复一起留档。

固件测试入口是 SmartWatch_Project/src/modules/ble/ble_task6_test.c，声明位于同目录的 ble_task6_test.h。ble_service.c 提供诊断快照和发送观察钩子。诊断启用条件为 RT_USING_FINSH。未配置注入时使用正常 SDK 发送路径。

## 测试映射

| 用例 | 验证 |
| --- | --- |
| Q1 | 固件标识、11 项只读编解码向量、探测签名、GATT 四项特征、初始 CCCD 和 NO_RESULT |
| P1–P2 | 0 B 和 8 B ATT 0x0D 且 RX 未受理、探测 1/8 B、9 B 合法分片、重复片、缺片超时 |
| P3–P4 | 版本、类型、范围、长度、UTF-8、内嵌 NUL、错序与重叠、MTU 足够时的 21 B 超长拒绝 |
| P5–P6 | PC UTC 校时、读回代际、状态、已完成 ID 去重、跨片 UTF-8、通知替换和合并、210 B 最大负载 |
| P7–P8 | RESULT 通知、STATUS 设备侧最小间隔、最长 8 秒软件额度注入、同一结果重试、发送等待到期、RESULT READ 保留及恢复 |
| P9 | 带未完成分片断连，重新广播、重连、CCCD 与结果清理、新代际从 ID 1 开始 |
| 设备回归 | 开始与结束保留 RTC、通知、运动、BLE、线程、heap 原始输出。实物表盘、弹层、按键触摸另在现场观察 |

事件日志区分 ATT 结果、逻辑结果、设备 SDK 接纳和 Windows 通知回调。软件模拟不会消耗 SDK credit，也不计入实际 SDK 无额度计数。真实 SDK 无额度是否出现按串口计数单独记录。MTU 不足导致超长用例跳过时，summary.json 标为 partial。

## 实测前与证据

使用任务06候选固件的 watch_info 标识作为 FirmwareMarker。电池和 USB 连续供电，设备应处于未连接且在广播的状态。关闭其他串口工具，手机保持断连。COM7 的已验证流控设置须保留。脚本会用电脑 UTC 修改手表 RTC，并提交测试通知。

一次会话使用新的输出目录。events.jsonl 保存 GATT 与 UART 记录，uart-rx.bin 保存实际收到的串口字节，summary.json 汇总已通过、跳过、失败和清理。上限 45 分钟为自动流程停止预算，单次操作另有时限。整体验收计划约 50 分钟，余量用于实物回归。WinRT 操作超时后停止提交新操作并释放本机对象，底层 ATT 完成状态按未知记录。

Windows 端在 GATT_QUALIFIED 事件记录实际 MTU。任务06的 MTU 23 实链采用手机单独验证。若 P9 的 Windows 服务发现返回 Unreachable，本次失败保留在 summary.json，重连复验使用新的证据目录。

运行形式见下方，固件标识和目录在实际下载后填入。

~~~powershell
powershell.exe -NoProfile -File .\Run-Task6.ps1 -OutputDirectory '<新的绝对证据目录>' -FirmwareMarker '<任务06候选标识>'
~~~
