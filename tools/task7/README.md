# 任务07 | BLE 恢复验证

这是 Windows 主机测试工具。使用 Windows PowerShell 5.1，从同级 task6 目录加载已验证的 Sw52Task6WinRt.cs。Task7Transport.ps1 沿用任务06的帧格式、串口回复解析、设备地址与服务发现过滤、无缓存 GATT 操作和 CCCD 原始读取。每次运行占用一个串口并产生独立证据目录。

## 运行模式

| Mode | 内容 |
| --- | --- |
| Qualification | 3 个独立连接，依次验证 STATUS、校时、通知。 |
| Anomalies | 7 个自动专项，覆盖未订阅／退订／重订阅、8 槽 RX 满和恢复、通知与状态并发、重组中断连、执行前断连、UI 完成后 RESULT 待发送时断连、SDK 接纳 RESULT 后断连。 |
| Hundred | 100 个正式轮次，每 10 轮取资源与业务进展快照，另有起点快照。STATUS、校时、通知分别占 34、33、33 轮。资格轮及专项使用各自的证据目录。 |
| Phone | 2 个人工配合专项，覆盖手机关闭蓝牙和退出应用。手机完成动作后，Windows 复验重新发现、连接、订阅和通知。 |

先核对板卡、电池与 USB，确认 COM7 空闲且保持已验证的流控设置，退出其他串口与 BLE 客户端。FirmwareMarker 使用板上 watch_info 实际标识。当前任务06候选的标识为 `0a178ffc-dirty`，SDK 标识为 `5ca1901c`。电脑时钟应准确，校时轮会写入电脑 UTC，通知轮会更新最近通知。手机在前三个模式中保持断连。

~~~powershell
$task7Root = 'D:\Embedded_App\SF32LB52\SIFI_PlanDocx\part4\evidence\task7\UART'
$task7Entry = 'D:\Embedded_App\SF32LB52\SiFil_Project\SmartWatch_Project\tools\task7\Run-Task7.ps1'
$task7Mode = 'Qualification'
$task7Output = Join-Path $task7Root ($task7Mode + '_' + (Get-Date -Format yyyyMMdd_HHmmss))

& 'C:\Windows\System32\WindowsPowerShell\v1.0\powershell.exe' -NoProfile -File $task7Entry `
    -Mode $task7Mode -OutputDirectory $task7Output -FirmwareMarker '0a178ffc-dirty'
~~~

资格通过后，将 Mode 分别改为 Anomalies、Hundred 或 Phone。 自动专项中途停止时，可在新的证据目录用 -FromAnomaly 指定起始编号。原失败轮次保留。OutputDirectory 必须是一个尚未创建的新目录。默认 COM7、1000000 baud、8N1、无握手，DTR 和 RTS 均关闭。整批的默认预算为 75 分钟，可用 BudgetMinutes 调整。Windows 按当前实际协商 MTU 运行，每轮记录 MTU。

## 判定与留档

每次新连用设备连接事件和连接代际确认真实切换，检查两个 CCCD 均为 `00 00`，RESULT 为该代际的 `NO_RESULT`。释放 Windows GATT 对象后还要等到设备收到断连、队列结清并重新可扫描。遇到异常时保留当前轮次，停止正式批次。未执行轮数单列。重新验证时使用新目录，WinRT `Unreachable` 或超时照实保留。

- `run_context.json` 记录串口、板卡、测试参数、脚本和 WinRT 桥哈希。磁盘候选文件存在时也记录其哈希，板上身份另由串口核对。
- `rounds.csv` 每轮或每个专项写一行，记录分组、各连接代际和 MTU、断连原因、重发现次数、业务结果、最终阶段、耗时、错误及原始串口字节偏移。按阶段的时间戳和 ATT、通知原始帧在 `events.jsonl`。
- `uart-rx.bin` 保存串口原始字节。`summary.json` 记录通过、失败、受限、未执行、资源检查点和清理结果。堆、内存池和栈趋势结合组快照复核。可见的内存池统计范围以设备输出为准。

连接留档细分为扫描、取得 Windows 设备对象、非缓存服务发现、逐特征发现、探测读取、串口确认、设备连接事件及 CCCD 初值检查。`events.jsonl` 的 `GATT_STEP_BEGIN`、`GATT_STEP_END`、`GATT_STEP_FAILED` 记录具体步骤、耗时、进程 PID 和原始串口偏移。

SDK 接纳 RESULT 后断连的专项会标为 `limited`，因为当前诊断只能观察 SDK 接纳，缺少逐发送完成事件的关联。软件 `hold`、SDK 实际无额度和手机收到通知分别记录。任务06的固件注入命令只在对应专项启用，正常清理和异常退出都会尝试解除本脚本启用的注入。

Phone 模式默认运行两项。可用 -PhoneCase BluetoothOff 或 -PhoneCase AppExit 在新证据目录单独复验，保留原用例编号。Phone 模式在控制台打印 `OPERATOR_WAIT`、操作说明和确认文件路径。按提示完成手机操作后，将 `{"ok":true,"note":"实际现象"}` 保存为该确认文件，UTF-8，建议先写临时文件再原子改名。退出应用后若手机系统仍保留链路，脚本会单独请求手动断开并把该用例标为受限。物理界面观察随实际操作单独留证。

### Hundred 失败后的 STATUS 探测

- 正式批次在首次异常停止，先落盘失败轮次、剩余未运行数和清理结果，退出码保持失败。其他模式沿用各自的原有流程。
- 只有非缓存服务发现已返回 `Unreachable`，且 COM7 在失败时及清理后均确认设备在广播、连接事件与代际未变、业务计数未增长、订阅和待处理状态已清空，才另启一个 Windows PowerShell 进程做一次 STATUS 探测。发现仍悬挂、状态证据缺失或清理出错时跳过，原因见 `summary.json` 的 `recovery`。
- 子进程继承本批板上身份、目标地址和串口配置。重新核对基线、做一次 STATUS 读取和订阅通知、断连并确认重新可发现。探测只写 STATUS 的 CCCD，无应用特征写入。
- `recovery/recovery.json` 单独统计尝试、成功和失败，以批次、正式轮次和尝试编号关联。控制台输出及 `recovery/status_probe/` 的逐轮、GATT、UART 和汇总独立保存。探测成功只算恢复成功，原轮次和正式 100 轮通过数保持原值。
