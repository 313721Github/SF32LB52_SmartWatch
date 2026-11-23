#requires -Version 5.1
[CmdletBinding()]
param(
    [Parameter(Mandatory=$true)][string]$OutputDirectory,
    [Parameter(Mandatory=$true)][ValidateNotNullOrEmpty()][string]$FirmwareMarker,
    [ValidatePattern('^(?:[0-9A-Fa-f]{2}:){5}[0-9A-Fa-f]{2}$')][string]$Address='5C:FD:52:80:08:2C',
    [string]$Port='COM7', [int]$Baud=1000000,
    [ValidateRange(2,45)][int]$BudgetMinutes=45
)
$ErrorActionPreference='Stop'
$ProgressPreference='SilentlyContinue'
if ($PSVersionTable.PSEdition -ne 'Desktop') { throw 'Use Windows PowerShell 5.1 (powershell.exe).' }
$OutputDirectory=[IO.Path]::GetFullPath($OutputDirectory)
if (Test-Path -LiteralPath $OutputDirectory) { throw 'Use a new evidence directory.' }
[void][IO.Directory]::CreateDirectory($OutputDirectory)
$clock=[Diagnostics.Stopwatch]::StartNew()
$utf8=[Text.UTF8Encoding]::new($false)
$uartDecoder=$utf8.GetDecoder()
$uartBuffer=[byte[]]::new(4096)
$textBuffer=[char[]]::new(8192)
$eventsPath=Join-Path $OutputDirectory 'events.jsonl'
$summary=[ordered]@{address=$Address; port=$Port; firmware_marker=$FirmwareMarker; passed=$false;
    cases=@(); skipped=@(); failure=$null; cleanup='pending'; started_utc=[DateTime]::UtcNow.ToString('o')}
$link=@{device=$null; service=$null; chars=@{}; uncertain=$false}
$bridge=$null; $uart=$null; $rawLog=$null
$script:epoch=0
$script:nextId=0
$uuidTail='-7a25-4e33-9c52-001122334455'
$serviceUuid=[guid]('7e570001'+$uuidTail)
$ids=@{probe='7e570002'; command='7e570003'; result='7e570004'; status='7e570005'}

function Log-Event($Type,$Details) {
    $row=@{type=$Type; utc=[DateTime]::UtcNow.ToString('o'); ms=$clock.ElapsedMilliseconds; data=$Details}
    [IO.File]::AppendAllText($eventsPath,($row | ConvertTo-Json -Depth 10 -Compress)+[Environment]::NewLine,$utf8)
}
function Require([bool]$Condition,[string]$Message) { if (-not $Condition) { throw $Message } }
function Pass([string]$Name) { $summary.cases+= $Name; Log-Event 'PASS' @{case=$Name} }
function Check-Budget { Require ($clock.Elapsed.TotalMinutes -lt $BudgetMinutes) 'Global execution budget reached' }
function Receive-Uart {
    $count=[Math]::Min($uart.BytesToRead,$uartBuffer.Length)
    if ($count -eq 0) { return '' }
    $size=$uart.Read($uartBuffer,0,$count)
    $rawLog.Write($uartBuffer,0,$size)
    $rawLog.Flush()
    $chars=$uartDecoder.GetChars($uartBuffer,0,$size,$textBuffer,0,$false)
    [string]::new($textBuffer,0,$chars)
}
function Query([string]$Command,[switch]$Cleanup) {
    if (-not $Cleanup) { Check-Budget }
    [void](Receive-Uart)
    Log-Event 'UART_TX' @{command=$Command}
    $uart.Write($Command+[char]13)
    $reply=[Text.StringBuilder]::new()
    $timer=[Diagnostics.Stopwatch]::StartNew()
    do {
        [void]$reply.Append((Receive-Uart))
        $raw=$reply.ToString()
        # SDK output can arrive after the prompt in the same capture.
        # Task 06 commands require their own end marker followed by a prompt.
        $task6Command=$Command -like 'ble_task6 *'
        $complete=if ($task6Command) {
            $raw -match '(?s)\[T6\]\[END\] rc=(-?\d+)\r*\n.*?msh />'
        } else {
            $raw -match 'msh />'
        }
        if ($complete) {
            if ($task6Command) { $returnCode=[int]$Matches[1] }
            Log-Event 'UART_REPLY' @{command=$Command; raw=$raw}
            if ($task6Command) {
                Require ($returnCode -eq 0) "Firmware rejected $Command (rc=$returnCode)"
            }
            return $raw
        }
        Start-Sleep -Milliseconds 30
    } while ($timer.Elapsed.TotalSeconds -lt 5)
    throw "UART did not return to the Shell prompt: $Command"
}
function State {
    $v=@{}
    foreach ($m in [regex]::Matches((Query 'ble_task6 stats'),'\b([a-z_]+)=([0-9]+)')) {
        $v[$m.Groups[1].Value]=[long]$m.Groups[2].Value
    }
    foreach ($key in @('epoch','connected','ready','advertising','calls','accepted','invalid','rejected','queued',
        'processing','succeeded','failed','discarded','backend','terminal','result_pending','hold')) {
        Require ($v.ContainsKey($key)) "Missing device statistic: $key"
    }
    Require ($v.calls -eq ($v.accepted+$v.invalid+$v.rejected)) 'RX admission accounting'
    Require ($v.accepted -eq ($v.queued+$v.processing+$v.succeeded+$v.failed+$v.discarded)) 'RX terminal accounting'
    foreach ($channel in @('result','status')) {
        Require ($v[$channel+'_attempt'] -eq ($v[$channel+'_tx']+$v[$channel+'_nocredit']+
            $v[$channel+'_reject'])) "Actual SDK TX accounting: $channel"
    }
    $v
}
function Wait-Until([scriptblock]$Condition,[int]$Seconds,[string]$Label) {
    $timer=[Diagnostics.Stopwatch]::StartNew()
    do {
        Check-Budget
        if (& $Condition) { return }
        Start-Sleep -Milliseconds 60
    } while ($timer.Elapsed.TotalSeconds -lt $Seconds)
    throw "Timed out: $Label"
}
function Await-Host($Task,[int]$Seconds,[string]$Label) {
    try { Wait-Until { [void](Receive-Uart); $Task.IsCompleted } $Seconds $Label }
    catch { if (-not $Task.IsCompleted) { $link.uncertain=$true }; throw }
    $Task.GetAwaiter().GetResult()
}
function Load-Bridge {
    $assemblies=@('System.Runtime','System.Runtime.InteropServices.WindowsRuntime','System.Runtime.WindowsRuntime')
    foreach ($name in $assemblies) { Add-Type -AssemblyName $name }
    $refs=@('System.dll','System.Core.dll')
    foreach ($name in @('Foundation','Devices','Storage')) {
        $refs+= Join-Path $env:WINDIR "System32\WinMetadata\Windows.$name.winmd"
    }
    $refs+= @([AppDomain]::CurrentDomain.GetAssemblies() | Where-Object { $_.GetName().Name -in $assemblies } |
        ForEach-Object Location)
    $provider=[Microsoft.CSharp.CSharpCodeProvider]::new()
    try {
        $options=[CodeDom.Compiler.CompilerParameters]::new()
        $options.GenerateInMemory=$true
        foreach ($ref in $refs) { [void]$options.ReferencedAssemblies.Add($ref) }
        $compiled=$provider.CompileAssemblyFromFile($options,(Join-Path $PSScriptRoot 'Sw52Task6WinRt.cs'))
        if ($compiled.Errors.HasErrors) { throw ($compiled.Errors | Out-String) }
        Require ($null -ne $compiled.CompiledAssembly.GetType('Sw52Task6WinRt')) 'Bridge not loaded'
    } finally { $provider.Dispose() }
}
function Bytes([AllowEmptyString()][string]$Hex) {
    Require ($Hex -match '^(?:[0-9A-Fa-f]{2})*$') "Invalid hex: $Hex"
    $data=[byte[]]::new([int]($Hex.Length/2))
    for ($i=0;$i -lt $data.Length;$i++) { $data[$i]=[Convert]::ToByte($Hex.Substring(2*$i,2),16) }
    return ,$data
}
function Hex([byte[]]$Data) { [BitConverter]::ToString($Data).Replace('-','') }
function Le16([int]$Value) { '{0:X2}{1:X2}' -f ($Value -band 255),(($Value -shr 8) -band 255) }
function Frame([int]$Version,[int]$Kind,[int]$Id,[int]$Length,[int]$Offset,[string]$Payload) {
    '{0:X2}{1:X2}{2}{3}{4}{5}' -f $Version,$Kind,(Le16 $Id),(Le16 $Length),(Le16 $Offset),$Payload
}
function Read-Value([string]$Kind) {
    $r=Await-Host ([Sw52Task6WinRt]::Read($link.chars[$Kind])) 10 "READ $Kind"
    $data=[Sw52Task6WinRt]::ReadHex($r)
    Log-Event 'GATT_READ' @{kind=$Kind; status=$r.Status.ToString(); hex=$data}
    Require ($r.Status.ToString() -eq 'Success') "Read failed: $Kind"
    $data
}
function Write-Value([string]$Kind,[AllowEmptyString()][string]$Hex,[int]$Att=-1) {
    Log-Event 'GATT_WRITE_SUBMIT' @{kind=$Kind; hex=$Hex; with_response=$true}
    $r=Await-Host ([Sw52Task6WinRt]::Write($link.chars[$Kind],(Bytes $Hex))) 10 "WRITE $Kind"
    $code=[Sw52Task6WinRt]::WriteError($r)
    Log-Event 'GATT_WRITE_RESULT' @{kind=$Kind; hex=$Hex; status=$r.Status.ToString(); att=$code}
    if ($Att -lt 0) { Require ($r.Status.ToString() -eq 'Success') "Expected accepted $Kind write: $Hex" }
    else { Require ($r.Status.ToString() -eq 'ProtocolError' -and $code -eq $Att) "Wrong ATT result: $Hex" }
}
function Read-Result {
    $b=Bytes (Read-Value 'result')
    Require ($b.Length -eq 16 -and $b[0] -eq 1 -and $b[1] -eq 0x81 -and $b[6] -eq 0 -and $b[7] -eq 0) 'Malformed RESULT'
    @{id=[BitConverter]::ToUInt16($b,2); command=$b[4]; code=$b[5]; epoch=[BitConverter]::ToUInt32($b,8);
      generation=[BitConverter]::ToUInt32($b,12); bytes=(Hex $b)}
}
function Wait-Result([int]$Id,[int[]]$Code,[int]$Seconds=7) {
    $timer=[Diagnostics.Stopwatch]::StartNew()
    do {
        $r=Read-Result
        Require ($r.epoch -eq $script:epoch) 'RESULT belongs to another epoch'
        if ($r.id -eq $Id) {
            Require ($Code -contains $r.code) "RESULT ID $Id expected $Code, got $($r.code)"
            return $r
        }
        Start-Sleep -Milliseconds 200
    } while ($timer.Elapsed.TotalSeconds -lt $Seconds)
    throw "RESULT not observed for ID $Id"
}
function Read-Status {
    $b=Bytes (Read-Value 'status')
    Require ($b.Length -eq 20 -and $b[0] -eq 1 -and $b[1] -eq 0x82) 'Malformed STATUS'
    $flags=[BitConverter]::ToUInt16($b,2)
    $utc=[BitConverter]::ToUInt32($b,4)
    $boot=[BitConverter]::ToUInt64($b,8)
    $today=[BitConverter]::ToUInt32($b,16)
    Require (($flags -band 0xFF80) -eq 0) 'Reserved STATUS flags'
    Require ((($flags -band 1) -ne 0) -or $utc -eq 0) 'Invalid UTC not cleared'
    Require ((($flags -band 2) -ne 0) -or $boot -eq 0) 'Invalid boot steps not cleared'
    Require ((($flags -band 4) -ne 0) -or ($today -eq 0 -and ($flags -band 0x18) -eq 0)) 'Invalid today not cleared'
    Require ((($flags -band 4) -eq 0) -or ($flags -band 3) -eq 3) 'Today flag dependency'
    @{flags=$flags; utc=$utc; boot=$boot; today=$today}
}
function Notify([string]$Kind,[bool]$Enabled) {
    $r=Await-Host ([Sw52Task6WinRt]::Configure($link.chars[$Kind],$Enabled)) 10 "CCCD $Kind"
    Log-Event 'CCCD_WRITE' @{kind=$Kind; notify=$Enabled; status=$r.ToString()}
    Require ($r.ToString() -eq 'Success') "CCCD write failed: $Kind"
    $v=State
    Require ($v[$Kind+'_sub'] -eq [int]$Enabled) "Device CCCD fact mismatch: $Kind"
}
function Connect-Target {
    $bridge.StartScan($serviceUuid)
    try { Wait-Until { $bridge.Seen -gt 0 } 20 'target address and service advertisement' }
    finally { $bridge.StopScan() }
    $link.device=Await-Host ($bridge.OpenDevice()) 30 'Open target'
    Require ($null -ne $link.device) 'Device unavailable'
    $link.service=Await-Host ([Sw52Task6WinRt]::OpenService($link.device,$serviceUuid)) 30 'Discover service'
    foreach ($kind in $ids.Keys) {
        $uuid=[guid]($ids[$kind]+$uuidTail)
        $link.chars[$kind]=Await-Host ([Sw52Task6WinRt]::OpenCharacteristic($link.service,$uuid)) 15 "Discover $kind"
    }
    $bridge.Attach($link.chars.result)
    $bridge.Attach($link.chars.status)
    Require ((Read-Value 'probe') -eq '01051400') 'Probe signature mismatch'
    $s=State
    Require ($s.connected -eq 1 -and $s.ready -eq 1 -and $s.epoch -gt 0) 'UART connection not confirmed'
    $script:epoch=$s.epoch
    $script:nextId=0
    Log-Event 'GATT_QUALIFIED' @{epoch=$script:epoch; mtu=[Sw52Task6WinRt]::GetMtu($link.service)}
}
function Close-Target {
    foreach ($kind in @('result','status')) {
        if ($link.chars.ContainsKey($kind)) { $bridge.Detach($link.chars[$kind]) }
    }
    $link.chars.Clear()
    if ($null -ne $link.service) { $link.service.Dispose(); $link.service=$null }
    if ($null -ne $link.device) { $link.device.Dispose(); $link.device=$null }
}
function Assert-ConnectionDefaults {
    $s=State
    Require ($s.result_sub -eq 0 -and $s.status_sub -eq 0 -and $s.assembly -eq 0 -and
        $s.result_pending -eq 0 -and $s.highest_id -eq 0) 'Connection-local state was not reset'
    $r=Read-Result
    Require ($r.id -eq 0 -and $r.code -eq 0x10 -and $r.epoch -eq $script:epoch) 'NO_RESULT mismatch'
    $cccdUuid=[guid]'00002902-0000-1000-8000-00805f9b34fb'
    foreach ($kind in @('result','status')) {
        $descriptors=@(Await-Host ([Sw52Task6WinRt]::Descriptors($link.chars[$kind])) 12 "Find CCCD $kind")
        $cccd=@($descriptors | Where-Object { $_.Uuid -eq $cccdUuid })
        Require ($cccd.Count -eq 1) "Expected one CCCD for $kind"
        $read=Await-Host ([Sw52Task6WinRt]::ReadDescriptor($cccd[0])) 10 "Read CCCD $kind"
        $status=$read.Status.ToString()
        $hex=if ($status -eq 'Success') { [Sw52Task6WinRt]::ReadHex($read) } else { $null }
        Log-Event 'CCCD_DESCRIPTOR_READ' @{kind=$kind; status=$status; att=[Sw52Task6WinRt]::ReadError($read); hex=$hex}
        Require ($status -eq 'Success' -and $hex -eq '0000') "CCCD not reset: $kind"
    }
}
function Send-Command([int]$Kind,[string]$Payload,[int[]]$Code,[int]$Version=1) {
    $script:nextId++
    $id=$script:nextId
    $length=[int]($Payload.Length/2)
    for ($offset=0; $offset -lt $length; $offset+=12) {
        $chunk=[Math]::Min(12,$length-$offset)
        Write-Value 'command' (Frame $Version $Kind $id $length $offset ($Payload.Substring(2*$offset,2*$chunk)))
    }
    $r=Wait-Result $id $Code
    Require ($r.command -eq $Kind) 'RESULT command mismatch'
    $r
}
function Drain-Notifications {
    if ($null -eq $bridge) { return }
    while ($null -ne ($n=$bridge.Take())) {
        Log-Event 'GATT_NOTIFICATION' @{uuid=$n.Characteristic.ToString(); ms=$n.ElapsedMs; hex=$n.Hex}
        $n
    }
}
function Wait-Notification([string]$Kind,[string]$Hex,[int]$Seconds) {
    $uuid=[guid]($ids[$Kind]+$uuidTail)
    Wait-Until {
        $batch=@(Drain-Notifications)
        @($batch | Where-Object { $_.Characteristic -eq $uuid -and ($Hex -eq '' -or $_.Hex -eq $Hex) }).Count -gt 0
    } $Seconds "$Kind notification"
}

try {
    Load-Bridge
    $bridge=[Sw52Task6WinRt]::new([Convert]::ToUInt64($Address.Replace(':',''),16))
    $rawLog=[IO.File]::Open((Join-Path $OutputDirectory 'uart-rx.bin'),[IO.FileMode]::CreateNew)
    $uart=[IO.Ports.SerialPort]::new($Port,$Baud,[IO.Ports.Parity]::None,8,[IO.Ports.StopBits]::One)
    $uart.Handshake=[IO.Ports.Handshake]::None
    $uart.DtrEnable=$false
    $uart.RtsEnable=$false
    $uart.ReadTimeout=300
    $uart.WriteTimeout=1000
    $uart.Open()
    [void](Query '')
    Require ((Query 'watch_info').Contains($FirmwareMarker)) 'Firmware identity mismatch'
    Require ((Query 'ble_task6 selftest') -match '\[T6\]\[SELF\] pass=11 fail=0') 'Incomplete codec vectors'
    $s=State
    Require ($s.connected -eq 0 -and $s.ready -eq 1 -and $s.advertising -eq 1 -and
        $s.queued -eq 0 -and $s.processing -eq 0 -and $s.hold -eq 0) 'Expected idle advertising'
    $regression=@('time_diag status','notice_diag status','motion_diag stats','ble_diag debug','list_thread','free')
    foreach ($command in $regression) { [void](Query $command) }
    Connect-Target
    Assert-ConnectionDefaults
    [void](Read-Status)
    Pass 'Q1-firmware-probe-codec-cccd'

    $before=State
    Write-Value 'command' (Frame 1 1 1 4 0 '') 0x0D
    $after=State
    Require ($after.calls -eq $before.calls+1 -and $after.invalid -eq $before.invalid+1 -and
        $after.accepted -eq $before.accepted -and $after.highest_id -eq $before.highest_id) '8 B command entered RX'
    Write-Value 'command' '' 0x0D
    $zero=State
    Require ($zero.accepted -eq $after.accepted -and $zero.highest_id -eq $after.highest_id) 'Zero-byte write entered RX'
    Log-Event 'ZERO_LENGTH_REJECTION' @{project_invalid_delta=$zero.invalid-$after.invalid}
    Write-Value 'probe' 'A5'
    Write-Value 'probe' '01010A0004000000'
    Require ((State).accepted -eq $zero.accepted+2) 'Legacy probe write admission'
    Pass 'P1-eight-byte-command-and-probe'

    $id=1
    $script:nextId=$id
    $first=Frame 1 2 $id 2 0 '00'
    $before=State
    Write-Value 'command' $first
    Wait-Until { $v=State; $v.assembly -eq 1 -and $v.highest_id -eq $id } 4 '9 B assembly'
    Write-Value 'command' $first
    [void](Wait-Result $id 0x24 14)
    $v=State
    Require ($v.accepted -eq $before.accepted+2 -and $v.dup -eq $before.dup+1 -and
        $v.assembly_timeout -eq $before.assembly_timeout+1 -and $v.backend -eq $before.backend) 'Duplicate/expiry accounting'
    Pass 'P2-nine-byte-duplicate-loss-expiry'

    $before=State
    [void](Send-Command 1 '80436D38' 0x20 2)
    [void](Send-Command 0x7F '80436D38' 0x21)
    [void](Send-Command 1 '005786F4' 0x25)
    [void](Send-Command 2 '0100C3' 0x26)
    [void](Send-Command 2 '010341' 0x22)
    [void](Send-Command 2 '000100' 0x26)
    Require ((State).backend -eq $before.backend) 'Rejected command reached backend'
    if ([Sw52Task6WinRt]::GetMtu($link.service) -ge 24) {
        Write-Value 'command' ('11'*21) 0x0D
        Pass 'P3-oversize-att'
    } else {
        $summary.skipped+= @{case='P3-oversize-att'; reason='Host MTU cannot carry 21 bytes'}
        Log-Event 'SKIP' $summary.skipped[-1]
    }
    Pass 'P3-version-command-range-length-text'

    $before=State
    foreach ($offset in @(2,0)) {
        $script:nextId++
        $id=$script:nextId
        Write-Value 'command' (Frame 1 2 $id 4 0 '01')
        Write-Value 'command' (Frame 1 2 $id 4 $offset '0041')
        [void](Wait-Result $id 0x23)
    }
    Require ((State).backend -eq $before.backend) 'Bad fragment reached backend'
    Pass 'P4-gap-overlap'

    $before=State
    $utcNow=[DateTimeOffset]::UtcNow.ToUnixTimeSeconds()
    $utcHex=Hex ([BitConverter]::GetBytes([uint32]$utcNow))
    $r=Send-Command 1 $utcHex 0
    Require ($r.generation -gt 0) 'Calendar generation absent'
    Wait-Until { $v=Read-Status; ($v.flags -band 1) -eq 1 -and [Math]::Abs([double]$v.utc-$utcNow) -le 10 } 8 'trusted STATUS UTC'
    Write-Value 'command' (Frame 1 1 $r.id 4 0 $utcHex)
    Wait-Until { (State).old -eq $before.old+1 } 4 'clock ID dedup'
    Require ((State).backend -eq $before.backend+1) 'Clock command submitted twice'
    [void](Query 'time_diag status')
    Pass 'P5-clock-status-and-dedup'

    $before=State
    $script:nextId++
    $id=$script:nextId
    $first=Frame 1 2 $id 10 0 '02064869E6B5'
    Write-Value 'command' $first
    Write-Value 'command' $first
    Write-Value 'command' (Frame 1 2 $id 10 6 '8B0A4F4B')
    [void](Wait-Result $id 1)
    [void](Send-Command 2 '010052' 2)
    [void](Send-Command 2 '010052' 3)
    $maxPayload='30A0'+('54'*48)+('42'*160)
    $r=Send-Command 2 $maxPayload @(1,2)
    Write-Value 'command' (Frame 1 2 $r.id 210 0 ($maxPayload.Substring(0,24)))
    Wait-Until { (State).old -eq $before.old+1 } 4 'completed notice replay'
    Require ((State).backend -eq $before.backend+4) 'Notice backend count mismatch'
    [void](Query 'notice_diag status')
    Pass 'P6-split-utf8-max-length-replacement-dedup'

    Notify 'result' $true
    Wait-Until { (State).result_pending -eq 0 } 5 'settle subscription replay'
    [void]@(Drain-Notifications)
    $before=State
    $r=Send-Command 1 '005786F4' 0x25
    Wait-Notification 'result' $r.bytes 5
    Wait-Until { (State).result_pending -eq 0 } 5 'RESULT completion'
    Require ((State).result_tx -gt $before.result_tx) 'RESULT SDK acceptance absent'
    Notify 'status' $true
    Wait-Notification 'status' '' 8
    Wait-Until { [void]@(Drain-Notifications); $v=State; $v.rate_epoch -eq $script:epoch -and $v.gaps -ge 2 } 10 'STATUS intervals'
    $v=State
    Require ($v.rate_ticks -gt 0 -and $v.min_gap -ge $v.rate_ticks) 'Device-side STATUS rate limit'
    Notify 'status' $false
    Pass 'P7-result-notification-and-status-rate'

    $before=State
    [void](Query 'ble_task6 hold 8000')
    $r=Send-Command 1 '005786F4' 0x25
    Wait-Until { (State).held -gt $before.held } 2 'simulated no-credit before recovery'
    $during=State
    Require ($during.result_pending -eq 1 -and $during.result_tx -eq $before.result_tx) 'RESULT not retained under hold'
    [void](Query 'ble_task6 off')
    Wait-Notification 'result' $r.bytes 5
    Wait-Until { (State).result_pending -eq 0 } 5 'same RESULT retried'
    $after=State
    Require ($after.result_tx -eq $before.result_tx+1 -and $after.result_expire -eq $before.result_expire) 'Same-result retry accounting'
    Pass 'P8-same-result-no-credit-retry'

    $before=State
    [void](Query 'ble_task6 hold 8000')
    $r=Send-Command 1 '005786F4' 0x25
    Wait-Until { (State).held -gt $before.held } 2 'simulated no-credit before expiry'
    Require ((State).result_tx -eq $before.result_tx) 'SDK sent RESULT during hold'
    Wait-Until { $v=State; $v.result_expire -eq $before.result_expire+1 -and $v.result_pending -eq 0 } 6 'RESULT TX expiry'
    Require ((Read-Result).bytes -eq $r.bytes) 'RESULT read cache lost on TX expiry'
    Wait-Until { (State).hold -eq 0 } 9 'natural injection expiry'
    $r=Send-Command 1 '005786F4' 0x25
    Wait-Notification 'result' $r.bytes 5
    Wait-Until { (State).result_pending -eq 0 } 5 'slot released after recovery'
    Pass 'P8-software-no-credit-expiry-read-recovery'

    Notify 'status' $true
    $script:nextId++
    Write-Value 'command' (Frame 1 2 $script:nextId 2 0 '00')
    Wait-Until { (State).assembly -eq 1 } 4 'old incomplete command'
    $old=$script:epoch
    Close-Target
    Wait-Until { $v=State; $v.connected -eq 0 -and $v.advertising -eq 1 } 30 'disconnect and advertising'
    [void]@(Drain-Notifications)
    Connect-Target
    Require ($script:epoch -ne $old) 'Connection epoch did not advance'
    Assert-ConnectionDefaults
    $r=Send-Command 1 '005786F4' 0x25
    Require ($r.id -eq 1) 'New connection request sequence'
    Pass 'P9-reconnect-cccd-assembly-result'

    [void]@(Drain-Notifications)
    Require ($bridge.Dropped -eq 0) 'Windows notification queue dropped evidence'
    Close-Target
    Wait-Until { $v=State; $v.connected -eq 0 -and $v.advertising -eq 1 -and
        $v.queued -eq 0 -and $v.processing -eq 0 } 30 'final RX settlement'
    foreach ($command in $regression) { [void](Query $command) }
    $summary.passed=$true
    $summary.partial=($summary.skipped.Count -gt 0)
} catch {
    $summary.failure=$_.ToString()
    Log-Event 'FAIL' @{error=$summary.failure; line=$_.InvocationInfo.ScriptLineNumber}
    throw
} finally {
    $errors=@()
    if ($null -ne $bridge) {
        try { $bridge.StopScan(); [void]@(Drain-Notifications); Close-Target }
        catch { $errors+= $_.ToString() }
    }
    if ($null -ne $uart) {
        try {
            if ($uart.IsOpen) { [void](Query 'ble_task6 off' -Cleanup); [void](Receive-Uart) }
        } catch { $errors+= $_.ToString() }
        finally { $uart.Dispose() }
    }
    if ($null -ne $rawLog) { $rawLog.Dispose() }
    $summary.cleanup=if ($errors.Count -eq 0) { 'resources_closed' } else { $errors }
    $summary.gatt_operation_uncertain=$link.uncertain
    $summary.ended_utc=[DateTime]::UtcNow.ToString('o')
    $summary.elapsed_ms=$clock.ElapsedMilliseconds
    [IO.File]::WriteAllText((Join-Path $OutputDirectory 'summary.json'),($summary | ConvertTo-Json -Depth 12),$utf8)
    if ($summary.passed -and $errors.Count -gt 0) { throw ('Cleanup failed: '+($errors -join ', ')) }
}
