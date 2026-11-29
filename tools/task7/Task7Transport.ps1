# Shared protocol and Windows transport, adapted from the Task 06 runner.
$task6BridgeSource = Join-Path (Split-Path $PSScriptRoot -Parent) 'task6\Sw52Task6WinRt.cs'

function Read-LinkStats([switch]$Cleanup) {
    $raw = Query 'ble_diag stats' -Cleanup:$Cleanup
    Require ($raw -match 'connected_events=(\d+)\s+disconnected_events=(\d+)\s+mtu_events=(\d+)') 'BLE event counters absent'
    @{ connected = [long]$Matches[1]; disconnected = [long]$Matches[2]; mtu = [long]$Matches[3] }
}

function Discover-Target {
    $bridge.StartScan($serviceUuid)
    try { Wait-Until { $bridge.Seen -gt 0 } 20 'target address and service advertisement' }
    finally { $bridge.StopScan() }
    Log-Event 'ADVERTISEMENT' @{ address = $Address; service = $serviceUuid.ToString(); seen = $bridge.Seen }
}

function Test-IdleState($State) {
    $null -ne $State -and $State.ready -eq 1 -and $State.connected -eq 0 -and $State.advertising -eq 1 -and
        $State.queued -eq 0 -and $State.processing -eq 0 -and $State.assembly -eq 0 -and
        $State.backend_pending -eq 0 -and $State.result_sub -eq 0 -and $State.status_sub -eq 0 -and
        $State.result_pending -eq 0 -and $State.status_pending -eq 0 -and $State.hold -eq 0
}

function Assert-Idle {
    $s = State
    Require (Test-IdleState $s) 'Device not idle and clean'
    $s
}

function Test-RecoveryUnchanged($Before,$After) {
    (Test-IdleState $Before.state) -and (Test-IdleState $After.state) -and
        $null -ne $Before.link -and $null -ne $After.link -and
        $After.state.epoch -eq $Before.state.epoch -and
        $After.link.connected -eq $Before.link.connected -and
        $After.link.disconnected -eq $Before.link.disconnected -and
        $After.state.calls -eq $Before.state.calls -and
        $After.state.accepted -eq $Before.state.accepted -and
        $After.state.backend -eq $Before.state.backend
}

function Await-Advertising {
    Wait-Until {
        $s = State
        $s.ready -eq 1 -and $s.connected -eq 0 -and $s.advertising -eq 1
    } 30 'UART disconnect and advertising'
}

function Open-Session {
    $previous = Assert-Idle
    [void]@(Drain-Notifications)
    $prior = Read-LinkStats
    $link.open_baseline = @{ state = $previous; link = $prior }
    if ($null -ne $link.recovery_baseline) {
        Require (Test-RecoveryUnchanged $link.recovery_baseline $link.open_baseline) 'Device changed before STATUS recovery'
    }
    Connect-Target
    Invoke-GattStep 'uart-link-events' {
        $now = Read-LinkStats
        $expectedEpoch = if ($previous.epoch -eq [uint32]::MaxValue) { 1 } else { $previous.epoch + 1 }
        Require ($script:epoch -eq $expectedEpoch -and $now.connected -eq $prior.connected + 1 -and
            $now.disconnected -eq $prior.disconnected) 'Expected exactly one new device connection'
        $script:row.epochs += "$script:epoch"
        $script:row.mtu += [string][Sw52Task6WinRt]::GetMtu($link.service)
        $script:sessionEvents = $now
        $script:sessionEpoch = $script:epoch
    }
    Invoke-GattStep 'connection-defaults' { Assert-ConnectionDefaults }
}

function End-Session([switch]$ReleaseRx) {
    Close-Target
    Await-Advertising
    $after = Read-LinkStats
    Require ($after.disconnected -eq $script:sessionEvents.disconnected + 1 -and
        $after.connected -eq $script:sessionEvents.connected) 'Expected exactly one device disconnect'
    $debug = Query 'ble_diag debug'
    Require ($debug -match 'disconnect_reason=(0x[0-9A-Fa-f]{2})') 'Disconnect reason unavailable'
    $script:row.disconnect_reason += $Matches[1]
    if ($ReleaseRx) {
        [void](Query 'ble_diag fault off')
        $script:pauseRxArmed = $false
    }
    Wait-Until {
        $s = State
        $s.queued -eq 0 -and $s.processing -eq 0 -and $s.backend_pending -eq 0 -and $s.assembly -eq 0
    } 12 'disconnected queue and backend settlement'
    $s = Assert-Idle
    Require ($s.epoch -eq $script:sessionEpoch) 'Link epoch changed while settling disconnect'
    [void]@(Drain-Notifications)
    Discover-Target
    $script:row.rediscoveries++
}

function Notification-Payload([string]$Title,[string]$Body) {
    $titleBytes = $utf8.GetBytes($Title)
    $bodyBytes = $utf8.GetBytes($Body)
    Require ($titleBytes.Length -le 48 -and $bodyBytes.Length -le 160) 'Notice exceeds protocol limits'
    Hex ([byte[]](@([byte]$titleBytes.Length, [byte]$bodyBytes.Length) + $titleBytes + $bodyBytes))
}

function Write-CommandFragments([int]$Kind,[string]$Payload) {
    $script:nextId++
    $id = $script:nextId
    $length = [int]($Payload.Length / 2)
    Require ($length -gt 0 -and $length -le 210) 'Invalid command payload length'
    for ($offset = 0; $offset -lt $length; $offset += 12) {
        $size = [Math]::Min(12, $length - $offset)
        Write-Value 'command' (Frame 1 $Kind $id $length $offset ($Payload.Substring(2 * $offset, 2 * $size)))
    }
    $id
}

function Read-ClockWrites {
    $raw = Query 'time_diag status'
    Require ($raw -match '\bwrite=(\d+)/(\d+)/(\d+)') 'RTC write counters unavailable'
    @{ attempts = [long]$Matches[1]; success = [long]$Matches[2]; failure = [long]$Matches[3]; raw = $raw }
}

function Read-NoticeCompletions {
    $raw = Query 'notice_diag status'
    Require ($raw -match '\[NOTICE\]\[SERVICE\][^\r\n]*\bcompleted=(\d+)') 'UI completion counter unavailable'
    [long]$Matches[1]
}

function Require([bool]$Condition,[string]$Message) { if (-not $Condition) { throw $Message } }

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
        if (-not $Cleanup) { Check-Budget }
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

function State([switch]$Cleanup) {
    $v=@{}
    foreach ($m in [regex]::Matches((Query 'ble_task6 stats' -Cleanup:$Cleanup),'\b([a-z_]+)=([0-9]+)')) {
        $v[$m.Groups[1].Value]=[long]$m.Groups[2].Value
    }
    foreach ($key in @('epoch','connected','ready','advertising','calls','accepted','invalid','rejected','queued',
        'processing','succeeded','failed','discarded','backend','terminal','result_pending','status_pending','hold',
        'result_sub','status_sub','assembly','backend_pending','highest_id','held','assembly_timeout','result_expire',
        'rate_epoch','min_gap','rate_ticks','gaps','result_tx','status_tx','result_nocredit','status_nocredit')) {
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

function Wait-Until([scriptblock]$Condition,[int]$Seconds,[string]$Label,[switch]$Cleanup) {
    $timer=[Diagnostics.Stopwatch]::StartNew()
    do {
        if (-not $Cleanup) { Check-Budget }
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
        $compiled=$provider.CompileAssemblyFromFile($options,$task6BridgeSource)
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
    Require ($link.application_writes_allowed -ne $false) 'Application writes are disabled for STATUS recovery'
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
    Decode-Status (Read-Value 'status')
}
function Decode-Status([string]$Hex) {
    $b=Bytes $Hex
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

function Invoke-GattStep([string]$Name,[scriptblock]$Action,[hashtable]$Details = @{}) {
    $started = $clock.ElapsedMilliseconds
    Log-Event 'GATT_STEP_BEGIN' @{ step = $Name; detail = $Details }
    try {
        & $Action
    } catch {
        $failure = @{ step = $Name; detail = $Details; elapsed_ms = $clock.ElapsedMilliseconds - $started
            error = $_.Exception.Message; status = $null; service_count = $null }
        if ($Name -eq 'discover-service' -and !$link.uncertain) {
            # The WinRT bridge throws this message after the service query has returned a result.
            $cause = $_.Exception
            while ($null -ne $cause) {
                if ($cause -is [InvalidOperationException] -and
                    $cause.Message -cmatch '^Service discovery: Unreachable count=([0-9]+)$') {
                    $failure.status = 'Unreachable'
                    $failure.service_count = [int]$Matches[1]
                    break
                }
                $cause = $cause.InnerException
            }
        }
        $link.failed_step = $failure
        Log-Event 'GATT_STEP_FAILED' $failure
        throw
    }
    $connection = $null
    if ($Name -in @('open-device','discover-service')) {
        try { $connection = $link.device.ConnectionStatus.ToString() } catch { $connection = $null }
    }
    Log-Event 'GATT_STEP_END' @{ step = $Name; detail = $Details; elapsed_ms = $clock.ElapsedMilliseconds - $started
        windows_connection = $connection }
}

function Connect-Target {
    $link.failed_step = $null
    Invoke-GattStep 'scan' { Discover-Target } @{ address = $Address; uuid = $serviceUuid.ToString() }
    Invoke-GattStep 'open-device' {
        $link.device = Await-Host ($bridge.OpenDevice()) 30 'Open target'
        Require ($null -ne $link.device) 'Device unavailable'
    } @{ address = $Address }
    Invoke-GattStep 'discover-service' {
        $link.service = Await-Host ([Sw52Task6WinRt]::OpenService($link.device,$serviceUuid)) 30 'Discover service'
    } @{ uuid = $serviceUuid.ToString(); cache = 'Uncached' }
    foreach ($kind in $ids.Keys) {
        $uuid = [guid]($ids[$kind]+$uuidTail)
        Invoke-GattStep 'discover-characteristic' {
            $link.chars[$kind] = Await-Host ([Sw52Task6WinRt]::OpenCharacteristic($link.service,$uuid)) 15 "Discover $kind"
        } @{ kind = $kind; uuid = $uuid.ToString(); cache = 'Uncached' }
    }
    Invoke-GattStep 'attach-notification-handlers' {
        $bridge.Attach($link.chars.result)
        $bridge.Attach($link.chars.status)
    }
    Invoke-GattStep 'probe-read' {
        Require ((Read-Value 'probe') -eq '01051400') 'Probe signature mismatch'
    }
    Invoke-GattStep 'uart-confirm' {
        $s = State
        Require ($s.connected -eq 1 -and $s.ready -eq 1 -and $s.epoch -gt 0) 'UART connection not confirmed'
        $script:epoch = $s.epoch
        $script:nextId = 0
    }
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
        $matching = @($batch | Where-Object { $_.Characteristic -eq $uuid -and ($Hex -eq '' -or $_.Hex -eq $Hex) })
        if ($Kind -eq 'status') {
            foreach ($notice in $matching) { [void](Decode-Status $notice.Hex) }
        }
        $matching.Count -gt 0
    } $Seconds "$Kind notification"
}
