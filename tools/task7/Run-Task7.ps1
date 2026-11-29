#requires -Version 5.1
[CmdletBinding()]
param(
    [Parameter(Mandatory=$true)][ValidateSet('Qualification','Anomalies','Hundred','Phone','StatusRecovery')][string]$Mode,
    [Parameter(Mandatory=$true)][string]$OutputDirectory,
    [ValidateNotNullOrEmpty()][string]$FirmwareMarker,
    [ValidateNotNullOrEmpty()][string]$SdkMarker = '5ca1901c',
    [ValidatePattern('^(?:[0-9A-Fa-f]{2}:){5}[0-9A-Fa-f]{2}$')][string]$Address = '5C:FD:52:80:08:2C',
    [string]$Port = 'COM7',
    [int]$Baud = 1000000,
    [ValidateRange(3,180)][int]$BudgetMinutes = 75,
    [ValidateRange(1,7)][int]$FromAnomaly = 1,
    [ValidateSet('Both','BluetoothOff','AppExit')][string]$PhoneCase = 'Both',
    [ValidateNotNullOrEmpty()][string]$RecoveryOf
)
$ErrorActionPreference = 'Stop'
$ProgressPreference = 'SilentlyContinue'
if ($Mode -ne 'Anomalies' -and $PSBoundParameters.ContainsKey('FromAnomaly')) {
    throw 'FromAnomaly applies only to Anomalies.'
}
if ($Mode -ne 'Phone' -and $PSBoundParameters.ContainsKey('PhoneCase')) {
    throw 'PhoneCase applies only to Phone.'
}
if ($PSVersionTable.PSEdition -ne 'Desktop') { throw 'Use Windows PowerShell 5.1 (powershell.exe).' }
$OutputDirectory = [IO.Path]::GetFullPath($OutputDirectory)
if (Test-Path -LiteralPath $OutputDirectory) { throw 'Use a new evidence directory.' }
$OutputDirectory = $OutputDirectory.TrimEnd([char[]]@('\','/'))

$recoverySource = $null
if ($Mode -eq 'StatusRecovery') {
    if (!$RecoveryOf) { throw 'StatusRecovery requires the parent Hundred evidence directory.' }
    $RecoveryOf = [IO.Path]::GetFullPath($RecoveryOf)
    if ($OutputDirectory -ne (Join-Path $RecoveryOf 'recovery\status_probe')) {
        throw 'StatusRecovery must use its reserved evidence directory.'
    }
    $parent = Get-Content -Raw -LiteralPath (Join-Path $RecoveryOf 'summary.json') -Encoding UTF8 | ConvertFrom-Json
    $context = Get-Content -Raw -LiteralPath (Join-Path $RecoveryOf 'run_context.json') -Encoding UTF8 | ConvertFrom-Json
    if ($parent.mode -ne 'Hundred' -or $parent.run_status -ne 'failed' -or !$parent.recovery.eligible -or
        $parent.pid -eq $PID -or $null -eq $parent.final_state -or $null -eq $parent.final_link_stats) {
        throw 'Parent run did not authorize a separate STATUS recovery.'
    }
    $recoverySource = @{ run_id = $context.run_id; round = $parent.first_failure.number
        state = $parent.final_state; link = $parent.final_link_stats }
    $FirmwareMarker = $context.firmware_marker
    $SdkMarker = $context.sdk_marker
    $Address = $context.address
    $Port = $context.port
    $Baud = $context.baud
    $BudgetMinutes = 3
} elseif ($RecoveryOf) {
    throw 'RecoveryOf applies only to StatusRecovery.'
}
if ([string]::IsNullOrWhiteSpace($FirmwareMarker)) { throw 'FirmwareMarker is required.' }

$entryScript = $PSCommandPath
$clock = [Diagnostics.Stopwatch]::StartNew()
$utf8 = [Text.UTF8Encoding]::new($false)
$uartDecoder = $utf8.GetDecoder()
$uartBuffer = [byte[]]::new(4096)
$textBuffer = [char[]]::new(8192)
$eventsPath = Join-Path $OutputDirectory 'events.jsonl'
$rawLog = $null
$uart = $null
$bridge = $null
$link = @{ device = $null; service = $null; chars = @{}; uncertain = $false
    failed_step = $null; open_baseline = $null; recovery_baseline = $recoverySource
    application_writes_allowed = $Mode -ne 'StatusRecovery' }
$script:row = $null
$script:epoch = 0
$script:nextId = 0
$uuidTail = '-7a25-4e33-9c52-001122334455'
$serviceUuid = [guid]('7e570001' + $uuidTail)
$ids = [ordered]@{ probe = '7e570002'; command = '7e570003'; result = '7e570004'; status = '7e570005' }
. (Join-Path $PSScriptRoot 'Task7Transport.ps1')

$specials = [ordered]@{
    'subscriptions' = 'Test-Subscriptions'
    'rx-full' = 'Test-FullRx'
    'notice-status-burst' = 'Test-Burst'
    'partial-assembly' = 'Test-PartialAssembly'
    'queued-before-backend' = 'Test-QueuedCommand'
    'backend-completed-result-pending' = 'Test-PendingResult'
    'sdk-submitted-then-disconnect' = 'Test-SubmittedResult'
}
$planned = switch ($Mode) {
    'Qualification' { 3 }
    'Anomalies' { $specials.Count - $FromAnomaly + 1 }
    'Hundred' { 100 }
    'StatusRecovery' { 1 }
    'Phone' { if ($PhoneCase -eq 'Both') { 2 } else { 1 } }
}
$runId = [IO.Path]::GetFileName($OutputDirectory)
$summary = [ordered]@{
    run_id = $runId; pid = $PID; mode = $Mode; planned = $planned; passed = 0; failed = 0; limited = 0; not_run = $planned
    started_utc = [DateTime]::UtcNow.ToString('o'); ended_utc = $null; elapsed_ms = $null
    run_status = 'running'; failure = $null; cleanup_errors = @(); gatt_operation_uncertain = $false
    final_state = $null; final_link_stats = $null; checkpoints = @()
    first_failure = $null; recovery = $null
    recovery_of = if ($recoverySource) { @{ run_id = $recoverySource.run_id; round = $recoverySource.round; attempt = 1 } } else { $null }
}
$recoveryCandidate = $null
$firmwareConfirmed = $false
$script:pauseRxArmed = $false
$script:holdArmed = $false
$rowsPath = Join-Path $OutputDirectory 'rounds.csv'

function Write-Json([string]$Name,$Data) {
    [IO.File]::WriteAllText((Join-Path $OutputDirectory $Name),($Data | ConvertTo-Json -Depth 12),$utf8)
}

function Log-Event([string]$Type,$Details) {
    $record = [ordered]@{
        type = $Type; utc = [DateTime]::UtcNow.ToString('o'); ms = $clock.ElapsedMilliseconds
        number = $script:row.number; stage = $script:row.stage; pid = $PID
        serial_offset = if ($null -ne $rawLog) { $rawLog.Position } else { 0 }
        data = $Details
    }
    [IO.File]::AppendAllText($eventsPath,($record | ConvertTo-Json -Depth 12 -Compress) + [Environment]::NewLine,$utf8)
}

function Set-Stage([string]$Stage) {
    $script:row.stage = $Stage
    Log-Event 'STAGE' @{ stage = $Stage }
}

function Invoke-RecordedCase([int]$Number,[string]$Name,[scriptblock]$Body) {
    $script:row = [ordered]@{
        number = $Number; group = [int][Math]::Ceiling($Number / 10.0); name = $Name; stage = 'start'
        status = 'failed'; started_utc = [DateTime]::UtcNow.ToString('o'); elapsed_ms = 0
        epochs = @(); mtu = @(); disconnect_reason = @(); rediscoveries = 0
        business = ''; result_hex = ''; evidence_limit = ''; error = ''; gatt_step = ''; serial_offset = $rawLog.Position; serial_end = 0
    }
    $start = $clock.ElapsedMilliseconds
    $link.failed_step = $null
    $summary.not_run--
    try {
        Log-Event 'CASE_START' @{ name = $Name }
        & $Body
        Require ($bridge.Dropped -eq 0) 'Windows notification capture overflow'
        if ($script:row.evidence_limit) {
            $script:row.status = 'limited'
            $summary.limited++
        } else {
            $script:row.status = 'passed'
            $summary.passed++
        }
    } catch {
        $script:row.error = $_.Exception.Message
        $script:row.gatt_step = $link.failed_step.step
        $summary.failed++
        $summary.first_failure = $script:row
        if ($Mode -eq 'Hundred' -and $script:row.stage -eq 'connect' -and
            $link.failed_step.step -eq 'discover-service' -and $link.failed_step.status -eq 'Unreachable') {
            $script:recoveryCandidate = @{ step = $link.failed_step; before = $link.open_baseline; failure_state = $null }
            try {
                $script:recoveryCandidate.failure_state = @{ state = (State -Cleanup); link = (Read-LinkStats -Cleanup) }
                Log-Event 'RECOVERY_FAILURE_SNAPSHOT' $script:recoveryCandidate.failure_state
            } catch {
                Log-Event 'RECOVERY_SNAPSHOT_FAILED' @{ error = $_.Exception.Message }
            }
        }
        throw
    } finally {
        $script:row.elapsed_ms = $clock.ElapsedMilliseconds - $start
        $script:row.serial_end = $rawLog.Position
        foreach ($key in @('epochs','mtu','disconnect_reason')) { $script:row[$key] = $script:row[$key] -join ',' }
        [pscustomobject]$script:row | Export-Csv -LiteralPath $rowsPath -NoTypeInformation -Encoding UTF8 -Append
        Log-Event 'CASE_END' $script:row
        Write-Host ('[{0}] {1}: {2}' -f $Number,$Name,$script:row.status)
        $script:row = $null
    }
}

function Checkpoint([int]$Group) {
    $idle = Assert-Idle
    $heap = Query 'free'
    Require ($heap -match 'total memory:\s*(\d+)\s+used memory\s*:\s*(\d+)\s+maximum allocated memory:\s*(\d+)') 'Heap counters unavailable'
    $heapTotal = [long]$Matches[1]
    $heapFree = $heapTotal - [long]$Matches[2]
    $heapPeak = [long]$Matches[3]
    $sensors = @{}
    $sensorRaw = Query 'sensor_service_stats'
    foreach ($match in [regex]::Matches($sensorRaw,'\[SENSOR\]\[STATS\]\[([^\]]+)\][^\r\n]*\bsuccess=(\d+)')) {
        $sensors[$match.Groups[1].Value] = [long]$match.Groups[2].Value
    }
    Require ($sensors.Count -eq 3) 'Expected three sensor success counters'
    $motion = Query 'motion_diag stats'
    Require ($motion -match '\[MOTION\]\[U64\] passed_to_alg=(\d+)') 'Motion consumption counter unavailable'
    $processed = [long]$Matches[1]
    $app = Query 'app_stats'
    $ui = Query 'ui_stats'
    [void](Query 'list_thread')
    [void](Query 'list_memheap')
    [void](Query 'list_mempool')
    [void](Query 'time_diag status')
    [void](Query 'notice_diag status')
    $facts = [ordered]@{ group = $Group; heap_free = $heapFree; heap_total = $heapTotal; heap_peak = $heapPeak
        sensor_success = $sensors; motion_processed = $processed; ble = $idle; app = $app; ui = $ui }
    $prior = if ($summary.checkpoints.Count) { $summary.checkpoints[-1] } else { $null }
    $summary.checkpoints += $facts
    Log-Event 'CHECKPOINT' $facts
    if ($null -ne $prior) {
        Require ($heapTotal -eq $prior.heap_total -and $processed -gt $prior.motion_processed) 'Heap identity changed or motion did not progress'
        foreach ($name in $prior.sensor_success.Keys) {
            Require ($sensors.ContainsKey($name) -and $sensors[$name] -gt $prior.sensor_success[$name]) "Sensor did not progress: $name"
        }
    }
}

function Complete-Notice([string]$Tag) {
    $before = Read-NoticeCompletions
    $r = Send-Command 2 (Notification-Payload 'Task 07' $Tag) @(1,2)
    Require ((Read-NoticeCompletions) -eq $before + 1) 'Expected one UI completion'
    $r
}

function Test-BusinessRound([int]$Number,[string]$Business) {
    Set-Stage 'connect'
    Open-Session
    $before = State
    $script:row.business = $Business
    Set-Stage "business:$Business"
    if ($Business -eq 'STATUS') {
        Notify 'status' $true
        [void](Read-Status)
        Wait-Notification 'status' '' 8
        Require ((State).status_tx -gt $before.status_tx) 'SDK STATUS acceptance absent'
    } else {
        Notify 'result' $true
        if ($Business -eq 'CLOCK') {
            $writes = Read-ClockWrites
            $utc = [DateTimeOffset]::UtcNow.ToUnixTimeSeconds()
            $r = Send-Command 1 (Hex ([BitConverter]::GetBytes([uint32]$utc))) 0
            $written = Read-ClockWrites
            Require ($r.generation -gt 0 -and $written.success -eq $writes.success + 1 -and
                $written.attempts -eq $writes.attempts + 1 -and $written.failure -eq $writes.failure) 'Clock write accounting'
            Wait-Until {
                $s = Read-Status
                ($s.flags -band 1) -ne 0 -and [Math]::Abs([double]$s.utc - $utc) -le 15
            } 8 'STATUS reflects the written UTC'
        } else {
            $r = Complete-Notice ('{0} {1:D3}' -f $Mode,$Number)
        }
        $script:row.result_hex = $r.bytes
        Wait-Notification 'result' $r.bytes 5
        $after = State
        Require ($after.backend -eq $before.backend + 1 -and $after.result_tx -eq $before.result_tx + 1) 'Business or RESULT accounting'
    }
    Set-Stage 'disconnect'
    End-Session
    $after = State
    Require ($after.failed -eq $before.failed -and $after.discarded -eq $before.discarded -and
        $after.invalid -eq $before.invalid -and $after.rejected -eq $before.rejected) 'Unexpected steady-round RX failure'
}

function Test-Subscriptions {
    Set-Stage 'connect'
    Open-Session
    Set-Stage 'unsubscribed-read'
    $before = State
    $r = Send-Command 1 '005786F4' 0x25
    [void](Read-Status)
    $s = State
    Require ($s.result_tx -eq $before.result_tx -and $s.status_tx -eq $before.status_tx) 'Unsubscribed link generated TX'
    Set-Stage 'resubscribe'
    Notify 'result' $true
    Wait-Notification 'result' $r.bytes 5
    Notify 'status' $true
    Wait-Notification 'status' '' 8
    Set-Stage 'unsubscribe'
    Notify 'result' $false
    Notify 'status' $false
    [void]@(Drain-Notifications)
    $before = State
    $r = Send-Command 1 '005786F4' 0x25
    $until = $clock.ElapsedMilliseconds + 1600
    while ($clock.ElapsedMilliseconds -lt $until) {
        [void](Receive-Uart)
        Start-Sleep -Milliseconds 40
    }
    $s = State
    Require ($s.result_pending -eq 0 -and $s.status_pending -eq 0 -and $s.result_tx -eq $before.result_tx -and
        $s.status_tx -eq $before.status_tx -and (Read-Result).bytes -eq $r.bytes) 'Unsubscribe did not settle or broke READ'
    Set-Stage 'disconnect'
    End-Session
}

function Set-RxPause {
    $script:pauseRxArmed = $true
    [void](Query 'ble_diag fault pause_rx 20')
    Require ((Query 'ble_diag debug') -match '\bpause_active=1\b') 'RX pause did not start'
}

function Test-FullRx {
    Set-Stage 'connect'
    Open-Session
    Set-Stage 'fill-eight-slots'
    $before = State
    Set-RxPause
    for ($i = 0; $i -lt 8; $i++) { Write-Value 'probe' ('{0:X2}' -f $i) }
    $full = State
    Require ($full.queued -eq 8 -and $full.processing -eq 0 -and $full.accepted -eq $before.accepted + 8) 'RX full window not obtained'
    Write-Value 'probe' '08' 0x11
    $v = State
    Require ($v.queued -eq 8 -and $v.accepted -eq $full.accepted -and $v.rejected -eq $before.rejected + 1) 'RX full rejection accounting'
    Set-Stage 'rx-recovery'
    [void](Query 'ble_diag fault off')
    $script:pauseRxArmed = $false
    Wait-Until {
        $s = State
        $s.queued -eq 0 -and $s.processing -eq 0 -and $s.succeeded -eq $before.succeeded + 8
    } 10 'full RX recovery'
    [void](Complete-Notice 'RX recovered')
    Set-Stage 'disconnect'
    End-Session
}

function Test-Burst {
    Set-Stage 'connect'
    Open-Session
    Notify 'status' $true
    Notify 'result' $true
    Set-Stage 'rapid-ui-updates-with-status'
    $before = State
    for ($i = 1; $i -le 6; $i++) {
        $r = Complete-Notice "burst $i"
        $script:row.result_hex = $r.bytes
        Wait-Notification 'result' $r.bytes 5
    }
    Wait-Until {
        [void]@(Drain-Notifications)
        $s = State
        $s.rate_epoch -eq $script:epoch -and $s.gaps -ge 2
    } 10 'STATUS intervals under overlap'
    $after = State
    Require ($after.min_gap -ge $after.rate_ticks -and $after.backend -eq $before.backend + 6 -and
        $after.status_tx -gt $before.status_tx -and $after.result_tx -eq $before.result_tx + 6) 'Burst delivery or status rate accounting'
    Log-Event 'SDK_CREDIT_OBSERVATION' @{
        result = $after.result_nocredit - $before.result_nocredit
        status = $after.status_nocredit - $before.status_nocredit
    }
    Set-Stage 'disconnect'
    End-Session
}

function Invoke-ReconnectCheck([string]$Tag) {
    Set-Stage 'reconnect'
    Open-Session
    Notify 'result' $true
    $r = Complete-Notice $Tag
    Require ($r.id -eq 1) 'New connection did not start at request ID 1'
    $script:row.result_hex = $r.bytes
    Wait-Notification 'result' $r.bytes 5
    Set-Stage 'disconnect-after-reconnect'
    End-Session
}

function Test-PartialAssembly {
    Set-Stage 'connect'
    Open-Session
    Set-Stage 'disconnect-during-assembly'
    $before = State
    $script:nextId = 1
    Write-Value 'command' (Frame 1 2 1 3 0 '01')
    Wait-Until { $s = State; $s.assembly -eq 1 -and $s.highest_id -eq 1 } 4 'partial notice buffered'
    End-Session
    $after = State
    Require ($after.backend -eq $before.backend -and $after.assembly_timeout -eq $before.assembly_timeout) 'Partial notice reached backend or its timeout preceded disconnect'
    Invoke-ReconnectCheck 'After partial assembly'
}

function Test-QueuedCommand {
    Set-Stage 'connect'
    Open-Session
    Set-Stage 'disconnect-before-backend'
    $before = State
    Set-RxPause
    [void](Write-CommandFragments 2 '010051')
    $s = State
    Require ($s.queued -eq 1 -and $s.processing -eq 0 -and $s.backend -eq $before.backend) 'Queued-command window not obtained'
    End-Session -ReleaseRx
    $after = State
    Require ($after.discarded -eq $before.discarded + 1 -and $after.backend -eq $before.backend) 'Old queued command was not discarded'
    Invoke-ReconnectCheck 'After queued command'
}

function Test-PendingResult {
    Set-Stage 'connect'
    Open-Session
    Notify 'result' $true
    Set-Stage 'queue-notice-before-winrt-release'
    $before = State
    $notices = Read-NoticeCompletions
    $script:holdArmed = $true
    [void](Query 'ble_task6 hold 8000')
    Set-RxPause
    $payload = Notification-Payload 'Task 07' 'Pending at disconnect'
    $fragmentCount = [int][Math]::Ceiling($payload.Length / 24.0)
    [void](Write-CommandFragments 2 $payload)
    $s = State
    Require ($s.queued -eq $fragmentCount -and $s.backend -eq $before.backend) 'Notice did not remain queued'

    # WinRT disposal requests release. Resume queued work during the measured
    # delay between host release and the device disconnect event.
    Set-Stage 'winrt-release-and-rx-resume'
    Close-Target
    Log-Event 'HOST_RELEASE' @{ epoch = $script:epoch }
    $resumeAt = $clock.ElapsedMilliseconds + 1500
    while ($clock.ElapsedMilliseconds -lt $resumeAt) {
        Check-Budget
        [void](Receive-Uart)
        Start-Sleep -Milliseconds 30
    }
    $s = State
    Require ($s.connected -eq 1 -and $s.epoch -eq $script:epoch -and
        $s.queued -eq $fragmentCount -and $s.hold -eq 1) 'Link or injection ended before RX resume'
    [void](Query 'ble_diag fault off')
    $script:pauseRxArmed = $false
    Wait-Until {
        $v = State
        Require ($v.connected -eq 1) 'Link ended before RESULT pending was observed'
        $v.held -gt $before.held
    } 2 'software send hold'
    $afterNotices = Read-NoticeCompletions
    $s = State
    Require ($s.connected -eq 1 -and $s.epoch -eq $script:epoch -and
        $s.backend -eq $before.backend + 1 -and $s.terminal -eq $before.terminal + 1 -and
        $afterNotices -eq $notices + 1 -and $s.result_pending -eq 1 -and
        $s.held -gt $before.held -and $s.result_tx -eq $before.result_tx -and
        $s.result_expire -eq $before.result_expire) 'RESULT pending window not obtained'
    Log-Event 'RESULT_PENDING_AT_DISCONNECT_WINDOW' $s
    Set-Stage 'disconnect-with-held-result'
    End-Session
    $after = State
    Require ($after.result_tx -eq $before.result_tx -and $after.result_expire -eq $before.result_expire) 'RESULT was sent or expired before cleanup'
    [void](Query 'ble_task6 off')
    $script:holdArmed = $false
    Invoke-ReconnectCheck 'After pending result'
}

function Test-SubmittedResult {
    Set-Stage 'connect'
    Open-Session
    Notify 'result' $true
    Set-Stage 'disconnect-after-sdk-admission'
    $before = State
    $r = Send-Command 1 '005786F4' 0x25
    Wait-Until { (State).result_tx -gt $before.result_tx } 4 'SDK RESULT admission'
    $script:row.result_hex = $r.bytes
    End-Session
    Invoke-ReconnectCheck 'After submitted result'
    $script:row.evidence_limit = 'SDK accepted a RESULT before disconnect. Per-send completion versus disconnect ordering is unavailable.'
}

function Wait-Operator([string]$Name,[string]$Action) {
    $confirm = Join-Path $OutputDirectory ($Name + '.confirm.json')
    Require (-not (Test-Path -LiteralPath $confirm)) "Stale operator acknowledgement: $confirm"
    Log-Event 'OPERATOR_WAIT' @{ name = $Name; action = $Action; confirm = $confirm }
    Write-Host "OPERATOR_WAIT: $Action"
    Write-Host "Confirm file: $confirm"
    Wait-Until { [void](Receive-Uart); Test-Path -LiteralPath $confirm -PathType Leaf } 240 "operator: $Name"
    $reply = Get-Content -LiteralPath $confirm -Raw -Encoding UTF8 | ConvertFrom-Json
    Require ($reply.ok -is [bool] -and $reply.ok) "Operator did not confirm: $Name"
    Log-Event 'OPERATOR_CONFIRMED' @{ name = $Name; note = $reply.note }
}

function Test-PhoneCase([string]$Name,[string]$Action) {
    Set-Stage 'phone-connect'
    $before = Read-LinkStats
    Wait-Operator "$Name-connect" "Enable phone Bluetooth if needed and connect nRF Connect to $Address, then confirm. Keep the phone connected."
    $s = State
    Require ($s.connected -eq 1 -and (Read-LinkStats).connected -eq $before.connected + 1) 'Expected exactly one phone connection'
    $script:row.epochs += $s.epoch
    $raw = Query 'ble_diag status'
    if ($raw -match '\bmtu=(\d+)') { $script:row.mtu += $Matches[1] }
    Set-Stage 'phone-action'
    Wait-Operator "$Name-action" $Action
    if ($Name -eq 'app-exit') {
        $timer = [Diagnostics.Stopwatch]::StartNew()
        while ((State).connected -eq 1 -and $timer.Elapsed.TotalSeconds -lt 15) {
            Check-Budget
            Start-Sleep -Milliseconds 200
        }
        if ((State).connected -eq 1) {
            $script:row.evidence_limit = 'Phone retained the BLE link after app exit.'
            Wait-Operator 'app-exit-release' 'The link is still active. Disconnect from the phone and confirm.'
        }
    }
    Await-Advertising
    $after = Read-LinkStats
    Require ($after.connected -eq $before.connected + 1 -and $after.disconnected -eq $before.disconnected + 1) 'Phone link event counts'
    $debug = Query 'ble_diag debug'
    Require ($debug -match 'disconnect_reason=(0x[0-9A-Fa-f]{2})') 'Phone disconnect reason unavailable'
    $script:row.disconnect_reason += $Matches[1]
    [void](Assert-Idle)
    Discover-Target
    $script:row.rediscoveries++
    Invoke-ReconnectCheck "After phone $Name"
}

function Invoke-Task7Schedule {
    if ($Mode -eq 'StatusRecovery') {
        Invoke-RecordedCase 1 'STATUS' { Test-BusinessRound 1 'STATUS' }
    } elseif ($Mode -in @('Qualification','Hundred')) {
        $businesses = @('STATUS','CLOCK','NOTICE')
        for ($i = 1; $i -le $planned; $i++) {
            $business = $businesses[($i - 1) % 3]
            Invoke-RecordedCase $i $business { Test-BusinessRound $i $business }
            if ($i % 10 -eq 0 -or $i -eq $planned) { Checkpoint ([int][Math]::Ceiling($i / 10.0)) }
        }
    } elseif ($Mode -eq 'Anomalies') {
        $index = 0
        foreach ($name in $specials.Keys) {
            $index++
            if ($index -ge $FromAnomaly) {
                Invoke-RecordedCase $index $name { & $specials[$name] }
            }
        }
        Checkpoint 1
    } else {
        if ($PhoneCase -in @('Both','BluetoothOff')) {
            Invoke-RecordedCase 1 'bluetooth-off' { Test-PhoneCase 'bluetooth-off' 'Turn the phone Bluetooth off, then confirm. Leave it off pending the recovery check.' }
        }
        if ($PhoneCase -in @('Both','AppExit')) {
            Invoke-RecordedCase 2 'app-exit' { Test-PhoneCase 'app-exit' 'Exit the phone app without manually disconnecting, then confirm.' }
        }
        Checkpoint 1
    }
}

function Get-RecoveryDecision {
    $decision = [ordered]@{ eligible = $false; reason = 'No completed Unreachable service discovery in Hundred'
        attempt_record = $null; host_step = $null; before = $null; failure_state = $null }
    if ($null -eq $recoveryCandidate) { return $decision }
    $decision.host_step = $recoveryCandidate.step
    $decision.before = $recoveryCandidate.before
    $decision.failure_state = $recoveryCandidate.failure_state
    $settled = @{ state = $summary.final_state; link = $summary.final_link_stats }
    if ($summary.gatt_operation_uncertain -or $summary.cleanup_errors.Count -ne 0) {
        $decision.reason = 'GATT operation pending or cleanup failed'
    } elseif (!(Test-RecoveryUnchanged $recoveryCandidate.before $recoveryCandidate.failure_state)) {
        $decision.reason = 'Failure snapshot missing or device activity changed during discovery'
    } elseif (!(Test-RecoveryUnchanged $recoveryCandidate.before $settled)) {
        $decision.reason = 'Advertising, idle state or device counters could not be confirmed after cleanup'
    } else {
        $decision.eligible = $true
        $decision.reason = 'Service discovery returned Unreachable and device state remained idle'
        $decision.attempt_record = 'recovery\recovery.json'
    }
    $decision
}

function Start-StatusRecovery {
    $dir = Join-Path $OutputDirectory 'recovery'
    $probeDir = Join-Path $dir 'status_probe'
    $recordPath = Join-Path $dir 'recovery.json'
    $report = [ordered]@{ run_id = $runId; round = $summary.first_failure.number; attempt = 1
        attempted = 0; passed = 0; failed = 0; status = 'starting'; pid = $null; exit_code = $null
        parent_summary = '..\summary.json'; probe_summary = 'status_probe\summary.json'; error = $null }
    if (Test-Path -LiteralPath $dir) { throw 'STATUS recovery evidence already exists.' }
    [void][IO.Directory]::CreateDirectory($dir)
    [IO.File]::WriteAllText($recordPath,($report | ConvertTo-Json -Depth 5),$utf8)
    $process = $null
    try {
        # Windows file paths cannot contain double quotes. Quote each path for Start-Process.
        $launch = @{
            FilePath = Join-Path $PSHOME 'powershell.exe'
            ArgumentList = @('-NoLogo','-NoProfile','-NonInteractive','-File',('"{0}"' -f $entryScript),
                '-Mode','StatusRecovery','-OutputDirectory',('"{0}"' -f $probeDir),
                '-RecoveryOf',('"{0}"' -f $OutputDirectory))
            WindowStyle = 'Hidden'; PassThru = $true; Wait = $true
            RedirectStandardOutput = Join-Path $dir 'stdout.log'
            RedirectStandardError = Join-Path $dir 'stderr.log'
        }
        $process = Start-Process @launch
        $report.attempted = 1
        $report.pid = $process.Id
        $report.exit_code = $process.ExitCode
        $child = Get-Content -Raw -LiteralPath (Join-Path $probeDir 'summary.json') -Encoding UTF8 | ConvertFrom-Json
        if ($report.exit_code -ne 0 -or $child.run_status -ne 'passed' -or $child.passed -ne 1 -or
            $child.pid -ne $report.pid -or $child.recovery_of.run_id -ne $runId -or
            $child.recovery_of.round -ne $report.round -or $child.recovery_of.attempt -ne 1) {
            $reason = @($child.failure) + @($child.cleanup_errors) | Where-Object { $_ }
            throw ('STATUS recovery failed. ' + ($reason -join ' / '))
        }
        $report.passed = 1
        $report.status = 'passed'
    } catch {
        $report.failed = $report.attempted
        $report.status = if ($report.attempted) { 'failed' } else { 'launch_failed' }
        $report.error = $_.Exception.Message
    } finally {
        if ($null -ne $process) { $process.Dispose() }
        [IO.File]::WriteAllText($recordPath,($report | ConvertTo-Json -Depth 5),$utf8)
    }
    Write-Host "STATUS recovery $($report.status). Evidence: $recordPath"
}

[void][IO.Directory]::CreateDirectory($OutputDirectory)
try {
    $projectRoot = Split-Path (Split-Path $PSScriptRoot -Parent) -Parent
    $diskBin = Join-Path $projectRoot 'project\build_sf32lb52-lchspi-ulp_hcpu\main.bin'
    $diskBinSha = if (Test-Path -LiteralPath $diskBin -PathType Leaf) { (Get-FileHash -LiteralPath $diskBin).Hash } else { $null }
    Write-Json 'run_context.json' ([ordered]@{
        disk_candidate_bin = $diskBin; disk_candidate_sha256 = $diskBinSha
        run_id = $runId; pid = $PID; recovery_of = $summary.recovery_of
        board = 'sf32lb52-lchspi-ulp_hcpu'; mode = $Mode; planned = $planned; firmware_marker = $FirmwareMarker
        sdk_marker = $SdkMarker; address = $Address; port = $Port; baud = $Baud; budget_minutes = $BudgetMinutes
        first_anomaly = if ($Mode -eq 'Anomalies') { $FromAnomaly } else { $null }
        phone_case = if ($Mode -eq 'Phone') { $PhoneCase } else { $null }
        started_utc = $summary.started_utc; hostname = $env:COMPUTERNAME; windows = [Environment]::OSVersion.VersionString
        script_sha256 = (Get-FileHash -LiteralPath $PSCommandPath).Hash
        transport_sha256 = (Get-FileHash -LiteralPath (Join-Path $PSScriptRoot 'Task7Transport.ps1')).Hash
        bridge_sha256 = (Get-FileHash -LiteralPath $task6BridgeSource).Hash
    })
    Load-Bridge
    $bridge = [Sw52Task6WinRt]::new([Convert]::ToUInt64($Address.Replace(':',''),16))
    $rawLog = [IO.File]::Open((Join-Path $OutputDirectory 'uart-rx.bin'),[IO.FileMode]::CreateNew,[IO.FileAccess]::Write,[IO.FileShare]::Read)
    $uart = [IO.Ports.SerialPort]::new($Port,$Baud,[IO.Ports.Parity]::None,8,[IO.Ports.StopBits]::One)
    $uart.Handshake = [IO.Ports.Handshake]::None
    $uart.DtrEnable = $false
    $uart.RtsEnable = $false
    $uart.ReadTimeout = 300
    $uart.WriteTimeout = 1000
    $uart.Open()
    [void](Query '')
    $identity = Query 'watch_info'
    Require ($identity.Contains($FirmwareMarker) -and $identity.Contains($SdkMarker)) 'Firmware or SDK identity mismatch'
    $firmwareConfirmed = $true
    Require ((Query 'ble_task6 selftest') -match 'pass=11 fail=0') 'Task 06 self-test failed'
    $diag = Query 'ble_diag debug'
    Require ($diag -match 'pause_active=0\b' -and $diag -match 'suppress_active=0\b') 'Pre-existing injection is active'
    if ($Mode -ne 'StatusRecovery') { Checkpoint 0 }
    Invoke-Task7Schedule
} catch {
    $summary.failure = $_.Exception.Message
    Log-Event 'RUN_FAILURE' @{ error = $summary.failure; line = $_.InvocationInfo.ScriptLineNumber }
} finally {
    if ($null -ne $bridge) {
        try { Close-Target; $bridge.StopScan(); [void]@(Drain-Notifications) }
        catch { $summary.cleanup_errors += $_.Exception.Message }
    }
    if ($null -ne $uart) {
        if ($uart.IsOpen -and $firmwareConfirmed) {
            if ($script:pauseRxArmed) {
                try { [void](Query 'ble_diag fault off' -Cleanup) }
                catch { $summary.cleanup_errors += $_.Exception.Message }
            }
            if ($script:holdArmed) {
                try { [void](Query 'ble_task6 off' -Cleanup) }
                catch { $summary.cleanup_errors += $_.Exception.Message }
            }
            try {
                Wait-Until {
                    $s = State -Cleanup
                    Test-IdleState $s
                } 12 'final cleanup' -Cleanup
                $summary.final_state = State -Cleanup
                if ($null -ne $recoveryCandidate -or $Mode -eq 'StatusRecovery') {
                    $summary.final_link_stats = Read-LinkStats -Cleanup
                }
                if ($Mode -eq 'StatusRecovery') {
                    $state = $summary.final_state
                    Require ($state.calls -eq $recoverySource.state.calls -and $state.accepted -eq $recoverySource.state.accepted -and
                        $state.backend -eq $recoverySource.state.backend) 'Unexpected application write in STATUS recovery'
                    if ($summary.passed -eq 1) {
                        Require ((Test-IdleState $state) -and $state.epoch -eq $script:sessionEpoch -and
                            $summary.final_link_stats.connected -eq $recoverySource.link.connected + 1 -and
                            $summary.final_link_stats.disconnected -eq $recoverySource.link.disconnected + 1) 'STATUS recovery link or cleanup changed'
                    }
                }
            }
            catch { $summary.cleanup_errors += $_.Exception.Message }
        }
        try { $uart.Dispose() } catch { $summary.cleanup_errors += $_.Exception.Message }
    }
    if ($null -ne $rawLog) {
        try { $rawLog.Dispose() } catch { $summary.cleanup_errors += $_.Exception.Message }
    }
    $summary.gatt_operation_uncertain = $link.uncertain
    $summary.ended_utc = [DateTime]::UtcNow.ToString('o')
    $summary.elapsed_ms = $clock.ElapsedMilliseconds
    $summary.run_status = if ($summary.failure -or $summary.cleanup_errors.Count -or $summary.not_run) { 'failed' }
        elseif ($summary.limited) { 'limited' } else { 'passed' }
    if ($Mode -eq 'Hundred') { $summary.recovery = Get-RecoveryDecision }
    Write-Json 'summary.json' $summary
}
if ($Mode -eq 'Hundred' -and $summary.recovery.eligible) {
    # Keep the first failure and the formal counts on disk before the child starts.
    try { Start-StatusRecovery }
    catch { Write-Warning "Could not record STATUS recovery: $($_.Exception.Message)" }
}
if ($summary.run_status -eq 'failed') { throw "Task 07 failed. See $OutputDirectory\summary.json" }
Write-Host "Task 07 $($summary.run_status). Evidence: $OutputDirectory"
