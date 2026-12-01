param(
    [string]$ListenAddress = '',
    [int]$Port = 17880,
    [int]$DomainId = 1,
    [string]$Topic = '0211',
    [string]$ReceiveTopic = '',
    [string]$StopReceiveTopic = '',
    [string]$PositionHoldReceiveTopic = '',
    [string]$TerminateReceiveTopic = '',
    [string]$TrackReceiveTopic = '',
    [string]$PermissionReceiveTopic = '',
    [string]$ParamReceiveTopic = '',
    [string]$MarkerReceiveTopic = '',
    [string]$BerthReceiveTopic = '',
    [string]$FullRouteReceiveTopic = '',
    [string]$SegmentSendTopic = '',
    [string]$SendTopic = '',
    [string]$OwnshipSendTopic = '0411',
    [string]$ObstacleSendTopic = '0141',
    [string]$StatusSendTopic = '0051',
    [string]$ProgressSendTopic = '0053',
    [string]$ThrustSendTopic = '0054',
    [string]$ExtraSendTopics = '',
    [string]$OwnshipReceiveTopic = '0411',
    [string]$ObstacleReceiveTopic = '0141',
    [ValidateSet('best_effort', 'reliable')][string]$Qos = 'best_effort',
    [string]$BindIp = '',
    [string]$LibraryPath = '',
    [string]$PythonExe = '',
    # 逐包收包日志（0411/0141 以外每包一行）；默认追加到 %LOCALAPPDATA%\usv_ladds\relay_packets.log。
    [string]$PacketLog = ''
)
# 在 Windows 加载 LaDDS SDK（1.0.5 及以后，不需要授权文件）；本机 TCP 仅绑定 WSL 虚拟网卡。
$ErrorActionPreference = 'Stop'
if (-not $ReceiveTopic) { $ReceiveTopic = $Topic }
if (-not $SendTopic) { $SendTopic = $Topic }
if (-not $PacketLog) {
    # 按用户固定的位置，不用 %TEMP%：不同终端（如管理员窗口、IDE 终端）的 TEMP 可能不同。
    $laddsLogDir = Join-Path $env:LOCALAPPDATA 'usv_ladds'
    New-Item -ItemType Directory -Force -Path $laddsLogDir | Out-Null
    $PacketLog = Join-Path $laddsLogDir 'relay_packets.log'
}
$laddsRoot = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..')).Path
if (-not $LibraryPath) {
    if ($env:LADDS_LIBRARY_PATH) {
        $LibraryPath = $env:LADDS_LIBRARY_PATH
    } else {
        $LibraryPath = Join-Path $laddsRoot 'local\ladds\LaDDS.dll'
    }
}
if (-not (Test-Path -LiteralPath $LibraryPath -PathType Leaf)) {
    throw '未找到 LaDDS.dll。请把 LaDDS SDK 1.0.5 的 lib\LaDDS.dll 放到 local\ladds，设置 LADDS_LIBRARY_PATH，或传入 -LibraryPath。'
}
$laddsPackage = Join-Path $laddsRoot 'src\core\communication_module\usv_ladds_bridge'
$laddsLibrary = (Resolve-Path -LiteralPath $LibraryPath).Path
if (-not $ListenAddress) {
    $laddsAddresses = @(Get-NetIPAddress -AddressFamily IPv4 |
        Where-Object { $_.InterfaceAlias -like 'vEthernet (WSL*' })
    if ($laddsAddresses.Count -ne 1) {
        throw '无法唯一确定 WSL 虚拟网卡，请通过 -ListenAddress 指定 Windows 的本机 WSL 网卡 IPv4。'
    }
    $ListenAddress = $laddsAddresses[0].IPAddress
}
if (-not $PythonExe) {
    $laddsBundledPython = Join-Path $env:USERPROFILE '.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe'
    if (Test-Path -LiteralPath $laddsBundledPython) { $PythonExe = $laddsBundledPython }
    else { $PythonExe = (Get-Command python -ErrorAction Stop).Source }
}
$laddsPreviousPath = $env:PYTHONPATH
$laddsPreviousEncoding = $env:PYTHONIOENCODING
try {
    $env:PYTHONPATH = $laddsPackage
    if ($laddsPreviousPath) { $env:PYTHONPATH += ';' + $laddsPreviousPath }
    $env:PYTHONIOENCODING = 'utf-8'
    # 在 SDK 所在目录运行。
    Push-Location -LiteralPath (Split-Path -Parent $laddsLibrary)
    try {
        Write-Host "LaDDS: domain=$DomainId receive=$ReceiveTopic stop=$StopReceiveTopic berth=$BerthReceiveTopic full-route=$FullRouteReceiveTopic ownship-rx=$OwnshipReceiveTopic obstacle-rx=$ObstacleReceiveTopic send=$SendTopic ownship=$OwnshipSendTopic obstacle=$ObstacleSendTopic status=$StatusSendTopic progress=$ProgressSendTopic segment=$SegmentSendTopic thrust=$ThrustSendTopic qos=$Qos; TCP=$ListenAddress`:$Port; packet log=$PacketLog"
        $laddsArgs = @('-u', '-m', 'usv_ladds_bridge.relay', '--library', $laddsLibrary,
            '--listen', $ListenAddress, '--port', "$Port", '--domain-id', "$DomainId",
            '--send-topic', $SendTopic, '--ownship-send-topic', $OwnshipSendTopic,
            '--obstacle-send-topic', $ObstacleSendTopic,
            '--status-send-topic', $StatusSendTopic,
            '--progress-send-topic', $ProgressSendTopic,
            '--receive-topic', $ReceiveTopic,
            '--ownship-receive-topic', $OwnshipReceiveTopic,
            '--obstacle-receive-topic', $ObstacleReceiveTopic,
            '--qos', $Qos, '--packet-log', $PacketLog)
        if ($BindIp) { $laddsArgs += @('--bind-ip', $BindIp) }
        if ($StopReceiveTopic) { $laddsArgs += @('--stop-receive-topic', $StopReceiveTopic) }
        if ($PositionHoldReceiveTopic) { $laddsArgs += @('--position-hold-receive-topic', $PositionHoldReceiveTopic) }
        # 0235 任务终止/继续（1111 版）：默认不登记，航路联调入口传入。
        if ($TerminateReceiveTopic) { $laddsArgs += @('--terminate-receive-topic', $TerminateReceiveTopic) }
        if ($TrackReceiveTopic) { $laddsArgs += @('--track-receive-topic', $TrackReceiveTopic) }
        # 0014 推进设备权限切换、0093 规划参数查询/控制（1123 版）：默认不登记，航路联调入口传入；0093 的应答走 ExtraSendTopics。
        if ($PermissionReceiveTopic) { $laddsArgs += @('--permission-receive-topic', $PermissionReceiveTopic) }
        if ($ParamReceiveTopic) { $laddsArgs += @('--param-receive-topic', $ParamReceiveTopic) }
        # 0153 物标接收（1130 版）：默认不登记，航路联调入口传入；查询的回复 0154 走 ExtraSendTopics。
        if ($MarkerReceiveTopic) { $laddsArgs += @('--marker-receive-topic', $MarkerReceiveTopic) }
        if ($ExtraSendTopics) { $laddsArgs += @('--extra-send-topics', $ExtraSendTopics) }
        if ($BerthReceiveTopic) { $laddsArgs += @('--berth-receive-topic', $BerthReceiveTopic) }
        # 0254 完整航路 / 0255 当前航段回执：默认不登记，航路联调入口传入。
        if ($FullRouteReceiveTopic) { $laddsArgs += @('--full-route-receive-topic', $FullRouteReceiveTopic) }
        if ($SegmentSendTopic) { $laddsArgs += @('--segment-send-topic', $SegmentSendTopic) }
        # 航控推力 0054 默认登记；传 -ThrustSendTopic '' 不登记（空参数不传给原生命令）。
        if ($ThrustSendTopic) { $laddsArgs += @('--thrust-send-topic', $ThrustSendTopic) }
        & $PythonExe @laddsArgs
        if ($LASTEXITCODE -ne 0) { throw "LaDDS relay exited: $LASTEXITCODE" }
    } finally { Pop-Location }
} finally {
    $env:PYTHONPATH = $laddsPreviousPath
    $env:PYTHONIOENCODING = $laddsPreviousEncoding
}
