# 0211 航路联调中继入口：话题固定写在这里，再调用 start_ladds_relay.ps1；-ListenAddress、-Port、-Qos、-LibraryPath 等其余参数原样透传。
# Topics are fixed for route integration. To change a topic, call start_ladds_relay.ps1 directly;
# passing one of these topic parameters here fails as "specified more than once".
$ErrorActionPreference = 'Stop'
$relay = Join-Path $PSScriptRoot 'start_ladds_relay.ps1'
$routeTopics = @{
    DomainId             = 1
    ReceiveTopic         = '0211'
    StopReceiveTopic     = '0332'
    PositionHoldReceiveTopic = '0331'
    TerminateReceiveTopic = '0235'
    TrackReceiveTopic    = '0221'
    PermissionReceiveTopic = '0014'
    ParamReceiveTopic    = '0093'
    MarkerReceiveTopic   = '0153'
    BerthReceiveTopic    = '0212'
    FullRouteReceiveTopic = '0254'
    OwnshipReceiveTopic  = '0411'
    ObstacleReceiveTopic = '0141'
    SendTopic            = '0052'
    StatusSendTopic      = '0051'
    ProgressSendTopic    = '0053'
    SegmentSendTopic     = '0255'
    ThrustSendTopic      = '0054'
    OwnshipSendTopic     = '0411'
    ObstacleSendTopic    = '0141'
    # 任务回报 0001、0234、0236、0237、0238（目标跟踪路径反馈），推进设备权限状态 0612，平台状态 0012，
    # 0093 规划参数应答（与请求同一主题），0154 物标列表（回 0153 查询），和发给 CCS 平台的四条报文。
    ExtraSendTopics      = '0001,0234,0236,0237,0238,0612,0012,0093,0154,COLTYP,OSBHV,OSCA,OSJET'
}
& $relay @routeTopics @args
