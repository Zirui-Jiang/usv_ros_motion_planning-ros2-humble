# CCS 测试平台适配节点：经 TCP 连平台，发会遇态势 $COLTYP、本船行为 $OSBHV、避让信息 $OSCA，把决策参考轨迹换成
# waterjet 控制 $OSJET（油门 + 方位角）发给平台，平台对每条 $ 报文的 @ 回执逐条记进日志文件。
# 本船、目标、航线默认走后端转换后的 LaDDS 报文（0411、0141、0211，由 usv_ladds_bridge 接收），平台自己的动态数据不用。
"""ROS 2 adapter between the CCS test platform and the navigation stack.

The adapter sends ``$COLTYP`` (encounter types), ``$OSBHV``/``$OSCA``
(avoidance behaviour and manoeuvre) and one ``$OSJET`` (waterjet power and
nozzle azimuth for both jets in one message) per second, steering along
``navigation/reference``. Every ``@`` reply to these lines, success or
failure, goes to a reply log file (see reply_log.py).

``handshake`` selects who runs the protocol-109 handshake:

false (default)  Another system does ($READY, @SCINFO, @SCOS, @OSCHAR, @SPDTB,
                 @ROUTE, @SCTS, @WTREQ, @BGNSC/@ENDSC, the DATA messages). The
                 adapter ignores every server line except replies, steers
                 whenever it is connected and has a fresh own ship and a task,
                 and sends ``$COLTYP`` when the decision reports a new
                 encounter (target numbers from the 0141 batch numbers).
true             The adapter is the platform's whole user program: it answers
                 ``$READY`` and ``@WTREQ,COLTYP`` (from @SCOS and @SCTS, with
                 the platform's target numbers) and steers between ``@BGNSC``
                 and ``@ENDSC``. Always so with ``state_source`` platform.

``state_source`` selects where the vessel, the targets and the route come from:

dds (default)  The platform's state reaches the stack through the back end as
               LaDDS 0411 (own ship), 0141 (targets) and 0211 (route), handled
               by usv_ladds_bridge. The adapter only reads <ns>/odom, broadcasts
               the TF for it and ignores @DATA100, @DATA200 and @ROUTE.
platform       Self-contained test against the stand-in platform: @SCOS and
               @DATA100 become <ns>/odom and TF, @SCTS/@DATA200 an occupancy
               grid for perception's ladds_obstacle_layer, @ROUTE a
               navigation/navigate_route request. Each scenario has its own map
               origin, the own-ship position in @SCOS.

The CCS package runs no usv_control, so the adapter is the decision's control
peer: it publishes a ``control`` heartbeat and ``navigation/control_report``
with the power it actually sent. A cancelled task gets zero power at once, so
the decision can confirm the cancellation and a new route can replace the old
one; reaching the final goal and stopping under 0331 are reported as finished.

Everything runs on the wall clock. The socket is read on a background thread;
all protocol handling and ROS calls happen on the executor thread.
"""
import json
import math
import os
import queue
import socket
import threading
import time
import uuid

import rclpy
from geometry_msgs.msg import Pose2D, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.logging import get_logging_directory
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64, String
from std_srvs.srv import Trigger
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from common.geodesy import GeoReference, heading_to_yaw
from usv_ladds_bridge.obstacle_grid import ObstacleDisc, rasterize
from usv_navigation.heartbeat import HEARTBEAT_PERIOD
from usv_navigation_interfaces.msg import ControlReport, ModuleHeartbeat, NavigationReference, RouteWaypoint
from usv_navigation_interfaces.srv import NavigateRoute

from . import protocol
from .avoidance_report import AvoidanceReporter
from .console import (encounter_detail_text, encounter_short_text, encounter_text, maneuver_text, report_text,
                      review_failure_text, status_line)
from .encounter import classify_colregs, coltyp_items
from .helm import HelmConfig, Telegraph, compass_from_yaw, desired_knots, pursue, rudder_order
from .jet_control import JetControlConfig, RescueJetController, _adrc_defaults, _pi_defaults
from .ladrc import LadrcConfig
from .navigation_link import ReferenceLink, goal_tolerance
from .protocol import KNOT, NAUTICAL_MILE, POWER_LIMIT
from .reply_log import ReplyLog

STATE_SOURCES = ("dds", "platform")

PARAMETERS = {
    # 本船、目标、航线的来源：dds 为后端转来的 LaDDS 0411/0141/0211（由 usv_ladds_bridge 接收）；
    # platform 为平台自己的 @SCOS/@DATA100/@DATA200/@ROUTE（只配仿冒平台自测时用）。
    "state_source": "dds",
    # dds 时本船 odom 超过这么多秒没更新就不再下发舵令和车钟令。
    "odom_timeout": 3.0,
    # 平台地址；端口按协议固定为 13145，联调现场只改 IP。
    "host": "127.0.0.1",
    "port": 13145,
    "reconnect_period": 2.0,
    # 协议 109 版的握手（$READY、@SCINFO、@SCOS、@OSCHAR、@SPDTB、@ROUTE、@SCTS、@WTREQ、@BGNSC/@ENDSC）和平台动态数据由谁处理。
    # false（默认，2026-10-27 起的分工）：由其他系统负责，本节点连上平台后只发 $COLTYP、$OSBHV、$OSCA、$OSJET 并记回执，
    # 平台发来的其他报文一概不处理；$COLTYP 在决策判出新的会遇局面时发。true：本节点自己走完整握手（老做法；
    # state_source 为 platform 时总是如此）。下面带"握手时"的参数只在 true 时起作用。
    "handshake": False,
    # 回执日志所在目录：每条 @ 回执一行（成功、失败都记），带收到时刻、对应的 $ 报文及其发送时刻；空为 ROS 日志目录
    # （ROS_LOG_DIR，缺省 ~/.ros/log）。文件名 ccs_replies_<节点启动时刻>.log。
    "reply_log_dir": "",
    # 避碰规划用的最小安全会遇距离。safe_distance_nm（海里，start_ccs.bash --sda-nm 传入）大于 0 时节点一起来就下发给决策
    # （话题 collision_avoidance/safety_distance，米），决策按它同比放大避碰的时间、长度尺度；不大于 0 时决策沿用启动配置（0.5 海里）。
    # 握手时：@SCINFO 每个场景给的预设值是平台的验收线（实测最近距离要大于它），safe_distance_nm 不大于 0 时规划用
    # 预设值 × safe_distance_factor、每个场景自动下发；safe_distance_nm 大于 0 时不随场景变，平台预设更大时报错。
    # declare_safe_distance 为真时还在每个场景开始前用 $SCCNF 报固定值（2026-10-26 真实平台对 $SCCNF 回 ERR_NA，默认不发）。
    "safe_distance_nm": 0.0,
    "safe_distance_factor": 1.5,
    "declare_safe_distance": False,
    # 握手时等平台 @BGNSC 才开始下发舵令和车钟（协议流程）。对端是没有"开始场景"这一步的简化测试工具时设为 false：
    # 收到 @SCOS 就开始（dds 时仍要有新鲜的 0411 才发）。
    "require_scenario_start": True,
    # 收到航线任务（决策发出有效参考轨迹）之前不发舵令和车钟：外部仿真的握手只说明连上了，航行要等后端下发任务
    # （0211 等）。任务结束或取消后照常发停船指令（车钟 0、保持艏向）。false 为原做法：场景一开始就按初始艏向和航速开船。
    "wait_for_task": True,
    # 航线航速取 @SCOS 的初始对地航速；低于 0.5 节时用 default_speed_knots，并且不超过 max_route_speed_mps。
    # wait_for_task 为 false 时，还没有参考轨迹也按这个航速保持初始艏向。
    "default_speed_knots": 10.0,
    "max_route_speed_mps": 19.5,
    # 以下航线和目标栅格参数只在 platform 时使用；dds 时航线由 usv_ladds_route 下发（其 waypoint_radius 在
    # config/ladds_overrides.yaml 里设成同样的 60 米），目标栅格由 usv_ladds_rx 画。
    # 航路点到达半径（米）；离起点不到 skip_waypoint_distance（米）的开头航路点视为起点，不再下发。
    # 进入半径即算到达，决策随即从当前船位直接连向下一个航点；转角限速为 0.45 × 半径 / 转向时间。
    # 半径越小越贴原航线、转角前减速越多。仿冒平台 16 节、45° 转角实测：60 米时偏线最大约 16 米、转角最低约 3.5 节；
    # 100 米时约 34 米、6.5 节；250 米时约 100 米、基本不减速。按"转角要减速、贴住航线"取 60 米。
    "waypoint_radius": 60.0,
    "skip_waypoint_distance": 50.0,
    # 目标船画成圆：半径为半个船体对角线加 target_radius_margin（米）；栅格分辨率和以本船为中心的窗口边长（米）。
    "obstacles_enabled": True,
    "obstacle_grid_topic": "ladds/obstacle_grid",
    "obstacle_grid_resolution": 2.0,
    "obstacle_grid_max_size": 1500.0,
    "target_radius_margin": 10.0,
    # 纯追踪前视距离：max(lookahead_min 米, lookahead_time 秒 × 航速)；参考轨迹超过 reference_timeout 秒没更新就不用。
    "lookahead_time": 6.0,
    "lookahead_min": 30.0,
    "reference_timeout": 5.0,
    # 0331 刹停：油门、方位角归零，船速降到这么多节以下算停住，向决策回报。
    "brake_stop_knots": 0.5,
    # 按决策状态里的避碰机动上报 $OSCA（避让时机、改向角、复航时机）和 $OSBHV（CA、RV）；离回归起点不到
    # avoidance_arrive_distance（米）即报复航。
    "report_avoidance": True,
    "avoidance_arrive_distance": 60.0,
    # 终端里每隔这么多秒打印一行中文状态摘要（与 ccs/status 话题同一份内容）；0 为不打印。
    "console_status_period": 5.0,
    # 舵令和车钟由谁算：ccs 为交付的救援艇控制器（纵向 PI + 改进 ADRC + 推力分配，见 jet_control.py）；
    # ladrc 为同样的纵向 PI 和推力分配、艏向环换成带 ESO 的模型辅助线性 ADRC（见 ladrc.py）；
    # simple 为早先的简化舵令车钟（艏向误差比例舵令 + 速度表前馈车钟，两台同令，见 helm.py），留作对照。
    "controller": "ccs",
    # ccs、ladrc 的推力分配：differential 为交付的 ThrustAllocator 模式 0（左右油门差转艏，方位角恒发 0）；
    # nozzle 为两台同油门、两个喷口同角度偏转转艏（之前的做法）。
    "jet_allocation": "differential",
    # ccs、ladrc 用哪一版交付控制器（纵向 PI、改进 ADRC、差速分配器）：1024 为 ccs_controller（模式 0 方位角恒 0）；
    # 1104 为 ccs_controller_1104（模式 0 用喷口偏转出转艏力矩、不够再补油门差；两个喷口同步偏转），见 jet_control.py。
    "ccs_controller_version": "1024",
    # 1104 版时艏向三个增益（adrc_k_p/k_d/k_i_heading）整体乘的倍数：它的分配器按喷泵间距估喷口偏转的力矩，实际力臂是
    # 喷口到重心的纵向距离，偏转的转艏效果比它估的大数倍，靠降增益补；0.3 是替身船模上 27 种船模偏差下挑的。只在航行中乘：
    # 停船保持艏向时喷口不偏、只靠油门差（它算得对），不乘。1024 版不用。
    "adrc_gain_scale_1104": 0.3,
    # 各控制器共用：舵令（$OSJET 方位角，度；协议允许到 45，控制器按 35 调过）和车钟（$OSJET 油门，%）上限；
    # 平台没给速度表时 100% 对应的航速（节）。
    "rudder_limit": 35,
    "telegraph_limit": 100,
    "fallback_max_knots": 38.0,
    # ccs：两台喷泵满车钟总推力（牛）、喷口到重心距离（米）、算推力和增益的最低航速（米/秒）、增益调度参考航速（节）；
    # 纵向 PI 与改进 ADRC 的增益（参考航速下的值，运行时按航速缩放），单位见 jet_control.py。
    "jet_total_thrust_max": 20000.0,
    "jet_nozzle_lever": 5.5,
    "jet_min_effective_speed": 2.0,
    "jet_reference_speed_knots": 16.0,
    # nozzle 分配的舵效推力取法：thrust（喷水推进，默认）或 speed（舵效只随航速，平台实测转角偏大时改用），见 jet_control.py。
    "jet_steering_basis": "thrust",
    "pi_k_p_speed": 2000.0,
    "pi_k_i_speed": 150.0,
    "adrc_k_p_heading": 15000.0,
    "adrc_k_d_heading": 30000.0,
    "adrc_k_i_heading": 300.0,
    "adrc_integral_limit": 3000.0,
    "adrc_error_reset_deg": 20.0,
    "adrc_filter_window_length": 3,
    # 只有 1104 版 ADRC 有：艏向误差变化率计入积分的增益，0 为不用。
    "adrc_k_i_heading_add": 0.0,
    # ladrc：控制器带宽与观测器带宽（弧度/秒）、转动惯量估计（千克·米²）、16 节时的转艏阻尼率（1/秒）、
    # 低于参考航速时控制器带宽按航速减小的下限比例（1 为不调度）。
    "ladrc_controller_bandwidth": 0.3,
    "ladrc_observer_bandwidth": 0.5,
    "ladrc_inertia": 130000.0,
    "ladrc_damping_ref": 0.9,
    "ladrc_bandwidth_min_scale": 0.5,
    # simple：艏向误差衰减时间常数（秒）、单位航速舵效（度/秒每度每米/秒，手册拟合）、算舵效的最低航速（米/秒）；
    # 车钟对地航速比例增益（%/节）、积分增益（%/(节·秒)）、积分限幅（%）、只在误差不超过这么多节时积分。
    "heading_time_constant": 5.0,
    "rudder_gain_per_speed": 0.0275,
    "min_gain_speed": 2.0,
    "speed_kp": 2.0,
    "speed_ki": 0.2,
    "speed_integral_limit": 20.0,
    "speed_integral_band": 2.0,
}
CONTROLLERS = ("ccs", "ladrc", "simple")


# 一个场景的累积状态；收到 @SCINFO 时整体换新。
class ScenarioState:
    def __init__(self, info=None):
        self.info = info
        self.origin = None
        self.own_init = None
        self.modes = ()
        self.speed_table = None
        self.route = protocol.RouteAssembler()
        self.targets = {}
        self.started = False
        self.ended = False
        # 最近一次的任务状态（waiting / tracking / stopped / holding），变化时在终端提示一次。
        self.task = None
        self.route_request = None
        self.route_status = "waiting"
        self.hold_heading = None
        self.last_stamp_ms = None
        # 本场景收到过参考轨迹后参考又消失（到达终点、无路可走），车钟归零停船，而不是按初始航速继续开。
        self.guided = False

    @property
    def scene(self):
        return self.info.scene if self.info is not None else 0


# 节点：一个后台线程收发 TCP，执行器线程处理报文、发布 ROS 消息并下发舵令和车钟令。
class CcsBridgeNode(Node):
    """Connect to the CCS platform and drive the vessel from the decision reference."""

    def __init__(self):
        super().__init__("ccs_bridge")
        self.p = {name: self.declare_parameter(name, default).value for name, default in PARAMETERS.items()}
        self.source = self.p["state_source"]
        if self.source not in STATE_SOURCES:
            raise ValueError(f"state_source must be one of {STATE_SOURCES}, got {self.source!r}")
        if self.p["controller"] not in CONTROLLERS:
            raise ValueError(f"controller must be one of {CONTROLLERS}, got {self.p['controller']!r}")
        # platform 自测要用平台的 @SCOS、@DATA100、@ROUTE，必须自己握手。
        self.handshake = bool(self.p["handshake"]) or self.source == "platform"
        self.helm = HelmConfig(int(self.p["rudder_limit"]), self.p["heading_time_constant"],
                               self.p["rudder_gain_per_speed"], self.p["min_gain_speed"])
        self.jet_config = self._jet_config()
        prefix = self.get_namespace().strip("/")
        prefix = prefix + "/" if prefix else ""
        self.map_frame, self.odom_frame, self.base_frame = prefix + "map", prefix + "odom", prefix + "base_link"

        # dds 时 odom 和目标栅格由 usv_ladds_rx 发布，这里不能再建同名发布者。
        self.odom_pub = self.grid_pub = None
        if self.source == "platform":
            self.odom_pub = self.create_publisher(Odometry, "odom", 10)
            latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.grid_pub = self.create_publisher(OccupancyGrid, self.p["obstacle_grid_topic"], latched)
        else:
            self.create_subscription(Odometry, "odom", self._on_odom,
                                     QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
            self.create_timer(1.0, self._tick_dds)
        self.status_pub = self.create_publisher(String, "ccs/status", 10)
        # 避碰规划用的安全会遇距离（米）：锁存，决策晚起也能拿到；planning_sda_nm 为最近下发的值（海里），
        # sda_confirmed 表示决策状态里已出现这个值。
        self.sda_pub = self.create_publisher(Float64, "collision_avoidance/safety_distance", QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.planning_sda_nm = None
        self.sda_confirmed = False
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        self.create_subscription(NavigationReference, "navigation/reference", self._on_reference, 10)
        self.create_subscription(String, "navigation_status", self._on_navigation_status, 10)
        self.reporter = AvoidanceReporter(self.p["avoidance_arrive_distance"])
        self.avoidance = None
        # 上次播报过的会遇记录（目标编号 → 记录）和避碰紧急状态，变化时在终端用中文提示。
        self.encounters = {}
        self.emergency = False
        self.route_client = self.create_client(NavigateRoute, "navigation/navigate_route")
        self.cancel_client = self.create_client(Trigger, "cancel_navigation")
        # CCS 包不起航控 usv_control，本节点顶替它：发 control 心跳，回报最近一条发出去的 $OSJET 油门（左、右，%），
        # 决策据此确认取消（换航线前）、到达终点和 0331 刹停完成。
        self.session = uuid.uuid4().hex
        self.link = ReferenceLink()
        self.goal_tolerance = None
        self.sent_power = (0, 0)
        self.heartbeat_sequence = 0
        self.heartbeat_pub = self.create_publisher(ModuleHeartbeat, "navigation/heartbeat", 10)
        self.report_pub = self.create_publisher(ControlReport, "navigation/control_report", QoSProfile(
            depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE))
        self.create_timer(HEARTBEAT_PERIOD, self._heartbeat, clock=Clock(clock_type=ClockType.STEADY_TIME))

        self.scenario = ScenarioState()
        self.telegraph = None
        self.jet = None
        self.reference = None
        self.reference_wall = -math.inf
        self.own = None
        self.odom_state = None
        self.odom_wall = -math.inf
        self.last_steer_wall = None
        self.orders = None
        self.connected = False
        self.ready_pending = False
        self.reply_errors = 0
        self.last_error = ""
        # 不握手时：已提示过"不处理"的平台报文类型；上一拍决策会遇局面对应的 $COLTYP 条目（出现新条目才发）。
        self.skipped = set()
        self.encounter_items = set()
        self.replies = self._open_reply_log()

        self._send_static_tf()
        if self.p["safe_distance_nm"] > 0.0:
            self._publish_safe_distance(self.p["safe_distance_nm"], "固定值 safe_distance_nm（--sda-nm），不随场景变")
        if self.grid_pub is not None:
            self._publish_grid(())
        self._inbox = queue.Queue()
        self._sock = None
        self._sock_lock = threading.Lock()
        self._stop = threading.Event()
        self._io = threading.Thread(target=self._io_loop, name="ccs-socket", daemon=True)
        self._io.start()
        self.create_timer(0.05, self._drain)
        self.create_timer(1.0, self._publish_status)
        if self.p["console_status_period"] > 0.0:
            self.create_timer(float(self.p["console_status_period"]), self._log_console_status)
        if self.source == "dds":
            state = f"本船取 {self.resolve_topic_name('odom')}（LaDDS 0411），航线和目标经 LaDDS 桥（0211、0141）"
        else:
            state = f"本船、目标、航线取平台报文，目标栅格发到 {self.resolve_topic_name(self.p['obstacle_grid_topic'])}"
        if self.handshake:
            start = "等平台 @BGNSC 开始场景" if self.p["require_scenario_start"] else "收到 @SCOS 即开始场景（不等 @BGNSC）"
            task = "收到航线任务前不发舵令车钟" if self.p["wait_for_task"] else "场景一开始就按初始航速开船"
            flow = f"自己与平台握手，{start}，{task}"
        else:
            # 没有场景握手：节点一起来就算场景进行中，连着平台、本船数据新鲜并且有航线任务时下发 $OSJET。
            self._reset_control()
            task = "收到航线任务前不发" if self.p["wait_for_task"] else "没有任务时按缺省航速保持艏向"
            flow = (f"握手由其他系统负责，本节点只发 $COLTYP、$OSBHV、$OSCA、$OSJET，平台发来的其他报文不处理；"
                    f"$OSJET {task}")
        log = f"回执逐条记入 {self.replies.path}" if self.replies.path else "回执日志文件没打开，只在终端提示"
        self.get_logger().info(f"CCS 适配节点：平台 {self.p['host']}:{self.p['port']}，状态来源 {self.source}：{state}；"
                               f"{flow}；控制器 {self._controller_text()}；{log}")

    # 终端提示用的控制器说明：ccs、ladrc 带上交付控制器版本和推力分配方式（simple 总是两台同令、喷口转向）。
    def _controller_text(self):
        name = self.p["controller"]
        if name == "simple":
            return name
        version = self.jet_config.controller_version
        allocation = self.p["jet_allocation"]
        if allocation == "nozzle":
            how = "两台同油门、喷口同角度偏转"
        elif version == "1104":
            how = "两个喷口反向偏转转艏、不够再补左右油门差"
        else:
            how = "左右油门差转艏、方位角 0"
        return f"{name}，交付控制器 {version} 版，推力分配 {allocation}（{how}）"

    # 回执日志文件：放在 reply_log_dir（空为 ROS 日志目录），打不开时只计数、不写文件。
    def _open_reply_log(self):
        directory = self.p["reply_log_dir"] or get_logging_directory()
        path = os.path.join(os.path.expanduser(directory), time.strftime("ccs_replies_%Y%m%d_%H%M%S.log"))
        try:
            return ReplyLog(path)
        except OSError as error:
            self.get_logger().error(f"打不开回执日志 {path}（{error}），回执只在终端提示")
            return ReplyLog()

    # ---------------- 套接字（后台线程） ----------------

    def _io_loop(self):
        warned = False
        while not self._stop.is_set():
            try:
                sock = socket.create_connection((self.p["host"], int(self.p["port"])), timeout=5.0)
            except OSError as error:
                if not warned:
                    self._inbox.put(("log", f"连不上 CCS 平台 {self.p['host']}:{self.p['port']}（{error}），"
                                            f"每 {self.p['reconnect_period']:g} 秒重试"))
                    warned = True
                self._stop.wait(self.p["reconnect_period"])
                continue
            warned = False
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            sock.settimeout(1.0)
            with self._sock_lock:
                self._sock = sock
            self._inbox.put(("connected", None))
            buffer = b""
            while not self._stop.is_set():
                try:
                    chunk = sock.recv(65536)
                except socket.timeout:
                    continue
                except OSError:
                    break
                if not chunk:
                    break
                lines, buffer = protocol.split_lines(buffer + chunk)
                # 收到时刻在这里记，回执日志的时刻不受执行器排队影响。
                wall = time.time()
                for line in lines:
                    self._inbox.put(("line", (line, wall)))
            with self._sock_lock:
                self._sock = None
            try:
                sock.close()
            except OSError:
                pass
            self._inbox.put(("disconnected", None))
            self._stop.wait(self.p["reconnect_period"])

    # 发一行 $ 报文；发出去的记进回执日志的待回执队列（发送时刻取发之前，回执可能在 sendall 返回前就到了）。
    def _send(self, payload):
        with self._sock_lock:
            sock = self._sock
            if sock is None:
                return False
            wall = time.time()
            try:
                sock.sendall(payload)
            except OSError as error:
                self.last_error = f"send failed: {error}"
                return False
        text = payload.decode("ascii").strip()
        self.replies.sent(text[1:].split(",", 1)[0], text, wall)
        return True

    # ---------------- 报文处理（执行器线程） ----------------

    def _drain(self):
        for _ in range(500):
            try:
                event, value = self._inbox.get_nowait()
            except queue.Empty:
                break
            if event == "line":
                self._handle_line(*value)
            elif event == "connected":
                self.connected, self.ready_pending = True, self.handshake
                # 重连后把当前的会遇局面重新报一次。
                self.encounter_items = set()
                self.get_logger().info(f"已连上 CCS 平台 {self.p['host']}:{self.p['port']}")
            elif event == "disconnected":
                self.connected, self.ready_pending = False, False
                self.replies.reset()
                self.get_logger().warning("与 CCS 平台的连接断开，等待重连")
            elif event == "log":
                self.get_logger().warning(value)
        if self.ready_pending:
            self._send_ready_when_able()
        self._submit_route()

    # 平台收到 $READY 就开始场景，所以要等导航栈能接任务了再发：决策的航路服务已就绪，
    # dds 时还要 usv_ladds_rx 已在发本船 odom（否则 0211、0411 到达前船已按初始航速开走，第一个航点落在船后）。
    def _send_ready_when_able(self):
        missing = []
        if not self.route_client.service_is_ready():
            missing.append("决策的航路服务 navigation/navigate_route")
        if self.source == "dds" and self.count_publishers(self.resolve_topic_name("odom")) == 0:
            missing.append("LaDDS 桥的本船数据（usv_ladds_rx 发布的 odom）")
        if missing:
            self.get_logger().info("等待" + "、".join(missing) + " 就绪后再发 $READY", throttle_duration_sec=10.0)
            return
        self.ready_pending = False
        self.get_logger().info("导航栈已就绪，发送 $READY")
        self._send(protocol.encode_ready())

    # wall 为收到这一行的本地时刻（秒）。不握手时只处理回执，其他报文每种提示一次后不再理会。
    def _handle_line(self, text, wall):
        try:
            line = protocol.parse_line(text)
            if not self.handshake and line.kind not in protocol.REPLY_KINDS:
                self._skip(line.kind)
                return
            message = protocol.decode(line)
        except ValueError as error:
            self.last_error = str(error)
            self.get_logger().warning(f"丢弃格式不对的平台报文 {text!r}：{error}", throttle_duration_sec=5.0)
            return
        if isinstance(message, protocol.Reply):
            self._on_reply(message, text, wall)
            return
        handler = {
            protocol.ScenarioInfo: self._on_scenario_info, protocol.OwnShipInit: self._on_own_init,
            protocol.OwnShipChar: self._on_own_char, protocol.SpeedTable: self._on_speed_table,
            protocol.RouteChunk: self._on_route, protocol.TargetInit: self._on_target_init,
            protocol.WaitRequest: self._on_wait_request, protocol.SceneEvent: self._on_scene_event,
            protocol.OwnShipData: self._on_own_data, protocol.TargetData: self._on_target_data,
        }.get(type(message))
        if handler is not None:
            handler(message)

    def _skip(self, kind):
        if kind in self.skipped:
            return
        self.skipped.add(kind)
        self.get_logger().info(f"收到平台 @{kind}：握手和场景数据由其他系统负责，本节点不处理（同类报文不再提示）")

    # 每条回执不论成功失败都记进回执日志；终端里 $OSJET（每秒一条）只提示失败，其余回执都提示。
    def _on_reply(self, reply, text, wall):
        record = self.replies.received(reply, text, wall)
        sent = record["sent"] or f"${reply.kind}"
        delay = f"，{record['round_trip_ms']} 毫秒" if record["round_trip_ms"] is not None else ""
        if reply.kind == "READY":
            if reply.ok:
                self.get_logger().info(f"平台已确认 $READY（协议版本 {reply.extra[0] or '?'}），等待场景信息")
            else:
                self.get_logger().error(f"平台拒收 $READY：{reply.error}")
            return
        if not reply.ok:
            self.reply_errors += 1
            self.last_error = f"${reply.kind}: {reply.error}"
            warning = f"平台拒收 {sent}：{text}（累计 {self.reply_errors} 次{delay}）"
            # rclpy 不许同一处日志调用换节流参数，两种情况分开写。
            if reply.kind == "OSJET":
                self.get_logger().warning(warning, throttle_duration_sec=5.0)
            else:
                self.get_logger().warning(warning)
        elif reply.kind != "OSJET":
            self.get_logger().info(f"平台已确认 {sent}：{text}{delay}")

    def _on_scenario_info(self, info):
        if self.scenario.started:
            self._end_scenario("superseded by a new @SCINFO")
        self.scenario = ScenarioState(info)
        self.reference, self.telegraph, self.jet = None, None, None
        self.get_logger().info(
            f"场景 {info.scene}：{info.targets} 条目标船，时长 {info.minutes:g} 分钟，平台预设最小安全会遇距离 "
            f"{info.safe_distance_nm:g} 海里")
        if self.p["safe_distance_nm"] > 0.0:
            if self.p["declare_safe_distance"]:
                self._send(protocol.encode_scenario_config(info.scene, self.p["safe_distance_nm"]))
            # 固定值模式不跟随平台：预设更大时只能告警，去掉 --sda-nm（按预设值 × 系数自动跟随）或按它重启。
            if info.safe_distance_nm > self.p["safe_distance_nm"] + 0.005:
                self.get_logger().error(
                    f"平台预设最小安全会遇距离 {info.safe_distance_nm:g} 海里大于避碰所用的固定值 "
                    f"{self.p['safe_distance_nm']:.2f} 海里，请去掉 --sda-nm 或改大后重启")
        elif self.p["safe_distance_factor"] > 0.0:
            if info.safe_distance_nm > 0.0:
                factor = self.p["safe_distance_factor"]
                self._publish_safe_distance(info.safe_distance_nm * factor,
                                            f"平台预设 {info.safe_distance_nm:g} 海里 × {factor:g}")
            else:
                self.get_logger().warning("平台预设最小安全会遇距离不大于 0，避碰沿用上次的安全会遇距离")

    # 下发避碰规划用的安全会遇距离（海里换成米）；决策状态里出现这个值才算用上（见 _on_navigation_status）。
    def _publish_safe_distance(self, nautical_miles, why):
        self.planning_sda_nm, self.sda_confirmed = float(nautical_miles), False
        self.sda_pub.publish(Float64(data=self.planning_sda_nm * NAUTICAL_MILE))
        self.get_logger().info(f"避碰按最小安全会遇距离 {self.planning_sda_nm:.2f} 海里"
                               f"（{self.planning_sda_nm * NAUTICAL_MILE:.0f} 米）规划：{why}")

    # 以 @SCOS 的船位为本场景地图原点（会遇态势总用它；platform 时也是导航原点）。
    def _on_own_init(self, own):
        s = self.scenario
        s.own_init = own
        s.origin = GeoReference(own.latitude, own.longitude, 0.0)
        s.hold_heading = own.heading
        if self.source == "platform":
            self._publish_own(0.0, 0.0, own.heading, own.course, own.speed_knots, own.rot_deg_per_min)
        size = f"，船长 {own.length:g} 米、船宽 {own.beam:g} 米" if own.length and own.beam else ""
        self.get_logger().info(f"本船初始状态：{own.latitude:.6f}, {own.longitude:.6f}，艏向 {own.heading:g}°，"
                               f"航速 {own.speed_knots:g} 节{size}")
        if not self.p["require_scenario_start"] and not s.started:
            self._start_scenario(s.scene, "收到 @SCOS，不等 @BGNSC（require_scenario_start 为 false）")

    def _on_own_char(self, char):
        self.scenario.modes = char.modes
        if "OSJET" not in char.modes:
            self.get_logger().error(f"本船 {char.name} 不支持 OSJET（只有 {list(char.modes)}）；"
                                    "本适配节点只用 waterjet 控制 $OSJET")

    def _on_speed_table(self, table):
        self.scenario.speed_table = table
        # $OSJET 的油门与原无级车钟同义，两种速度表都按百分比用。
        if table.kind not in ("OSJET", "OSVTEL"):
            self.get_logger().warning(f"平台速度表是 {table.kind} 的，不是 OSJET 或 OSVTEL；仍按它用")

    def _on_route(self, chunk):
        try:
            waypoints = self.scenario.route.add(chunk)
        except ValueError as error:
            self.get_logger().error(f"@ROUTE 报文有误：{error}")
            return
        if waypoints is not None:
            used = "提交给决策" if self.source == "platform" else "不用（航线以 LaDDS 0211 为准）"
            self.get_logger().info(f"平台航线收齐：{len(waypoints)} 个航点，{used}")

    def _on_target_init(self, target):
        self.scenario.targets[target.number] = dict(
            latitude=target.latitude, longitude=target.longitude, heading=target.heading, course=target.course,
            speed=target.speed_knots, length=target.length, beam=target.beam)

    # 平台在场景开始前要求回各目标船的会遇态势：按 @SCOS 和 @SCTS（平台真值、平台的目标编号）用避碰层的会遇分类。
    def _on_wait_request(self, request):
        if request.request != "COLTYP":
            self.get_logger().warning(f"不认识的 @WTREQ 请求：{request.request}")
            return
        s = self.scenario
        items = []
        if s.own_init is not None and s.origin is not None:
            own = (0.0, 0.0, s.own_init.heading, s.own_init.course, s.own_init.speed_knots)
            for number in sorted(s.targets):
                t = s.targets[number]
                x, y, _ = s.origin.to_local(t["latitude"], t["longitude"])
                items.append((number, classify_colregs(own, (x, y, t["heading"], t["course"], t["speed"]))))
        self._send(protocol.encode_collision_types(items))
        self.get_logger().info("已回会遇态势 $COLTYP " + ", ".join(f"{n}:{k}" for n, k in items)
                               + f"（{encounter_text(items)}）")

    def _on_scene_event(self, event):
        if event.kind == "BGNSC":
            s = self.scenario
            if s.origin is None:
                self.get_logger().error(f"收到 @BGNSC,{event.scene} 时还没有本船初始状态 @SCOS，无法开始场景")
                return
            if s.started:
                self.get_logger().info(f"@BGNSC,{event.scene}：场景已在进行")
                return
            self._start_scenario(event.scene, f"收到 @BGNSC,{event.scene}")
        else:
            self._end_scenario(f"收到 @ENDSC,{event.scene}")

    # 握手时收到 @BGNSC（或 @SCOS）开始下发舵令和车钟。
    def _start_scenario(self, scene, why):
        self._reset_control()
        wait = "；收到航线任务（0211）后才发舵令和车钟" if self.p["wait_for_task"] else ""
        self.get_logger().info(f"场景 {scene} 开始（{why}），控制器 {self._controller_text()}{wait}")

    # 场景标为进行中，重建车钟和救援艇控制器（有平台速度表用速度表，没有时按 fallback_max_knots 线性兜底；
    # 不握手时总是没有），清掉避让上报状态。
    def _reset_control(self):
        self.scenario.started = True
        self.scenario.task = None
        self.reporter.reset()
        self.last_steer_wall = None
        self.telegraph = self._make_telegraph()
        self.jet = self._make_jet() if self.p["controller"] in ("ccs", "ladrc") else None

    def _end_scenario(self, why):
        s = self.scenario
        s.started, s.ended = False, True
        self.reporter.reset()
        self.reference = None
        if self.cancel_client.service_is_ready():
            self.cancel_client.call_async(Trigger.Request())
        self.get_logger().info(f"场景 {s.scene} 结束（{why}），已取消导航")

    # 救援艇控制器参数：节点参数覆盖 jet_control 的默认值。
    def _jet_config(self):
        p = self.p
        pi = _pi_defaults()
        pi.update(k_p_speed=p["pi_k_p_speed"], k_i_speed=p["pi_k_i_speed"])
        adrc = _adrc_defaults()
        adrc.update(k_p_heading=p["adrc_k_p_heading"], k_d_heading=p["adrc_k_d_heading"],
                    k_i_heading=p["adrc_k_i_heading"], integral_min=-p["adrc_integral_limit"],
                    integral_max=p["adrc_integral_limit"], error_reset_deg=p["adrc_error_reset_deg"],
                    filter_window_length=p["adrc_filter_window_length"], k_i_heading_add=p["adrc_k_i_heading_add"])
        ladrc = LadrcConfig(controller_bandwidth=p["ladrc_controller_bandwidth"],
                            observer_bandwidth=p["ladrc_observer_bandwidth"], inertia=p["ladrc_inertia"],
                            damping_ref=p["ladrc_damping_ref"], bandwidth_min_scale=p["ladrc_bandwidth_min_scale"])
        return JetControlConfig(total_thrust_max=p["jet_total_thrust_max"], nozzle_lever=p["jet_nozzle_lever"],
                                rudder_limit=int(p["rudder_limit"]), telegraph_limit=int(p["telegraph_limit"]),
                                min_effective_speed=p["jet_min_effective_speed"],
                                reference_speed=p["jet_reference_speed_knots"] * KNOT,
                                allocation=p["jet_allocation"], steering_basis=p["jet_steering_basis"], pi=pi, adrc=adrc,
                                heading_controller="ladrc" if p["controller"] == "ladrc" else "delivered",
                                ladrc=ladrc, controller_version=str(p["ccs_controller_version"]),
                                heading_gain_scale=(float(p["adrc_gain_scale_1104"])
                                                    if str(p["ccs_controller_version"]) == "1104" else 1.0))

    # 救援艇控制器按本场景的速度表标定推力；速度表不可用时按 fallback_max_knots 线性兜底。
    def _make_jet(self):
        table = self.scenario.speed_table
        entries = table.percent_entries() if table is not None else ()
        try:
            if entries:
                return RescueJetController(entries, self.jet_config)
        except ValueError as error:
            self.get_logger().warning(f"平台速度表不能用于救援艇控制器（{error}），改用线性速度表")
        return RescueJetController.linear(self.p["fallback_max_knots"], self.jet_config)

    def _make_telegraph(self):
        kwargs = dict(kp=self.p["speed_kp"], ki=self.p["speed_ki"], integral_limit=self.p["speed_integral_limit"],
                      limit=int(self.p["telegraph_limit"]), integral_band=self.p["speed_integral_band"])
        table = self.scenario.speed_table
        entries = table.percent_entries() if table is not None else ()
        try:
            if entries:
                return Telegraph(entries, **kwargs)
        except ValueError as error:
            self.get_logger().warning(f"平台速度表不能用（{error}），改用线性速度表")
        return Telegraph.linear(self.p["fallback_max_knots"], **kwargs)

    # 航线收齐、场景已开始且决策服务就绪后提交一次；离起点很近的开头航路点去掉。
    def _submit_route(self):
        s = self.scenario
        waypoints = s.route.waypoints()
        if self.source != "platform" or not s.started or s.route_request is not None or waypoints is None:
            return
        if not self.route_client.service_is_ready():
            s.route_status = "waiting for navigation/navigate_route"
            return
        speed = s.own_init.speed_knots * KNOT if s.own_init.speed_knots >= 0.5 else (
            self.p["default_speed_knots"] * KNOT)
        speed = min(speed, self.p["max_route_speed_mps"])
        points = [s.origin.to_local(w.latitude, w.longitude)[:2] for w in waypoints]
        while points and math.hypot(*points[0]) < self.p["skip_waypoint_distance"]:
            points.pop(0)
        if not points:
            s.route_request, s.route_status = "empty", "no waypoint beyond the start"
            self.get_logger().error("平台航线在起点之外没有航点")
            return
        request = NavigateRoute.Request()
        request.request_id = f"ccs-{s.scene}-{uuid.uuid4().hex[:8]}"
        request.header.frame_id = self.map_frame
        request.header.stamp = self.get_clock().now().to_msg()
        request.waypoint_radius = float(self.p["waypoint_radius"])
        previous = (0.0, 0.0)
        for x, y in points:
            waypoint = RouteWaypoint()
            waypoint.pose = Pose2D(x=float(x), y=float(y), theta=math.atan2(y - previous[1], x - previous[0]))
            waypoint.desired_speed_mps = float(speed)
            request.waypoints.append(waypoint)
            previous = (x, y)
        s.route_request, s.route_status = request.request_id, "submitted"
        future = self.route_client.call_async(request)
        future.add_done_callback(lambda done, scene=s: self._on_route_response(scene, done))
        self.get_logger().info(f"已向决策提交 {len(points)} 个航点，航速 {speed / KNOT:.1f} 节")

    def _on_route_response(self, scene, future):
        try:
            response = future.result()
        except Exception as error:  # noqa: BLE001 - 服务调用失败只记录
            scene.route_status = f"call failed: {error}"
            self.get_logger().error(f"调用 navigate_route 失败：{error}")
            return
        scene.route_status = "accepted" if response.accepted else f"rejected: {response.reason}"
        if response.accepted:
            self.get_logger().info("决策已受理航线")
        else:
            self.get_logger().error(f"决策拒绝航线：{response.reason}")

    def _on_target_data(self, data):
        target = self.scenario.targets.setdefault(data.number, dict(length=0.0, beam=0.0))
        target.update(latitude=data.latitude, longitude=data.longitude, heading=data.heading, course=data.course,
                      speed=data.speed_knots)

    # platform：每秒一包本船动态，发 odom 和 TF、刷新目标栅格，再下发舵令和车钟令。dds 时本船来自 0411，忽略它。
    def _on_own_data(self, data):
        s = self.scenario
        if self.source != "platform" or s.origin is None:
            return
        x, y, _ = s.origin.to_local(data.latitude, data.longitude)
        self._publish_own(x, y, data.heading, data.course, data.speed_knots, data.rot_deg_per_min)
        self._publish_targets(x, y)
        if s.started:
            dt = 1.0 if s.last_stamp_ms is None else max((data.stamp_ms - s.last_stamp_ms) / 1000.0, 0.0)
            s.last_stamp_ms = data.stamp_ms
            self._steer(x, y, data.heading, data.speed_knots, dt)

    # dds：usv_ladds_rx 由 0411 解出的 odom。记下地图坐标、真北顺时针艏向和航速（节），并发它对应的 TF。
    def _on_odom(self, message):
        if message.header.frame_id and message.header.frame_id != self.odom_frame:
            self.get_logger().warning(f"本船 odom 的坐标系是 {message.header.frame_id}，应为 {self.odom_frame}",
                                      throttle_duration_sec=10.0)
        pose, twist = message.pose.pose, message.twist.twist
        yaw = math.atan2(2.0 * (pose.orientation.w * pose.orientation.z + pose.orientation.x * pose.orientation.y),
                         1.0 - 2.0 * (pose.orientation.y ** 2 + pose.orientation.z ** 2))
        speed = math.copysign(math.hypot(twist.linear.x, twist.linear.y), twist.linear.x)
        self.odom_state = (pose.position.x, pose.position.y, compass_from_yaw(yaw), speed / KNOT)
        self.odom_wall = time.monotonic()
        self.own = dict(x=round(pose.position.x, 1), y=round(pose.position.y, 1),
                        heading=round(self.odom_state[2], 1), knots=round(self.odom_state[3], 1))
        transform = TransformStamped()
        transform.header.stamp = message.header.stamp
        transform.header.frame_id = self.odom_frame
        transform.child_frame_id = self.base_frame
        transform.transform.translation.x, transform.transform.translation.y = pose.position.x, pose.position.y
        transform.transform.rotation = pose.orientation
        self.tf.sendTransform(transform)

    # dds：场景开始后每秒按最新 odom 下发一次舵令和车钟令；没连着平台或 odom 过期就停发，等它恢复
    # （停发期间控制器不积分，恢复后的第一拍按 1 秒算）。
    def _tick_dds(self):
        s = self.scenario
        if not s.started or self.odom_state is None:
            return
        if not self.connected:
            self.last_steer_wall = None
            return
        now = time.monotonic()
        if now - self.odom_wall > self.p["odom_timeout"]:
            self.get_logger().warning(f"已 {now - self.odom_wall:.1f} 秒没收到 LaDDS 0411 本船数据（超过 "
                                      f"{self.p['odom_timeout']:g} 秒），暂停下发舵令车钟",
                                      throttle_duration_sec=5.0)
            self.last_steer_wall = None
            return
        dt = 1.0 if self.last_steer_wall is None else now - self.last_steer_wall
        self.last_steer_wall = now
        self._steer(*self.odom_state, dt)

    # 按参考轨迹求期望艏向和航速，发一条 $OSJET：两台喷泵的油门和方位角由控制器给出（差速分配时油门不同、方位角为 0；
    # nozzle 分配和 simple 时两台同令），翻斗置 0；heading 为真北顺时针度。
    def _steer(self, x, y, heading, knots_now, dt):
        s = self.scenario
        link = self.link
        speed = knots_now * KNOT
        # 先判当前任务是否已到达终点、0331 刹停是否已停住：判到就不再跟踪，回报随本拍发出。
        distance = link.reach(x, y, self.goal_tolerance)
        if distance is not None:
            self.reference = None
            self.get_logger().info(f"到达终点：离终点 {distance:.0f} 米，不超过判定半径 {self.goal_tolerance:g} 米，"
                                   "向决策回报任务完成；之后停船并保持艏向")
        if link.stop_reached(knots_now, self.p["brake_stop_knots"]):
            self.get_logger().info(f"0331 刹停：船速 {knots_now:.1f} 节，不超过 {self.p['brake_stop_knots']:g} 节，"
                                   "算停住，向决策回报")
        if link.zero_output or link.braking:
            # 撤销的任务和 0331 刹停都是油门、方位角归零。刹停不保持艏向：喷泵倒车推力比正车弱得多，
            # 差速保艏向的一正一负合起来仍向前推，船会一直以一节多的速度往前走、停不下来。
            self._send_zero("idle" if link.zero_output else "braking")
            self._publish_report()
            return
        guidance = None
        if self.reference is not None and time.monotonic() - self.reference_wall <= self.p["reference_timeout"]:
            lookahead = max(self.p["lookahead_min"], self.p["lookahead_time"] * speed)
            guidance = pursue(self.reference, x, y, lookahead)
        if guidance is not None:
            s.hold_heading, s.guided = guidance.heading, True
        if not s.guided and self.p["wait_for_task"]:
            # 本场景还没收到过航线任务：不控制，外部仿真里的船保持原状态。
            self.orders = dict(controller=self.p["controller"], waiting_for_task=True, task="waiting")
            self._task_changed("waiting")
            return
        if s.hold_heading is None:
            # 不握手时没有 @SCOS 的初始艏向，保持当前艏向。
            s.hold_heading = heading
        if s.guided:
            fallback = 0.0
        elif s.own_init is not None and s.own_init.speed_knots >= 0.5:
            fallback = s.own_init.speed_knots
        else:
            fallback = self.p["default_speed_knots"]
        knots = desired_knots(guidance, fallback)
        if self.jet is not None:
            orders = self.jet.update(s.hold_heading, heading, knots * KNOT, speed, dt)
        else:
            rudder = rudder_order(s.hold_heading, heading, speed, self.helm)
            telegraph = self.telegraph.update(knots, knots_now, dt)
            # 舵令右正，$OSJET 方位角左正右负。
            azimuth = protocol.AZIMUTH_SIGN * rudder + 0.0
            orders = (telegraph, azimuth, telegraph, azimuth)
        self._send_jet(orders)
        task = "tracking" if guidance is not None else ("stopped" if s.guided else "holding")
        self.orders = dict(controller=self.p["controller"], task=task, power=[orders[0], orders[2]],
                           azimuth=[orders[1], orders[3]], heading=round(s.hold_heading, 1), knots=round(knots, 1),
                           guided=guidance is not None,
                           **(self.jet.last if self.jet is not None else {}))
        self._task_changed(task)
        self._publish_report()

    # 发一条 $OSJET；发成功才记为平台正在执行的油门（回报给决策的就是它）。
    def _send_jet(self, orders):
        if self._send(protocol.encode_jet(*orders)):
            self.sent_power = (orders[0], orders[2])

    # 油门、方位角都归零（不保持艏向）：task 为 idle（决策撤销了任务，确认零输出后才接新航线）或 braking（0331 刹停）。
    def _send_zero(self, task):
        self._send_jet((0, 0.0, 0, 0.0))
        heading = self.orders.get("heading", 0.0) if self.orders else 0.0
        self.orders = dict(controller=self.p["controller"], task=task, power=[0, 0], azimuth=[0.0, 0.0],
                           heading=heading, knots=0.0, guided=False)
        self._task_changed(task)

    # control 心跳（0.2 秒一次，决策和 0051 模块状态都看它），顺带补发一次控制回报。
    def _heartbeat(self):
        self.heartbeat_sequence += 1
        self.heartbeat_pub.publish(ModuleHeartbeat(module="control", session=self.session,
                                                   sequence=self.heartbeat_sequence, ready=True))
        self._publish_report()

    # 控制回报：当前参考的任务号和序号、本节点的结论，以及最近发出去的油门（归一到 ±1）；没收到过参考时不发。
    def _publish_report(self):
        link = self.link
        if not link.planner_session:
            return
        tracking = bool(self.orders) and self.orders.get("task") == "tracking"
        message = ControlReport()
        message.header.stamp = self.get_clock().now().to_msg()
        message.control_session, message.planner_session = self.session, link.planner_session
        message.task_id, message.reference_sequence = link.task_id, link.sequence
        message.state = link.report_state(tracking)
        message.task_finished = link.finished is not None
        message.left = self.sent_power[0] / POWER_LIMIT
        message.right = self.sent_power[1] / POWER_LIMIT
        message.lateral = 0.0
        message.metrics_json = message.counters_json = message.process_json = "{}"
        self.report_pub.publish(message)

    # 任务状态变化时在终端提示一次：等任务、开始跟踪、参考结束停船、没有任务时保持初始艏向。
    def _task_changed(self, task):
        s = self.scenario
        if task == s.task:
            return
        s.task = task
        o = self.orders
        if task == "waiting":
            text = "等待航线任务：与平台握手只说明已连上，前端下发 0211 后才开始发舵令和车钟"
        elif task == "tracking":
            text = f"收到航线任务，开始跟踪：期望艏向 {o['heading']:.1f}°，航速 {o['knots']:.1f} 节"
        elif task == "stopped":
            text = f"参考轨迹结束（到达终点或无路可走），停船：纵向推力 0，保持艏向 {o['heading']:.1f}°"
        elif task == "braking":
            text = f"0331 刹停：油门、方位角归零，船速降到 {self.p['brake_stop_knots']:g} 节以下算停住"
        elif task == "idle":
            text = "决策撤销了任务（换新航线前的取消、刹停完成等），油门、方位角归零，等下一条航线"
        else:
            text = f"还没有航线任务，按 {o['knots']:.1f} 节保持艏向 {o['heading']:.1f}°（wait_for_task 为 false）"
        self.get_logger().info(text)

    # 每条参考都记下任务身份（取消确认要对上它）；只跟踪当前任务的普通导航参考，非活动、刹停或已判到达都视为没有参考。
    # 决策撤销任务时马上发零油门并回报，不等下一拍，决策两秒内等不到零输出就判取消失败。
    def _on_reference(self, message):
        was_zero = self.link.zero_output
        change = self.link.observe(message)
        if change is None:
            return
        if change == "task":
            self.goal_tolerance = goal_tolerance(message.parameters_json)
        if self.link.zero_output:
            self.reference = None
            if not was_zero or change == "task":
                if self.scenario.started:
                    self._send_zero("idle")
                self._publish_report()
            return
        if not self.link.navigating or not message.points:
            self.reference = None
            return
        if message.trajectory_frame and message.trajectory_frame != self.map_frame:
            self.get_logger().warning(f"参考轨迹的坐标系是 {message.trajectory_frame}，应为 {self.map_frame}",
                                      throttle_duration_sec=10.0)
            return
        self.reference = [(p.time, p.s, p.x, p.y, p.theta, p.kappa, p.velocity) for p in message.points]
        self.reference_wall = time.monotonic()

    # 决策状态里的避碰摘要：场景进行中按机动的开始、回归上报 $OSCA 和 $OSBHV。
    def _on_navigation_status(self, message):
        try:
            summary = json.loads(message.data).get("avoidance")
        except (ValueError, AttributeError):
            return
        self.avoidance = summary
        self._confirm_safe_distance(summary)
        self._announce(summary)
        if not self.handshake:
            self._report_encounters(summary)
        if not self.p["report_avoidance"] or not self.scenario.started:
            return
        own = speed = None
        if self.odom_state is not None:
            own, speed = self.odom_state[:2], self.odom_state[3] * KNOT
        elif self.own is not None:
            own, speed = (self.own["x"], self.own["y"]), self.own["knots"] * KNOT
        for line in self.reporter.update(summary, own, speed or 0.0):
            self._send(line)
            text = line.decode("ascii").strip()
            detail = maneuver_text((summary or {}).get("maneuver_detail"))
            self.get_logger().info(f"已上报 {text}：{report_text(text)}" + (f"；机动：{detail}" if detail else ""))

    # 不握手时 $COLTYP 跟着决策的会遇局面发：出现新的会遇目标或某个目标的局面变了，就发一条列出当前全部会遇目标；
    # 只是会遇解除不发。本拍规划出错（摘要不带会遇记录）或没连着平台时跳过，连上后再补报。
    def _report_encounters(self, summary):
        if not summary or summary.get("error") or not self.connected:
            return
        items = coltyp_items(summary.get("encounters"))
        fresh = set(items) - self.encounter_items
        self.encounter_items = set(items)
        if not fresh:
            return
        self._send(protocol.encode_collision_types(items))
        self.get_logger().info("已上报会遇态势 $COLTYP " + ", ".join(f"{n}:{k}" for n, k in items)
                               + f"（{encounter_text(items)}；新增或变化：{encounter_text(sorted(fresh))}）")

    # 决策状态里的安全会遇距离与下发值一致时提示一次（决策拒收时会一直对不上，状态里 confirmed 为 false）。
    def _confirm_safe_distance(self, summary):
        distance = (summary or {}).get("safety_distance")
        if self.planning_sda_nm is None or self.sda_confirmed or distance is None:
            return
        if abs(float(distance) - self.planning_sda_nm * NAUTICAL_MILE) < 1.0:
            self.sda_confirmed = True
            self.get_logger().info(f"决策已按 {float(distance):.0f} 米的安全会遇距离规划避碰")

    # 决策的会遇局面（进入、变化、解除）和避碰紧急状态有变化时在终端用中文播报一次；只是提示，不发给平台。
    # 本拍规划出错时避碰摘要不带会遇记录，跳过，免得把还在的会遇播成解除。
    def _announce(self, summary):
        if not summary or summary.get("error"):
            return
        current = {str(e["id"]): e for e in summary.get("encounters") or [] if e.get("id") is not None}
        for target, encounter in current.items():
            previous = self.encounters.get(target)
            if previous is None:
                self.get_logger().info("会遇局面：" + encounter_detail_text(encounter))
            elif (previous.get("situation"), previous.get("role")) != (encounter.get("situation"), encounter.get("role")):
                self.get_logger().info("会遇局面变化：" + encounter_detail_text(encounter))
        for target in sorted(self.encounters.keys() - current.keys()):
            self.get_logger().info(f"会遇解除：{encounter_short_text(self.encounters[target])}（目标已驶过让清或不再跟踪）")
        self.encounters = current
        emergency = bool(summary.get("emergency") or summary.get("takeover_request"))
        if emergency and not self.emergency:
            failures = "；".join(review_failure_text(f) for f in (summary.get("review") or {}).get("failures") or [])
            self.get_logger().error("避碰紧急处置：" + (failures or "找不到满足安全要求的机动") + "，请求人工接管")
        elif self.emergency and not emergency:
            self.get_logger().info("避碰紧急状态解除")
        self.emergency = emergency

    # ---------------- ROS 输出 ----------------

    def _send_static_tf(self):
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = self.map_frame
        transform.child_frame_id = self.odom_frame
        transform.transform.rotation.w = 1.0
        self.static_tf.sendTransform(transform)

    # 位置为地图米；艏向、航向为真北顺时针度，航速为节，转头率为度/分（右正）。体轴速度由对地航速和偏流角求出。
    def _publish_own(self, x, y, heading, course, knots, rot_deg_per_min):
        stamp = self.get_clock().now().to_msg()
        yaw = heading_to_yaw(heading)
        drift = math.radians(course - heading)
        speed = knots * KNOT
        message = Odometry()
        message.header.stamp = stamp
        message.header.frame_id = self.odom_frame
        message.child_frame_id = self.base_frame
        message.pose.pose.position.x, message.pose.pose.position.y = float(x), float(y)
        message.pose.pose.orientation.z = math.sin(yaw / 2.0)
        message.pose.pose.orientation.w = math.cos(yaw / 2.0)
        message.twist.twist.linear.x = speed * math.cos(drift)
        message.twist.twist.linear.y = -speed * math.sin(drift)
        message.twist.twist.angular.z = -math.radians(rot_deg_per_min / 60.0)
        self.odom_pub.publish(message)
        transform = TransformStamped()
        transform.header = message.header
        transform.child_frame_id = self.base_frame
        transform.transform.translation.x, transform.transform.translation.y = float(x), float(y)
        transform.transform.rotation = message.pose.pose.orientation
        self.tf.sendTransform(transform)
        self.own = dict(x=round(x, 1), y=round(y, 1), heading=heading, knots=knots)

    def _publish_targets(self, x, y):
        if not self.p["obstacles_enabled"]:
            return
        s = self.scenario
        discs = []
        for target in s.targets.values():
            if "latitude" not in target:
                continue
            tx, ty, _ = s.origin.to_local(target["latitude"], target["longitude"])
            radius = 0.5 * math.hypot(target["length"], target["beam"]) + self.p["target_radius_margin"]
            discs.append(ObstacleDisc(tx, ty, radius))
        self._publish_grid(discs, (x, y))

    def _publish_grid(self, discs, anchor=None):
        grid = rasterize(discs, resolution=self.p["obstacle_grid_resolution"],
                         max_size=self.p["obstacle_grid_max_size"], anchor=anchor)
        message = OccupancyGrid()
        stamp = self.get_clock().now().to_msg()
        message.header.stamp = stamp
        message.header.frame_id = self.map_frame
        message.info.map_load_time = stamp
        message.info.resolution = float(grid.resolution)
        message.info.width, message.info.height = grid.width, grid.height
        message.info.origin.position.x = float(grid.origin_x)
        message.info.origin.position.y = float(grid.origin_y)
        message.info.origin.orientation.w = 1.0
        message.data = grid.data
        self.grid_pub.publish(message)

    # ccs/status 的内容；终端的中文状态摘要用同一份。
    def _status(self):
        s = self.scenario
        now = time.monotonic()
        reference_age = now - self.reference_wall if self.reference is not None else None
        odom_age = now - self.odom_wall if self.odom_state is not None else None
        avoidance = self.avoidance or {}
        return dict(
            connected=self.connected, platform=f"{self.p['host']}:{self.p['port']}", ready_pending=self.ready_pending,
            handshake=self.handshake, state_source=self.source, scene=s.scene, started=s.started, ended=s.ended,
            route=s.route_status if self.source == "platform" else "LaDDS 0211",
            route_waypoints=len(s.route.waypoints() or ()), targets=len(s.targets), own=self.own,
            odom_age=None if odom_age is None else round(odom_age, 2),
            orders=self.orders, reference_age=None if reference_age is None else round(reference_age, 2),
            avoidance=dict(phase=self.reporter.phase, decision=avoidance.get("decision"),
                           maneuver=avoidance.get("maneuver"), targets=avoidance.get("targets"),
                           level=avoidance.get("gb_level"), reports=self.reporter.events[-6:]),
            safe_distance=dict(preset_nm=s.info.safe_distance_nm if s.info is not None else None,
                               planning_nm=self.planning_sda_nm, confirmed=self.sda_confirmed),
            reply_errors=self.reply_errors, last_error=self.last_error,
            replies={kind: dict(ok=ok, failed=failed) for kind, (ok, failed) in sorted(self.replies.counts.items())},
            reply_log=self.replies.path)

    def _publish_status(self):
        self.status_pub.publish(String(data=json.dumps(self._status())))

    def _log_console_status(self):
        status = dict(self._status(), require_scenario_start=self.p["require_scenario_start"],
                      odom_timeout=self.p["odom_timeout"])
        self.get_logger().info(status_line(status, self.avoidance))

    def destroy_node(self):
        self._stop.set()
        with self._sock_lock:
            sock, self._sock = self._sock, None
        if sock is not None:
            try:
                sock.close()
            except OSError:
                pass
        self.replies.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CcsBridgeNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
