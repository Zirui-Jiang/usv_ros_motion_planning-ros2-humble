# 感知模块进程身份监控：观察输出发布端点，发布模块心跳以通知下游感知链是否重启；
# 另按决策请求的档位，在线切换代价地图的分辨率和窗口边长（航路用粗格大窗口，靠泊用细格小窗口）。
"""Identify restarts in the existing multi-process perception module and switch the costmap profile."""
import math
import time
import uuid

from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParametersAtomically
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from usv_navigation_interfaces.msg import ModuleHeartbeat
from usv_navigation.heartbeat import HEARTBEAT_PERIOD
from usv_navigation.node_runner import run_node


# 代价地图档位名：route 是启动时的航路配置，berth 是靠离泊用的细格配置。
PROFILES = ('route', 'berth')
# 改参数的服务调用超过该秒数没有回应就放弃这一次，下一拍重试。
PROFILE_CALL_TIMEOUT = 5.


# 发布者存在性决定 ready，端点身份变化切换 session；观测内容新鲜度由消费者另行检查。
class PerceptionMonitor(Node):
    def __init__(self):
        super().__init__('usv_perception')
        self.declare_parameter('watched_topics', ['odom', 'costmap_raw', 'map'])
        self.topics = [self.resolve_topic_name(topic) for topic in self.get_parameter('watched_topics').value]
        if not self.topics:
            raise ValueError('The perception module must monitor its output publishers')
        self.session = uuid.uuid4().hex
        self.sequence = 0
        self.ready = False
        self.publisher_identities = {}
        self.retired = {topic: set() for topic in self.topics}
        self.heartbeat_pub = self.create_publisher(ModuleHeartbeat, 'navigation/heartbeat', 10)
        self._setup_costmap_profiles()
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(HEARTBEAT_PERIOD, self._poll, clock=self.steady_clock)

    # 两个档位各是 [分辨率米, 窗口宽米, 窗口高米]，由感知 launch 从两份代价地图 YAML 里取出；分辨率不为正表示没有这个档位。
    # 代价地图启动时用的就是 route 档。只有两个档位都给出时才订阅档位请求。
    def _setup_costmap_profiles(self):
        """Declare the two costmap profiles and subscribe to the requested one.

        A profile only carries resolution, width and height: the launch file
        checks that the two costmap YAML files agree on everything else, so
        setting these three parameters equals starting with the other file.
        """
        self.declare_parameter('costmap_node', 'costmap')
        self.profiles = {}
        for name in PROFILES:
            self.declare_parameter(name + '_costmap', [0., 0., 0.])
            values = [float(value) for value in self.get_parameter(name + '_costmap').value]
            if len(values) != 3:
                raise ValueError(name + '_costmap must be [resolution, width, height]')
            if values[0] > 0:
                if min(values) <= 0 or not all(math.isfinite(value) for value in values):
                    raise ValueError(name + '_costmap needs a positive finite resolution, width and height')
                self.profiles[name] = tuple(values)
        self.applied_profile = self.requested_profile = 'route'
        self._profile_call = None
        self._profile_warned = set()
        self.profile_client = None
        if len(self.profiles) < len(PROFILES):
            return
        self.profile_client = self.create_client(
            SetParametersAtomically, self.get_parameter('costmap_node').value + '/set_parameters_atomically')
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, 'navigation/costmap_profile', self._on_profile, latched)

    # 决策发来想要的档位；未知名字忽略并告警一次。实际切换在 _apply_profile 里做，失败由心跳定时器重试。
    def _on_profile(self, message):
        name = message.data
        if name not in self.profiles:
            if name not in self._profile_warned:
                self._profile_warned.add(name)
                self.get_logger().warning(f'Unknown costmap profile requested: {name!r}')
            return
        self.requested_profile = name
        self._apply_profile()

    # 把请求的档位设到代价地图节点上：分辨率、宽、高三个参数一次原子设置，Nav2 收到后重建整张地图。
    def _apply_profile(self):
        if self.profile_client is None:
            return
        now = time.monotonic()
        if self._profile_call is not None:
            if now - self._profile_call[2] < PROFILE_CALL_TIMEOUT:
                return
            self.get_logger().warning('Costmap profile change got no reply; retrying')
            self._profile_call = None
        name = self.requested_profile
        if name == self.applied_profile:
            return
        if self.profiles[name] == self.profiles[self.applied_profile]:
            # 两个档位数值相同（例如直接用靠泊配置启动），无须改参数。
            self.applied_profile = name
            return
        if not self.profile_client.service_is_ready():
            return
        resolution, width, height = self.profiles[name]
        request = SetParametersAtomically.Request(parameters=[
            Parameter(name='resolution', value=ParameterValue(
                type=ParameterType.PARAMETER_DOUBLE, double_value=resolution)),
            # Nav2 把 width/height 声明为整数（米）。
            Parameter(name='width', value=ParameterValue(
                type=ParameterType.PARAMETER_INTEGER, integer_value=int(round(width)))),
            Parameter(name='height', value=ParameterValue(
                type=ParameterType.PARAMETER_INTEGER, integer_value=int(round(height))))])
        future = self.profile_client.call_async(request)
        self._profile_call = (name, future, now)
        future.add_done_callback(self._profile_applied)

    def _profile_applied(self, future):
        if self._profile_call is None or self._profile_call[1] is not future:
            return
        name = self._profile_call[0]
        self._profile_call = None
        try:
            result = future.result().result
        except Exception as error:
            self.get_logger().warning(f'Costmap profile {name} was not applied: {error}')
            return
        if not result.successful:
            self.get_logger().warning(f'Costmap profile {name} was rejected: {result.reason}')
            return
        self.applied_profile = name
        resolution, width, height = self.profiles[name]
        self.get_logger().info(
            f'Costmap profile {name}: resolution {resolution:g} m, window {width:g} x {height:g} m')

    # 短暂消失只撤销就绪状态；出现新的端点身份才生成新会话并重置序列号。
    def _poll(self):
        self._apply_profile()
        ready, restarted = True, False
        for topic in self.topics:
            current = {bytes(info.endpoint_gid) for info in self.get_publishers_info_by_topic(topic)}
            current -= self.retired[topic]
            ready = ready and bool(current)
            if not current:
                # A temporary disappearance pauses consumers but does not
                # erase the identity needed to recognize a returning process.
                continue
            previous = self.publisher_identities.get(topic)
            if previous is not None and current - previous:
                restarted = True
                self.retired[topic].update(previous - current)
            self.publisher_identities[topic] = current
        if restarted:
            self.session = uuid.uuid4().hex
            self.sequence = 0
            self.get_logger().info('Perception publisher restarted; a new navigation goal is required')
        self.ready = ready
        self.sequence += 1
        self.heartbeat_pub.publish(ModuleHeartbeat(
            module='perception', session=self.session, sequence=self.sequence, ready=ready,
            reason='' if ready else 'Waiting for perception output publishers'))


# 交给公共节点运行器处理感知监控节点的启动和退出。
def main(args=None):
    run_node(PerceptionMonitor, args)
