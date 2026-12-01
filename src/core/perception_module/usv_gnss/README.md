# usv_gnss：实船双天线 GNSS 定位

把实验室实船上双天线 GNSS 接收机的串口输出换成导航用的 `odom` 和 TF。它在实船上取代仿真里的 `fake_localization`。

## 数据流

```
接收机 ──USB 串口 115200 8N1──> gnss_odometry ──> odom（nav_msgs/Odometry，<ns>/odom → <ns>/base_link）
  $GNRMC 位置、对地速度、航迹向               ├──> TF <ns>/map → <ns>/odom（静态单位变换）、<ns>/odom → <ns>/base_link
  $GPTRA 双天线艏向、俯仰、横滚、解状态       └──> gnss/status（String，JSON，1 Hz）
```

坐标系、话题和 `fake_localization` 完全相同。感知、决策、航控不用改。

## 换算

- **位置**：RMC 经纬度用 `common.geodesy.GeoReference` 换到地图 ENU（x 向东、y 向北，单位米）。LaDDS 桥用的也是这套换算。
  - 没设原点时，第一个有效定位就是原点。
  - 主天线不在船体原点上时，用 `antenna_x/antenna_y` 扣除杆臂。
- **艏向**：船艏向 = GPTRA 艏向 + `heading_offset_deg`，再换成 ROS yaw（东向起算、逆时针为正）。
- **速度**：RMC 对地速度和航迹向按当前艏向投到船体系，得到 u（向前）和 v（向左）。
  - 横漂会体现在 v 上。
  - 对地速度低于 0.05 米/秒或没有航迹向时按静止处理。
- **角速度 r**：相邻两条 GPTRA 的艏向差分。间隔超过 2 秒记 0。
- **姿态**：只用艏向，俯仰和横滚不进 odom（与 0411 输入一致）。

## 发布频率与外推

接收机现在只按 1 Hz 输出，而决策和航控把超过 `navigation.state_timeout`（0.5 秒）的状态当作丢失。所以本节点按 `publish_rate`（默认 10 Hz）定时发布：

- 两次测量之间，位置按匀速外推，艏向按匀角速度外推，时间戳取发布时刻。
- 定位或艏向超过 `max_age`（默认 1.5 秒）没有更新，就停发 odom，导航按状态丢失停船。

1 Hz 外推只是兜底，转向时控制效果有限。建议把接收机的 RMC 和 TRA 输出提到 5–10 Hz（命令因型号而异），提频后外推量自然变小，本节点不用改。

## 不发 odom 的情况

下面任何一种情况都停发 odom，导航随之停船。原因写在 `gnss/status` 的 `reason` 字段，并打一条日志：

- RMC 无效：status 不是 A，或模式为 N（无效）、E（推算）、M、S。
- GPTRA 解状态不在 `heading_qualities` 里。默认只接受 4（固定解）。
- 定位或艏向超过 `max_age`。
- 串口打不开或读出错。会按 `reconnect_period` 自动重试。

## 启动

```bash
ros2 launch usv_gnss gnss.launch.py robot_namespace:=otter gnss_params:=/path/to/gnss.yaml
ros2 topic echo /otter/gnss/status
ros2 topic hz /otter/odom
```

在 Docker 中运行时，要把宿主的 `/dev/serial/by-id/usb-Prolific_Technology_Inc._USB-Serial_Controller_DXAZb144J08-if00-port0` 映射成容器里的 `port`（默认 `/dev/ttyUSB0`）。用 by-id 路径，插拔后 ttyUSB 编号变了也不受影响。串口直接用 termios 读，不依赖 pyserial。

## 待实船确认

- **两天线怎么装、`heading_offset_deg` 填多少**：GPTRA 艏向是主天线指向从天线的方向。
  - 前后装、从天线在前：0。
  - 左右装、从天线在右舷：-90；在左舷：90。
  - 首次下水要用罗经或岸上已知方向核对。
- **主天线相对船体原点的位置**：填 `antenna_x`（向前）、`antenna_y`（向左），单位米。
- **接收机型号和解状态取值**：目前按常见约定，0 无效、1 单点、2 差分、4 固定、5 浮点。
- **地图原点**：与 LaDDS 桥联用时，必须和桥配置里的 `origin_latitude/origin_longitude` 相同。只在本地发目标点时可以不填。
- **接收机输出频率**：见上文。
