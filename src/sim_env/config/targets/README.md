# 避碰测试用目标船场景

供 `sim_env/target_vessels`（`ros2 launch sim_env target_vessels.launch.py scenario:=<文件>`）使用。坐标是本船地图坐标（= Gazebo 世界，米），`heading_deg` 东为 0、逆时针为正，`speed` 米/秒，`length`/`width`/`height` 米，`start_delay` 是触发后多少秒开始动。给了 `waypoints` 时按航点折线走，走完后 `end: continue` 沿最后方向继续、`end: stop` 停下。

这些场景都按同一个本船设置编排：`ocean` 世界，Otter 出生在 `(23, -10)`、艏向 0（`robot_x:=23.0 robot_y:=-10.0 robot_yaw:=0.0`），目标点 `(323, -10)`，航速 2 米/秒（16 节以下的默认巡航速度）。目标船在本船起步时触发，约 60 秒后与本船在 `x ≈ 140` 附近相遇。

| 文件 | 局面 | 本船应当 |
|---|---|---|
| `head_on.yaml` | 对遇（规则 14） | 右转，左舷对左舷通过 |
| `head_on_port_offset.yaml` | 对遇，对方略偏本船左舷 | 仍右转，不往左让 |
| `crossing_give_way.yaml` | 交叉，目标从右舷来（规则 15） | 让路：右转或减速，从对方船尾通过 |
| `crossing_stand_on.yaml` | 交叉，目标从左舷来、不让路（规则 17） | 先保向保速，紧迫危险时自行避让，不向左转 |
| `overtaking.yaml` | 本船追越慢船（规则 13） | 保持足够横距追越 |
| `overtaken.yaml` | 本船被快船追越、对方不让（规则 13、17） | 先保向保速，紧迫危险时让开 |
| `multi.yaml` | 对遇 + 右舷交叉两条目标 | 两条都按安全距离通过 |
| `clear.yaml` | 远距离横越，无碰撞危险 | 不机动 |
| `traffic.yaml` | 连续航行 1.2 公里（`own_goal` 为 (1223, -10)），先后遇到对遇、右舷交叉、左舷交叉、帆船、追越、偏置对遇、45 度交叉共 7 条目标 | 每次都按局面避让，全程不中断 |
