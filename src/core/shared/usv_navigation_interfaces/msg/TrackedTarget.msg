# 一个被跟踪的目标（他船、漂浮物等）在所属数组 header 坐标系下的状态，供决策做动态避碰。
# 位置米、速度米/秒（对地、同一坐标系），测量时刻取数组 header.stamp。
# 编号在同一来源内跨帧稳定；会遇局面按编号记忆，编号变化会被当成新目标。
string id
# 来源说明，例如 sim_truth、ladds_0141、lidar。
string source
float64 x
float64 y
float64 vx
float64 vy
# 外接圆半径，米；只知道船长船宽时取半对角线。未知时应给保守值。
float64 radius
# 船长、船宽，米；不知道时为 0。
float64 length
float64 width
# 船舶类别（规则 18）：空串或 power 为一般机动船；not_under_command、restricted、constrained、fishing、sailing
# 是本船应给它让路的船；anchored、aground 按静止物处理。
string category
# 艏向（所属数组 header 坐标系下的 ROS yaw，弧度）；heading_known 为 false 时 heading 无意义。目标跟踪用它确定静止目标的船头方向。
float64 heading
bool heading_known
