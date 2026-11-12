geometry_msgs/Pose2D pose
float64 desired_speed_mps
# 时间航渡：到达该点的时刻，相对决策受理任务那一刻的秒数；0 表示这个点不限定到达时间。
# 航路里只要有一个点大于 0 就按时间航渡执行：各点的 desired_speed_mps 不看（可填 0），航速由决策按时刻表算。
float64 arrival_time_s
