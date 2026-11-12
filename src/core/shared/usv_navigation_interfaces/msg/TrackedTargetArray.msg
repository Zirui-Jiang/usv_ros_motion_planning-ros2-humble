# 某一时刻的完整目标快照：每条消息都列出当前全部目标，没列出的目标视为已不在视野内。
# header.frame_id 必须是本船的 map 坐标系（例如 otter/map），header.stamp 为测量时刻。
std_msgs/Header header
TrackedTarget[] targets
