# usv_battery：实船电量监控与低电量返航

Jetson（Orin NX）由 3 串三元锂电池（标称 10.8 V、充满 12.6 V）直接供电。板载 INA3221 的 VDD_IN 通道（`/sys/bus/i2c/drivers/ina3221/1-0040/hwmon/hwmon*/in1_input`，单位毫伏）测的就是电池电压。读它要 root 权限，导航容器里是 root。推进器用另一块电池，这里看不到。

## 做什么

- **读电压**：每秒读一次电压，取 10 秒平均，按三元锂单节电压表折算剩余电量（见 `soc.py`）。这张表是轻载静置电压，Jetson 只用 0.5–1 A，偏差不大。带载时读数偏低，返航会偏早，这个方向是安全的。
- **低电量告警**：电量 ≤ 30% 时，每分钟告警一次。
- **自动返航**：电量 ≤ 20% 时，自动返回起航点（见 `return_home.py`）。有任务在跑时先调 `cancel_navigation`，再用 `navigation/navigate_to` 把起航点作为目标下发，航速用 `return_speed`（决策的 `navigation.speed_cap` 还会再压一次）。一旦触发就锁住，电压回升也不撤。各种情况的处理：
  - 正在 0332 刹停：等刹停结束再返航，因为刹停不能被取消。
  - 返航途中前端发了新任务、人工取消，或者发了 0332 刹停：让给操作员，不再自动返航，只继续告警。
  - 航控或感知重启、时钟回拨等打断了返航：自动重新下发。
  - 触发时船已在起航点 5 m 以内：不返航。
- **起航点**：取节点启动后第一个任务开始时的船位。启动时已经在跑的任务不算。
  - 起航点保存到 `home_file`，算法在水上重启后能找回。保存超过 `home_keep_hours`（6 小时）的，当作上一次出航的，不再使用。
  - 换了下水地点、又在 6 小时以内重启时，用 `battery/set_home` 把当前船位设为起航点：

    ```bash
    ros2 service call /otter/battery/set_home std_srvs/srv/Trigger '{}'
    ```

  - 也可以用参数 `home_x`/`home_y`（地图坐标，米）固定一个点。
- **状态话题**：状态每秒发在 `battery/status`，是 JSON，字段有 voltage、average、current、percent、return_state、reason、home、distance_home：

  ```bash
  ros2 topic echo /otter/battery/status
  ```

## 局限

- 只按电压估电量，不做库仑计数。电池老化或低温时，同样的电压对应的电量会变。
- 返航只是开回起航点，路上照常避障。不会估算剩下的电够不够开回去，阈值要按最远离岸距离留余量。
- 看不到推进器电池。推进器电池没电了，这里不会知道。
- 现有协议里我没找到电量字段，前端看不到电量，只能看日志或 `battery/status`。
