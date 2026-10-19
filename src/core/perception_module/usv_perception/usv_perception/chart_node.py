# 已知地图节点：读入地图文件（map_server YAML 或地图坐标的 GeoJSON），以锁存方式发布一次不可通行栅格。
"""Publish a known map (chart) as a latched OccupancyGrid in the vessel's map frame.

The map feeds two consumers (远距离规划第二阶段): the fine costmap's
``chart_layer`` (a Nav2 StaticLayer) and the decision node's coarse guide grid.
Cells are 100 (no-go), 0 (free) or -1 (unknown, raster maps only).
"""
import array
import sys

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from perception.chart import load_chart


# 地图坐标系随命名空间（<命名空间>/map），与代价地图、决策一致；不做经纬度换算。
class ChartNode(Node):
    def __init__(self):
        super().__init__('chart')
        self.declare_parameter('map_file', '')
        self.declare_parameter('resolution', 1.0)
        path = self.get_parameter('map_file').value
        if not path:
            raise ValueError('map_file must name a map_server YAML or a map-frame GeoJSON file')
        prefix = self.get_namespace().strip('/')
        self.frame = (prefix + '/' if prefix else '') + 'map'
        chart, ignored = load_chart(path, coordinates='map', resolution=float(self.get_parameter('resolution').value))
        message = OccupancyGrid()
        message.header.frame_id = self.frame
        message.header.stamp = self.get_clock().now().to_msg()
        message.info.map_load_time = message.header.stamp
        message.info.resolution = float(chart.resolution)
        message.info.width, message.info.height = chart.width, chart.height
        message.info.origin.position.x, message.info.origin.position.y = chart.origin_x, chart.origin_y
        message.info.origin.orientation.w = 1.0
        message.data = array.array('b', chart.data.tobytes())
        self.publisher = self.create_publisher(
            OccupancyGrid, 'chart/obstacle_grid',
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.publisher.publish(message)
        no_go = int((chart.data == 100).sum())
        self.get_logger().info(
            f'Known map {path}: {chart.width}x{chart.height} at {chart.resolution:g} m, origin '
            f'({chart.origin_x:g}, {chart.origin_y:g}) in {self.frame}, {no_go} no-go cells'
            + (f'; ignored GeoJSON geometries: {sorted(set(ignored))}' if ignored else ''))


def main(args=None):
    rclpy.init(args=args)
    try:
        node = ChartNode()
    except (OSError, ValueError) as error:
        print(f'[chart] {error}', file=sys.stderr)
        rclpy.shutdown()
        sys.exit(1)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
