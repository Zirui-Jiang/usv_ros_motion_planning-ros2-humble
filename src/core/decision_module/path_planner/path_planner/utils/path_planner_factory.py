# 从同一配置入口构造八邻域栅格搜索器（A*、Dijkstra、GBFS）；未知名称在构造时拒绝。
"""Explicit factory for the eight-neighbour grid search."""

from ..graph_planner.astar_planner import AStarPathPlanner


def create_planner(config: dict | None = None):
    return AStarPathPlanner(config)


class PathPlannerFactory:
    create_planner = staticmethod(create_planner)
