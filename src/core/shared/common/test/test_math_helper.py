# 验证平移参考折线的拼接：入口点接到原折线上最近的点，再沿原折线到终点。
"""Translation polyline shared by the decision sweep check and the translation controller."""
import numpy as np
import pytest

from common.math_helper import translation_polyline


# 单点目标：入口到目标的一条直线。
def test_single_target_gives_a_straight_leg():
    assert translation_polyline((1., 2.), [(1., 8.)]).tolist() == [[1., 2.], [1., 8.]]


# 入口在首段起点之前（船还没到泊前点）：先到泊前点，再沿原折线走。
def test_entry_short_of_the_path_joins_at_its_first_point():
    result = translation_polyline((66., -2.), [(65., -.75), (65., 8.25)])
    assert result.tolist() == [[66., -2.], [65., -.75], [65., 8.25]]


# 入口在首段旁边（船已经走了一段）：接到首段上的垂足，不退回首段起点。
def test_entry_beside_a_leg_joins_at_the_closest_point():
    result = translation_polyline((65.4, 4.), [(65., -.75), (65., 8.25)])
    assert result.tolist() == [[65.4, 4.], [65., 4.], [65., 8.25]]


# 多段折线：接到最近的那一段，之前的顶点全部略过。
def test_entry_near_a_later_leg_skips_earlier_vertices():
    result = translation_polyline((4., 1.), [(0., 0.), (5., 0.), (5., 5.)])
    assert result.tolist() == [[4., 1.], [4., 0.], [5., 0.], [5., 5.]]
    late = translation_polyline((5.5, 3.), [(0., 0.), (5., 0.), (5., 5.)])
    assert late.tolist() == [[5.5, 3.], [5., 3.], [5., 5.]]


# 相邻重合点合并：入口恰在折线上时不留零长度段，恰在终点时只剩一个点；重复顶点不产生零长度段。
def test_coincident_points_are_merged():
    assert translation_polyline((65., 2.), [(65., -.75), (65., 8.25)]).tolist() == [[65., 2.], [65., 8.25]]
    assert translation_polyline((65., 8.25), [(65., -.75), (65., 8.25)]).tolist() == [[65., 8.25]]
    assert translation_polyline((0., 0.), [(0., 0.)]).tolist() == [[0., 0.]]
    repeated = translation_polyline((0., 1.), [(0., 0.), (0., 0.), (3., 0.)])
    assert np.all(np.linalg.norm(np.diff(repeated, axis=0), axis=1) > 1e-6)
    assert repeated[-1].tolist() == [3., 0.]


@pytest.mark.parametrize("entry, path", [
    ((0., 0.), []), ((0., 0.), [(1., 2., 3.)]), ((0.,), [(1., 2.)]),
    ((float("nan"), 0.), [(1., 2.)]), ((0., 0.), [(1., float("inf"))]),
])
def test_invalid_input_is_rejected(entry, path):
    with pytest.raises(ValueError):
        translation_polyline(entry, path)
