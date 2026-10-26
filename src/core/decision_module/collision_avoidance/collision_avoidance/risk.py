# 概率风险与目标风险等级：两船中心距离按预测协方差在视线方向上的投影近似为正态分布，算出侵入安全域、进入碰撞净距的
# 概率与侵入程度的期望；再按原航线的这些概率给每条目标定风险等级，升级立即生效、降级带迟滞（报告 4.7.2 (2)(3) RiskProfile）。
"""Probabilistic clearance terms and the per-target risk profile.

The centre distance ``D`` between the own vessel and a predicted target mode
is approximated as normal with mean ``d`` (distance to the mode mean) and
standard deviation ``sigma`` (the target position covariance projected on the
line of sight), a first-order approximation. With ``sigma == 0`` every
function reduces exactly to its deterministic counterpart. Probabilities
below about 3e-5 (more than four standard deviations away) are returned as
zero so that far-away targets cost exactly nothing.
"""
from dataclasses import dataclass, replace
import math

import numpy as np

_TAIL = 4.0
_SQRT2 = math.sqrt(2.0)
_INV_SQRT_2PI = 1.0 / math.sqrt(2.0 * math.pi)

# 风险等级，从低到高。
SAFE, CAUTION, WARNING, DANGER, EMERGENCY = "SAFE", "CAUTION", "WARNING", "DANGER", "EMERGENCY"
LEVELS = (SAFE, CAUTION, WARNING, DANGER, EMERGENCY)


# 误差函数（Abramowitz–Stegun 7.1.26，绝对误差小于 1.5e-7），numpy 向量化，不依赖 scipy。
def _erf(value):
    sign = np.sign(value)
    a = np.abs(value)
    t = 1.0 / (1.0 + 0.3275911 * a)
    poly = t * (0.254829592 + t * (-0.284496736 + t * (1.421413741 + t * (-1.453152027 + t * 1.061405429))))
    return sign * (1.0 - poly * np.exp(-a * a))


# 标准正态分布函数。
def normal_cdf(z):
    return 0.5 * (1.0 + _erf(np.asarray(z, dtype=float) / _SQRT2))


# P(D < limit)，D ~ N(distance, sigma²)；sigma 为 0 时是 distance < limit。
def exceed_probability(distance, sigma, limit):
    distance, sigma = np.asarray(distance, dtype=float), np.asarray(sigma, dtype=float)
    with np.errstate(divide="ignore", invalid="ignore"):
        z = np.where(sigma > 0.0, (limit - distance) / np.where(sigma > 0.0, sigma, 1.0), 0.0)
    probability = np.where(z > -_TAIL, normal_cdf(z), 0.0)
    return np.where(sigma > 0.0, probability, (distance < limit).astype(float))


# E[(c − D)+]，D ~ N(distance, sigma²)：(c − d)Φ(z) + σφ(z)，z = (c − d)/σ；sigma 为 0 时是 max(c − d, 0)。
def _shortfall(distance, sigma, limit):
    positive = sigma > 0.0
    safe_sigma = np.where(positive, sigma, 1.0)
    # 距离为 inf（本船到终点之后的时刻）时 z 为 -inf，算式里会出现 inf×0，结果由下一行置 0。
    with np.errstate(invalid="ignore"):
        z = (limit - distance) / safe_sigma
        value = (limit - distance) * normal_cdf(z) + safe_sigma * _INV_SQRT_2PI * np.exp(-0.5 * z * z)
    value = np.where(z > -_TAIL, value, 0.0)
    return np.where(positive, value, np.maximum(limit - distance, 0.0))


# 侵入程度的期望 E[clip((safe − D)/(safe − hard), 0, 1)]：期望净距处为 0、碰撞净距处为 1 的斜坡，sigma 为 0 时即确定值。
def ramp_expectation(distance, sigma, safe, hard):
    distance, sigma = np.asarray(distance, dtype=float), np.asarray(sigma, dtype=float)
    span = np.maximum(np.asarray(safe, dtype=float) - hard, 1e-9)
    value = (_shortfall(distance, sigma, safe) - _shortfall(distance, sigma, hard)) / span
    return np.clip(value, 0.0, 1.0)


# 正态分布的 Φ(z) 与 φ(z)：只在 |z| < 4 的元素上计算，z ≥ 4 时 Φ 取 1、z ≤ -4 时取 0，φ 都取 0。
def _normal_parts(z):
    cdf = (z >= _TAIL).astype(float)
    pdf = np.zeros_like(z)
    near = np.abs(z) < _TAIL
    if near.any():
        value = z[near]
        cdf[near] = 0.5 * (1.0 + _erf(value / _SQRT2))
        pdf[near] = _INV_SQRT_2PI * np.exp(-0.5 * value * value)
    return cdf, pdf


# 一次算出间距 D ~ N(distance, sigma²)（sigma > 0）的四个量：侵入程度期望 E[clip((safe − D)/(safe − hard), 0, 1)]、
# P(D < hard)、P(D < required)、P(D < safe)。与 ramp_expectation、exceed_probability 的结果相同，只是共用中间量、
# 只在界限附近计算正态分布函数。distance 可以为 inf（本船到终点之后）。
def clearance_terms(distance, sigma, safe, hard, required):
    def parts(limit):
        with np.errstate(invalid="ignore", divide="ignore"):
            z = np.where(np.isfinite(distance), (limit - distance) / sigma, -np.inf)
        cdf, pdf = _normal_parts(z)
        with np.errstate(invalid="ignore"):
            shortfall = np.where(cdf > 0.0, (limit - distance) * cdf, 0.0) + sigma * pdf
        return cdf, shortfall

    p_safe, short_safe = parts(safe)
    p_hard, short_hard = parts(hard)
    p_required, _ = parts(required)
    span = np.maximum(safe - hard, 1e-9)
    violation = np.clip((short_safe - short_hard) / span, 0.0, 1.0)
    return violation, p_hard, p_required, p_safe


# 一条目标的风险等级记录：当前等级、进入时刻，以及待降到的等级和它开始的时刻（迟滞）。
@dataclass(frozen=True)
class RiskState:
    target_id: str
    level: str
    since: float
    pending: str = ""
    pending_since: float = 0.0
    last_seen: float = 0.0

    def as_dict(self):
        return dict(id=self.target_id, level=self.level, since=self.since)


# 由原航线的概率算出的等级（不含迟滞）。p_domain 为侵入动态安全域的最大概率，p_collision 为进入碰撞净距的最大概率，
# collision_time 为后者首次达到 danger 门限的预测时刻（秒，没有为 inf）。
def raw_level(p_domain, p_collision, collision_time, config):
    if p_collision >= config.risk_danger_probability:
        return EMERGENCY if collision_time <= config.risk_emergency_time else DANGER
    if p_domain >= config.risk_warning_probability:
        return WARNING
    if p_domain >= config.risk_caution_probability:
        return CAUTION
    return SAFE


# 更新风险等级：升级立即生效；降级须新等级持续 risk_hold_time 秒；目标消失超过 forget_time 秒删除。
# levels: {目标编号: 本拍原始等级}。返回按编号排序的 RiskState 元组。
def update_risks(previous, levels, now, config):
    result = {}
    rank = {level: i for i, level in enumerate(LEVELS)}
    for state in previous:
        if state.target_id not in levels:
            if now - state.last_seen <= config.forget_time:
                result[state.target_id] = state
    for target_id, level in levels.items():
        state = next((s for s in previous if s.target_id == target_id), None)
        if state is None or rank[level] > rank[state.level]:
            result[target_id] = RiskState(target_id, level, now, last_seen=now)
        elif rank[level] == rank[state.level]:
            result[target_id] = replace(state, pending="", pending_since=0.0, last_seen=now)
        else:
            pending_since = state.pending_since if state.pending == level else now
            if now - pending_since >= config.risk_hold_time:
                result[target_id] = RiskState(target_id, level, now, last_seen=now)
            else:
                result[target_id] = replace(state, pending=level, pending_since=pending_since, last_seen=now)
    return tuple(result[key] for key in sorted(result))
