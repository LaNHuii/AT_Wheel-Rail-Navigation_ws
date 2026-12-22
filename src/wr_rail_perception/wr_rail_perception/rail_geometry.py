"""基于双平行直线几何先验的轨道入口检测。

输入是 base_link 坐标系下的 XYZ 点。流程为 ROI 裁剪、地面高度估计、
RANSAC 直线提取、双轨间距约束和通行走廊判断。
调车参数位于 config/rail_perception.yaml；实车应重点标定 ROI、高度带、
line_distance_threshold、expected_spacing 和 minimum_line_points。
"""

from dataclasses import dataclass, field
import math

import numpy as np


@dataclass
class RailGeometryConfig:
    roi_min_x: float = 0.15
    roi_max_x: float = 4.0
    roi_half_width: float = 1.2
    roi_min_z: float = -0.45
    roi_max_z: float = 0.10
    ground_bin_size: float = 0.01
    rail_min_height: float = 0.015
    rail_max_height: float = 0.085
    line_distance_threshold: float = 0.025
    minimum_line_points: int = 35
    ransac_iterations: int = 120
    maximum_heading: float = math.radians(35.0)
    maximum_parallel_error: float = math.radians(7.0)
    expected_spacing: float = 0.60
    spacing_tolerance: float = 0.08
    minimum_visible_length: float = 0.80
    obstacle_min_height: float = 0.10
    obstacle_corridor_margin: float = 0.10
    obstacle_lookahead: float = 2.0
    minimum_obstacle_points: int = 5
    # Set a signed lateral prior only when the intended entrance is known.
    use_entry_prior: int = 0
    expected_lateral: float = 0.0
    entry_prior_tolerance: float = 0.20
    pipe_radius: float = 0.0  # 仅已知尺寸的温室模型开启圆管精拟合


@dataclass
class LineModel:
    point: np.ndarray
    direction: np.ndarray
    inlier_count: int
    length: float
    residual: float
    first_point: np.ndarray


@dataclass
class RailGeometryResult:
    detected: bool
    entry_x: float = 0.0
    entry_y: float = 0.0
    heading: float = 0.0
    spacing: float = 0.0
    visible_length: float = 0.0
    confidence: float = 0.0
    blocked: bool = False
    ground_z: float = 0.0
    reason: str = ''
    lateral_error: float = 0.0
    candidate_points: np.ndarray = field(
        default_factory=lambda: np.empty((0, 3), dtype=np.float64))
    obstacle_points: np.ndarray = field(
        default_factory=lambda: np.empty((0, 3), dtype=np.float64))


def _estimate_ground_z(z_values, bin_size):
    """用低高度主峰估计局部地面高度。"""
    if z_values.size < 10:
        return None
    lower = float(np.percentile(z_values, 2.0))
    upper = float(np.percentile(z_values, 80.0))
    if upper <= lower:
        return float(np.median(z_values))
    bins = max(2, int(math.ceil((upper - lower) / bin_size)))
    histogram, edges = np.histogram(z_values, bins=bins, range=(lower, upper))
    index = int(np.argmax(histogram))
    return float(0.5 * (edges[index] + edges[index + 1]))


def _refine_line(points):
    centre = np.mean(points, axis=0)
    covariance = np.cov((points - centre).T)
    values, vectors = np.linalg.eigh(covariance)
    direction = vectors[:, int(np.argmax(values))]
    if direction[0] < 0.0:
        direction = -direction
    projection = (points - centre) @ direction
    first = centre + float(np.min(projection)) * direction
    residual = np.abs(
        (points[:, 0] - centre[0]) * direction[1]
        - (points[:, 1] - centre[1]) * direction[0])
    return LineModel(
        point=centre,
        direction=direction,
        inlier_count=int(points.shape[0]),
        length=float(np.ptp(projection)),
        residual=float(np.mean(residual)),
        first_point=first,
    )


def _extract_lines(points, config):
    """使用固定随机种子的 RANSAC 逐条提取候选轨道线。"""
    remaining = np.asarray(points, dtype=np.float64)
    lines = []
    rng = np.random.default_rng(7)
    for _ in range(6):
        if remaining.shape[0] < config.minimum_line_points:
            break
        best_mask = None
        best_score = (-1, -1.0)
        for _ in range(config.ransac_iterations):
            indices = rng.choice(remaining.shape[0], size=2, replace=False)
            delta = remaining[indices[1]] - remaining[indices[0]]
            norm = float(np.linalg.norm(delta))
            if norm < 0.10:
                continue
            direction = delta / norm
            if direction[0] < 0.0:
                direction = -direction
            if abs(math.atan2(direction[1], direction[0])) > config.maximum_heading:
                continue
            offset = remaining - remaining[indices[0]]
            distance = np.abs(offset[:, 0] * direction[1] - offset[:, 1] * direction[0])
            mask = distance <= config.line_distance_threshold
            count = int(np.count_nonzero(mask))
            if count < config.minimum_line_points:
                continue
            projected = offset[mask] @ direction
            length = float(np.ptp(projected))
            score = (count, length)
            if score > best_score:
                best_score = score
                best_mask = mask
        if best_mask is None:
            break
        model = _refine_line(remaining[best_mask])
        if model.length >= config.minimum_visible_length:
            lines.append(model)
        remaining = remaining[~best_mask]
    return lines


def _ground_plane(xyz):
    """按纵向分段初始化地面，排除上坡期间不同距离处的高度差。"""
    x, y, z = xyz.T
    seeds = []
    for start in np.arange(.65, 3.85, .25):
        mask = (x >= start) & (x < start+.25)
        if mask.sum() >= 12:
            seeds.append((np.median(x[mask]), np.percentile(z[mask], 30.)))
    if len(seeds) < 5:
        return None
    slope, intercept = np.polyfit(*np.asarray(seeds).T, 1)
    design = np.column_stack((x, y, np.ones_like(x)))
    ground = slope*x + intercept
    for tolerance in (.012, .005, .004):
        mask = np.abs(z-ground) < tolerance
        if mask.sum() < 60 or np.ptp(x[mask]) < 1.2 or np.ptp(y[mask]) < .45:
            return None
        coeff, _, rank, _ = np.linalg.lstsq(design[mask], z[mask], rcond=None)
        if rank != 3 or np.linalg.norm(coeff[:2]) > .12:
            return None
        ground = design @ coeff
    return ground


def _pipe_axes(points, cfg, entry, ground, lateral, heading):
    """在直轨段联合拟合双圆管。地面高度和车体俯仰作为干扰量一起估计。"""
    radius = cfg.pipe_radius
    x, y, z = points.T
    c, s = math.cos(heading), math.sin(heading)
    u = x*c + y*s
    v = y*c - x*s - lateral
    side = np.sign(v) * (cfg.expected_spacing / 2.)
    # 可见起点可能落在坡道中部，额外跳过 70 cm 引坡，排除支架。
    use = ((u > entry @ np.array([c, s]) + .73)
           & (np.abs(v-side) < 2*radius) & (z > ground + .025))
    x, y, z, side = x[use], y[use], z[use], side[use]
    if len(x) < 16:
        return None
    offset, angle, height, pitch = lateral, heading, ground+.05, 0.
    for _ in range(9):
        c, s = math.cos(angle), math.sin(angle)
        u = x*c + y*s
        h = y*c - x*s - offset - side
        dz = z-height-pitch*(u-2.)
        norm = np.maximum(np.hypot(h, dz), 1.e-8)
        residual = norm-radius
        a, b = h/norm, dz/norm
        jac = np.column_stack((a, u*a+pitch*(y*c-x*s)*b, b, (u-2.)*b))
        weight = 1./np.hypot(1., residual/.002)
        delta, _, rank, sv = np.linalg.lstsq(
            jac*weight[:, None], residual*weight, rcond=None)
        if rank < 4 or sv[0] > 100*sv[-1]:
            return None
        offset += delta[0]
        angle += delta[1]
        height += delta[2]
        pitch += delta[3]
        if max(abs(delta)) < 1.e-7:
            break
    if (abs(offset-lateral) > .035 or abs(angle-heading) > .025
            or abs(angle) > cfg.maximum_heading or abs(pitch) > .12
            or np.median(np.abs(residual)) > .0025):
        return None
    for mask in (side > 0, side < 0):
        good = mask & (np.abs(residual) < .004)
        if good.sum() < 8 or np.ptp(u[good]) < .45:
            return None
    return float(offset), float(angle)


def detect_rail_geometry(points, config=None):
    """检测双轨入口位姿、几何置信度与轨内障碍状态。"""
    cfg = config or RailGeometryConfig()
    # ROI 以车体前方为 x 正方向。修改雷达安装角后，应先校验 TF，
    # 再在 rail_perception.yaml 调节 roi_min/max_x、roi_half_width 和 z 范围。
    xyz = np.asarray(points, dtype=np.float64).reshape((-1, 3))
    finite = np.isfinite(xyz).all(axis=1)
    roi = (
        (xyz[:, 0] >= cfg.roi_min_x) & (xyz[:, 0] <= cfg.roi_max_x)
        & (np.abs(xyz[:, 1]) <= cfg.roi_half_width)
        & (xyz[:, 2] >= cfg.roi_min_z) & (xyz[:, 2] <= cfg.roi_max_z)
    )
    xyz = xyz[finite & roi]
    if xyz.shape[0] < 2 * cfg.minimum_line_points:
        return RailGeometryResult(False, reason='insufficient ROI points')
    ground_z = _estimate_ground_z(xyz[:, 2], cfg.ground_bin_size)
    if ground_z is None:
        return RailGeometryResult(False, reason='ground height unavailable')
    ground = _ground_plane(xyz) if cfg.pipe_radius > 0. else ground_z
    if ground is None:
        return RailGeometryResult(False, reason='insufficient ground plane support')
    height = xyz[:, 2] - ground
    rail_band = (height >= cfg.rail_min_height) & (height <= cfg.rail_max_height)
    candidate_points = xyz[rail_band]
    candidates = candidate_points[:, :2]
    if candidates.shape[0] < 2 * cfg.minimum_line_points:
        return RailGeometryResult(
            False, ground_z=ground_z, reason='insufficient rail-height points',
            candidate_points=candidate_points)
    # RANSAC 只生成候选线，后续还必须通过平行度、间距和可见长度约束。
    lines = _extract_lines(candidates, cfg)
    pairs = []
    for left_index in range(len(lines)):
        for right_index in range(left_index + 1, len(lines)):
            first = lines[left_index]
            second = lines[right_index]
            dot = float(np.clip(np.dot(first.direction, second.direction), -1.0, 1.0))
            parallel_error = math.acos(abs(dot))
            if parallel_error > cfg.maximum_parallel_error:
                continue
            second_direction = second.direction if dot >= 0.0 else -second.direction
            direction = first.direction + second_direction
            direction /= np.linalg.norm(direction)
            normal = np.array([-direction[1], direction[0]])
            spacing = abs(float(np.dot(second.point - first.point, normal)))
            spacing_error = abs(spacing - cfg.expected_spacing)
            if spacing_error > cfg.spacing_tolerance:
                continue
            starts = [float(line.first_point @ direction) for line in (first, second)]
            ends = [start + line.length * float(line.direction @ direction)
                    for start, line in zip(starts, (first, second))]
            visible = min(ends) - max(starts)
            if visible < cfg.minimum_visible_length:
                continue
            offset = float(0.5 * (first.point + second.point) @ normal)
            if cfg.use_entry_prior and not abs(offset - cfg.expected_lateral) <= cfg.entry_prior_tolerance:
                continue
            pairs.append((first, second, direction, spacing, visible, parallel_error))
    if len(pairs) > 1:
        return RailGeometryResult(
            False, ground_z=ground_z, reason='ambiguous parallel rail pairs',
            candidate_points=candidate_points)
    if not pairs:
        return RailGeometryResult(
            False, ground_z=ground_z, reason='no valid parallel rail pair',
            candidate_points=candidate_points)
    first, second, direction, spacing, visible, parallel_error = pairs[0]
    entry = 0.5 * (first.first_point + second.first_point)
    heading = math.atan2(float(direction[1]), float(direction[0]))
    normal = np.array([-direction[1], direction[0]])
    centre_point = 0.5 * (first.point + second.point)
    # 横向误差定义为车体原点到双轨中心线的有符号垂直距离。
    # 正值表示中心线位于 base_link 左侧，负值表示位于右侧。
    lateral_error = float(np.dot(centre_point, normal))
    if cfg.pipe_radius > 0.:
        level = candidate_points.copy()
        level[:, 2] = height[rail_band]
        refined = _pipe_axes(level, cfg, entry, 0., lateral_error, heading)
        if refined is None:
            return RailGeometryResult(False, ground_z=ground_z, reason='unreliable pipe fit',
                                      candidate_points=candidate_points)
        lateral_error, heading = refined
        direction = np.array([math.cos(heading), math.sin(heading)])
        normal = np.array([-direction[1], direction[0]])
        entry = (entry @ direction) * direction + lateral_error * normal
    spacing_score = 1.0 - abs(spacing - cfg.expected_spacing) / cfg.spacing_tolerance
    parallel_score = 1.0 - parallel_error / cfg.maximum_parallel_error
    length_score = min(1.0, visible / 2.0)
    confidence = float(np.clip(
        0.45 * spacing_score + 0.30 * parallel_score + 0.25 * length_score,
        0.0, 1.0))
    along = (xyz[:, :2] - entry) @ direction
    across = np.abs((xyz[:, :2] - entry) @ normal)
    obstacle_height = height
    # 通行性判断使用双轨中心走廊。obstacle_lookahead、高度和点数阈值
    # 在 rail_perception.yaml 调节；阈值偏小更保守，但更容易误停。
    obstacle = (
        (along >= 0.0) & (along <= cfg.obstacle_lookahead)
        & (across <= 0.5 * spacing + cfg.obstacle_corridor_margin)
        & (obstacle_height >= cfg.obstacle_min_height)
    )
    blocked = int(np.count_nonzero(obstacle)) >= cfg.minimum_obstacle_points
    obstacle_points = xyz[obstacle]
    return RailGeometryResult(
        True,
        entry_x=float(entry[0]),
        entry_y=float(entry[1]),
        heading=heading,
        spacing=spacing,
        visible_length=visible,
        confidence=confidence,
        blocked=blocked,
        ground_z=ground_z,
        reason='parallel rail pair detected',
        lateral_error=lateral_error,
        candidate_points=candidate_points,
        obstacle_points=obstacle_points,
    )


class EntranceConfirmation:
    """Require three consistent clear observations. Blockage is never delayed."""
    def __init__(self):
        self.last_ns = 0
        self.reset()

    def reset(self):
        self.reference = None
        self.count = 0

    def accept(self, result, stamp_ns):
        if stamp_ns <= self.last_ns:
            self.reset()
            return False
        dt = stamp_ns - self.last_ns
        self.last_ns = stamp_ns
        obs = (result.lateral_error, result.heading, result.spacing)
        if not result.detected or result.blocked or not all(math.isfinite(x) for x in obs):
            self.reset()
            return False
        if (self.reference is None or dt > 250000000 or
                any(abs(x-y)>tol for x,y,tol in zip(obs,self.reference,(.08,.08,.06)))):
            self.reset()
        self.reference = obs
        self.count = min(3, self.count+1)
        return self.count == 3


class MotionWindow:
    """Three base-frame clouds transformed via time-matched odom poses."""
    def __init__(self):
        self.frames = []

    def push(self, stamp, points, rotation, translation):
        if (stamp <= 0 or not np.isfinite(translation).all() or
                not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6)
                or np.linalg.det(rotation) < 0):
            self.frames.clear()
            raise ValueError('invalid odometry transform')
        if self.frames:
            prev, _, r, t = self.frames[-1]
            if (not 0 < stamp-prev <= 150000000 or np.linalg.norm(translation-t) > .12
                    or np.trace(rotation.T @ r) < 1+2*math.cos(.15)):
                self.frames.clear()
        self.frames.append((stamp, points, rotation, translation))
        self.frames = self.frames[-3:]
        if len(self.frames)<3 or stamp-self.frames[0][0]>250000000:
            return None
        return np.vstack([(p @ r.T + (t-translation)) @ rotation
                          for _,p,r,t in self.frames])

def combine_results(single, merged):
    """Retain single-frame detail and propagate vetoes from either view."""
    ambiguous = 'ambiguous parallel rail pairs'
    if single.blocked or single.reason == ambiguous:
        return single
    if merged.blocked or merged.reason == ambiguous:
        return merged
    if single.detected and merged.detected:
        if (abs(single.heading-merged.heading)>.08 or
                abs(single.lateral_error-merged.lateral_error)>.08):
            return RailGeometryResult(False, reason=ambiguous)
    if not single.detected and single.reason in (
            'no valid parallel rail pair', 'insufficient rail-height points'):
        return merged
    return single
