"""全局定位可信度判定的纯逻辑。"""

from dataclasses import dataclass
import math


@dataclass
class LocalizationGuardConfig:
    map_frame: str = 'map'
    pose_timeout: float = 0.5
    max_position_stddev: float = 0.50
    max_yaw_stddev: float = 0.35


@dataclass
class LocalizationGuardResult:
    localized: bool
    position_stddev: float
    yaw_stddev: float
    reason: str


def evaluate_localization(map_loaded, pose_frame, pose_age, covariance, config=None):
    """依据地图、时间、坐标系和协方差判断全局位姿是否可用于返航。"""
    cfg = config or LocalizationGuardConfig()
    if not map_loaded:
        return LocalizationGuardResult(False, math.inf, math.inf, 'global map unavailable')
    if pose_frame != cfg.map_frame:
        return LocalizationGuardResult(False, math.inf, math.inf, 'global pose frame mismatch')
    if not math.isfinite(pose_age) or pose_age < 0.0 or pose_age > cfg.pose_timeout:
        return LocalizationGuardResult(False, math.inf, math.inf, 'global pose stale')
    if len(covariance) < 36:
        return LocalizationGuardResult(False, math.inf, math.inf, 'pose covariance unavailable')
    vx, vy, yaw_variance = (float(covariance[i]) for i in (0, 7, 35))
    if not all(math.isfinite(v) and v >= 0 for v in (vx, vy, yaw_variance)):
        return LocalizationGuardResult(False, math.inf, math.inf, 'pose covariance invalid')
    # Planar covariance must be symmetric and positive semidefinite.
    xy, xt, yt = (float(covariance[i]) for i in (1, 5, 11))
    if (not all(math.isfinite(v) for v in covariance)
            or any(not math.isclose(a, covariance[i], abs_tol=1e-8)
                   for a, i in ((xy,6), (xt,30), (yt,31)))
            or xy*xy > vx*vy + 1e-12 or xt*xt > vx*yaw_variance + 1e-12
            or yt*yt > vy*yaw_variance + 1e-12
            or vx*vy*yaw_variance + 2*xy*xt*yt - vx*yt*yt - vy*xt*xt - yaw_variance*xy*xy < -1e-12
            or max(vx,vy,yaw_variance)==0.):
        return LocalizationGuardResult(False, math.inf, math.inf, 'inconsistent planar covariance')
    position_stddev = math.sqrt(.5*(vx+vy+math.hypot(vx-vy,2*xy)))
    yaw_stddev = math.sqrt(yaw_variance)
    localized = (
        math.isfinite(position_stddev) and math.isfinite(yaw_stddev)
        and position_stddev <= cfg.max_position_stddev
        and yaw_stddev <= cfg.max_yaw_stddev
    )
    return LocalizationGuardResult(
        localized, position_stddev, yaw_stddev,
        'global localization trusted' if localized else 'global pose uncertainty too large')


def pose_age_seconds(now_ns, stamp_ns, receipt_age):
    """Require both the measurement and the latest delivery to be fresh."""
    if (stamp_ns <= 0 or now_ns < stamp_ns
            or not math.isfinite(receipt_age) or receipt_age < 0):
        return math.inf
    return max(receipt_age, (now_ns - stamp_ns) * 1e-9)


def valid_pose(pose):
    p, q = pose.position, pose.orientation
    return (all(math.isfinite(x) for x in (p.x, p.y, p.z, q.x, q.y, q.z, q.w))
            and abs(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w - 1.) < .01)


def usable_map(message, frame):
    info = message.info
    return (message.header.frame_id == frame and info.width > 0 and info.height > 0
            and math.isfinite(info.resolution) and info.resolution > 0
            and len(message.data) == info.width * info.height
            and valid_pose(info.origin) and 0 in message.data)


def planar_yaw(q):
    return math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))


def center_on_free_cell(grid, pose):
    """Necessary check only. Footprint clearance remains the costmap's job."""
    info = grid.info
    origin = info.origin
    yaw = planar_yaw(origin.orientation)
    dx, dy = pose.position.x-origin.position.x, pose.position.y-origin.position.y
    u = (math.cos(yaw)*dx+math.sin(yaw)*dy)/info.resolution
    v = (-math.sin(yaw)*dx+math.cos(yaw)*dy)/info.resolution
    return (0 <= u < info.width and 0 <= v < info.height
            and grid.data[int(v)*info.width+int(u)] == 0)


class PoseContinuity:
    """Latch physically implausible jumps until explicit localization restart."""
    def __init__(self):
        self.last = None
        self.fault = False

    def check(self, stamp_ns, pose):
        if self.fault or not valid_pose(pose) or stamp_ns <= 0:
            return False
        x, y = pose.position.x, pose.position.y
        yaw = planar_yaw(pose.orientation)
        if self.last is not None:
            stamp, px, py, angle = self.last
            dt = (stamp_ns-stamp)*1e-9
            if dt <= 0:
                return False
            turn = abs(math.remainder(yaw-angle, 2*math.pi))
            # Allow a bounded registration correction in addition to vehicle motion.
            if math.hypot(x-px, y-py) > .35+.50*dt or turn > .35+.80*dt:
                self.fault = True
                return False
        self.last = stamp_ns, x, y, yaw
        return True
