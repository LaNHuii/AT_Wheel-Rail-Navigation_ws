"""Single-ended rail return. Requires an independent rear and road observer."""
import math
from .runtime_transition import (RuntimeTransitionOutput as Output, CLAMP_IDLE,
    CLAMP_RELEASE, ALL_MODULES_MASK, EXIT_RELEASE, FAILED, COMPLETE)

REVERSE = 'exit_reverse'


class ReverseExit:
    operation = 'reverse'

    def __init__(self):
        self.phase = EXIT_RELEASE
        self.origin = None
        self.initial = None
        self.sent = False
        self.stopped_samples = 0
        self.last_stamp = -1

    def fail(self, reason):
        self.phase = FAILED
        return Output(FAILED, failed=True, reason=reason)

    def update(self, data, evidence, stamp, speed, straight):
        if self.phase == FAILED:
            return self.fail('latched reverse fault')
        if self.phase == COMPLETE:
            return Output(COMPLETE, done=True)
        if (data.safety_blocked or evidence is None or not evidence.rear_observed
                or not evidence.reference_valid or not evidence.surface_feedback_valid
                or not evidence.rear_clear or stamp <= 0 or stamp < self.last_stamp):
            return self.fail('reverse safety or observation unavailable')
        remaining = evidence.distance_remaining
        if (not all(math.isfinite(x) for x in (speed, data.travelled, remaining,
                evidence.heading_error, evidence.lateral_error))
                or abs(evidence.heading_error) > .10 or abs(evidence.lateral_error) > .06
                or remaining < -.05 or speed > .02 or speed < -.09
                or not 0 <= evidence.rail_contact_mask <= 15):
            return self.fail('reverse geometry or speed invalid')
        fresh = stamp > self.last_stamp
        self.last_stamp = stamp
        if self.phase == EXIT_RELEASE:
            if not self.sent:
                if abs(speed) > .01 or remaining <= .05 or evidence.rail_contact_mask != 15 or evidence.road_confirmed:
                    return self.fail('reverse requires stationary on-rail start')
                self.sent = True
                return Output(EXIT_RELEASE, clamp_action=CLAMP_RELEASE, module_mask=ALL_MODULES_MASK)
            if not data.feedback_valid or data.clamp_state == 8:
                return Output(EXIT_RELEASE)
            if abs(speed) > .01 or evidence.rail_contact_mask != 15 or evidence.road_confirmed:
                return self.fail('movement or lost rail during release')
            if data.clamp_state != CLAMP_IDLE or not straight:
                return self.fail('release not confirmed')
            self.phase = REVERSE
            self.origin, self.initial = data.travelled, remaining
            return Output(REVERSE)
        if not data.feedback_valid or data.clamp_state != CLAMP_IDLE or not straight:
            return self.fail('lost steering confirmation')
        reverse_travel = self.origin - data.travelled
        if reverse_travel < -.02 or abs(self.initial - reverse_travel - remaining) > .15:
            return self.fail('reference and odometry disagree')
        if remaining > .03:
            if self.stopped_samples:
                return self.fail('exit reference changed while stopping')
            return Output(REVERSE, vx=-min(.05, remaining*.6))
        if evidence.rail_contact_mask or not evidence.road_confirmed:
            return self.fail('road or wheel clearance unconfirmed')
        if abs(speed)>.01:
            self.stopped_samples = 0
        elif fresh:
            self.stopped_samples += 1
        if self.stopped_samples>=3:
            self.phase = COMPLETE
            return Output(COMPLETE, done=True)
        return Output(REVERSE)
