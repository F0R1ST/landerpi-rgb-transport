"""One pickup/dropoff cycle. Every transition can be tested without ROS."""
import math
import uuid
from .arm_protocol import verified_result


class ObservationClock:
    """Deduplicate source timestamps before converting clock domains."""
    def __init__(self, max_age):
        self.max_age = max_age
        self.last = {}

    def accept(self, operation, stamp, ros_now, monotonic_now):
        if (not all(math.isfinite(v) for v in (stamp, ros_now, monotonic_now)) or
                stamp <= 0 or not 0 <= ros_now - stamp <= self.max_age or
                stamp <= self.last.get(operation, float('-inf'))):
            return None
        self.last[operation] = stamp
        return monotonic_now - (ros_now - stamp)


class Mission:
    MOVING = ('TO_PICKUP', 'TO_DROPOFF')
    STOPPING = ('STOPPING_PICKUP', 'STOPPING_DROPOFF')
    WAITING = ('WAIT_PICKUP', 'WAIT_DROPOFF')

    def __init__(self, settings, session_id=None):
        settings.validate()
        self.cfg = settings
        self.session_id = session_id or uuid.uuid4().hex
        self.state = 'IDLE'
        self.reason = ''
        self.entered_at = 0.0
        self.request = None
        self._detection_count = 0
        self._last_detection = None
        self._still_since = None
        self._target_key = None
        self._input_lost_since = None

    @property
    def motion_requested(self):
        return self.state in self.MOVING

    @property
    def operation(self):
        if self.state.endswith('PICKUP'):
            return 'pickup'
        if self.state.endswith('DROPOFF'):
            return 'dropoff'
        return None

    def _enter(self, state, now):
        self.state, self.entered_at = state, now
        self._detection_count, self._last_detection, self._still_since = 0, None, None
        self._target_key = None
        self._input_lost_since = None

    def start(self, now):
        if self.state != 'IDLE':
            return False
        self._enter('TO_PICKUP', now)
        return True

    def fault(self, reason, now):
        if self.state in ('FAULT', 'COMPLETE', 'ABORTED'):
            return
        self.reason, self.request = reason, None
        self._enter('FAULT', now)

    def abort(self, now):
        self.reason, self.request = 'operator_abort', None
        self._enter('ABORTED', now)

    def observe(self, operation, x, y, stamp, now, target_key=None, target_confirmed=True,alignment_ok=True):
        if not self.motion_requested or operation != self.operation:
            return False
        if not alignment_ok:
            self._detection_count=0
            return False
        if (not all(math.isfinite(v) for v in (x, y, stamp, now)) or
                not 0 <= now - stamp <= self.cfg.vision_timeout or
                stamp < self.entered_at or x <= 0):
            return False
        if self._last_detection is not None and stamp <= self._last_detection:
            return False
        if target_key!=self._target_key:
            self._detection_count=0
            self._target_key=target_key
        distance = self.cfg.pickup_distance if operation == 'pickup' else self.cfg.dropoff_distance
        if math.hypot(x, y) > distance or abs(y) > self.cfg.target_lateral_window:
            self._detection_count, self._last_detection = 0, stamp
            return False
        if self._last_detection is None or stamp - self._last_detection > self.cfg.detection_gap:
            self._detection_count = 0
        self._last_detection = stamp
        self._detection_count += 1
        if self._detection_count >= self.cfg.confirmation_frames and target_confirmed:
            return self.stop_for_work(operation,now)
        return False

    def stop_for_work(self,operation,now):
        if not self.motion_requested or operation!=self.operation:
            return False
        self._enter('STOPPING_'+operation.upper(),now)
        return True

    def tick(self, now, healthy, stationary, nav_idle, sample_time=None,input_issue=''):
        elapsed = now - self.entered_at
        if self.motion_requested:
            if not healthy:
                if self._input_lost_since is None:self._input_lost_since=now
                if now-self._input_lost_since>=self.cfg.sensor_timeout:
                    self.fault('navigation_inputs_unavailable'+(': '+input_issue if input_issue else ''), now)
            else:self._input_lost_since=None
            if elapsed > self.cfg.stage_timeout:
                self.fault('stage_timeout', now)
        elif self.state in self.STOPPING:
            if not healthy:
                self.fault('cannot_confirm_stop_without_fresh_inputs', now)
            elif elapsed > self.cfg.stop_timeout:
                self.fault('stop_or_navigation_cancel_timeout', now)
            elif stationary and nav_idle:
                sample = now if sample_time is None else sample_time
                if sample < self.entered_at:
                    self._still_since = None
                    return
                if self._still_since is None:
                    self._still_since = sample
                if sample - self._still_since >= self.cfg.settle_seconds:
                    op = self.operation
                    self.request = {'session_id': self.session_id,
                                    'request_id': uuid.uuid4().hex, 'operation': op}
                    self._enter('WAIT_' + op.upper(), now)
            else:
                self._still_since = None
        elif self.state in self.WAITING and elapsed > self.cfg.work_timeout:
            self.fault('work_timeout', now)

    def result(self, message, now):
        if not isinstance(message, dict) or self.state not in self.WAITING or not self.request:
            return False
        if any(message.get(k) != v for k, v in self.request.items()):
            return False
        if type(message.get('success')) is not bool:
            return False
        if message['success'] and self.cfg.require_work_verification and not verified_result(message,self.operation):
            return False
        if now - self.entered_at > self.cfg.work_timeout:
            self.fault('work_timeout', now)
            return False
        if not message['success']:
            if message.get('retryable') is True:
                state = 'TO_' + self.operation.upper()
                self.request = None
                self._enter(state, now)
            else:
                self.fault('work_failed: ' + str(message.get('reason', 'unspecified'))[:200], now)
        else:
            state = 'TO_DROPOFF' if self.operation == 'pickup' else 'COMPLETE'
            self.request = None
            self._enter(state, now)
        return True
