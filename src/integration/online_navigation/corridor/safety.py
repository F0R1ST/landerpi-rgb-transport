"""Velocity leases use local monotonic reception times, never remote wall time."""
import math


def guard_conditions(settings, nearest, scan_age, odom_age, conflict, fault):
    """Extra proximity latch is optional; valid sensors and sole ownership are not."""
    fresh = (0 <= scan_age <= settings.sensor_timeout and
             0 <= odom_age <= settings.sensor_timeout)
    clear = nearest is not None and nearest > settings.emergency_margin
    ready = (fresh and (clear or not settings.proximity_stop_enabled) and
             not conflict and fault is None)
    return fresh, clear, ready


def body_clearance(x, y, settings):
    """Distance from a laser return in base_footprint to the body boundary."""
    if settings.robot_width:
        return math.hypot(max(abs(x) - settings.robot_length / 2, 0),
                          max(abs(y) - settings.robot_width / 2, 0))
    return max(0.0, math.hypot(x, y) - settings.robot_radius)


class CommandSourceWindow:
    """DDS source times reject commands queued before this enable transition."""
    def __init__(self, max_age):
        self.max_age_ns = int(max_age * 1e9)
        self.enabled_after = 0
        self.last_source = 0

    def enable(self, source_nanoseconds):
        self.enabled_after = source_nanoseconds

    def accept(self, source_nanoseconds, now_nanoseconds):
        if (source_nanoseconds <= max(self.enabled_after, self.last_source, 0) or
                not 0 <= now_nanoseconds - source_nanoseconds <= self.max_age_ns):
            return False
        self.last_source = source_nanoseconds
        return True


class VelocityGate:
    def __init__(self, settings):
        self.cfg = settings
        self.session = None
        self.enabled = False
        self.last_permit = None
        self.last_command = None
        self.last_lateral = 0.0

    def permit(self, session, enabled, now):
        expired = self.last_permit is None or now - self.last_permit > self.cfg.permit_timeout
        if session != self.session or not enabled or not self.enabled or expired:
            self.last_command = None
            self.last_lateral = 0.0
        self.session, self.enabled, self.last_permit = session, enabled, now

    def command(self, linear, angular, now, lateral=0.0):
        if not self.enabled or not all(math.isfinite(v) for v in (linear, lateral, angular)):
            self.last_command = None
            self.last_lateral = 0.0
            return
        self.last_command = now, linear, angular
        self.last_lateral = lateral

    def live(self, now, healthy, conflict=False):
        return (self.enabled and healthy and not conflict and self.last_permit is not None and
                0 <= now-self.last_permit <= self.cfg.permit_timeout and
                self.last_command is not None and
                0 <= now-self.last_command[0] <= self.cfg.command_timeout)

    def output(self, now, healthy, conflict=False):
        if not self.live(now,healthy,conflict):
            return 0.0, 0.0
        _, linear, angular = self.last_command
        return (max(-self.cfg.max_linear if self.cfg.straight_visual else 0.,min(self.cfg.max_linear,linear)),
                0. if self.cfg.straight_visual else max(-self.cfg.max_angular,min(self.cfg.max_angular,angular)))

    def output_planar(self, now, healthy, conflict=False):
        x,w=self.output(now,healthy,conflict)
        if not self.live(now,healthy,conflict):return 0.,0.,0.
        y=max(-self.cfg.max_linear,min(self.cfg.max_linear,self.last_lateral)) if self.cfg.straight_visual else 0.
        speed=math.hypot(x,y)
        if speed>self.cfg.max_linear:x,y=x*self.cfg.max_linear/speed,y*self.cfg.max_linear/speed
        return x,y,w
