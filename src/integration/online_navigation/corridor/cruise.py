"""Rolling cruise handover policy; precise visual approach uses a full stop."""
import math

CRUISE_GOAL_TOLERANCE = .15


def handover_due(cfg, nav, pose, goal, origin, sent_at, now, kind, visual_mode):
    return bool(cfg.continuous_cruise and nav.can_replace and pose and goal and origin and
                kind == 'route' and visual_mode in ('SEARCHING', 'DISABLED') and
                now - sent_at >= cfg.cruise_replace_interval and
                math.hypot(pose[0]-origin[0], pose[1]-origin[1]) >= cfg.cruise_replace_advance and
                math.hypot(pose[0]-goal.x, pose[1]-goal.y) <= cfg.cruise_replace_distance)
