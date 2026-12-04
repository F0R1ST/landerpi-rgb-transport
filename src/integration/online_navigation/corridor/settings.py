"""One validated configuration shared by planning, handoff, and velocity guard."""
from dataclasses import dataclass, fields
import json
import math
from pathlib import Path


@dataclass(frozen=True)
class Settings:
    straight_visual: bool = False
    geometry_confirmed: bool = False
    live_costmap_navigation: bool = False
    use_costmap_route: bool = False
    cruise_waypoints: bool = False
    continuous_cruise: bool = False
    route_stability: bool = False
    rectangular_route: bool = False
    pose_based_route: bool = False
    retain_valid_path: bool = False
    footprint_unknown_clearing: bool = False
    local_unknown_is_obstacle: bool = True
    cruise_replace_distance: float = 0.35
    cruise_replace_interval: float = 1.0
    cruise_replace_advance: float = 0.15
    visual_targets_required: bool = False
    navigation_only: bool = False
    require_work_verification: bool = False
    require_sdk_alignment: bool = False
    enforce_corridor_width: bool = True
    proximity_stop_enabled: bool = True
    collision_monitor_enabled: bool = False
    length: float = 8.0
    half_width: float = 0.8
    back_margin: float = 0.7
    robot_radius: float = 0.22
    robot_length: float = 0.0
    robot_width: float = 0.0
    clearance_margin: float = 0.06
    # Zero keeps the existing profile-derived inflation radius.
    obstacle_inflation_radius: float = 0.0
    route_probe_enabled: bool = False
    heading_offset_degrees: float = 0.0
    goal_step: float = 0.8
    min_advance: float = 0.2
    max_linear: float = 0.08
    max_angular: float = 0.3
    # Zero disables measured cruise floors. DWB only excludes a sample when
    # BOTH translation and rotation are below their respective minima.
    cruise_min_linear: float = 0.0
    cruise_min_angular: float = 0.0
    # Zero preserves the vendor DWB horizon. Override only for tested profiles.
    cruise_prediction_time: float = 0.0
    # Zero preserves the vendor's transformed-plan limits.
    cruise_local_plan_distance: float = 0.0
    cruise_rotation_penalty: float = 0.0
    actuator_angular_floor: float = 0.0
    tight_turn_radius: float = 0.0
    pickup_distance: float = 0.45
    dropoff_distance: float = 0.55
    target_lateral_window: float = 0.2
    confirmation_frames: int = 3
    detection_gap: float = 0.35
    vision_timeout: float = 0.5
    visual_min_confidence: float = 0.7
    visual_position_jump: float = 0.15
    # DWB uses a 5cm local grid. Cover its cell-scale scoring plateau, then
    # put that whole arrival neighborhood inside the visual stopping range.
    approach_stop_margin: float = 0.10
    approach_goal_tolerance: float = 0.08
    approach_replan_distance: float = 0.05
    sensor_timeout: float = 0.8
    map_timeout: float = 5.0
    tf_timeout: float = 0.8
    permit_timeout: float = 0.4
    command_timeout: float = 0.3
    settle_seconds: float = 0.6
    stationary_linear: float = 0.01
    stationary_angular: float = 0.03
    stage_timeout: float = 240.0
    work_timeout: float = 90.0
    stop_timeout: float = 8.0
    goal_timeout: float = 45.0
    cancel_timeout: float = 5.0
    # Zero waits/replans without this limit; stage/input/goal protections remain.
    no_goal_timeout: float = 6.0
    max_navigation_failures: int = 3
    emergency_margin: float = 0.03

    @classmethod
    def from_dict(cls, values):
        if not isinstance(values, dict):
            raise ValueError('Configuration must be an object')
        unknown = set(values) - {f.name for f in fields(cls)}
        if unknown:
            raise ValueError('Unknown configuration keys: ' + ', '.join(sorted(unknown)))
        cfg = cls(**values)
        cfg.validate()
        return cfg

    @classmethod
    def load(cls, path):
        return cls.from_dict(json.loads(Path(path).read_text(encoding='utf-8')))

    def validate(self):
        booleans=('straight_visual', 'geometry_confirmed', 'live_costmap_navigation', 'visual_targets_required',
                  'navigation_only', 'require_work_verification', 'require_sdk_alignment', 'enforce_corridor_width', 'proximity_stop_enabled', 'use_costmap_route',
                  'cruise_waypoints', 'continuous_cruise', 'route_stability', 'rectangular_route',
                  'footprint_unknown_clearing', 'pose_based_route', 'retain_valid_path',
                  'collision_monitor_enabled', 'route_probe_enabled', 'local_unknown_is_obstacle')
        for key in booleans:
            if type(getattr(self,key)) is not bool:
                raise ValueError(key+' must be a boolean')
        if self.retain_valid_path and not (self.pose_based_route and self.cruise_waypoints):
            raise ValueError('Retained paths require pose-based routing and cruise waypoints')
        if self.route_probe_enabled and not (self.navigation_only and self.tight_turn_radius and
                self.retain_valid_path and self.continuous_cruise and self.collision_monitor_enabled):
            raise ValueError('Route probes require monitored continuous navigation with native tight-turn planning')
        for f in fields(self):
            if f.name in booleans:
                continue
            value = getattr(self, f.name)
            if isinstance(value, bool) or not isinstance(value, (float, int)) or not math.isfinite(value):
                raise ValueError(f'{f.name} must be finite numeric data')
            if f.name in ('robot_length', 'robot_width', 'clearance_margin', 'obstacle_inflation_radius', 'cruise_min_linear', 'cruise_min_angular', 'cruise_prediction_time', 'cruise_local_plan_distance', 'cruise_rotation_penalty', 'actuator_angular_floor', 'tight_turn_radius', 'no_goal_timeout', 'max_navigation_failures'):
                if value < 0:
                    raise ValueError(f'{f.name} must be nonnegative')
            elif f.name != 'heading_offset_degrees' and value <= 0:
                raise ValueError(f'{f.name} must be positive')
        for key in ('confirmation_frames', 'max_navigation_failures'):
            if type(getattr(self, key)) is not int:
                raise ValueError(key + ' must be an integer')
        if bool(self.robot_length) != bool(self.robot_width):
            raise ValueError('Specify both robot_length and robot_width')
        if self.rectangular_route and (not self.use_costmap_route or not self.robot_width):
            raise ValueError('Rectangle route requires costmap routing and body dimensions')
        if self.pose_based_route and (not self.use_costmap_route or not self.live_costmap_navigation or
                not self.robot_width or self.rectangular_route):
            raise ValueError('Pose routing requires live costmap routing and dimensions, without fixed rectangle filtering')
        if self.footprint_unknown_clearing and (not self.live_costmap_navigation or not self.robot_width):
            raise ValueError('Footprint clearing requires live costmaps and body dimensions')
        half_body_width = self.robot_width / 2 if self.robot_width else self.robot_radius
        if self.enforce_corridor_width and self.half_width <= half_body_width + self.clearance_margin:
            raise ValueError('Corridor cannot fit configured footprint')
        if self.goal_step <= self.min_advance or self.length <= self.goal_step:
            raise ValueError('Require min_advance < goal_step < length')
        if self.continuous_cruise and (not self.cruise_waypoints or not self.use_costmap_route or
                not 0.15 < self.cruise_replace_distance < self.goal_step or
                self.cruise_replace_advance >= self.goal_step):
            raise ValueError('Continuous cruise requires costmap cruise and valid handover distances')
        if self.max_linear > 0.3 or self.max_angular > 0.8:
            raise ValueError('Speeds exceed this initial integration envelope')
        if bool(self.cruise_min_linear) != bool(self.cruise_min_angular):
            raise ValueError('Specify both cruise speed floors, or set both to zero')
        if self.cruise_min_linear > self.max_linear or self.cruise_min_angular > self.max_angular:
            raise ValueError('Cruise speed floors cannot exceed maximum speeds')
        if self.cruise_prediction_time and (not self.cruise_waypoints or
                self.cruise_prediction_time < max(self.max_linear / .25, self.max_angular / .6) + .1):
            raise ValueError('Cruise prediction must cover configured braking time plus one control period')
        if self.cruise_rotation_penalty and not self.cruise_waypoints:
            raise ValueError('Cruise rotation penalty requires cruise waypoints')
        if self.cruise_local_plan_distance and (not self.cruise_waypoints or
                not self.cruise_prediction_time or
                self.cruise_local_plan_distance < max(.25, self.max_linear*self.cruise_prediction_time+.1)):
            raise ValueError('Local plan distance requires cruise and must cover its prediction horizon')
        if self.actuator_angular_floor and (not self.cruise_waypoints or
                self.actuator_angular_floor>self.max_angular):
            raise ValueError('Effective angular floor requires cruise and cannot exceed angular limit')
        if self.collision_monitor_enabled and not self.robot_width:
            raise ValueError('Collision monitor requires rectangular body dimensions')
        if self.tight_turn_radius and (not self.retain_valid_path or
                not self.actuator_angular_floor or not self.collision_monitor_enabled or
                not 0 < self.tight_turn_radius < .30 or
                self.tight_turn_radius+1e-9 < self.cruise_min_linear/self.max_angular):
            raise ValueError('Tight-turn fallback requires retained pose routing, monitored effective turns and feasible radius below 0.30m')
        if not self.visual_min_confidence<=1:
            raise ValueError('visual_min_confidence must be at most 1')
        if not self.approach_goal_tolerance<self.approach_stop_margin<min(self.pickup_distance,self.dropoff_distance):
            raise ValueError('Require goal tolerance < approach margin < target stopping distances')

    def validate_motion(self):
        self.validate()
        if not self.geometry_confirmed:
            raise ValueError('Measure footprint/corridor and set geometry_confirmed before motion')

    @property
    def planning_footprint(self):
        if self.robot_width:
            return (self.robot_length + 2 * self.clearance_margin,
                    self.robot_width + 2 * self.clearance_margin)
        return None
