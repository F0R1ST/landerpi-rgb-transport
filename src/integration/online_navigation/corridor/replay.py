"""Deterministic logic replay with injected growing maps; not a physics simulation."""
from dataclasses import replace
import json

from .grid import Grid, Corridor, choose_goal
from .mission import Mission
from .settings import Settings


def replay():
    cfg = replace(Settings(), half_width=1.2, robot_radius=0.15, clearance_margin=0.03,
                  pickup_distance=0.35, dropoff_distance=0.35)
    mission = Mission(cfg, 'offline-replay')
    lane = Corridor(0, 0, 0, cfg.length, cfg.half_width, cfg.back_margin)
    position, clock, path, visited = (0.0, 0.0), 0.0, [], []
    states, trace, operations = [], [], []
    first_known = last_known = 0
    mission.start(clock)
    for _ in range(2000):
        clock += 0.1
        if not states or states[-1] != mission.state:
            states.append(mission.state)
        if mission.state == 'COMPLETE':
            break
        if mission.state in ('FAULT', 'ABORTED'):
            raise RuntimeError(mission.reason)
        if mission.motion_requested:
            target_x = 1.4 if mission.operation == 'pickup' else 6.0
            distance = target_x - position[0]
            if 0 < distance < 0.34 and abs(position[1]) < cfg.target_lateral_window:
                mission.observe(mission.operation, distance, -position[1], clock, clock)
                # Keep the synthetic robot here while delivering distinct frames.
                continue
            if not path:
                # This is a deterministic injected observation boundary, not lidar ray tracing.
                data = []
                for row in range(30):
                    for col in range(100):
                        x, y = -1 + (col + 0.5) * 0.1, -1.5 + (row + 0.5) * 0.1
                        data.append(-1 if x > position[0] + 1.6 else
                                    100 if 3.0 <= x <= 3.5 and abs(y) < 0.3 else 0)
                grid = Grid(100, 30, 0.1, -1, -1.5, 0, tuple(data))
                last_known = sum(v >= 0 for v in data)
                if not first_known:
                    first_known = last_known
                goal = choose_goal(grid, lane, position,
                    radius=cfg.robot_radius + cfg.clearance_margin, visited=visited)
                if goal is None:
                    raise RuntimeError('Replay has no reachable goal at ' + str(position))
                path = list(goal.path[1:])
                visited.append((goal.x, goal.y))
            position = path.pop(0)
            trace.append(position)
            mission.tick(clock, True, False, False)
        elif mission.state in mission.STOPPING:
            path = []
            mission.tick(clock, True, True, True, sample_time=clock)
        elif mission.state in mission.WAITING:
            operations.append(mission.operation)
            mission.result({**mission.request, 'success': True}, clock)
    else:
        raise RuntimeError('Replay iteration limit')
    return {'kind': 'injected_map_and_event_logic_replay', 'states': states,
            'work_operations': operations, 'goal_count': len(visited),
            'maximum_lateral_m': round(max(abs(y) for _, y in trace), 3),
            'known_cells_start': first_known, 'known_cells_end': last_known,
            'trace': trace, 'physical_motion': False}


if __name__ == '__main__':
    print(json.dumps(replay(), indent=2))
