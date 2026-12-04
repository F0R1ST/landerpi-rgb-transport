"""Inspect installed factory files and dependencies without commanding hardware."""
import argparse
import importlib.util
import json
from pathlib import Path

from corridor.arm_factory import probe_factory


def inspection(config):
    cfg=json.loads(Path(config).read_text(encoding='utf-8'))
    result={'ready':False,'physical_motion_started':False,'missing':[]}
    if cfg.get('motion_policy'):
        try:
            from corridor.arm_motion import MotionPolicy
            path=Path(config).resolve().parent/cfg['motion_policy']
            policy=MotionPolicy.from_dict(json.loads(path.read_text(encoding='utf-8')))
            result['motion_policy']={'valid':True,'pitch_candidates':policy.pitch_candidates,
                'planning_limits':policy.planning_limits,'execution_limits':policy.execution_limits,
                'wrist_preview_is_not_execution_qualification':True}
        except (OSError,ValueError,TypeError) as exc:result['missing'].append('motion_policy:'+str(exc))
    try:result['factory']=probe_factory(cfg['factory_path'])
    except (OSError,ValueError,SyntaxError) as exc:result['missing'].append(str(exc))
    for module in ('rclpy','kinematics','servo_controller','servo_controller_msgs','ros_robot_controller_msgs'):
        if importlib.util.find_spec(module) is None:result['missing'].append(module)
    result['ready']=not result['missing']
    return result


def check(config):
    result=inspection(config);print(json.dumps(result,indent=2),flush=True)
    return 0 if result['ready'] else 2


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config',default=str(Path(__file__).with_name('arm_config.json')))
    raise SystemExit(check(parser.parse_args().config))
