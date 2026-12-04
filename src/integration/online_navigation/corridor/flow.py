"""Explicit navigation-test placeholders, replaceable by real ROS adapters."""
import math


def validate_arm_flow(cfg,nav):
    if cfg.get('arm_backend') not in (None,'taught_rgbd_v1'):
        raise ValueError('unknown_arm_backend')
    if cfg.get('arm_config') or cfg.get('arm_backend'):
        if (cfg.get('arrival_source')!='external' or cfg.get('work_mode')!='external' or
                not nav.require_work_verification or not nav.visual_targets_required):
            raise ValueError('Integrated arm flow requires external vision, external work and verified results')


class FlowDriver:
    def __init__(self,cfg,session_id):
        self.cfg=cfg
        self.session_id=session_id
        self.pending=None
        self.wait_since=None
        self.completed=set()
        if cfg['arrival_source'] not in ('distance_placeholder','external'):
            raise ValueError('Invalid arrival_source')
        if cfg['work_mode'] not in ('pause_placeholder','external'):
            raise ValueError('Invalid work_mode')
        keys=('pickup_pause_seconds','dropoff_pause_seconds')
        if cfg['arrival_source']=='distance_placeholder':
            keys+=('pickup_stop_progress_m','dropoff_stop_progress_m')
        if any(type(cfg[k]) not in (float,int) or not math.isfinite(cfg[k]) or cfg[k]<=0 for k in keys):
            raise ValueError('Flow distances and times must be finite positive numbers')
        timeout=cfg['run_timeout_seconds']
        if type(timeout) not in (int,float) or not math.isfinite(timeout) or timeout<0:
            raise ValueError('Run timeout must be nonnegative (0 disables it)')
        if cfg['arrival_source']=='distance_placeholder' and cfg['pickup_stop_progress_m']>=cfg['dropoff_stop_progress_m']:
            raise ValueError('Pickup must precede dropoff')

    def update(self,status,now):
        if status.get('session_id')!=self.session_id:
            return {}
        state=status.get('state','')
        if state in ('TO_PICKUP','TO_DROPOFF'):
            self.pending=self.wait_since=None
            operation='pickup' if state=='TO_PICKUP' else 'dropoff'
            progress=status.get('progress_m')
            if (self.cfg['arrival_source']=='distance_placeholder' and
                    isinstance(progress,(int,float)) and math.isfinite(progress) and
                    progress>=self.cfg[operation+'_stop_progress_m']):
                return {'arrival':{'session_id':self.session_id,'operation':operation,
                                   'source':'distance_placeholder'}}
        if state not in ('WAIT_PICKUP','WAIT_DROPOFF') or self.cfg['work_mode']!='pause_placeholder':
            return {}
        operation='pickup' if state=='WAIT_PICKUP' else 'dropoff'
        req=status.get('request')
        if (not isinstance(req,dict) or req.get('session_id')!=self.session_id or
                req.get('operation')!=operation or not isinstance(req.get('request_id'),str)):
            return {}
        key=(operation,req['request_id'])
        if key in self.completed:
            return {}
        if key!=self.pending:
            self.pending,self.wait_since=key,now
        if now-self.wait_since>=self.cfg[operation+'_pause_seconds']:
            self.completed.add(key)
            # TODO(integration): replace this pause with the arm program's
            # actual completion feedback. This never commands an arm or claims
            # that a physical grasp/place was verified.
            return {'result':{**req,'success':True,'simulated':True,
                              'reason':'pause_placeholder_no_arm_motion'}}
        return {}
