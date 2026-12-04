"""Bind generated geometry to exact capture contents, calibration and work IDs."""
from copy import deepcopy
import hashlib
import json
from pathlib import Path


def digest(value):
    return hashlib.sha256(json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()


def capture_metadata(folder):
    folder=Path(folder)
    metadata=json.loads((folder/'metadata.json').read_text(encoding='utf-8'))
    metadata['_capture_assets']={name:hashlib.sha256((folder/name).read_bytes()).hexdigest()
                                 for name in ('rgb.png','depth.npy','metadata.json')}
    return metadata


def bind_geometry(geometry,metadata,request,calibration):
    """For producers AFTER recomputing geometry, never to upgrade a legacy file."""
    result=deepcopy(geometry);result.pop('provenance',None)
    result['provenance']={'request':deepcopy(request),'rgb_stamp':metadata['rgb_stamp'],
        'capture_sha256':digest(metadata),'calibration_sha256':digest(calibration),'geometry_sha256':digest(result)}
    return result


def validate_geometry(geometry,metadata,request,calibration):
    assets=metadata.get('_capture_assets',{})
    plain={k:v for k,v in geometry.items() if k!='provenance'}
    expected={'request':request,'rgb_stamp':metadata.get('rgb_stamp'),
        'capture_sha256':digest(metadata),'calibration_sha256':digest(calibration),'geometry_sha256':digest(plain)}
    if (set(assets)!={'rgb.png','depth.npy','metadata.json'} or
            any(not isinstance(v,str) or len(v)!=64 or any(c not in '0123456789abcdef' for c in v) for v in assets.values()) or
            geometry.get('provenance')!=expected):
        raise ValueError('geometry_provenance_does_not_match_capture_request_or_calibration')
    return deepcopy(expected)


def seal_job(job,proof):
    from .arm_protocol import identity
    result=deepcopy(job);result.pop('provenance',None)
    if proof.get('request')!=identity(job) or proof.get('rgb_stamp')!=job['capture_stamp']:
        raise ValueError('target_provenance_identity_mismatch')
    result['provenance']={**deepcopy(proof),'target_sha256':digest(result)}
    return result


def validate_job(job):
    from .arm_protocol import identity
    proof=job.get('provenance',{})
    if (not isinstance(proof,dict) or proof.get('request')!=identity(job) or
            proof.get('rgb_stamp')!=job['capture_stamp'] or
            any(not isinstance(proof.get(k),str) or len(proof[k])!=64 for k in
                ('capture_sha256','calibration_sha256','geometry_sha256')) or
            proof.get('target_sha256')!=digest({k:v for k,v in job.items() if k!='provenance'})):
        raise ValueError('arm_target_provenance_mismatch')
