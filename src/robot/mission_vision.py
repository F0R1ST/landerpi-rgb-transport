"""Fast RGB-D navigation observations; no ROS, model loading or actuators."""
import math
import cv2
import numpy as np
from robot.geometry import localize

COLORS={'blue':((85,65,25),(135,255,255)),
        'green':((35,65,25),(85,255,255))}


class CameraPoseMemory:
    """Reuse the last measured arm pose while carrying toward the markers."""
    def __init__(self):
        self.phase=None;self.pose=None

    def select(self,phase,bracket_pose,latest_pair):
        if phase!=self.phase:self.phase=phase;self.pose=None
        if bracket_pose is not None:
            self.pose=bracket_pose[1:]
            return bracket_pose,False
        if phase=='TO_DROPOFF' and self.pose is not None and latest_pair is not None:
            return (latest_pair,*self.pose),True
        return None,False

def stable_bracket(samples):
    if len(samples)<2:return None
    before,after=samples[-2],samples[-1]
    if before[1]>after[0] or np.max(np.abs(before[2]-after[2]))>2:return None
    return before,after

def color_mask(image,color):
    hsv=cv2.cvtColor(image,cv2.COLOR_BGR2HSV)
    if color=='red':
        return cv2.inRange(hsv,(0,65,25),(10,255,255))|cv2.inRange(hsv,(170,65,25),(179,255,255))
    low,high=COLORS[color]
    return cv2.inRange(hsv,low,high)

def _ellipse(contour):
    if len(contour)<12:return None
    center,axes,angle=cv2.fitEllipse(contour)
    if min(axes)<8 or min(axes)/max(axes)<.22:return None
    points=contour.reshape(-1,2)-center
    a=math.radians(angle);c,s=math.cos(a),math.sin(a)
    rotated=points@np.array([[c,-s],[s,c]])
    radial=np.sqrt(np.sum((rotated/(np.array(axes)/2))**2,axis=1))
    if np.quantile(np.abs(radial-1),.9)>.12:return None
    return np.array(center),np.array(axes),angle


def _placement_tolerance(metadata,transform,point,center,axes,angle):
    """Ground radius available around the center after allowing for the cube."""
    a=math.radians(angle);c,s=math.cos(a),math.sin(a)
    theta=np.linspace(0,2*math.pi,32,endpoint=False)
    offsets=np.column_stack((np.cos(theta)*axes[0]/2,np.sin(theta)*axes[1]/2))
    pixels=center+offsets@np.array([[c,s],[-s,c]])
    info=metadata['rgb_info']
    rays=cv2.undistortPoints(pixels.reshape(-1,1,2),np.asarray(info['k']).reshape(3,3),np.asarray(info['d'])).reshape(-1,2)
    transform=np.asarray(transform)
    directions=np.column_stack((rays,np.ones(len(rays))))@transform[:3,:3].T
    distance=(point[2]-transform[2,3])/directions[:,2]
    outline=transform[:2,3]+directions[:,:2]*distance[:,None]
    radius=float(np.min(np.linalg.norm(outline-point[:2],axis=1)))
    return max(0.,radius-.025)

def _ground_mask(depth,metadata,transform):
    ys,xs=np.indices(depth.shape)
    pixels=np.stack((xs,ys),axis=-1).astype(np.float64).reshape(-1,1,2)
    info=metadata['rgb_info']
    rays=cv2.undistortPoints(pixels,np.asarray(info['k']).reshape(3,3),np.asarray(info['d'])).reshape(*depth.shape,2)
    z=depth*metadata['depth_unit_m'];row=np.asarray(transform)[2]
    height=z*(rays[:,:,0]*row[0]+rays[:,:,1]*row[1]+row[2])+row[3]
    return (255*(np.isfinite(z)&(z>0)&(height>=-.03)&(height<=.05))).astype(np.uint8)

def detect_targets(bgr,depth,metadata,operation,eligible):
    """Find color blocks or ground-level round markers; rings are optional."""
    if operation not in ('pickup','dropoff'):raise ValueError('invalid_operation')
    if bgr is None or depth is None or bgr.shape[:2]!=depth.shape:return []
    sdk_from_camera=metadata.get('sdk_from_camera')
    if operation=='dropoff' and sdk_from_camera is None:return []
    ground=_ground_mask(depth,metadata,sdk_from_camera) if operation=='dropoff' else None
    found=[]
    for color in sorted(set(eligible)&{'red','green','blue'}):
        mask=color_mask(bgr,color)
        if ground is not None:
            visible_ground=ground
            h,w=ground.shape
            if color=='red' and np.any(mask[-1,int(w*.40):int(w*.85)]):
                # Mask the claw/cargo silhouette before fitting, independently
                # of missing depth or background-depth fragments on the cube.
                visible_ground=ground.copy()
                visible_ground[int(h*.70):,int(w*.40):int(w*.85)]=0
            mask&=visible_ground
            interior=cv2.erode(visible_ground,np.ones((5,5),np.uint8))
        contours,hierarchy=cv2.findContours(mask,cv2.RETR_TREE,cv2.CHAIN_APPROX_NONE)
        if hierarchy is None:continue
        hierarchy=hierarchy[0];candidates=[]
        for index,contour in enumerate(contours):
            if hierarchy[index][3]!=-1 or cv2.contourArea(contour)<90:continue
            x,y,w,h=cv2.boundingRect(contour)
            if operation=='pickup':
                if x<=1 or y<=1 or x+w>=bgr.shape[1]-1 or y+h>=bgr.shape[0]-1:continue
                polygon=cv2.approxPolyDP(contour,.035*cv2.arcLength(contour,True),True)
                if len(polygon) not in (4,5,6):continue
                # Specular highlights create tiny holes in a solid cube's mask.
                child=hierarchy[index][2];hole_area=0.
                while child!=-1:
                    hole_area+=cv2.contourArea(contours[child]);child=hierarchy[child][0]
                if hole_area>.05*cv2.contourArea(contour):continue
                if min(w,h)/max(w,h)<.4 or cv2.contourArea(contour)/(w*h)<.60:continue
                box=[x,y,x+w,y+h];center=[x+w/2,y+h/2];kind='color_block'
            else:
                # Image-edge cuts are straight lines, not part of the circle.
                # Fit its visible curved outline so a clipped outer ring can
                # still locate a center that remains inside the image.
                points=contour.reshape(-1,2)
                visible=(points[:,0]>1)&(points[:,1]>1)&(points[:,0]<bgr.shape[1]-2)&(points[:,1]<bgr.shape[0]-2)
                # Remove the held cube before fitting, including the artificial
                # contour edge where that foreground object covers the marker.
                visible&=interior[points[:,1],points[:,0]]>0
                outer=_ellipse(points[visible].reshape(-1,1,2))
                if outer is None:continue
                center,axes,angle=outer;u,v=map(float,center)
                if not (0<=u<bgr.shape[1] and 0<=v<bgr.shape[0]):continue
                # The center may be unpainted or crossed by a thin black line.
                # Read its ground depth without requiring color at the center.
                radius=max(10,int(min(axes)*.07))
                box=[u-radius,v-radius,u+radius+1,v+radius+1];kind='concentric_target'
            detection=dict(label=color+' cube' if operation=='pickup' else 'marker_center',score=.85,box_xyxy=box)
            point=localize(bgr,depth,metadata,detection)
            if not point['localization_valid']:continue
            if operation=='dropoff':
                sdk=np.asarray(sdk_from_camera)@np.r_[point['point_camera_m'],1.]
                # A held cube is above the floor even if its color/outline match.
                if not -.03<=sdk[2]<=.05:continue
            candidate=dict(color=color,kind=kind,confidence=.85,
                target_id=('block_' if operation=='pickup' else 'target_')+color+'_01',
                center_px=np.asarray(center,dtype=float).tolist(),
                point_camera_m=point['point_camera_m'],box_xyxy=box)
            if operation=='dropoff':
                candidate['placement_tolerance_m']=_placement_tolerance(metadata,sdk_from_camera,sdk[:3],center,axes,angle)
            candidates.append(candidate)
        if len(candidates)==1:found.extend(candidates)
    return found

def observation_message(target,metadata,session_id,operation,now,max_age=.5):
    stamp=float(metadata['rgb_stamp'])
    if not math.isfinite(stamp) or not 0<=now-stamp<=max_age:raise ValueError('stale_image')
    expected='color_block' if operation=='pickup' else 'concentric_target'
    if target['kind']!=expected:raise ValueError('wrong_target_kind')
    sec=int(stamp);ns=int(round((stamp-sec)*1e9))
    if ns==1_000_000_000:sec+=1;ns=0
    return dict(session_id=session_id,operation=operation,kind=expected,
                color=target['color'],target_id=target['target_id'],confidence=target['confidence'],
                header=dict(stamp=dict(sec=sec,nanosec=ns),frame_id=metadata['rgb_frame']),
                position=dict(zip(('x','y','z'),map(float,target['point_camera_m']))))

def marker_alignment(target,position_sdk_m,image_stamp,now,physical_stamp,tolerance=.02):
    if target['kind']!='concentric_target':raise ValueError('not_a_round_target')
    if not 0<=now-image_stamp<=.5 or not 0<=now-physical_stamp<=.3:
        raise ValueError('stale_image_or_physical_pose')
    point=np.asarray(position_sdk_m,dtype=float)
    if point.shape!=(3,) or not np.isfinite(point).all():raise ValueError('invalid_sdk_point')
    error=float(np.linalg.norm(point[:2]-[.2052081,.0106332]))
    tolerance=target.get('placement_tolerance_m',tolerance)
    return dict(kind='color_marker',color=target['color'],target_id=target['target_id'],
                stamp=image_stamp,position_sdk_m=point.tolist(),aligned=error<=tolerance,
                alignment_error_m=error,physical_pose_stamp=physical_stamp,
                placement_tolerance_m=tolerance)
