"""Conservative localization of detector boxes in a synchronized RGB-D frame.

Positions are observations, never grasp commands. Existing TF is diagnostic only
until hand-eye calibration and physical measurements have been checked.
"""
import cv2
import numpy as np


def quaternion_rotation(q):
    q = np.asarray(q, dtype=float)
    q /= np.linalg.norm(q)
    x, y, z, w = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def localize(bgr, depth, metadata, detection):
    result = dict(detection)
    result.update(localization_valid=False, grasp_ready=False, calibration_verified=False)
    h, w = depth.shape
    if bgr.shape[:2] != depth.shape:
        result['reason'] = 'RGB and depth dimensions differ'
        return result
    if metadata.get('sync_delta_s', 999) > .05:
        result['reason'] = 'RGB-D timestamps are not synchronized'
        return result
    if metadata.get('driver_parameters', {}).get('align_mode') is not True:
        result['reason'] = 'Driver RGB-D alignment mode not confirmed; 2D detection only'
        return result
    x1, y1, x2, y2 = detection['box_xyxy']
    x1, y1 = max(0, int(np.ceil(x1))), max(0, int(np.ceil(y1)))
    x2, y2 = min(w, int(np.floor(x2))), min(h, int(np.floor(y2)))
    if x2-x1 < 5 or y2-y1 < 5:
        result['reason'] = 'Detection too small for reliable depth sampling'
        return result
    mask = np.zeros((h, w), np.uint8)
    mask[y1:y2, x1:x2] = 255
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    label = detection['label'].lower()
    color_mask = None
    if 'blue' in label:
        color_mask = cv2.inRange(hsv, (85, 65, 25), (135, 255, 255))
    elif 'green' in label:
        color_mask = cv2.inRange(hsv, (35, 65, 25), (85, 255, 255))
    elif 'red' in label:
        color_mask = cv2.inRange(hsv, (0, 65, 25), (10, 255, 255)) | cv2.inRange(hsv, (170, 65, 25), (179, 255, 255))
    if color_mask is not None:
        mask &= color_mask
        count, components, stats, _ = cv2.connectedComponentsWithStats(mask)
        if count < 2:
            result['reason'] = 'No matching color pixels inside the Grounding DINO box'
            return result
        index = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
        mask = np.uint8(components == index) * 255
        method = 'GroundingDINO box + HSV foreground + eroded depth median'
    else:
        margin_x, margin_y = max(2, (x2-x1)//4), max(2, (y2-y1)//4)
        mask[:] = 0
        mask[y1+margin_y:y2-margin_y, x1+margin_x:x2-margin_x] = 255
        method = 'GroundingDINO box central depth patch (object surface unverified)'
    mask = cv2.erode(mask, np.ones((3, 3), np.uint8), iterations=2) > 0
    region_count = int(mask.sum())
    depth_m = depth.astype(float) * metadata['depth_unit_m']
    valid = mask & np.isfinite(depth_m) & (depth_m >= .15) & (depth_m <= 4)
    result.update(depth_sample_count=int(valid.sum()),
                  depth_valid_fraction=float(valid.sum()/max(region_count, 1)), depth_method=method)
    if valid.sum() < 20 or result['depth_valid_fraction'] < .5:
        result['reason'] = 'Insufficient foreground depth; do not substitute background depth'
        return result
    values = depth_m[valid]
    z = float(np.median(values))
    p10, p90 = np.percentile(values, [10, 90])
    result.update(depth_m=z, depth_p10_p90_m=[float(p10), float(p90)])
    if p90-p10 > max(.03, z*.08):
        result['reason'] = 'Depth patch spans multiple surfaces or has excessive spread'
        return result
    ys, xs = np.nonzero(valid & (np.abs(depth_m-z) < max(.008, z*.02)))
    u, v = float(np.median(xs)), float(np.median(ys))
    camera = metadata['rgb_info']
    k = np.array(camera['k']).reshape(3, 3)
    if k[0, 0] <= 0 or k[1, 1] <= 0:
        result['reason'] = 'Camera intrinsics are invalid'
        return result
    ray = cv2.undistortPoints(np.array([[[u, v]]], dtype=np.float64), k,
                              np.asarray(camera['d'], dtype=float)).reshape(2)
    point = np.array([ray[0]*z, ray[1]*z, z])
    result.update(localization_valid=True, sample_pixel=[u, v],
                  point_camera_m=point.tolist(), camera_frame=metadata['rgb_frame'],
                  range_m=float(np.linalg.norm(point)),
                  reason='Approximate surface observation; RGB-D registration and hand-eye accuracy not physically validated',
                  registration_assumption='SDK align_mode=True; depth sampled on RGB pixel grid')
    tf = metadata.get('transforms', {}).get('base_link<-' + metadata['rgb_frame'])
    if tf:
        base = quaternion_rotation(tf['quaternion_xyzw']) @ point + tf['translation']
        result['point_base_link_diagnostic_m'] = base.tolist()
    return result


def annotate(bgr, depth, observations):
    output = bgr.copy()
    preview = cv2.applyColorMap(np.uint8(np.clip(depth.astype(float)/2000, 0, 1)*255), cv2.COLORMAP_TURBO)
    preview[depth == 0] = 0
    for item in observations:
        box = np.array(item['box_xyxy']).round().astype(int)
        x1, y1, x2, y2 = box
        color = (80, 220, 80) if item['localization_valid'] else (0, 190, 255)
        for image in (output, preview):
            cv2.rectangle(image, (x1, y1), (x2, y2), color, 2)
        label = f"{item['label']} {item['score']:.2f}"
        if item['localization_valid']:
            label += f"  Z~{item['depth_m']*100:.1f}cm"
            u, v = map(round, item['sample_pixel'])
            cv2.drawMarker(output, (u, v), (255, 255, 255), cv2.MARKER_CROSS, 12, 2)
        else:
            label += '  depth invalid'
        cv2.putText(output, label, (max(0, x1), min(output.shape[0]-8, max(18, y1-7))),
                    cv2.FONT_HERSHEY_SIMPLEX, .48, color, 1, cv2.LINE_AA)
    return output, preview
