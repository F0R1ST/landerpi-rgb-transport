"""Check a retained route against current whole-cell rectangular geometry."""
import math
from .footprint_clearance import footprint_cells


def valid_remaining_path(grid, path, pose, footprint):
    if not path or len(path)>2000 or len(pose)!=3:
        return False
    if not all(len(p)==3 and all(math.isfinite(v) for v in p) for p in [pose,*path]):
        return False
    nearest=min(range(len(path)),key=lambda i:math.dist(pose[:2],path[i][:2]))
    points=[pose,*path[nearest:]]
    # Bound work and reject a disconnected path instead of holding it.
    if math.dist(pose[:2],path[nearest][:2])>.3:
        return False
    total=0
    corner=math.hypot(*footprint)/2
    work=0
    def body_clear(sample,body):
        if not 0<=grid.value_at(*sample[:2])<99:return False
        for col,row in footprint_cells(grid,sample,body):
            if not (0<=col<grid.width and 0<=row<grid.height):return False
            if not 0<=grid.data[row*grid.width+col]<100:return False
        return True

    def interval_clear(a,b,depth=0):
        nonlocal work
        work+=1
        if work>10000:return False
        distance=math.dist(a[:2],b[:2])
        turn=math.remainder(b[2]-a[2],2*math.pi)
        mid=((a[0]+b[0])/2,(a[1]+b[1])/2,a[2]+turn/2)
        # The midpoint rectangle expanded by this displacement bounds every
        # intervening body, including translation and each rotating corner.
        margin=(distance+corner*abs(turn))/2
        if body_clear(mid,tuple(v+2*margin for v in footprint)):return True
        # An enclosing box can touch unknown space behind a body that is moving
        # away. Refine that interval instead of treating the box as the sweep.
        # Never accept an unresolved interval or alter an occupied/unknown cell.
        if depth>=12 or not body_clear(mid,footprint):return False
        return interval_clear(a,mid,depth+1) and interval_clear(mid,b,depth+1)

    if not body_clear(pose,footprint):return False
    for a,b in zip(points,points[1:]):
        distance=math.dist(a[:2],b[:2])
        turn=math.atan2(math.sin(b[2]-a[2]),math.cos(b[2]-a[2]))
        count=max(1,math.ceil(distance/.01),math.ceil(abs(turn)/.03))
        total+=count
        if total>3000:return False
        previous=a
        for k in range(count+1):
            t=k/count
            sample=(a[0]+t*(b[0]-a[0]),a[1]+t*(b[1]-a[1]),a[2]+t*turn)
            if not body_clear(sample,footprint):return False
            if k and not interval_clear(previous,sample):return False
            previous=sample
    return True
