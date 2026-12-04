"""Fixed-heading XY paths around measured boxes; unknown space is searchable."""
import heapq
import math
from .grid import Grid, _rectangle_clearance_mask
from .footprint_clearance import footprint_cells


def corner_path(grid, path):
    """Remove same-direction collinear cell centers without cutting corners."""
    if len(path)<3:return tuple(path)
    cells=[grid.cell(*point) for point in path]
    # The controller skips path[0]; keep its actual first driven waypoint too.
    points=list(path[:2])
    for i in range(2,len(path)-1):
        a,b,c=cells[i-1:i+2]
        dx,dy=b[0]-a[0],b[1]-a[1]
        ex,ey=c[0]-b[0],c[1]-b[1]
        if dx*ey!=dy*ex or dx*ex+dy*ey<=0:points.append(path[i])
    points.append(path[-1])
    return tuple(points)


def obstructed(grid, pose, goal, footprint):
    distance=math.hypot(goal.x-pose[0],goal.y-pose[1])
    steps=max(1,math.ceil(distance/(grid.resolution/2)))
    for i in range(steps+1):
        t=i/steps
        sample=(pose[0]+t*(goal.x-pose[0]),pose[1]+t*(goal.y-pose[1]),pose[2])
        for col,row in footprint_cells(grid,sample,footprint):
            if (0<=col<grid.width and 0<=row<grid.height and
                    grid.data[row*grid.width+col]==100):return True
    return False


def translation_path(grid, pose, goal, footprint):
    """A* through observed free cells, with the full rectangle at fixed yaw."""
    start=grid.cell(*pose[:2]);end=grid.cell(goal.x,goal.y)
    padding=math.ceil(1./grid.resolution)
    x0=max(0,min(start[0],end[0])-padding);y0=max(0,min(start[1],end[1])-padding)
    x1=min(grid.width,max(start[0],end[0])+padding+1)
    y1=min(grid.height,max(start[1],end[1])+padding+1)
    if not (x0<=start[0]<x1 and y0<=start[1]<y1 and x0<=end[0]<x1 and y0<=end[1]<y1):return None
    c,s=math.cos(grid.origin_yaw),math.sin(grid.origin_yaw)
    ox=grid.origin_x+(c*x0-s*y0)*grid.resolution
    oy=grid.origin_y+(s*x0+c*y0)*grid.resolution
    values=tuple(grid.data[y*grid.width+x] for y in range(y0,y1) for x in range(x0,x1))
    grid=Grid(x1-x0,y1-y0,grid.resolution,ox,oy,grid.origin_yaw,values)
    obstacle=Grid(grid.width,grid.height,grid.resolution,ox,oy,grid.origin_yaw,
                  tuple(100 if v==100 else 0 for v in values))
    angle=pose[2]-grid.origin_yaw
    extra=grid.resolution*(abs(math.cos(angle))+abs(math.sin(angle)))
    clear=_rectangle_clearance_mask(obstacle,tuple(v+extra for v in footprint),angle)
    allowed=[bool(clear[i] and 0<=v<=20) for i,v in enumerate(values)]
    start=(start[1]-y0)*grid.width+start[0]-x0
    end=(end[1]-y0)*grid.width+end[0]-x0
    if not allowed[start] or not allowed[end]:return None
    todo=[(0.,start)];cost={start:0.};parent={}
    while todo:
        _,current=heapq.heappop(todo)
        if current==end:break
        col,row=current%grid.width,current//grid.width
        for dx,dy in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)):
            x,y=col+dx,row+dy
            if not (0<=x<grid.width and 0<=y<grid.height):continue
            nxt=y*grid.width+x
            if not allowed[nxt]:continue
            if dx and dy and (not allowed[row*grid.width+x] or not allowed[y*grid.width+col]):continue
            score=cost[current]+math.hypot(dx,dy)
            if score>=cost.get(nxt,math.inf):continue
            cost[nxt]=score;parent[nxt]=current
            heapq.heappush(todo,(score+math.hypot(x-end%grid.width,y-end//grid.width),nxt))
    if end not in cost:return None
    cells=[end]
    while cells[-1]!=start:cells.append(parent[cells[-1]])
    cells.reverse()
    points=[pose[:2]]
    # Keep corners, so the controller follows the detour instead of its chord.
    previous=None
    for i in range(1,len(cells)):
        direction=(cells[i]%grid.width-cells[i-1]%grid.width,cells[i]//grid.width-cells[i-1]//grid.width)
        if previous is not None and direction!=previous:points.append(grid.world(cells[i-1]%grid.width,cells[i-1]//grid.width))
        previous=direction
    points.append(grid.world(end%grid.width,end//grid.width))
    points.append((goal.x,goal.y))
    return tuple(points)
