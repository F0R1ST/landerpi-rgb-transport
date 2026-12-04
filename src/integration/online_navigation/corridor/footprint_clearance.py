"""Unknown-only coverage of the current body, not a synthetic laser observation.

Nav2 already clears its current padded footprint. Use rectangle/square SAT to
cover boundary squares consistently across the SLAM and rolling costmap grids.
Never erase a measured obstacle, infer free rays, or clear a future footprint.
"""
import math
from .grid import Grid


def footprint_cells(grid, pose, footprint):
    """Yield every square touching the rectangle, including out-of-map cells."""
    if (len(pose) != 3 or len(footprint) != 2 or
            not all(math.isfinite(v) for v in (*pose, *footprint)) or
            min(footprint) <= 0):
        raise ValueError('Invalid footprint clearing geometry')
    x,y,yaw=pose;length,width=footprint
    angle=yaw-grid.origin_yaw;c,s=math.cos(angle),math.sin(angle)
    # Cell centers relative to the rectangle are tested on both rectangle
    # axes and both grid axes. A cell must actually intersect the current
    # configured footprint; no radial halo is added.
    half=grid.resolution/2;projected=half*(abs(c)+abs(s))
    ex=(abs(c)*length+abs(s)*width)/2+half
    ey=(abs(s)*length+abs(c)*width)/2+half
    gc,gs=math.cos(grid.origin_yaw),math.sin(grid.origin_yaw)
    dx,dy=x-grid.origin_x,y-grid.origin_y
    gx,gy=gc*dx+gs*dy,-gs*dx+gc*dy
    for row in range(math.floor((gy-ey)/grid.resolution),
                     math.floor((gy+ey)/grid.resolution)+1):
        for col in range(math.floor((gx-ex)/grid.resolution),
                         math.floor((gx+ex)/grid.resolution)+1):
            px=(col+.5)*grid.resolution-gx;py=(row+.5)*grid.resolution-gy
            if (abs(px)<=ex and abs(py)<=ey and
                    abs(c*px+s*py)<=length/2+projected and
                    abs(-s*px+c*py)<=width/2+projected):
                yield col,row


def clear_footprint_unknown(grid, pose, footprint):
    data=list(grid.data)
    for col,row in footprint_cells(grid,pose,footprint):
        if 0<=col<grid.width and 0<=row<grid.height:
            i=row*grid.width+col
            if data[i]==-1:data[i]=0
    return Grid(grid.width,grid.height,grid.resolution,grid.origin_x,
                grid.origin_y,grid.origin_yaw,tuple(data))
