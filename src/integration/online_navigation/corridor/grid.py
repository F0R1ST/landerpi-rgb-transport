"""Conservative known-space reachability, independent of ROS/Nav2."""
from collections import deque
from dataclasses import dataclass
import math
import heapq


@dataclass(frozen=True)
class Grid:
    width: int
    height: int
    resolution: float
    origin_x: float
    origin_y: float
    origin_yaw: float
    data: tuple

    def __post_init__(self):
        if (self.width <= 0 or self.height <= 0 or
                self.width * self.height > 1_000_000 or
                len(self.data) != self.width * self.height or
                not all(math.isfinite(v) for v in
                        (self.resolution, self.origin_x, self.origin_y, self.origin_yaw)) or
                self.resolution <= 0 or any(v < -1 or v > 100 for v in self.data)):
            raise ValueError('Invalid or oversized occupancy grid')

    def world(self, col, row):
        x, y = (col + 0.5) * self.resolution, (row + 0.5) * self.resolution
        c, s = math.cos(self.origin_yaw), math.sin(self.origin_yaw)
        return self.origin_x + c * x - s * y, self.origin_y + s * x + c * y

    def cell(self, x, y):
        c, s = math.cos(self.origin_yaw), math.sin(self.origin_yaw)
        dx, dy = x - self.origin_x, y - self.origin_y
        return (math.floor((c * dx + s * dy) / self.resolution),
                math.floor((-s * dx + c * dy) / self.resolution))

    def value_at(self, x, y):
        col, row = self.cell(x, y)
        if 0 <= col < self.width and 0 <= row < self.height:
            return self.data[row * self.width + col]
        return 100


@dataclass(frozen=True)
class Corridor:
    x: float
    y: float
    yaw: float
    length: float
    half_width: float
    back_margin: float
    enforce_width: bool = True

    def project(self, x, y):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        dx, dy = x - self.x, y - self.y
        return c * dx + s * dy, -s * dx + c * dy

    def contains(self, x, y):
        along, lateral = self.project(x, y)
        return (-self.back_margin <= along <= self.length and
                (not self.enforce_width or abs(lateral) <= self.half_width))


def mask_corridor(grid, lane, unknown_lethal=True):
    # Explicit lethal values survive Humble costmap max-combination/laser clearing.
    # Leaving -1 here would let a local StaticLayer treat unknown as free.
    data = tuple((0 if 0 <= value <= 20 else -1 if value == -1 and not unknown_lethal else 100)
                 if lane.contains(*grid.world(i % grid.width, i // grid.width)) else 100
                 for i, value in enumerate(grid.data))
    return Grid(grid.width, grid.height, grid.resolution, grid.origin_x,
                grid.origin_y, grid.origin_yaw, data)


@dataclass(frozen=True)
class Goal:
    x: float
    y: float
    yaw: float
    path: tuple


def choose_forward_candidate(grid, lane, position, step, min_advance, half_body_width, visited=()):
    """Offer observed forward cells to Nav2, which validates the actual path.

    The SLAM grid alone cannot certify connectivity underneath the scanner.
    Nav2's live costmap supplies laser clearing and footprint collision checks.
    This is a candidate, not a claim that a collision-free path exists.
    """
    origin_s,_=lane.project(*position)
    choices=[]
    for i,value in enumerate(grid.data):
        if not 0 <= value <= 20:
            continue
        x,y=grid.world(i%grid.width,i//grid.width)
        along,lateral=lane.project(x,y)
        advance=along-origin_s
        if (not min_advance <= advance <= step or along>lane.length-half_body_width or
                (lane.enforce_width and abs(lateral)>lane.half_width-half_body_width)):
            continue
        if any(math.hypot(x-vx,y-vy)<=min(.3,step*.4) for vx,vy in visited):
            continue
        choices.append((3*advance-2*abs(lateral),x,y))
    if not choices:
        return None
    _,x,y=max(choices)
    return Goal(x,y,lane.yaw,())


def choose_costmap_goal(grid, lane, position, step, min_advance, radius,
                        visited=(), failed=(), *, stable=False, previous_goal=None,
                        footprint=None, heading=None, min_goal_distance=0., pose_planner=False):
    """Reachable short waypoints toward a forward route, from Nav2's costmap.

    OccupancyGrid costs 99/100 are inscribed/lethal, -1 is unknown. Inflate
    actual lethal cells by the circumscribed body radius, without inflating
    Nav2's inflation a second time. An optional rectangular candidate filter
    uses the current heading; it is not a certificate of turning feasibility.
    Nav2 still validates the actual polygon along every driven trajectory.
    """
    if not all(math.isfinite(v) for v in (*position,step,min_advance,radius,min_goal_distance)):
        raise ValueError('Non-finite route input')
    if not 0 < min_advance < step or radius <= 0 or min_goal_distance < 0:
        raise ValueError('Invalid route dimensions')
    if footprint is not None and (heading is None or not math.isfinite(heading)):
        raise ValueError('Rectangle route requires a finite current heading')
    if pose_planner and footprint is not None:
        raise ValueError('Pose planner cannot use fixed-heading rectangle screening')
    col,row=grid.cell(*position)
    if not (0<=col<grid.width and 0<=row<grid.height):return None
    origin_s,origin_l=lane.project(*position)
    horizon=max(1.5,3*step)
    # Crop before inflation/search: bounded CPU work also bounds command-lease latency.
    extent=horizon+radius+grid.resolution
    cells=math.ceil(extent/grid.resolution)
    x0,y0=max(0,col-cells),max(0,row-cells)
    x1,y1=min(grid.width,col+cells+1),min(grid.height,row+cells+1)
    c,s=math.cos(grid.origin_yaw),math.sin(grid.origin_yaw)
    ox=grid.origin_x+(c*x0-s*y0)*grid.resolution
    oy=grid.origin_y+(s*x0+c*y0)*grid.resolution
    data=tuple(grid.data[y*grid.width+x] for y in range(y0,y1) for x in range(x0,x1))
    grid=Grid(x1-x0,y1-y0,grid.resolution,ox,oy,grid.origin_yaw,data)
    col,row=col-x0,row-y0
    obstacle=Grid(grid.width,grid.height,grid.resolution,ox,oy,grid.origin_yaw,
        tuple(100 if v==100 else 0 for v in data))
    # Reuse the existing SAT rectangle mask. Adding one cell to both dimensions
    # covers the center's +/- half-cell uncertainty in each grid axis: under
    # rotation its projection can reach half_cell*(abs(cos)+abs(sin)).
    if pose_planner:
        # Center cells must still be known and below inscribed cost. Full
        # orientation-dependent body clearance belongs to the SE2 planner,
        # then DWB, not a second fixed-yaw dilation of its costmap.
        clearance=bytearray([1])*len(data)
    elif footprint is None:
        clearance=_circular_clearance_mask(obstacle,radius)
    else:
        angle=heading-grid.origin_yaw
        uncertainty=grid.resolution*(abs(math.cos(angle))+abs(math.sin(angle)))
        clearance=_rectangle_clearance_mask(obstacle,
            tuple(v+uncertainty for v in footprint),angle)
    allowed=bytearray(len(data));coordinates={}
    for i,value in enumerate(data):
        if not clearance[i] or not 0<=value<99:continue
        xy=grid.world(i%grid.width,i//grid.width);a,l=lane.project(*xy)
        if (not lane.contains(*xy) or not origin_s-.5<=a<=origin_s+horizon or
                abs(l-origin_l)>horizon):continue
        # An action can fail because of its heading or a transient plan, not
        # because this region is occupied. Keep failure history out of the
        # transit mask: a .22m disk can otherwise seal a real narrow passage.
        # Endpoint retry exclusion remains below; actual costs/unknown space,
        # the SE2 planner and the driven-footprint checks remain authoritative.
        allowed[i]=1;coordinates[i]=(xy,a,l)
    start=row*grid.width+col
    if not allowed[start]:return None
    # Only protect the still-ahead suffix of a route that remains clear in
    # this costmap. Sample the connector too: an old waypoint is not evidence
    # that a changed obstacle layout still permits reaching it.
    keep_previous = False
    if stable and previous_goal and previous_goal.path:
        nearest = min(range(len(previous_goal.path)),
                      key=lambda k: math.dist(position, previous_goal.path[k]))
        suffix = (tuple(position),) + previous_goal.path[nearest:]
        keep_previous = True
        for a, b in zip(suffix, suffix[1:]):
            samples = max(1, math.ceil(math.dist(a, b)/(grid.resolution/3)))
            last_cell = None
            for k in range(samples+1):
                x = a[0]+(b[0]-a[0])*k/samples
                y = a[1]+(b[1]-a[1])*k/samples
                cx, cy = grid.cell(x, y)
                if not (0 <= cx < grid.width and 0 <= cy < grid.height and allowed[cy*grid.width+cx]):
                    keep_previous = False
                    break
                if last_cell and cx != last_cell[0] and cy != last_cell[1]:
                    if not (allowed[last_cell[1]*grid.width+cx] and allowed[cy*grid.width+last_cell[0]]):
                        keep_previous = False
                        break
                last_cell = (cx, cy)
            if not keep_previous:break
    parent={start:None};cost={start:0.};distance={start:0.};queue=[(0.,start)]
    candidates=[]
    while queue:
        score,i=heapq.heappop(queue)
        if score!=cost[i]:continue
        xy,along,lateral=coordinates[i];advance=along-origin_s
        if advance>=min_advance or (advance>=-.1 and abs(lateral-origin_l)>=.35):
            # History discourages loops, but must not turn known free space into a wall.
            reuse = max((max(0., 1.-math.hypot(xy[0]-x,xy[1]-y)/min(.3,step*.4))
                         for x,y in visited), default=0.)
            candidates.append((4*advance-(2.0 if stable else 1.5)*abs(lateral)-.35*score-.8*reuse,i))
        x,y=i%grid.width,i//grid.width
        for dx,dy in ((1,0),(0,1),(-1,0),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)):
            nx,ny=x+dx,y+dy
            if not (0<=nx<grid.width and 0<=ny<grid.height):continue
            j=ny*grid.width+nx
            if not allowed[j]:continue
            if dx and dy and (not allowed[y*grid.width+nx] or not allowed[ny*grid.width+x]):continue
            segment=grid.resolution*(math.sqrt(2) if dx and dy else 1.)
            travel=distance[i]+segment
            if travel>4*horizon:continue
            direction = 0.
            if stable:
                # Soft preference only: lateral/backward steps remain possible
                # when the known free route around alternating boxes needs them.
                forward = (coordinates[j][1]-coordinates[i][1])/segment
                direction = .8*(1-max(-1., min(1., forward)))
            total=score+segment*(1+2*data[j]/98.+
                (1.2 if stable else .8)*abs(coordinates[j][2])+direction)
            if total>=cost.get(j,float('inf')):continue
            cost[j]=total;distance[j]=travel;parent[j]=i
            heapq.heappush(queue,(total,j))
    for _,end in sorted(candidates,reverse=True):
        indices=[];i=end
        while i is not None:indices.append(i);i=parent[i]
        indices.reverse()
        path=[coordinates[i][0] for i in indices]
        k=next((k for k,i in enumerate(indices) if distance[i]>=step),len(indices)-1)
        gx,gy=path[k]
        # A waypoint already accepted by the controller creates an endless
        # send/succeed loop. Keep endpoint distance separate from axis advance.
        if math.hypot(gx-position[0],gy-position[1])<max(min_advance,min_goal_distance):continue
        if any(math.hypot(gx-x,gy-y)<.22 for x,y in failed):continue
        before=path[max(0,k-2)];after=path[min(len(path)-1,k+3)]
        heading=math.atan2(after[1]-before[1],after[0]-before[0])
        if keep_previous:
            vx, vy = previous_goal.x-position[0], previous_goal.y-position[1]
            remaining = math.hypot(vx, vy)
            # Preempt to extend the active route, not to cut back across its
            # corner before arrival. Once Nav2 finishes, normal replanning
            # resumes without this condition. Invalid old routes are unprotected.
            if remaining > max(min_advance,min_goal_distance):
                extension = ((gx-previous_goal.x)*vx+(gy-previous_goal.y)*vy)/remaining
                if extension < min_advance:
                    return previous_goal
        return Goal(gx,gy,heading,tuple(path[:k+1]))
    return None


def _circular_clearance_mask(grid, radius):
    """Reserve a body disk around occupied squares, including cell uncertainty.

    Use the minimum distance between two *whole* grid squares. This keeps any
    base position within an accepted cell clear, without the square dilation's
    unnecessary diagonal exclusion. Boundary/unknown cells remain blocked.
    """
    w, h, resolution = grid.width, grid.height, grid.resolution
    reach = math.ceil(radius / resolution + 1)
    offsets = [(dx, dy) for dy in range(-reach, reach+1)
               for dx in range(-reach, reach+1)
               if math.hypot(max(abs(dx)-1, 0)*resolution,
                             max(abs(dy)-1, 0)*resolution) <= radius + 1e-12]
    full = (1 << w) - 1
    rows = [full if y in (0, h-1) else
            sum(1 << x for x in range(w) if x in (0, w-1) or
                not 0 <= grid.data[y*w+x] <= 20) for y in range(h)]
    safe = bytearray(w*h)
    for y in range(h):
        blocked = 0
        for dx, dy in offsets:
            if not 0 <= y+dy < h or abs(dx) >= w:
                blocked = full
                break
            row = rows[y+dy]
            if dx > 0:
                blocked |= (row >> dx) | (full ^ (full >> dx))
            else:
                blocked |= (row << -dx) | ((1 << -dx) - 1)
        for x in range(w):
            safe[y*w+x] = not (blocked >> x) & 1
    return safe


def _clearance_mask(grid, radius):
    """Inflate with a conservative square; never underestimate circular radius."""
    w, h = grid.width, grid.height
    safe = bytearray(0 <= v <= 20 for v in grid.data)
    cells = math.ceil(radius / grid.resolution + 0.5) if radius > 0 else 0
    if not cells:
        return safe
    distances = [-1] * (w * h)
    queue = deque()
    for i, free in enumerate(safe):
        x, y = i % w, i // w
        if not free or x == 0 or y == 0 or x == w - 1 or y == h - 1:
            distances[i] = 0
            safe[i] = 0
            queue.append(i)
    while queue:
        i = queue.popleft()
        distance = distances[i] + 1
        if distance > cells:
            continue
        x, y = i % w, i // w
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                nx, ny = x + dx, y + dy
                if not (0 <= nx < w and 0 <= ny < h):
                    continue
                j = ny * w + nx
                if distances[j] == -1:
                    distances[j] = distance
                    safe[j] = 0
                    queue.append(j)
    return safe


def _rectangle_clearance_mask(grid, footprint, angle):
    """Inflate by every grid square touching the oriented rectangle (SAT).

    Row bitsets avoid a Python loop over cells for each footprint offset.
    Nav2 checks the actual polygon at every trajectory pose, including turns.
    """
    length, width = footprint
    if not all(math.isfinite(v) and v > 0 for v in footprint):
        raise ValueError('Invalid rectangle')
    c, s = math.cos(angle), math.sin(angle)
    half_cell = grid.resolution / 2
    extent_x = (abs(c) * length + abs(s) * width) / 2 + half_cell
    extent_y = (abs(s) * length + abs(c) * width) / 2 + half_cell
    rx, ry = math.ceil(extent_x / grid.resolution), math.ceil(extent_y / grid.resolution)
    projected_cell = half_cell * (abs(c) + abs(s))
    offsets = []
    for dy in range(-ry, ry + 1):
        for dx in range(-rx, rx + 1):
            x, y = dx * grid.resolution, dy * grid.resolution
            if (abs(x) <= extent_x + 1e-12 and abs(y) <= extent_y + 1e-12 and
                    abs(c*x+s*y) <= length/2 + projected_cell + 1e-12 and
                    abs(-s*x+c*y) <= width/2 + projected_cell + 1e-12):
                offsets.append((dx, dy))
    w, h = grid.width, grid.height
    full = (1 << w) - 1
    rows = [sum(1 << x for x in range(w) if not 0 <= grid.data[y*w+x] <= 20)
            for y in range(h)]
    safe = bytearray(w * h)
    for y in range(h):
        blocked = 0
        for dx, dy in offsets:
            if not 0 <= y+dy < h or abs(dx) >= w:
                blocked = full
                break
            row = rows[y+dy]
            if dx > 0:
                blocked |= (row >> dx) | (full ^ (full >> dx))
            else:
                blocked |= (row << -dx) | ((1 << -dx) - 1)
        for x in range(w):
            safe[y*w+x] = not (blocked >> x) & 1
    return safe


def choose_goal(grid, lane, position, radius=0.25, step=0.8,
                min_advance=0.2, visited=(), footprint=None):
    """Prefer forward progress, then an unvisited lateral observation position.

    Returned path is for reachability/evidence; Nav2 plans the actual trajectory.
    No unknown traversal, diagonal corner cutting, or arbitrary distant goals.
    """
    if not all(math.isfinite(v) for v in (*position, radius, step, min_advance)):
        raise ValueError('Non-finite planning input')
    if radius < 0 or step <= 0 or min_advance <= 0:
        raise ValueError('Invalid planning distances')
    grid = mask_corridor(grid, lane)
    w, h = grid.width, grid.height
    col, row = grid.cell(*position)
    if not (0 <= col < w and 0 <= row < h):
        return None
    safe = (_rectangle_clearance_mask(grid, footprint, lane.yaw - grid.origin_yaw)
            if footprint else _clearance_mask(grid, radius))
    start = row * w + col
    if not safe[start]:
        return None
    origin_s, origin_l = lane.project(*position)
    queue = deque([start])
    parent = {start: None}
    distance = {start: 0.0}
    forward, lateral = [], []
    while queue:
        i = queue.popleft()
        x, y = grid.world(i % w, i // w)
        along, cross = lane.project(x, y)
        advance = along - origin_s
        fresh = all(math.hypot(x - vx, y - vy) > min(0.3, step * 0.4) for vx, vy in visited)
        score = 3 * advance - 0.5 * abs(cross) - 0.15 * distance[i]
        if fresh and min_advance <= advance <= step:
            forward.append((score, i))
        elif (fresh and -0.1 <= advance <= step and
              abs(cross - origin_l) >= max(0.35, min_advance)):
            lateral.append((score, i))
        ix, iy = i % w, i // w
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nx, ny = ix + dx, iy + dy
            if not (0 <= nx < w and 0 <= ny < h):
                continue
            j = ny * w + nx
            if j in parent or not safe[j]:
                continue
            ns, _ = lane.project(*grid.world(nx, ny))
            nd = distance[i] + grid.resolution
            if not (origin_s - 0.5 <= ns <= origin_s + step + grid.resolution):
                continue
            if nd > 4 * step + 2:
                continue
            parent[j], distance[j] = i, nd
            queue.append(j)
    candidates = forward or lateral
    if not candidates:
        return None
    _, best = max(candidates)
    path, current = [], best
    while current is not None:
        path.append(grid.world(current % w, current // w))
        current = parent[current]
    x, y = grid.world(best % w, best // w)
    return Goal(x, y, lane.yaw, tuple(reversed(path)))
