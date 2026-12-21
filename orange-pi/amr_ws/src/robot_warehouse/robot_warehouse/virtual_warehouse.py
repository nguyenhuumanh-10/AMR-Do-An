"""Fail-closed, map-derived virtual pallet zones. No ROS dependency.

All poses exist only for this process/session.  Only a genuinely CLOSED wall
perimeter encloses the usable interior: unknown cells and door gaps connect to
the outside, and therefore invalidate the virtual warehouse.
"""
from collections import deque
import math

SLOTS = ('A11', 'A21', 'B11', 'B21')


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class WarehouseMapError(ValueError):
    pass


class Grid:
    def __init__(self, width, height, resolution, ox, oy, oyaw, data,
                 free_threshold=20, wall_threshold=65, require_closed=True):
        if not (3 <= width <= 1000 and 3 <= height <= 1000 and
                width * height <= 120000 and
                0.015 <= resolution <= 0.20 and
                all(math.isfinite(z) for z in (ox, oy, oyaw))):
            raise WarehouseMapError('INVALID_MAP_GEOMETRY')
        if len(data) != width * height or not (0 <= free_threshold < wall_threshold <= 100):
            raise WarehouseMapError('INVALID_MAP_DATA')
        self.w, self.h, self.res = width, height, resolution
        self.ox, self.oy, self.oyaw = ox, oy, oyaw
        self.data = tuple(int(v) for v in data)
        if any(v < -1 or v > 100 for v in self.data):
            raise WarehouseMapError('INVALID_OCCUPANCY_VALUE')
        self.free_threshold = free_threshold
        self.wall_threshold = wall_threshold
        self.c, self.s = math.cos(oyaw), math.sin(oyaw)
        # In supervised demo, an *observed free* map cell may be traversed
        # without requiring the entire building perimeter to be closed.
        # UNKNOWN (-1), walls and out-of-map cells remain blocked.
        self.require_closed = bool(require_closed)
        self.interior = (self._closed_interior() if self.require_closed else
                         bytes(int(0 <= cell <= self.free_threshold)
                               for cell in self.data))

    def _closed_interior(self):
        # Exterior floods through FREE and UNKNOWN. Any open door or wall gap
        # connects the room to the outside. Eight-neighbour: diagonal gaps count.
        w, h = self.w, self.h
        visited = bytearray(w*h)
        q = deque()
        for y in range(h):
            for x in (0, w-1):
                k = y*w+x
                if self.data[k] < self.wall_threshold and not visited[k]:
                    visited[k]=1; q.append(k)
        for x in range(w):
            for y in (0, h-1):
                k=y*w+x
                if self.data[k] < self.wall_threshold and not visited[k]:
                    visited[k]=1; q.append(k)
        while q:
            k=q.popleft(); x,y=k%w,k//w
            for dy in (-1,0,1):
                for dx in (-1,0,1):
                    if dx == dy == 0: continue
                    nx,ny=x+dx,y+dy
                    if 0 <= nx < w and 0 <= ny < h:
                        j=ny*w+nx
                        if not visited[j] and self.data[j] < self.wall_threshold:
                            visited[j]=1; q.append(j)
        return bytes(1 if (not visited[k] and 0 <= self.data[k] <=
                           self.free_threshold) else 0 for k in range(w*h))

    def cell(self, x, y):
        dx,dy=x-self.ox,y-self.oy
        u=self.c*dx+self.s*dy
        v=-self.s*dx+self.c*dy
        return int(math.floor(u/self.res)),int(math.floor(v/self.res))

    def center(self, cx, cy):
        u,v=(cx+.5)*self.res,(cy+.5)*self.res
        return self.ox+self.c*u-self.s*v, self.oy+self.s*u+self.c*v

    def safe(self,x,y):
        cx,cy=self.cell(x,y)
        return (0<=cx<self.w and 0<=cy<self.h and
                bool(self.interior[cy*self.w+cx]))

    def safe_circle(self,x,y,radius):
        # Rasterize disk plus full-cell discretization margin.
        t=radius+0.7072*self.res
        # Test centers of every cell intersecting the expanded circle.
        cx,cy=self.cell(x,y)
        reach=int(math.ceil(t/self.res))+2
        rr=t*t
        for iy in range(cy-reach,cy+reach+1):
            for ix in range(cx-reach,cx+reach+1):
                px,py=self.center(ix,iy)
                if (px-x)**2+(py-y)**2 <= rr:
                    if not (0 <= ix < self.w and 0 <= iy < self.h and
                            self.interior[iy*self.w+ix]):
                        return False
        return self.safe(x,y)

    def safe_box(self,x,y,yaw,half_length,half_width,margin):
        # Conservative: inflate rectangle by physical gap + diagonal cell error.
        a=half_length+margin+0.7072*self.res
        b=half_width+margin+0.7072*self.res
        step=self.res/2
        nx=int(math.ceil(2*a/step)); ny=int(math.ceil(2*b/step))
        c,s=math.cos(yaw),math.sin(yaw)
        for i in range(nx+1):
            dx=-a+2*a*i/nx
            for j in range(ny+1):
                dy=-b+2*b*j/ny
                if not self.safe(x+c*dx-s*dy,y+s*dx+c*dy):
                    return False
        return True


def build_reachable(grid, home, robot_radius):
    """Conservative center-cell navigation reachability with robot radius."""
    hx,hy=grid.cell(home[0],home[1]); w,h=grid.w,grid.h
    # HOME is a coordinate reference, not necessarily the CURRENT start of a
    # planned route. After pickup, the robot may be far from HOME while SLAM
    # has unknown cells around the original pose. Start at the supplied
    # current pose and only require its map center to have been observed free.
    # Nav2 itself checks actual robot footprint along the path.
    if not (0 <= hx < w and 0 <= hy < h and grid.safe(*home[:2])):
        raise WarehouseMapError('REACHABILITY_SEED_NOT_IN_OBSERVED_FREE_SPACE')
    valid={}
    def check(ix,iy):
        if ix<0 or iy<0 or ix>=w or iy>=h: return False
        k=iy*w+ix
        if k not in valid:
            cx,cy=grid.center(ix,iy)
            # Only relax clearance immediately around the robot's CURRENT
            # position. All storage poses and final approach corridors retain
            # full geometry validation; an unknown center is never traversed.
            escape=math.hypot(cx-home[0],cy-home[1]) <= robot_radius + 2*grid.res
            valid[k]=grid.safe(cx,cy) and (
                escape or grid.safe_circle(cx,cy,robot_radius))
        return valid[k]
    start=hy*w+hx
    reach={start}; q=deque([start])
    while q:
        k=q.popleft(); x,y=k%w,k//w
        for nx,ny in ((x+1,y),(x-1,y),(x,y+1),(x,y-1)):
            j=ny*w+nx
            if 0<=nx<w and 0<=ny<h and j not in reach and check(nx,ny):
                reach.add(j);q.append(j)
    return reach


def map_to_home(home, pose):
    dx,dy=pose[0]-home[0],pose[1]-home[1]
    c,s=math.cos(home[2]),math.sin(home[2])
    return {'x':c*dx+s*dy,'y':-s*dx+c*dy,
            'yaw':wrap(pose[2]-home[2])}


def validate_slot_group(grid, home, outer, settings, reach=None):
    """Validate slot group along HOME Y+, facing +90deg from HOME yaw."""
    head = wrap(home[2] + math.pi/2)
    c, sn = math.cos(head), math.sin(head)
    pitch = float(settings['slot_pitch_m'])
    gap = float(settings['wall_gap_m'])
    p_w = float(settings['pallet_width_m'])
    p_l = float(settings['pallet_depth_m'])
    robot_w = float(settings['robot_width_m'])
    robot_l = float(settings['robot_length_m'])
    stand = float(settings['storage_standoff_m'])
    if (not 0.05 <= gap <= 0.10 or pitch < p_l+0.05 or stand < 0.25
            or max(p_w, p_l, robot_w, robot_l) > 1.5):
        raise WarehouseMapError('INVALID_WAREHOUSE_DIMENSIONS')
    poses = {}
    for suffix, advance in (('21', 0.0), ('11', pitch)):
        x, y = outer[0] + c*advance, outer[1] + sn*advance
        if (not grid.safe_box(x, y, head, p_l/2, p_w/2, gap)
                or not grid.safe_box(x, y, head, robot_l/2, robot_w/2, gap)):
            return None
        n = max(2, int(math.ceil(stand/(grid.res/2))))
        for j in range(n+1):
            d = stand*j/n
            ax, ay = x-c*d, y-sn*d
            if not grid.safe_box(ax, ay, head, robot_l/2, robot_w/2, 0.0):
                return None
        ax, ay = x-c*stand, y-sn*stand
        ix, iy = grid.cell(ax, ay)
        if reach is not None and iy*grid.w+ix not in reach:
            return None
        poses[suffix] = (x, y, head)
    clearance = pitch - (robot_l/2+p_l/2)
    if clearance < -1e-9:
        return None
    return poses


def _project_pair(home, settings, center_y):
    """HOME Y+ warehouse layout, with configurable HOME X+ offset.

    A center HOME (X=x_offset,Y=center_y), B center HOME
    (X=x_offset+width+gap,Y=center_y). The offset is measured along HOME X+,
    which is the ROBOT'S ORIGINAL FORWARD direction, NOT global map X.
    Slot 21 is near HOME; 11 is farther along HOME Y+. Both are yaw +90deg.
    """
    if not all(math.isfinite(v) for v in home):
        raise WarehouseMapError('INVALID_HOME')
    gap = float(settings['wall_gap_m'])
    pitch = float(settings['slot_pitch_m'])
    p_w = float(settings['pallet_width_m'])
    x_gap = float(settings['warehouse_x_gap_m'])
    x_offset = float(settings.get('warehouse_x_offset_m', 0.0))
    center_separation = p_w + x_gap
    if (not math.isfinite(x_offset) or not 0.0 <= x_offset <= 2.0
            or not 0.05 <= gap <= 0.10
            or pitch < float(settings['pallet_depth_m']) + 0.05
            or not 0.05 <= x_gap <= 2.0
            or not 0.1 < p_w <= 1.0
            or not 0.2 <= center_y <= 20.0
            or settings.get('warehouse_axes') != 'home_y_plus'):
        raise WarehouseMapError('INVALID_WAREHOUSE_DIMENSIONS')
    result = {}
    # warehouse forward (along slot depth) is HOME +Y
    new_yaw = wrap(home[2] + math.pi/2)
    c, sn = math.cos(new_yaw), math.sin(new_yaw)
    # Anchor BOTH warehouses at HOME X + offset, converted to actual map XY.
    # Do not shift global-map X directly: HOME yaw can be non-zero.
    shifted_home_x = home[0] + math.cos(home[2])*x_offset
    shifted_home_y = home[1] + math.sin(home[2])*x_offset
    for key, right_offset in (('A', 0.0), ('B', -center_separation)):
        for suffix, forward in (('21', center_y - pitch/2),
                                ('11', center_y + pitch/2)):
            x = shifted_home_x + c*forward - sn*right_offset
            y = shifted_home_y + sn*forward + c*right_offset
            pose = (x, y, new_yaw)
            result[key+suffix] = {'map_pose': pose,
                                  'home_pose': map_to_home(home, pose)}
    return result


def propose_virtual_warehouse(home, settings):
    """Preview only: proposed geometry is not automatically navigable."""
    return _project_pair(home, settings, float(settings['preferred_y_m']))


def backoff_unoccupied_slots(home, settings, slots, occupied, active_slot, *, step_m=None):
    """One HOME -Y step. Never move a slot holding a physical pallet.

    Before the first delivery move the entire layout. Afterwards move only
    empty slots in the current region; an occupied slot and the other region
    retain their locations. Keep at least the configured intra-region pitch.
    A None result means the existing layout limits leave no such step.
    This is placement geometry, not a motion or map-clearance certification.
    """
    keys = ('A11', 'A21', 'B11', 'B21')
    if active_slot not in keys or occupied.get(active_slot, False):
        return None
    step = float(settings['backoff_step_m'] if step_m is None else step_m)
    min_y = float(settings['min_y_m'])
    pitch = float(settings['slot_pitch_m'])
    if not (0.05 <= step <= 0.20 and math.isfinite(min_y) and
            math.isfinite(pitch) and pitch > 0.0):
        raise WarehouseMapError('INVALID_WAREHOUSE_BACKOFF')
    if set(slots) != set(keys):
        return None
    moving = (set(keys) if not any(occupied.get(k, False) for k in keys)
              else {k for k in keys if k[0] == active_slot[0]
                    and not occupied.get(k, False)})
    candidate = {}
    c, sn = math.cos(home[2]), math.sin(home[2])
    for k in keys:
        previous = slots[k]['home_pose']
        x = float(previous['x'])
        y = float(previous['y']) - (step if k in moving else 0.0)
        yaw = float(previous['yaw'])
        if not all(math.isfinite(v) for v in (x, y, yaw)):
            return None
        if k in moving and y < min_y - 1e-8:
            return None
        if k not in moving:
            candidate[k] = slots[k]
            continue
        candidate[k] = {
            'home_pose': {'x': x, 'y': y, 'yaw': yaw},
            'map_pose': (home[0] + c*x - sn*y,
                         home[1] + sn*x + c*y, wrap(home[2]+yaw)),
        }
    for region in ('A', 'B'):
        inner = candidate[region+'11']['home_pose']['y']
        outer = candidate[region+'21']['home_pose']['y']
        if inner - outer < pitch - 1e-8:
            return None
    return candidate


def choose_virtual_warehouse(grid, home, settings, start=None):
    """Back off along HOME Y+ only; keep two-zone transverse gap fixed."""
    if not all(math.isfinite(v) for v in home):
        raise WarehouseMapError('INVALID_HOME')
    target = float(settings['preferred_y_m'])
    pitch = float(settings['slot_pitch_m'])
    min_y = float(settings['min_y_m']) + pitch/2
    step = float(settings.get('backoff_step_m', 0.10))
    if not (0.05 <= step <= 0.20 and 0.10 < min_y <= target <= 20.0):
        raise WarehouseMapError('INVALID_WAREHOUSE_BACKOFF')
    if sum(grid.interior) < 100:
        raise WarehouseMapError('NO_CLOSED_WALL_INTERIOR')
    radius = math.hypot(float(settings['robot_length_m'])/2,
                        float(settings['robot_width_m'])/2) + float(settings['wall_gap_m'])
    reachable = build_reachable(grid, start if start is not None else home, radius)
    count = int(math.floor((target-min_y)/step+1e-8))
    for n in range(count+1):
        candidate = _project_pair(home, settings, target - n*step)
        verified = {}
        for region in ('A','B'):
            outer = candidate[region+'21']['map_pose'][:2]
            group = validate_slot_group(grid, home, outer, settings, reachable)
            if group is None:
                break
            for suffix, pose in group.items():
                verified[region+suffix] = {
                    'map_pose': pose, 'home_pose': map_to_home(home, pose)}
        if len(verified) != 4:
            continue
        lateral_gap = float(settings['pallet_width_m']) + float(settings['warehouse_x_gap_m'])
        if lateral_gap < max(float(settings['robot_width_m']),
                             float(settings['pallet_width_m'])):
            raise WarehouseMapError('A_B_ZONES_OVERLAP')
        return verified
    raise WarehouseMapError('NO_SAFE_Y_PLUS_ZONE_AFTER_BACKOFF')


def validate_existing(grid, home, settings, slots, occupied=None, start=None):
    """Revalidate stationary warehouse approach goals; never move frozen slots."""
    occupied = occupied or {}
    reach = build_reachable(grid, start if start is not None else home,
        math.hypot(settings['robot_length_m']/2,
                   settings['robot_width_m']/2)+settings['wall_gap_m'])
    target_yaw = wrap(home[2] + math.pi/2)
    c, sn = math.cos(target_yaw), math.sin(target_yaw)
    gap = settings['wall_gap_m']
    stand = settings['storage_standoff_m']
    for key, slot in slots.items():
        x, y, yaw = slot['map_pose']
        if not all(math.isfinite(v) for v in (x,y,yaw)):
            raise WarehouseMapError('FROZEN_POSE_INVALID_'+key)
        if abs(wrap(yaw-target_yaw)) > 1e-5:
            raise WarehouseMapError('FROZEN_HEADING_CHANGED_'+key)
        if occupied.get(key):
            continue
        if (not grid.safe_box(x,y,yaw,settings['pallet_depth_m']/2,
                              settings['pallet_width_m']/2,gap)
            or not grid.safe_box(x,y,yaw,settings['robot_length_m']/2,
                                 settings['robot_width_m']/2,gap)):
            raise WarehouseMapError('FROZEN_DROP_BLOCKED_'+key)
        n = max(2,int(math.ceil(stand/(grid.res/2))))
        for j in range(n+1):
            d = stand*j/n
            ax,ay = x-c*d,y-sn*d
            if not grid.safe_box(ax,ay,yaw,settings['robot_length_m']/2,
                                 settings['robot_width_m']/2,0.0):
                raise WarehouseMapError('FROZEN_APPROACH_BLOCKED_'+key)
        ax,ay=x-c*stand,y-sn*stand
        ix,iy=grid.cell(ax,ay)
        if iy*grid.w+ix not in reach:
            raise WarehouseMapError('FROZEN_APPROACH_UNREACHABLE_'+key)
    return True
