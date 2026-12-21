"""Frontier selection independent of Task Manager. No ROS publisher."""
from collections import deque
import math
from robot_warehouse.virtual_warehouse import WarehouseMapError

# Goal-directed, observed-free frontier selection for the supervised demo.
# This is NOT a licence to drive into unknown space. Nav2 routes only to an
# observed, footprint-clear intermediate goal, then SLAM expands the map.
def goal_directed_frontier(grid, current, target, radius, history=()):
    """Pick a *known-free* Nav2 waypoint that advances mapping toward target.

    LiDAR+SLAM keep running during the trip. Unknown cells never become free
    merely because the target lies beyond them. Return None if no distinct
    waypoint exists; Task Manager will perform a measured observation pivot.
    An occupied/unknown map center is not a valid future waypoint.
    """
    if not (all(math.isfinite(z) for z in (*current[:2], *target[:2], radius))
            and 0.20 <= radius <= 1.0):
        raise WarehouseMapError('INVALID_FRONTIER_PARAMETERS')
    if grid.require_closed:
        raise WarehouseMapError('FRONTIER_REQUIRES_KNOWN_FREE_DEMO')
    w,h=grid.w,grid.h
    sx,sy=grid.cell(*current[:2])
    # Near a pallet the current *center* can still be marked unknown by SLAM.
    # Anchor reachability at the nearest observed-free center in the immediate
    # map vicinity; this never creates permission to drive into UNKNOWN.
    starts=[]
    for dy in range(-4,5):
        for dx in range(-4,5):
            x,y=sx+dx,sy+dy
            if 0<=x<w and 0<=y<h and grid.interior[y*w+x]:
                gx,gy=grid.center(x,y)
                if math.hypot(gx-current[0],gy-current[1]) <= 0.25:
                    starts.append((math.hypot(gx-current[0],gy-current[1]), y*w+x))
    if not starts:
        return None
    starts.sort()
    start=starts[0][1]

    # Distance to the unknown frontier / map boundary, in grid cells.
    # This boundary influences waypoint preferences, not motion permission.
    dist=[10**8]*(w*h)
    q=deque()
    for y in range(h):
        for x in range(w):
            k=y*w+x
            if grid.data[k] < 0 or x in (0,w-1) or y in (0,h-1):
                dist[k]=0; q.append(k)
    while q:
        k=q.popleft(); x,y=k%w,k//w
        for nx,ny in ((x+1,y),(x-1,y),(x,y+1),(x,y-1)):
            if 0<=nx<w and 0<=ny<h:
                j=ny*w+nx
                if dist[j]>dist[k]+1:
                    dist[j]=dist[k]+1; q.append(j)

    reachable={start}
    q=deque([(start,0)])
    scored=[]
    tx,ty=target[:2]
    start_goal_dist=math.hypot(tx-current[0],ty-current[1])
    while q:
        k,steps=q.popleft(); x,y=k%w,k//w
        gx,gy=grid.center(x,y)
        travel=math.hypot(gx-current[0],gy-current[1])
        if travel>=0.16:
            # Prefer progress to destination and positions near new unknown
            # space. Suppress already-attempted waypoints, but do not require
            # a fully mapped circular footprint around every frontier cell.
            delta=math.hypot(tx-gx,ty-gy)-start_goal_dist
            revisit=min((math.hypot(gx-a,gy-b) for a,b in history),default=99)
            # Do not retry a previously failed frontier point. The caller
            # observes in place when all known waypoints have been attempted.
            if revisit < 0.22:
                continue
            penalty=0.7 if revisit<0.45 else 0.0
            frontier_dist=dist[k]*grid.res
            edge_preference=max(0.0, frontier_dist-0.45)*0.25
            score=(delta + 0.10*steps*grid.res + penalty + edge_preference)
            scored.append((score,k,gx,gy))
        for nx,ny in ((x+1,y),(x-1,y),(x,y+1),(x,y-1)):
            if 0<=nx<w and 0<=ny<h:
                j=ny*w+nx
                if j not in reachable and grid.interior[j]:
                    reachable.add(j);q.append((j,steps+1))
    if not scored:
        return None
    scored.sort(key=lambda item:item[0])
    # First choice: full observed clearance; fallback: observed center and Nav2
    # controller/costmap decides whether the loaded robot can actually drive.
    # Never lie to Nav2 by marking unknown as free.
    select=None
    for entry in scored[:96]:
        if grid.safe_circle(entry[2],entry[3],radius):
            select=entry; break
    if select is None:
        select=scored[0]
    _,_,gx,gy=select
    yaw=math.atan2(ty-gy,tx-gx)
    return gx,gy,yaw
