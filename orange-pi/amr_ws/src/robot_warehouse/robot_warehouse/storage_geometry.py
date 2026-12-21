"""Pure geometry for live storage placement, separate from path planning.

Existing virtual_slots map_pose/robot_drop_pose semantics are preserved.
The configured loaded length/width are the same envelope Nav2 receives.
Unknown scan points never certify free space. Only positive external hits
can trigger a layout change; the Nav2 costmaps own route feasibility.
"""
import math


def in_frame(point, pose):
    dx, dy = point[0] - pose[0], point[1] - pose[1]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return c*dx + s*dy, -s*dx + c*dy


def to_map(point, pose):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return pose[0] + c*point[0] - s*point[1], pose[1] + s*point[0] + c*point[1]


def storage_goal_obstruction(points_base, scan_pose, goal_pose, settings,
                             occupied_poses=(), *, cargo_offset_x_m=0.0):
    """Return measured occupancy in the target footprint, or None.

    - A hit strictly before the front edge of the *current* envelope
      is not evidence for relocation (it may be carried cargo or chassis).
      It is NOT removed from the Nav2 obstacle layer by this function.
    - A hit elsewhere on the route is not a blocked placement.
    - Occupied pallets are never deleted from the collision geometry.
      Near neighbours outside the goal footprint are not wall-standoff
      violations; a genuine footprint overlap remains an obstruction.
    - No 10 cm blanket inflation is applied to pallet neighbours. The
      warehouse's configured wall gap still applies to its wall layout
      construction; a raw point alone cannot identify a wall.
    """
    if scan_pose is None or goal_pose is None:
        return None
    # The loaded Nav2 envelope is not the physical union at the drop goal.
    # Cargo centre in base_link is pallet_depth/2 - insertion_depth.
    length = float(settings.get('body_length_m', settings['robot_length_m']))
    width = float(settings.get('body_width_m', settings['robot_width_m']))
    pl = float(settings['pallet_depth_m'])
    pw = float(settings['pallet_width_m'])
    hx, hy = length/2, width/2
    cargo_x = float(cargo_offset_x_m)
    front = max(hx, cargo_x + pl/2)
    for px, py in points_base:
        if not (math.isfinite(px) and math.isfinite(py)) or px <= front:
            continue
        point = to_map((px, py), scan_pose)
        gx, gy = in_frame(point, goal_pose)
        body_hit = abs(gx) <= hx and abs(gy) <= hy
        cargo_hit = abs(gx-cargo_x) <= pl/2 and abs(gy) <= pw/2
        if not (body_hit or cargo_hit):
            continue
        for name, placed_pose in occupied_poses:
            sx, sy = in_frame(point, placed_pose)
            if abs(sx) <= pl/2 and abs(sy) <= pw/2:
                return {'kind': 'OCCUPIED_PALLET_OVERLAP', 'pallet': name,
                        'goal_x': gx, 'goal_y': gy}
        return {'kind': 'MEASURED_GOAL_FOOTPRINT_HIT',
                'goal_x': gx, 'goal_y': gy}
    return None
