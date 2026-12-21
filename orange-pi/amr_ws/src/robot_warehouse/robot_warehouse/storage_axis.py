"""Metric differential-drive final placement; no global path or pivot command.

Use the surveyed virtual slot in map and physical robot pose. Forward gains
are expressed per metre travelled, so lowering speed does not change the
spatial convergence of lateral/yaw errors. Reverse corrections use a bounded reverse approach along the same storage
axis, aligning as the differential drive moves backward; no pivot at the slot.
"""
import math

XY_TOL_M = .025
YAW_TOL_RAD = .035
STOP_V_MPS = .010
STOP_W_RADPS = .020


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def clamp(v, lo, hi):
    return min(hi, max(lo, v))


def errors(pose, goal):
    dx, dy = goal[0]-pose[0], goal[1]-pose[1]
    c, s = math.cos(goal[2]), math.sin(goal[2])
    return c*dx+s*dy, -s*dx+c*dy, wrap(pose[2]-goal[2])


def within_goal(pose, goal):
    a, b, h = errors(pose, goal)
    return math.hypot(a, b) <= XY_TOL_M and abs(h) <= YAW_TOL_RAD


def forward_command(pose, goal, max_v, max_w):
    """Approach along the desired axis; never aim at a point behind the AMR.

    Return (v, w, phase). RETRY asks the caller to use only a previously
    travelled approach for reverse correction. Neither RETRY nor DONE emits
    nonzero motion; the latter still needs physical stopped acknowledgement.
    """
    a, b, h = errors(pose, goal)
    if within_goal(pose, goal):
        return 0., 0., 'GOAL'
    # If forward progress cannot correct the remaining pose, do not pivot
    # around the goal or point the robot backwards to try again.
    if a <= XY_TOL_M*.5 or abs(h) >= math.pi/2:
        # Small on-axis overshoot can be corrected with a short straight reverse.
        if a < 0 and abs(b) <= XY_TOL_M*.5 and abs(h) <= YAW_TOL_RAD:
            v = -min(max_v, max(.025, .7*abs(a)))
            w = clamp(abs(v)*(-144.*b-24.*h), -min(max_w,.12), min(max_w,.12))
            return v, w, 'OVERSHOOT'
        return 0., 0., 'RETRY'
    # Feedback in distance domain: y'' + 24 y' + 144 y = 0 for small angles.
    v = min(max_v, max(.025, .7*a))
    w = clamp(v*(144.*b-24.*h), -max_w, max_w)
    return v, w, 'FORWARD'


def reverse_path_command(pose, path, index, max_v, max_w):
    """Reverse the actually travelled final approach, using local lookahead.

    Index only decreases. No generated reverse route and no in-place spin.
    The reverse target is an earlier pose (not the final goal behind us).
    """
    if not path:
        return 0., 0., 0, True
    index = min(max(0, index), len(path)-1)
    while index > 0 and math.dist(pose[:2], path[index][:2]) <= .10:
        index -= 1
    target = path[index]
    dx, dy = target[0]-pose[0], target[1]-pose[1]
    distance = math.hypot(dx, dy)
    if index == 0 and distance <= XY_TOL_M:
        return 0., 0., index, True
    heading = wrap(math.atan2(-dy, -dx)-pose[2])
    # If the earlier approach is not behind the robot, don't drive blindly.
    if abs(heading) >= math.pi/2:
        return 0., 0., index, False
    v = -min(max_v, max(.025, .7*distance))*max(.25, math.cos(heading))
    w = clamp(2.*abs(v)*math.sin(heading)/max(.10, distance), -max_w, max_w)
    return v, w, index, False


STORAGE_RETRY_LIMIT = 4
STORAGE_REVERSE_EXTRA_M = .15


def goal_in_odom(pose_map, pose_odom, goal_map):
    """Freeze the storage axis in odom for one local recovery manoeuvre."""
    d = wrap(pose_odom[2]-pose_map[2])
    c,s = math.cos(d),math.sin(d)
    dx,dy=goal_map[0]-pose_map[0],goal_map[1]-pose_map[1]
    return (pose_odom[0]+c*dx-s*dy, pose_odom[1]+s*dx+c*dy,
            wrap(goal_map[2]+d))


def reverse_recovery_standoff(along, initial_standoff, retry):
    """Retry 1/2/3/4 from 40/45/50/55 cm for the nominal 40 cm entry.

    If the robot is already near the old entry, allow useful reverse travel
    rather than immediately repeating the same failed forward pose.
    """
    limit = initial_standoff + STORAGE_REVERSE_EXTRA_M
    return min(limit, max(initial_standoff + .05*(retry-1), along+.10))


def reverse_axis_command(pose, drop, standoff, max_v, max_w):
    """Back toward a staging point while reducing both yaw and cross error.

    The yaw feedback damps heading in either direction; the cross term changes
    sign for reverse so lateral convergence is stable for differential drive.
    Never emit a pivot, and leave final placement acceptance unchanged.
    """
    a,b,h=errors(pose,drop)
    left=standoff-a
    if left <= XY_TOL_M/2:
        return 0.,0.,True
    if abs(h) >= math.pi/2:
        return 0.,0.,False
    speed=min(max_v,max(.025,.7*left))
    omega=clamp(speed*(-144.*b-24.*h),-max_w,max_w)
    return -speed,omega,False
