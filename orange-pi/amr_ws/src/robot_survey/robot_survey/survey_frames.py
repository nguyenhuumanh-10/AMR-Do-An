"""Pure 2D frame conversions for the initial pallet survey.

HOME: origin is the frozen robot starting position, +X is frozen HOME heading.
ROAD: same origin, +X follows the LiDAR-estimated aisle heading.
Both are expressed in the ROS map coordinate system. Do not conflate them.
"""
import math


def wrap(yaw):
    return math.atan2(math.sin(yaw), math.cos(yaw))


def map_to_frame(home_map, frame_yaw_map, map_pose):
    """Map pose -> local pose for specified axis, origin at HOME position."""
    dx = float(map_pose[0]) - float(home_map[0])
    dy = float(map_pose[1]) - float(home_map[1])
    c, s = math.cos(frame_yaw_map), math.sin(frame_yaw_map)
    return {'x': c*dx + s*dy, 'y': -s*dx + c*dy,
            'yaw': wrap(float(map_pose[2]) - frame_yaw_map)}


def frame_to_map(home_map, frame_yaw_map, x, y=0., yaw=0.):
    """Local pose whose axis is frame_yaw_map -> map."""
    c, s = math.cos(frame_yaw_map), math.sin(frame_yaw_map)
    return (float(home_map[0]) + c*x - s*y,
            float(home_map[1]) + s*x + c*y,
            wrap(frame_yaw_map + yaw))


def home_to_road_xy(home_map, road_yaw_map, x_home, y_home):
    """Coordinates for the same point in ROAD instead of HOME."""
    delta = float(home_map[2]) - float(road_yaw_map)
    c, s = math.cos(delta), math.sin(delta)
    return c*x_home - s*y_home, s*x_home + c*y_home


def road_to_home_xy(home_map, road_yaw_map, x_road, y_road):
    """Coordinates for the same point in HOME instead of ROAD."""
    delta = float(road_yaw_map) - float(home_map[2])
    c, s = math.cos(delta), math.sin(delta)
    return c*x_road - s*y_road, s*x_road + c*y_road
