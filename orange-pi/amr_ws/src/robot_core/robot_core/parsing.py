"""ROS-independent mission input validation."""
import json
import math

def safe_json(value):
    try:
        result = json.loads(value)
    except (TypeError, ValueError):
        return None
    return result if isinstance(result, dict) else None

def finite_pose(d):
    if not isinstance(d, dict):
        return False
    try:
        return all(
            math.isfinite(float(d[k]))
            for k in ('x', 'y', 'yaw')
        )
    except (ValueError, TypeError, KeyError):
        return False
