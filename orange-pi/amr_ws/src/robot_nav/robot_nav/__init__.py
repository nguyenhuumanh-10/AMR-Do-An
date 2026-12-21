"""Navigation planning helpers for target-directed exploration.

Exploration runs *during* the current delivery mission via Nav2 and the
existing mission's action client, never as a separate explore-first mission.
This Python library creates no ROS node and publishes no cmd_vel.
"""
