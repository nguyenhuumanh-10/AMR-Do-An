"""Entry point for the AMR mission coordinator.

Task Manager owns mission state and coordination, NOT motion, warehouse,
survey, docking or Navigation mathematics. These behaviors have one owner
in their respective packages. No duplicate cmd_vel publisher is created.
"""
import rclpy
from rclpy.node import Node

from robot_task_manager.runtime import TaskRuntimeMixin
from robot_task_manager.mission import MissionFlowMixin
from robot_nav.task_navigation import NavigationTaskMixin
from robot_base_io.behaviors import BaseIOBehaviorMixin
from robot_session.behaviors import SessionBehaviorMixin
from robot_pallet.task_handoff import PalletNavHandoffMixin
from robot_motion_controller.behaviors import MotionBehaviorMixin
from robot_warehouse.behaviors import WarehouseBehaviorMixin
from robot_warehouse.warehouse_routes import WarehouseRouteMixin
from robot_nav.behaviors import ExplorationBehaviorMixin
from robot_survey.behaviors import SurveyBehaviorMixin
from robot_pallet.behaviors import PalletBehaviorMixin


class RobotTaskManager(TaskRuntimeMixin, MissionFlowMixin,
                       BaseIOBehaviorMixin, SessionBehaviorMixin,
                       NavigationTaskMixin, PalletNavHandoffMixin,
                       MotionBehaviorMixin, WarehouseBehaviorMixin,
                       WarehouseRouteMixin, ExplorationBehaviorMixin,
                       SurveyBehaviorMixin, PalletBehaviorMixin, Node):
    """Only mission coordinator node. Behaviors remain single-owner libraries."""


def main(args=None):
    rclpy.init(args=args)

    node = RobotTaskManager()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.stop_motion()
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
