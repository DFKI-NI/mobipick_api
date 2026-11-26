#!/usr/bin/env python3

import rospy
try:
    from robot_api.ros_wrapper import get_ros_wrapper
except ModuleNotFoundError as exc:
    if exc.name != 'robot_api.ros_wrapper':
        raise
    from robot_api.lib import _init_node
else:
    _init_node = get_ros_wrapper()._init_node
from mobipick_api.navigation import Navigation
from mobipick_api.perception import Perception
from mobipick_api.manipulation import Manipulation
from mobipick_api.gripper import Gripper
from mobipick_api.semantic_environment_rep import SemEnvRep
from mobipick_api.hri import HRI
from mobipick_api.table_matcher import TableMatcher

from ur_dashboard_msgs.srv import GetSafetyMode, GetRobotMode
from ur_dashboard_msgs.msg import SafetyMode, RobotMode


class SafetyStateUnknown(RuntimeError):
    """The UR dashboard could not be asked (service missing or failing): the arm may be stopped, nobody knows."""

class Robot:
    def __init__(self, namespace: str=rospy.get_namespace(), connect_navigation_on_init: bool=False,
            connect_manipulation_on_init: bool=False) -> None:
        _init_node()
        # Make sure namespace naming is correct.
        if not namespace.startswith('/'):
            namespace = '/' + namespace
        if not namespace.endswith('/'):
            namespace += '/'
        self.namespace = namespace
        self.base = Navigation(namespace, connect_navigation_on_init)
        self.arm = Manipulation(namespace, connect_manipulation_on_init)
        self.gripper = Gripper(namespace)
        self.semantic_env_rep = SemEnvRep(namespace)
        self.arm_cam = Perception(namespace, self.arm, self.semantic_env_rep)
        # closed-set classes (identified by id) for the push re-identification; none listed = every object is re-found by
        # place and size (the safe, stricter rule), there is no marker of the detector in the pose selector
        closed_classes = set(rospy.get_param('~push_closed_set_classes', []) or [])
        self.arm.attach_push_perception(self.arm_cam, lambda oid: oid.rsplit('_', 1)[0] in closed_classes)
        self.hri = HRI(namespace)
        self.table_matcher = TableMatcher()

        self._emergency_stop_status = rospy.ServiceProxy(
            f'{self.namespace}ur_hardware_interface/dashboard/get_safety_mode',
            GetSafetyMode)

        self._robot_mode_status = rospy.ServiceProxy(
            f'{self.namespace}ur_hardware_interface/dashboard/get_robot_mode',
            GetRobotMode)

    def emergency_stop_triggered(self) -> bool:
        """Check if the emergency stop has been triggered.

        Returns:
            bool: True if emergency stop is triggered, False otherwise.

        Raises:
            SafetyStateUnknown: the dashboard could not be asked; this is not the same as "no stop".
        """
        try:
            self._emergency_stop_status.wait_for_service(timeout=5.0)
            self._robot_mode_status.wait_for_service(timeout=5.0)
            status_response = self._emergency_stop_status()
            robot_mode_response = self._robot_mode_status()
            return status_response.safety_mode.mode == SafetyMode.ROBOT_EMERGENCY_STOP or robot_mode_response.robot_mode.mode == RobotMode.POWER_OFF
        except (rospy.ServiceException, rospy.ROSException) as e:
            rospy.logerr(f'UR5 Dashboard Safety Mode Service not available: {e}')
            raise SafetyStateUnknown(f'UR dashboard safety mode service not available: {e}') from e

    def protective_stop_triggered(self) -> bool:
        """Check if the arm is in a protective stop (e.g. its cable got entangled or it hit something).

        Unlike the emergency stop it is released on the teach pendant; until then the arm cannot move.

        Returns:
            bool: True while the arm is protective or safeguard stopped, False otherwise.

        Raises:
            SafetyStateUnknown: the dashboard could not be asked; this is not the same as "no stop".
        """
        try:
            self._emergency_stop_status.wait_for_service(timeout=5.0)
            mode = self._emergency_stop_status().safety_mode.mode
            return mode in (SafetyMode.PROTECTIVE_STOP, SafetyMode.SAFEGUARD_STOP)
        except (rospy.ServiceException, rospy.ROSException) as e:
            rospy.logerr(f'UR5 Dashboard Safety Mode Service not available: {e}')
            raise SafetyStateUnknown(f'UR dashboard safety mode service not available: {e}') from e
