#!/usr/bin/env python3

import functools
from typing import List, Optional
import rospy
import actionlib
from robot_api.extensions import Arm

from grasplan.msg import PickObjectAction, PickObjectGoal, PlaceObjectAction
from grasplan.msg import PlaceObjectGoal, InsertObjectAction, InsertObjectGoal, InsertObjectResult
from mobipick_api.action_wait import wait_for_result
from mobipick_api.push_flow import push_aside_flow
from mobipick_api.push_result import PushResult

CANCELLED_ON_REQUEST = 'cancelled on request'
GOAL_PREEMPTED, GOAL_RECALLED = 2, 8  # actionlib_msgs/GoalStatus values


def _cancellable(method):
    """a cancel request belongs to one command: none is left over from the last one, and when the command ends
    (whatever way) there is nothing in progress any more to cancel"""
    @functools.wraps(method)
    def wrapper(self, *args, **kwargs):
        self._cancel_requested = False
        try:
            return method(self, *args, **kwargs)
        finally:
            self._active_action_client = None
    return wrapper


class Manipulation(Arm):
    def __init__(self, namespace: str, connect_manipulation_on_init):
        super().__init__(namespace, connect_manipulation_on_init)
        self.namespace = namespace
        # why the last pick/place/insert succeeded or failed (the grasplan action status text, a timeout or a missing
        # server), for callers that need more than the returned bool, e.g. to tell a person why a pick failed
        self.last_manipulation_message = ''
        # action client of the pick, place or insert in progress, for cancel_manipulation() from another thread
        self._active_action_client = None
        self._cancel_requested = False

    def attach_push_perception(self, perception, closed_set=None) -> None:
        '''hand over the Perception object push_aside observes with (Robot does this once it has built both)'''
        self._push_perception = perception
        self._push_closed_set = closed_set or (lambda object_id: False)

    def cancel_manipulation(self) -> bool:
        '''ask the server of the pick, place or insert in progress to stop; False when none is in progress. A cancel that
        comes before the goal is sent (while the action server is still being looked for) stops the command at once.'''
        client = self._active_action_client
        if client is None:
            return False
        self._cancel_requested = True
        client.cancel_goal()
        return True

    def _cancelled_before_sending(self) -> bool:
        if not self._cancel_requested:
            return False
        self.last_manipulation_message = CANCELLED_ON_REQUEST
        return True

    @staticmethod
    def _status_text(action_client) -> str:
        text = (action_client.get_goal_status_text() or '').strip()
        # grasplan answers a cancel with a bare preempted goal: say what happened instead of an empty reason
        get_state = getattr(action_client, 'get_state', None)
        if not text and get_state is not None and get_state() in (GOAL_PREEMPTED, GOAL_RECALLED):
            return CANCELLED_ON_REQUEST
        return text

    @_cancellable
    def pick_object(self, object_to_pick: str, support_surface_name: str, planning_scene_ignore_list: Optional[List[str]] = None,
                    timeout: float=50.0, pick_object_server_name: str='pick_object') -> bool:
        '''
        planning_scene_ignore_list : a list of objects that are inside e.g. a box. If you want to pick the box and has
        objects inside it will fail because it is in collision with multiple objects that are inside it.
        By adding those objects to the planning_scene_ignore_list you will be able to pick a box that has one or many items.
        e.g. multimeter_1 and relay_1 are inside the box klt_2, then planning_scene_ignore_list=[multimeter_1, relay_1]
             object_to_pick=klt_2, support_surface_name='table_1'
        '''
        if planning_scene_ignore_list is None:
            planning_scene_ignore_list = []
        self.last_manipulation_message = ''
        pick_object_server_name = self.namespace + pick_object_server_name
        action_client = actionlib.SimpleActionClient(pick_object_server_name, PickObjectAction)
        self._active_action_client = action_client
        rospy.loginfo(f'waiting for {pick_object_server_name} action server')
        if action_client.wait_for_server(timeout=rospy.Duration.from_sec(2.0)):
            rospy.loginfo(f'found {pick_object_server_name} action server')
            goal = PickObjectGoal()
            goal.object_name = object_to_pick
            goal.support_surface_name = support_surface_name
            for obj in planning_scene_ignore_list:
                goal.ignore_object_list.append(obj)
            rospy.loginfo(f'sending -> pick {object_to_pick} from {support_surface_name}')
            if len(goal.ignore_object_list) > 0:
                rospy.loginfo(f'the following objects: {goal.ignore_object_list} will not be added to the planning scene')
            else:
                rospy.loginfo('all objects are taken into account in planning scene')
            rospy.loginfo(f'sending goal to {pick_object_server_name} action server')
            if self._cancelled_before_sending():
                return False
            action_client.send_goal(goal)
            rospy.loginfo(f'waiting for result from {pick_object_server_name} action server')
            # gives up early when the grasplan server dies instead of waiting the whole timeout
            done, reason = wait_for_result(action_client, timeout)
            if done:
                result: InsertObjectResult = action_client.get_result()
                self.last_manipulation_message = self._status_text(action_client)
                rospy.loginfo(f'{pick_object_server_name} is done with execution, resuĺt was = "{result}"')
                if result.success:
                    rospy.loginfo(f'Succesfully picked {object_to_pick}')
                    return True
                else:
                    rospy.logerr(f'Failed to pick {object_to_pick}')
            else:
                rospy.logerr(f'Failed to pick {object_to_pick}: {reason}')
                # Cancel so the server stops instead of moving the arm after the caller gave up
                action_client.cancel_goal()
                self.last_manipulation_message = f'{reason}, goal cancelled'
        else:
            rospy.logerr(f'action server {pick_object_server_name} not available')
            self.last_manipulation_message = f'action server {pick_object_server_name} not available'
        return False

    @_cancellable
    def place_object(self, support_surface_name: str, observe_before_place: bool=False, timeout: float=50.0,
                     place_object_server_name: str='place_object') -> bool:
        self.last_manipulation_message = ''
        place_object_server_name = self.namespace + place_object_server_name
        action_client = actionlib.SimpleActionClient(place_object_server_name, PlaceObjectAction)
        self._active_action_client = action_client
        rospy.loginfo(f'waiting for {place_object_server_name} action server')
        if action_client.wait_for_server(timeout=rospy.Duration.from_sec(2.0)):
            rospy.loginfo(f'found {place_object_server_name} action server')
            goal = PlaceObjectGoal()
            goal.support_surface_name = support_surface_name
            goal.observe_before_place = observe_before_place
            rospy.loginfo(f'sending place goal to {place_object_server_name} action server')
            if self._cancelled_before_sending():
                return False
            action_client.send_goal(goal)
            rospy.loginfo(f'waiting for result from {place_object_server_name} action server')
            # gives up early when the grasplan server dies instead of waiting the whole timeout
            done, reason = wait_for_result(action_client, timeout)
            if done:
                result: InsertObjectResult = action_client.get_result()
                self.last_manipulation_message = self._status_text(action_client)
                rospy.loginfo(f'{place_object_server_name} is done with execution, resuĺt was = "{result}"')
                if result.success:
                    rospy.loginfo('Succesfully placed object')
                    return True
                else:
                    rospy.logerr('Failed to place object')
            else:
                rospy.logerr(f'Failed to place object: {reason}')
                # Cancel so the server stops instead of moving the arm after the caller gave up
                action_client.cancel_goal()
                self.last_manipulation_message = f'{reason}, goal cancelled'
        else:
            rospy.logerr(f'action server {place_object_server_name} not available')
            self.last_manipulation_message = f'action server {place_object_server_name} not available'
        return False

    @_cancellable
    def insert_object(self, container: str, observe_before_insert: bool=False, timeout: float=50.0,
                      insert_object_server_name: str='insert_object') -> bool:
        self.last_manipulation_message = ''
        insert_object_server_name = self.namespace + insert_object_server_name
        action_client = actionlib.SimpleActionClient(insert_object_server_name, InsertObjectAction)
        self._active_action_client = action_client
        rospy.loginfo(f'waiting for {insert_object_server_name} action server')
        if action_client.wait_for_server(timeout=rospy.Duration.from_sec(2.0)):
            rospy.loginfo(f'found {insert_object_server_name} action server')
            goal = InsertObjectGoal()
            goal.support_surface_name = container
            goal.observe_before_insert = observe_before_insert
            rospy.loginfo(f'sending insert goal to {insert_object_server_name} action server')
            if self._cancelled_before_sending():
                return False
            action_client.send_goal(goal)
            rospy.loginfo(f'waiting for result from {insert_object_server_name} action server')
            # gives up early when the grasplan server dies instead of waiting the whole timeout
            done, reason = wait_for_result(action_client, timeout)
            if done:
                result: InsertObjectResult = action_client.get_result()
                self.last_manipulation_message = self._status_text(action_client)
                rospy.loginfo(f'{insert_object_server_name} is done with execution, resuĺt was = "{result}"')
                if result.success:
                    rospy.loginfo(f'Succesfully inserted object')
                    return True
                else:
                    rospy.logerr(f'Failed to insert object')
                    return False
            else:
                rospy.logerr(f'Failed to insert object: {reason}')
                # Cancel so the server stops instead of moving the arm after the caller gave up
                action_client.cancel_goal()
                self.last_manipulation_message = f'{reason}, goal cancelled'
                return False
        else:
            rospy.logerr(f'action server {insert_object_server_name} not available')
            self.last_manipulation_message = f'action server {insert_object_server_name} not available'
        return False

    @_cancellable
    def push_aside(self, object_id: str, purpose: str = 'reveal', distance: Optional[float] = None,
                   direction_hint: Optional[List[float]] = None,
                   allow_unknown_space: bool = False, observe_before: bool = True, timeout: float = 120.0,
                   push_object_server_name: str = 'push_object') -> PushResult:
        '''push `object_id` away on its table with the arm (purpose 'reveal': uncover what it hides; 'reposition': move
        it by `distance` along `direction_hint`). Observes first, pushes, observes again and returns a PushResult whose
        outcome comes only from that new observation (SUCCESS, PARTIAL_SUCCESS, NO_DISPLACEMENT, NO_FEASIBLE_PUSH,
        INSUFFICIENT_PERCEPTION, EXECUTION_FAILURE, VERIFICATION_FAILURE); objects seen only after the push are listed
        apart in `revealed_objects`. The measured pose replaces the stored one. Needs the grasplan push action, which
        refuses goals while its feature flag is off. Never raises: the reason is in the result.'''
        try:
            from mobipick_api import push_adapters as pa
            perception = getattr(self, '_push_perception', None)
            if perception is None:
                return PushResult(outcome='INSUFFICIENT_PERCEPTION', object_id=object_id,
                                  reason='push_aside has no perception attached to observe with')
            from grasplan.msg import PushObjectAction
            name = self.namespace + push_object_server_name
            self.last_manipulation_message = ''

            def table_of(oid):
                for fact in perception.semantic_env_rep.get_facts():
                    if fact.name == 'on' and fact.values[0] == oid:
                        return fact.values[1]
                return None

            # one client, registered before anything happens, so a cancel during the first observation reaches this push
            client = actionlib.SimpleActionClient(name, PushObjectAction)
            self._active_action_client = client
            client_factory = lambda: client                                   # noqa: E731
            cancelled = lambda: self._cancel_requested                        # noqa: E731
            observer = pa.make_observer(perception, table_of, object_id, self._push_closed_set)
            frame = pa.frame_of(perception)
            pusher = pa.make_pusher(client_factory, pa.goal_from_dict, pa.result_to_dict, timeout, wait_for_result,
                                    cancelled=cancelled)
            viewpoint = pa.make_viewpoint(rospy.get_param('~push_viewpoint_frame',
                                                          self.namespace.strip('/') + '/eef_main_cam_depth_optical_frame'),
                                          frame)
            result = push_aside_flow(object_id, frame, observer, pusher, pa.make_store(perception),
                                     pa.make_remove(perception), purpose, distance, direction_hint, False,
                                     allow_unknown_space, observe_before, viewpoint=viewpoint,
                                     ready=pa.make_ready(client_factory, name), cancelled=cancelled)
            self.last_manipulation_message = result.reason or result.outcome
            return result
        except Exception as e:      # imports, frames, anything outside the flow: the reason is the answer, never a raise
            rospy.logerr(f'push_aside failed: {e}')
            self.last_manipulation_message = f'push_aside failed: {e}'
            return PushResult(outcome='EXECUTION_FAILURE', object_id=object_id,
                              reason=f'push_aside failed before or after the push: {e}')
