"""ROS side of push_aside: the observation buffer (pose selector) and the push action, turned into the plain callables
that `push_flow.push_aside_flow` takes. Kept apart from the flow so that the flow is testable without ROS."""
from typing import Callable, Dict, List, Optional

import rospy

from .push_result import Observed

# the motion-level result fields the flow reads; the action message names them the same way
RESULT_FIELDS = ('outcome', 'reason', 'contact_made', 'direction', 'intended_length', 'intended_displacement',
                 'contact_point', 'contact_strategy', 'pusher_travel', 'candidates_evaluated', 'candidates_feasible',
                 'rejections', 'plans_tried', 'secondary_objects', 'edge_margin_violated', 'scene_restored')


def split_id(object_id: str):
    class_id, instance = object_id.rsplit('_', 1)
    return class_id, int(instance)


class Observer:
    """observe(): perceive the table the object stands on, then read every stored object. The perceive server clears the
    table's stored poses itself before it looks, so what is read afterwards was seen by this observation (an object that was
    not seen again is not in the selector any more). A quick view is asked for explicitly: one view from the observation pose,
    so the arm does not move after it and the camera position read afterwards is the one of the picture."""
    def __init__(self, perception, table_of: Callable[[str], Optional[str]], object_id: str,
                 closed_set: Callable[[str], bool]):
        self.perception, self.table_of, self.object_id, self.closed_set = perception, table_of, object_id, closed_set

    def __call__(self) -> List[Observed]:
        table = self.table_of(self.object_id)
        if not table:
            raise RuntimeError('%s is not on a known table' % self.object_id)
        text = self.perception.perceive([table], view='quick')
        if not str(text or '').startswith('success'):       # 'failed:', 'partial:' or no text: not a usable observation
            raise RuntimeError(text or 'the perceive of %s returned no text' % table)
        resp = self.perception._call_pose_selector_service(self.perception.pose_selector_get_all_poses_srv_name,
                                                           self.perception.pose_selector_get_all_poses_srv)
        out = []
        for o in resp.poses.objects:
            oid = '%s_%d' % (o.class_id, o.instance_id)
            p, sz = o.pose.position, o.size
            size = (sz.x, sz.y, sz.z) if (sz.x or sz.y or sz.z) else None
            out.append(Observed(oid, str(o.class_id), (p.x, p.y, p.z), size, self.closed_set(oid)))
        return out


def make_observer(perception, table_of, object_id, closed_set) -> Observer:
    return Observer(perception, table_of, object_id, closed_set)


def make_store(perception) -> Callable[[Observed], None]:
    """Writes a measured pose back to the pose selector (replacing the entry of the same id)."""
    from object_pose_msgs.msg import ObjectList, ObjectPose
    from pose_selector.srv import PoseUpdate

    def store(o: Observed) -> None:
        # the observation came from the selector itself, so the stored frame is its own global frame
        resp = perception._call_pose_selector_service(perception.pose_selector_get_all_poses_srv_name,
                                                      perception.pose_selector_get_all_poses_srv)
        cur = next((x for x in resp.poses.objects if '%s_%d' % (x.class_id, x.instance_id) == o.object_id), None)
        if cur is None:
            raise RuntimeError('%s vanished from the pose selector' % o.object_id)
        cur.pose.position.x, cur.pose.position.y, cur.pose.position.z = o.position
        lst = ObjectList()
        lst.header = resp.poses.header
        lst.objects = [cur]
        srv = rospy.ServiceProxy(perception.pose_selector_get_all_poses_srv_name.rsplit('/', 1)[0] + '/pose_selector_update',
                                 PoseUpdate)
        srv(lst)
    return store


def make_remove(perception) -> Callable[[str], None]:
    from pose_selector.srv import PoseDeleteRequest

    def remove(object_id: str) -> None:
        class_id, instance = split_id(object_id)
        perception._call_pose_selector_service(perception.pose_selector_delete_srv_name, perception.pose_selector_delete_srv,
                                               PoseDeleteRequest(class_id=class_id, instance_id=instance))
    return remove


TERMINAL_STATES = (2, 3, 4, 5, 8, 9)       # actionlib: PREEMPTED, SUCCEEDED, ABORTED, REJECTED, RECALLED, LOST
CANCELLED_ON_REQUEST = 'cancelled on request'


def _wait_terminal(client, seconds: float, sleep=None) -> bool:
    """True when the goal reached a terminal state within `seconds` (the arm is no longer being commanded)."""
    import time
    sleep = sleep or time.sleep
    deadline = time.monotonic() + seconds
    while True:
        if client.get_state() in TERMINAL_STATES:
            return True
        if time.monotonic() >= deadline:
            return False
        sleep(0.1)


def make_pusher(client_factory: Callable[[], object], goal_from_dict: Callable[[Dict], object],
                result_to_dict: Callable[[object, str], Dict], timeout: float,
                wait_for_result: Callable, settle_s: float = 60.0, sleep=None,
                cancelled: Optional[Callable[[], bool]] = None) -> Callable[[Dict], Dict]:
    """push(goal dict) -> result dict via the grasplan push action. A missing server is an EXECUTION_FAILURE without
    contact. After the goal was sent, a timeout, a cancel or any exception cancels the goal and WAITS (bounded) for it to be
    terminal before anything may move the arm again; not terminal in time = `no_observe` (the arm may still move)."""
    def stopped(client, reason: str) -> Dict:
        client.cancel_goal()
        if _wait_terminal(client, settle_s, sleep):
            return {'outcome': 'EXECUTION_FAILURE', 'reason': reason, 'contact_made': True, 'cancelled': True}
        return {'outcome': 'EXECUTION_FAILURE', 'contact_made': True, 'no_observe': True,
                'reason': '%s; the push did not stop within %.0f s, the arm may still be moving' % (reason, settle_s)}

    def push(goal: Dict) -> Dict:
        client = client_factory()
        if not client.wait_for_server(timeout=rospy.Duration.from_sec(2.0)):
            return {'outcome': 'EXECUTION_FAILURE', 'reason': 'the push action server is not available',
                    'contact_made': False}
        if cancelled is not None and cancelled():       # a cancel that came while the server was looked for or the object seen
            return {'outcome': 'EXECUTION_FAILURE', 'reason': CANCELLED_ON_REQUEST, 'contact_made': False, 'cancelled': True}
        try:
            client.send_goal(goal_from_dict(goal))
        except Exception as e:                  # nothing was sent, or it is unknown whether it was
            return stopped(client, 'sending the push goal failed: %s' % e)
        try:
            done, why = wait_for_result(client, timeout)
            if not done:
                return stopped(client, '%s, goal cancelled' % why)
            text = (client.get_goal_status_text() or '').strip()
            if text == CANCELLED_ON_REQUEST or client.get_state() in (2, 8):
                # ended preempted: the server's own result says whether the fingers touched the object; only without a
                # result contact is assumed
                res = client.get_result()
                contact = True
                if res is not None:
                    try:
                        contact = bool(result_to_dict(res, text).get('contact_made'))
                    except Exception:
                        contact = True
                return {'outcome': 'EXECUTION_FAILURE', 'reason': text or CANCELLED_ON_REQUEST, 'contact_made': contact,
                        'cancelled': True}
            return result_to_dict(client.get_result(), text)
        except BaseException as e:               # a read error or a ROS interrupt after the goal was sent
            out = stopped(client, 'the push result could not be read: %s' % e)
            if not isinstance(e, Exception):
                raise
            return out
    return push


def frame_of(perception) -> str:
    """the frame the pose selector stores poses in (its own global reference frame parameter)"""
    node = perception.pose_selector_get_all_poses_srv_name.rsplit('/', 1)[0]
    return str(rospy.get_param(node + '/global_reference_frame', 'world'))


def goal_from_dict(goal: Dict):
    """PushObjectGoal from the flow's goal dict (the server reads poses and sizes from the pose selector itself)."""
    from geometry_msgs.msg import PointStamped, Vector3
    from grasplan.msg import PushObjectGoal
    g = PushObjectGoal()
    g.object_id = goal['object_id']
    g.purpose = goal['purpose']
    g.distance = float(goal['distance'] or 0.0)                  # 0 = automatic
    hint = goal.get('direction_hint') or [0.0, 0.0, 0.0]
    g.direction_hint = Vector3(*([float(v) for v in hint] + [0.0])[:3])
    g.allow_side_collisions = False                              # never sent: the action refuses it, and no caller may ask
    g.allow_unknown_space = bool(goal['allow_unknown_space'])
    vp = goal.get('view_point')
    g.view_point = PointStamped()
    if vp:
        g.view_point.header.frame_id = goal.get('view_frame', '')
        g.view_point.point.x, g.view_point.point.y, g.view_point.point.z = vp
    return g


def _vec(v):
    return [v.x, v.y, v.z] if v is not None and hasattr(v, 'x') else None


# Phrases of the skill's reason text that say the arm is left standing or may still move after a stop that was not a cancel
# (travel watch, abort, timeout). A look after such a stop is an arm move, so the flow must not make one. A test pins each
# phrase against the skill's source text.
NO_LOOK_PHRASES = ('arm left at contact', 'no way back was started', 'the way back stopped')


def result_to_dict(result, status_text: str) -> Dict:
    """flow result dict from a PushObjectResult; the status text fills a missing reason."""
    if result is None:
        # a server that died or threw may have touched the object: contact assumed, the old pose is not kept
        return {'outcome': 'EXECUTION_FAILURE', 'reason': status_text or 'the push action returned no result',
                'contact_made': True, 'no_observe': True}      # the arm state is unknown: no look (a look moves the arm)
    out = {'outcome': result.outcome, 'reason': result.reason or status_text, 'contact_made': bool(result.contact_made),
           'frame_id': str(getattr(result, 'frame_id', '') or ''),
           'direction': _vec(result.direction), 'intended_length': float(result.intended_length),
           'intended_displacement': _vec(result.intended_displacement), 'contact_point': _vec(result.contact_point),
           'contact_strategy': result.contact_strategy, 'pusher_travel': float(result.pusher_travel),
           'candidates_evaluated': int(result.candidates_evaluated), 'candidates_feasible': int(result.candidates_feasible),
           'rejections': dict(zip(result.rejection_reasons, [int(c) for c in result.rejection_counts])),
           'plans_tried': int(result.plans_tried), 'secondary_objects': list(result.secondary_objects),
           'edge_margin_violated': bool(result.edge_margin_violated), 'scene_restored': bool(result.scene_restored),
           'phase_seconds': dict(zip(result.phase_names, [float(t) for t in result.phase_seconds])),
           'unknown_clutter_checked': bool(result.unknown_clutter_checked),
           'reachability': str(getattr(result, 'reachability', '')),
           'table_polygon': [[p.x, p.y, p.z] for p in result.table_polygon],
           'edge_margin': float(result.edge_margin),
           'octomap_stamp': result.octomap_stamp.to_sec() if hasattr(result.octomap_stamp, 'to_sec') else None}
    if out['outcome'] == 'EXECUTION_FAILURE' and out['contact_made'] and any(p in (out['reason'] or '') for p in NO_LOOK_PHRASES):
        out['no_observe'] = True     # the arm stands at the contact point or may still move: no look (a look moves the arm)
    return out


class Viewpoint:
    """viewpoint(): where the camera is now, in `target_frame`, or None (no frame set / no transform). The latest transform is
    the right one here: the pose selector never stamps its pose list, and a quick table perceive ends at the observation pose
    with no arm motion after the picture. `source` says so and goes into the result."""
    SOURCE = 'latest transform, not at the capture'
    MAX_AGE_S = 2.0          # older than this = the camera frame is not being published: no position, no push

    def __init__(self, buffer, frame: str, target_frame: str):
        self.buffer, self.frame, self.target_frame, self.source = buffer, frame, target_frame, ''

    def __call__(self):
        if not self.frame:
            return None
        try:
            tf = self.buffer.lookup_transform(self.target_frame, self.frame, rospy.Time(0), rospy.Duration(1.0))
            t = tf.transform.translation
            stamp = getattr(getattr(tf, 'header', None), 'stamp', None)
            # a transform that stopped being published (the tf of a dead driver stays in the buffer): no camera position
            if stamp is not None and stamp.to_sec() > 0.0 and (rospy.Time.now() - stamp).to_sec() > self.MAX_AGE_S:
                self.source = ''
                return None
        except Exception:
            self.source = ''
            return None
        self.source = self.SOURCE
        return [t.x, t.y, t.z]


_TF_BUFFER = []        # one buffer with its listener for the process: a new one per call would leak a subscriber each time


def make_viewpoint(frame: str, target_frame: str):
    if not frame:
        return Viewpoint(None, '', target_frame)
    if not _TF_BUFFER:
        import tf2_ros
        buf = tf2_ros.Buffer()
        _TF_BUFFER.append((buf, tf2_ros.TransformListener(buf)))
    return Viewpoint(_TF_BUFFER[0][0], frame, target_frame)


def make_ready(client_factory: Callable[[], object], name: str, wait_s: float = 5.0) -> Callable[[], str]:
    """ready(): '' when the push action server is there, else the reason (asked before the first observation)"""
    def ready() -> str:
        client = client_factory()
        if client.wait_for_server(timeout=rospy.Duration.from_sec(wait_s)):
            return ''
        return 'the push action server %s is not available' % name
    return ready
