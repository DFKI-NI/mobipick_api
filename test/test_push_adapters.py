import os, sys, types, unittest
from types import SimpleNamespace as NS

rospy = types.ModuleType('rospy')
def _duration(s):
    return s
_duration.from_sec = lambda s: s
rospy.Duration = _duration
sys.modules['rospy'] = rospy
pkg = types.ModuleType('pb'); pkg.__path__ = [os.path.join(os.path.dirname(__file__), '..', 'mobipick_api')]
sys.modules['pb'] = pkg
from pb import push_adapters as pa   # noqa

PRE, SUC, ABT = 1, 3, 4


class Client:
    def __init__(self, states, server=True, text=''):
        self.states, self.server, self.text, self.cancelled, self.sent = list(states), server, text, 0, None

    def wait_for_server(self, timeout=None): return self.server
    def send_goal(self, g):
        if isinstance(self.sent, Exception): raise self.sent
        self.sent = g
    def cancel_goal(self): self.cancelled += 1
    def get_state(self): return self.states.pop(0) if len(self.states) > 1 else self.states[0]
    def get_goal_status_text(self): return self.text
    def get_result(self): return 'RES'


def pusher(client, wait=(True, ''), r2d=lambda r, t: {'outcome': 'EXECUTED_UNVERIFIED'}, settle=0.3):
    return pa.make_pusher(lambda: client, lambda g: g, r2d, 1.0, lambda c, t: wait, settle_s=settle, sleep=lambda s: None)


class T(unittest.TestCase):
    def test_server_missing_is_failure_without_contact(self):
        r = pusher(Client([SUC], server=False))({})
        self.assertEqual((r['outcome'], r['contact_made']), ('EXECUTION_FAILURE', False))

    def test_normal_result_goes_through_result_to_dict(self):
        self.assertEqual(pusher(Client([SUC]))({})['outcome'], 'EXECUTED_UNVERIFIED')

    def test_timeout_cancels_and_waits_for_a_terminal_state(self):
        c = Client([1, 1, 2])             # ACTIVE twice, then PREEMPTED
        r = pusher(c, wait=(False, 'timed out'))({})
        self.assertEqual((c.cancelled, r.get('cancelled'), r.get('no_observe'), r['contact_made']), (1, True, None, True))

    def test_not_terminal_in_time_means_no_observation(self):
        c = Client([1])                   # stays ACTIVE
        r = pusher(c, wait=(False, 'timed out'), settle=0.05)({})
        self.assertTrue(r['no_observe']); self.assertIn('may still be moving', r['reason'])

    def test_cancel_on_request_is_reported_as_cancelled(self):
        r = pusher(Client([PRE], text='cancelled on request'))({})
        self.assertTrue(r['cancelled'])

    def test_exception_after_send_cancels_the_goal_and_assumes_contact(self):
        def boom(r, t): raise ValueError('bad result')
        c = Client([PRE])
        r = pusher(c, r2d=boom)({})
        self.assertEqual((c.cancelled, r['contact_made'], r['outcome']), (1, True, 'EXECUTION_FAILURE'))
        self.assertIn('bad result', r['reason'])

    def test_send_failure_also_cancels(self):
        c = Client([PRE]); c.sent = RuntimeError('no link')
        r = pusher(c)({})
        self.assertEqual((c.cancelled, r['contact_made']), (1, True))


class MorePusher(unittest.TestCase):
    def test_x2_a_cancel_before_the_goal_goes_out_sends_nothing(self):
        c = Client([SUC])
        r = pa.make_pusher(lambda: c, lambda g: g, lambda r, t: {'outcome': 'EXECUTED_UNVERIFIED'}, 1.0,
                           lambda c, t: (True, ''), cancelled=lambda: True)({})
        self.assertEqual((c.sent, r['contact_made'], r['cancelled']), (None, False, True))

    def test_x6_a_preempted_goal_keeps_the_contact_of_its_own_result(self):
        c = Client([PRE], text='cancelled on request')
        r = pusher(c, r2d=lambda res, t: {'outcome': 'EXECUTION_FAILURE', 'contact_made': False})({})
        self.assertEqual((r['cancelled'], r['contact_made']), (True, False))
        c = Client([PRE], text='cancelled on request')
        self.assertTrue(pusher(c, r2d=lambda res, t: {'outcome': 'EXECUTION_FAILURE', 'contact_made': True})({})['contact_made'])
        c = Client([PRE], text='cancelled on request'); c.get_result = lambda: None
        self.assertTrue(pusher(c)({})['contact_made'])                    # no result: contact assumed

    def test_the_default_wait_for_the_arm_to_stop_is_60_seconds(self):
        import inspect
        self.assertEqual(inspect.signature(pa.make_pusher).parameters['settle_s'].default, 60.0)

    def test_ready_names_the_server_when_it_is_missing(self):
        self.assertEqual(pa.make_ready(lambda: Client([SUC]), 'ns/push_object')(), '')
        self.assertIn('ns/push_object', pa.make_ready(lambda: Client([SUC], server=False), 'ns/push_object')())


class Sel:
    """pose selector fake; perceive clears the table's entries itself (the perceive server does) and stores what it saw"""
    def __init__(self, entries):
        self.entries, self.fresh, self.perceived = entries, [], 0
        self.pose_selector_get_all_poses_srv_name, self.pose_selector_get_all_poses_srv = 'n', 's'
        self.views = []
    def perceive(self, targets, view='full'): self.perceived += 1; self.views.append(view); self.entries = list(self.fresh); return 'success: ok'
    def _call_pose_selector_service(self, *a):
        objs = [NS(class_id=c, instance_id=i, pose=NS(position=NS(x=x, y=y, z=z)), size=NS(x=.1, y=.1, z=.1))
                for c, i, x, y, z in self.entries]
        return NS(poses=NS(objects=objs, header=NS()))


class Obs(unittest.TestCase):
    def test_a_vanished_object_is_not_read_back_at_its_old_pose(self):
        sel = Sel([('box', 1, 0, 0, 0.8)]); sel.fresh = []
        obs = pa.make_observer(sel, lambda o: 'table_1', 'box_1', lambda o: False)
        self.assertEqual((obs(), sel.perceived), ([], 1))

    def test_new_entries_are_read_with_their_size_after_a_quick_view(self):
        sel = Sel([]); sel.fresh = [('box', 1, 0.2, 0, 0.8)]
        obs = pa.make_observer(sel, lambda o: 'table_1', 'box_1', lambda o: o == 'box_1')
        out = obs()
        self.assertEqual((out[0].object_id, out[0].closed_set, out[0].size), ('box_1', True, (.1, .1, .1)))
        self.assertEqual(sel.views, ['quick'])               # asked explicitly, never the library default

    def test_unknown_table_and_failed_perceive_raise_with_a_reason(self):
        sel = Sel([])
        with self.assertRaises(RuntimeError):
            pa.make_observer(sel, lambda o: None, 'box_1', lambda o: False)()
        for text in ('failed: camera', 'partial: one of two views', None, ''):         # only 'success' is an observation
            sel.perceive = lambda t, view='quick', text=text: text
            with self.assertRaises(RuntimeError):
                pa.make_observer(sel, lambda o: 't', 'box_1', lambda o: False)()


class Msgs(unittest.TestCase):
    """the goal and the result adapters, field by field, with stub message modules"""
    def setUp(self):
        gm = types.ModuleType('geometry_msgs.msg')
        class V3:
            def __init__(self, x=0.0, y=0.0, z=0.0): self.x, self.y, self.z = x, y, z
        class PS:
            def __init__(self): self.header = NS(frame_id=''); self.point = V3()
        gm.Vector3, gm.PointStamped = V3, PS
        gr = types.ModuleType('grasplan.msg')
        gr.PushObjectGoal = lambda: NS()
        sys.modules.update({'geometry_msgs': types.ModuleType('geometry_msgs'), 'geometry_msgs.msg': gm,
                            'grasplan': types.ModuleType('grasplan'), 'grasplan.msg': gr})

    def goal(self, **kw):
        d = dict(object_id='box_1', purpose='reveal', distance=None, direction_hint=None, allow_side_collisions=True,
                 allow_unknown_space=False, view_point=[0.1, 0.2, 1.0], view_frame='map')
        d.update(kw)
        return pa.goal_from_dict(d)

    def test_goal_fields(self):
        g = self.goal(distance=0.2, direction_hint=[1, 0], allow_unknown_space=True)
        self.assertEqual((g.object_id, g.purpose, g.distance, g.allow_unknown_space), ('box_1', 'reveal', 0.2, True))
        self.assertEqual((g.direction_hint.x, g.direction_hint.y, g.direction_hint.z), (1, 0, 0))
        self.assertEqual((g.view_point.header.frame_id, g.view_point.point.x, g.view_point.point.z), ('map', 0.1, 1.0))

    def test_side_collisions_are_never_sent_and_a_missing_distance_is_automatic(self):
        g = self.goal()
        self.assertFalse(g.allow_side_collisions); self.assertEqual(g.distance, 0.0)
        self.assertFalse(g.allow_unknown_space)                           # off unless the caller asked
        self.assertEqual((g.direction_hint.x, g.direction_hint.y, g.direction_hint.z), (0, 0, 0))

    def test_no_view_point_leaves_the_frame_empty(self):
        g = self.goal(view_point=None)
        self.assertEqual(g.view_point.header.frame_id, '')

    def result(self, **kw):
        v = lambda x, y, z: NS(x=x, y=y, z=z)
        r = NS(outcome='EXECUTED_UNVERIFIED', reason='', contact_made=True, frame_id='map', direction=v(1, 0, 0),
               intended_length=0.2, intended_displacement=v(.2, 0, 0), contact_point=v(0, 0, 0.8), contact_strategy='pad',
               pusher_travel=0.25, candidates_evaluated=9, candidates_feasible=4, rejection_reasons=['edge', 'reach'],
               rejection_counts=[3, 2], plans_tried=1, secondary_objects=['x_1'], edge_margin_violated=False,
               scene_restored=True, phase_names=['plan', 'push'], phase_seconds=[1.5, 3.0], unknown_clutter_checked=True,
               octomap_stamp=NS(to_sec=lambda: 7.0), table_polygon=[v(0, 0, .7), v(1, 0, .7), v(1, 1, .7)], edge_margin=0.05)
        r.__dict__.update(kw)
        return r

    def test_result_fields_are_all_read(self):
        d = pa.result_to_dict(self.result(), '')
        self.assertEqual((d['outcome'], d['contact_made'], d['frame_id'], d['intended_length']), ('EXECUTED_UNVERIFIED', True, 'map', 0.2))
        self.assertEqual((d['direction'], d['contact_point'], d['pusher_travel']), ([1, 0, 0], [0, 0, 0.8], 0.25))
        self.assertEqual((d['rejections'], d['phase_seconds']), ({'edge': 3, 'reach': 2}, {'plan': 1.5, 'push': 3.0}))
        self.assertEqual((d['unknown_clutter_checked'], d['octomap_stamp'], d['edge_margin']), (True, 7.0, 0.05))
        self.assertEqual(d['table_polygon'][1], [1, 0, .7])
        self.assertEqual((d['candidates_evaluated'], d['candidates_feasible'], d['plans_tried'], d['secondary_objects']), (9, 4, 1, ['x_1']))
        self.assertEqual((d['scene_restored'], d['edge_margin_violated']), (True, False))

    def test_a_stop_that_leaves_the_arm_standing_or_moving_forbids_a_look(self):
        self.assertEqual(pa.NO_LOOK_PHRASES, ('arm left at contact', 'no way back was started', 'the way back stopped'))
        for phrase in pa.NO_LOOK_PHRASES:
            d = pa.result_to_dict(self.result(outcome='EXECUTION_FAILURE', reason='the push stopped: x; %s (y)' % phrase), '')
            self.assertTrue(d.get('no_observe'), phrase)

    def test_other_failures_and_other_outcomes_keep_the_look(self):
        for kw in (dict(outcome='EXECUTION_FAILURE', reason='the push stopped: abort; the planning scene was changed back'),
                   dict(outcome='EXECUTION_FAILURE', contact_made=False, reason='arm left at contact'),
                   dict(outcome='EXECUTED_UNVERIFIED', reason='arm left at contact'),
                   dict(outcome='EXECUTION_FAILURE', reason='')):
            self.assertNotIn('no_observe', pa.result_to_dict(self.result(**kw), ''), kw)

    def test_the_phrases_are_the_skills_own_words(self):
        src = os.environ.get('PUSH_SKILL_SRC') or os.path.join(os.path.dirname(__file__), '..', '..', 'grasplan',
                                                               'src', 'grasplan', 'push_aside', 'skill.py')
        if not os.path.exists(src):
            self.skipTest('skill source not found; set PUSH_SKILL_SRC')
        text = open(src).read()
        for phrase in pa.NO_LOOK_PHRASES:
            self.assertIn(phrase, text, phrase)

    def test_no_result_means_contact_assumed(self):
        d = pa.result_to_dict(None, 'server died')
        self.assertEqual((d['outcome'], d['contact_made'], d['reason']), ('EXECUTION_FAILURE', True, 'server died'))
        self.assertTrue(d['no_observe'])                                  # no result: the arm state is unknown, no look

    def test_false_flags_and_an_empty_reason_use_the_status_text(self):
        d = pa.result_to_dict(self.result(contact_made=False, reason='', scene_restored=False, unknown_clutter_checked=False), 'status')
        self.assertEqual((d['contact_made'], d['reason'], d['scene_restored'], d['unknown_clutter_checked']), (False, 'status', False, False))


class View(unittest.TestCase):
    def test_the_latest_camera_position_is_used_and_the_source_is_named(self):
        asked = []
        class Buf:
            def lookup_transform(self, tgt, src, when, dur):
                asked.append((tgt, src, when)); return NS(transform=NS(translation=NS(x=9, y=9, z=9)))
        rospy.Time = lambda t: 'LATEST'
        v = pa.Viewpoint(Buf(), 'cam', 'map')
        self.assertEqual((v(), v.source, asked), ([9, 9, 9], 'latest transform, not at the capture', [('map', 'cam', 'LATEST')]))

    def test_no_frame_or_no_transform_is_none_and_the_source_is_cleared(self):
        class Buf:
            def lookup_transform(self, tgt, src, when, dur): return NS(transform=NS(translation=NS(x=1, y=2, z=3)))
        rospy.Time = lambda t: 'LATEST'
        self.assertIsNone(pa.Viewpoint(Buf(), '', 'map')())
        class Bad:
            def lookup_transform(self, *a): raise RuntimeError('no tf')
        v = pa.Viewpoint(Bad(), 'cam', 'map'); v.source = 'old'
        self.assertIsNone(v()); self.assertEqual(v.source, '')

    def test_a_transform_older_than_two_seconds_is_no_camera_position(self):
        class Now:
            def __init__(self, t): self.t = t
            def to_sec(self): return self.t
            def __sub__(self, o): return Now(self.t - o.t)
        class Buf:
            def __init__(self, stamp): self.stamp = stamp
            def lookup_transform(self, *a):
                return NS(header=NS(stamp=Now(self.stamp)), transform=NS(translation=NS(x=1, y=2, z=3)))
        rospy.Time = type('T', (), {'now': staticmethod(lambda: Now(100.0)), '__new__': lambda c, t: 'LATEST'})
        for stamp, expect in ((99.0, [1, 2, 3]), (97.9, None), (0.0, [1, 2, 3])):     # 0 = a static transform, never stale
            v = pa.Viewpoint(Buf(stamp), 'cam', 'map'); v.source = 'old'
            self.assertEqual(v(), expect, stamp)
            self.assertEqual(bool(v.source), expect is not None)

    def test_one_tf_buffer_serves_every_call(self):
        made = []
        tf2 = types.ModuleType('tf2_ros')
        tf2.Buffer = lambda: made.append('buffer') or NS()
        tf2.TransformListener = lambda b: made.append('listener')
        old = sys.modules.get('tf2_ros'); sys.modules['tf2_ros'] = tf2
        saved = list(pa._TF_BUFFER); del pa._TF_BUFFER[:]
        try:
            a, b = pa.make_viewpoint('cam', 'map'), pa.make_viewpoint('cam', 'map')
            self.assertIs(a.buffer, b.buffer); self.assertEqual(made, ['buffer', 'listener'])
        finally:
            del pa._TF_BUFFER[:]; pa._TF_BUFFER.extend(saved)
            if old is None: del sys.modules['tf2_ros']
            else: sys.modules['tf2_ros'] = old


if __name__ == '__main__':
    unittest.main()
