import os, sys, types, unittest
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
import importlib.util, types
# import the two pure modules without importing the ROS parts of the mobipick_api package
pkg = types.ModuleType('pa'); pkg.__path__ = [os.path.join(os.path.dirname(__file__), '..', 'mobipick_api')]
sys.modules['pa'] = pkg
from pa.push_result import *          # noqa
from pa.push_flow import push_aside_flow   # noqa

BOX = (0.1, 0.1, 0.1)


def obs(i, x, y, cat='box', cs=False):
    return Observed(i, cat, (x, y, 0.8), BOX, cs)


class Fx:
    def __init__(self, before, after, action):
        self.before, self.after, self.action = before, after, action
        self.calls, self.stored, self.removed, self.t = 0, [], [], 0.0

    def observe(self):
        self.calls += 1
        v = self.before if self.calls == 1 else self.after
        if isinstance(v, Exception):
            raise v
        return v

    def push(self, goal):
        if isinstance(self.action, Exception):
            raise self.action
        return self.action

    def run(self, oid='box_1', **kw):
        def clock():
            self.t += 0.1
            return self.t
        kw.setdefault('viewpoint', lambda: [0.0, 0.0, 1.2])
        return push_aside_flow(oid, 'map', self.observe, self.push, self.stored.append, self.removed.append,
                               clock=clock, **kw)


EX = dict(outcome=EXECUTED_UNVERIFIED, direction=[1, 0, 0], intended_length=0.2, contact_made=True)


class T(unittest.TestCase):
    def test_success(self):
        f = Fx([obs('box_1', 0, 0)], [obs('box_1', 0.2, 0), obs('cup_1', 1, 1)], EX)
        r = f.run()
        self.assertEqual(r.outcome, SUCCESS); self.assertEqual(r.reason, '')
        self.assertEqual(r.revealed_objects, ['cup_1']); self.assertEqual(f.stored[0].position[0], 0.2)
        self.assertEqual(r.final_position, [0.2, 0, 0.8])

    def test_partial(self):
        r = Fx([obs('box_1', 0, 0)], [obs('box_1', 0.1, 0)], EX).run()
        self.assertEqual(r.outcome, PARTIAL_SUCCESS); self.assertTrue(r.reason)

    def test_sideways_movement_does_not_count_as_success(self):
        # moved 0.17 m in total but only 0.14 m along the push (0.8 x 0.2 = 0.16 needed): PARTIAL, never SUCCESS
        r = Fx([obs('box_1', 0, 0)], [obs('box_1', 0.14, 0.099)], EX).run()
        self.assertEqual(r.outcome, PARTIAL_SUCCESS); self.assertAlmostEqual(r.actual_length_along_direction, 0.14, 3)

    def test_a_reason_tail_never_starts_with_a_separator(self):
        from pa.push_flow import _tail
        self.assertEqual((_tail('', 'x'), _tail('a', 'x')), ('x', 'a; x'))

    def test_no_displacement(self):
        r = Fx([obs('box_1', 0, 0)], [obs('box_1', 0.005, 0)], EX).run()
        self.assertEqual(r.outcome, NO_DISPLACEMENT)

    def test_no_feasible_push_touches_nothing(self):
        f = Fx([obs('box_1', 0, 0)], [], dict(outcome=NO_FEASIBLE_PUSH, reason='all 5 candidates rejected'))
        r = f.run()
        self.assertEqual((r.outcome, f.calls, f.stored, f.removed), (NO_FEASIBLE_PUSH, 1, [], []))

    def test_insufficient_perception_target_missing(self):
        r = Fx([obs('cup_1', 0, 0)], [], EX).run()
        self.assertEqual(r.outcome, INSUFFICIENT_PERCEPTION)

    def test_insufficient_perception_observe_fails_or_not_asked(self):
        self.assertEqual(Fx(RuntimeError('camera down'), [], EX).run().outcome, INSUFFICIENT_PERCEPTION)
        self.assertEqual(Fx([], [], EX).run(observe_before=False).outcome, INSUFFICIENT_PERCEPTION)

    def test_execution_failure_without_contact_leaves_entry(self):
        f = Fx([obs('box_1', 0, 0)], [], dict(outcome=EXECUTION_FAILURE, reason='protective stop', contact_made=False))
        r = f.run()
        self.assertEqual((r.outcome, f.calls, f.removed, f.stored), (EXECUTION_FAILURE, 1, [], []))

    def test_execution_failure_with_contact_observes_and_fills_final_pose(self):
        f = Fx([obs('box_1', 0, 0)], [obs('box_1', 0.05, 0)],
               dict(EX, outcome=EXECUTION_FAILURE, reason='watchdog stop'))
        r = f.run()
        self.assertEqual(r.outcome, EXECUTION_FAILURE); self.assertEqual(r.final_position, [0.05, 0, 0.8])
        self.assertIn('watchdog stop', r.reason)

    def test_action_raises_is_execution_failure(self):
        self.assertEqual(Fx([obs('box_1', 0, 0)], [], RuntimeError('boom')).run().outcome, EXECUTION_FAILURE)

    def test_verification_failure_removes_entry(self):
        for after in ([], [obs('box_1', 0.2, 0), obs('box_9', 0.21, 0)]):
            f = Fx([obs('box_1', 0, 0)], after, EX)
            r = f.run()
            self.assertEqual(r.outcome, VERIFICATION_FAILURE, after)
            self.assertEqual((f.removed, f.stored, r.final_position), (['box_1'], [], None))
            self.assertIn('perceive again', r.reason)

    def test_observe_after_fails_is_verification_failure(self):
        r = Fx([obs('box_1', 0, 0)], RuntimeError('camera down'), EX).run()
        self.assertEqual(r.outcome, VERIFICATION_FAILURE); self.assertIn('camera down', r.reason)

    def test_displaced_is_not_revealed(self):
        r = Fx([obs('box_1', 0, 0), obs('cup_1', 1, 1)], [obs('box_1', 0.2, 0), obs('cup_1', 1.1, 1)], EX).run()
        self.assertEqual((r.outcome, r.revealed_count), (SUCCESS, 0))

    def test_closed_set_same_id(self):
        f = Fx([Observed('klt_1', 'klt', (0, 0, .8), BOX, True)], [Observed('klt_1', 'klt', (0.5, 0, .8), BOX, True)],
               dict(EX, intended_length=0.5))
        out = push_aside_flow('klt_1', 'map', f.observe, f.push, f.stored.append, f.removed.append,
                               viewpoint=lambda: [0, 0, 1.0])
        self.assertEqual(out.outcome, SUCCESS)

    def test_goal_carries_the_viewpoint_and_the_phases_come_back(self):
        seen = {}
        f = Fx([obs('box_1', 0, 0)], [obs('box_1', 0.2, 0)], dict(EX, phase_seconds={'plan': 1.5}))
        f.push = lambda g: (seen.update(g), f.action)[1]
        r = push_aside_flow('box_1', 'map', f.observe, f.push, f.stored.append, f.removed.append,
                            viewpoint=lambda: [0.1, 0.2, 1.0])
        self.assertEqual(seen['view_point'], [0.1, 0.2, 1.0]); self.assertEqual(seen['view_frame'], 'map')
        self.assertEqual(r.phase_durations_s['plan'], 1.5)

    def test_reveal_without_a_camera_position_is_refused_without_motion(self):
        f = Fx([obs('box_1', 0, 0)], [obs('box_1', 0.2, 0)], EX)
        for vp in (None, lambda: None):
            f.calls = 0
            r = f.run(viewpoint=vp)
            self.assertEqual(r.outcome, INSUFFICIENT_PERCEPTION)
            self.assertEqual(f.calls, 1)
            self.assertIn('hides', r.reason)
        f.calls = 0
        f.calls = 0
        self.assertEqual(f.run(purpose='reposition', viewpoint=None, distance=0.1, direction_hint=[1, 0]).outcome, INSUFFICIENT_PERCEPTION)
        f.calls = 0
        self.assertEqual(f.run(purpose='reposition', viewpoint=lambda: [0, 0, 1.0], distance=0.1, direction_hint=[1, 0]).outcome, SUCCESS)
        f.calls = 0
        self.assertEqual(f.run(allow_unknown_space=True, viewpoint=None).outcome, SUCCESS)

    def test_f1_no_usable_intended_displacement_is_never_success(self):
        for bad in (0.0, None, float('nan'), -0.1, 0.01):
            act = dict(EX, intended_length=bad)
            r = Fx([obs('box_1', 0, 0)], [obs('box_1', 0.2, 0)], act).run()
            self.assertEqual(r.outcome, EXECUTION_FAILURE, bad)
        r = Fx([obs('box_1', 0, 0)], [obs('box_1', 0.2, 0)], dict(EX, direction=[0, 0, 0])).run()
        self.assertEqual(r.outcome, EXECUTION_FAILURE)

    POLY = [[-1, -1], [1, -1], [1, 1], [-1, 1]]

    def test_f2_object_off_the_table_or_at_another_height_fails(self):
        act = dict(EX, table_polygon=self.POLY, edge_margin=0.05, intended_length=2.0)
        r = Fx([obs('box_1', 0, 0)], [obs('box_1', 1.5, 0)], act).run()           # outside the polygon
        self.assertEqual((r.outcome, r.edge_margin_violated), (EXECUTION_FAILURE, True))
        r = Fx([obs('box_1', 0, 0)], [Observed('box_1', 'box', (0.2, 0, 0.0), BOX)], dict(act, intended_length=0.2)).run()
        self.assertEqual(r.outcome, EXECUTION_FAILURE)                              # fell to the floor

    def test_f5_near_the_edge_is_flagged_but_the_outcome_stays(self):
        act = dict(EX, table_polygon=self.POLY, edge_margin=0.05, intended_length=0.9)
        r = Fx([obs('box_1', 0, 0)], [obs('box_1', 0.9, 0)], act).run()           # box radius 0.07 + margin 0.05 > 0.1
        self.assertEqual((r.outcome, r.edge_margin_violated, r.edge_checked), (SUCCESS, True, True))
        self.assertIn('edge', r.reason)
        r = Fx([obs('box_1', 0, 0)], [obs('box_1', 0.2, 0)], dict(act, intended_length=0.2)).run()
        self.assertEqual((r.outcome, r.edge_margin_violated, r.edge_checked), (SUCCESS, False, True))

    def test_f3_open_set_object_may_stop_anywhere_on_the_push_line(self):
        r = Fx([obs('box_1', 0, 0)], [obs('box_7', 0.25, 0.02)], dict(EX, intended_length=0.5)).run()
        self.assertEqual(r.outcome, PARTIAL_SUCCESS)           # 0.25 from both ends but on the line
        r = Fx([obs('box_1', 0, 0)], [obs('box_7', 0.25, 0.3)], dict(EX, intended_length=0.5)).run()
        self.assertEqual(r.outcome, VERIFICATION_FAILURE)      # beside the line

    def test_f4_revealed_ignores_new_ids_of_known_objects_and_the_match(self):
        before = [obs('box_1', 0, 0), obs('cup_1', 1, 1, 'cup')]
        after = [obs('box_9', 0.2, 0), obs('cup_5', 1.02, 1.0, 'cup'), obs('ball_1', 2, 2, 'ball')]
        r = Fx(before, after, EX).run()
        self.assertEqual((r.outcome, r.revealed_objects), (SUCCESS, ['ball_1']))

    def test_f6_the_action_phase_is_named_action(self):
        r = Fx([obs('box_1', 0, 0)], [obs('box_1', 0.2, 0)], EX).run()
        self.assertIn('action', r.phase_durations_s); self.assertNotIn('push', r.phase_durations_s)

    def test_w1_cancelled_or_unsettled_push_makes_no_second_observation(self):
        for extra in (dict(cancelled=True, reason='cancelled on request'), dict(no_observe=True, reason='arm may still move')):
            f = Fx([obs('box_1', 0, 0)], [obs('box_1', 0.2, 0)], dict(outcome=EXECUTION_FAILURE, contact_made=True, **extra))
            r = f.run()
            self.assertEqual((r.outcome, f.calls, f.removed), (EXECUTION_FAILURE, 1, ['box_1']), extra)
            self.assertIn('perceive again', r.reason)

    def test_w2_push_raising_assumes_contact_and_does_not_observe(self):
        f = Fx([obs('box_1', 0, 0)], [obs('box_1', 0.2, 0)], RuntimeError('boom'))
        r = f.run()
        self.assertEqual((r.outcome, f.calls, f.removed), (EXECUTION_FAILURE, 1, ['box_1']))

    def test_w3_match_with_another_id_removes_the_old_entry(self):
        f = Fx([obs('box_1', 0, 0)], [obs('box_7', 0.2, 0)], EX)
        r = f.run()
        self.assertEqual((r.outcome, f.removed, [o.object_id for o in f.stored]), (SUCCESS, ['box_1'], ['box_7']))

    def test_w8_empty_outcome_is_an_execution_failure_without_a_look(self):
        f = Fx([obs('box_1', 0, 0)], [obs('box_1', 0.2, 0)], dict(outcome='', reason=''))
        r = f.run()
        self.assertEqual(r.outcome, EXECUTION_FAILURE); self.assertEqual(f.calls, 1)    # no look: the arm state is unknown
        self.assertTrue(r.reason); self.assertIn('perceive again', r.reason); self.assertEqual(f.removed, ['box_1'])

    def test_w8b_an_unknown_outcome_never_looks_either(self):
        f = Fx([obs('box_1', 0, 0)], [obs('box_1', 0.2, 0)], dict(outcome='MAYBE', reason='odd'))
        r = f.run()
        self.assertEqual((r.outcome, f.calls), (EXECUTION_FAILURE, 1)); self.assertIn('odd', r.reason)

    def test_result_needs_reason_and_known_outcome(self):
        with self.assertRaises(ValueError):
            PushResult(outcome=NO_DISPLACEMENT)
        with self.assertRaises(ValueError):
            PushResult(outcome='MAYBE', reason='x')

    def test_all_seven_outcomes_reached(self):
        self.assertEqual(len(OUTCOMES), 7)


# ---- the same flow with the REAL result adapter (F7: every branch with a full adapter-shaped dict) ------------------------
from types import SimpleNamespace as NS
_rospy = types.ModuleType('rospy'); _rospy.Duration = NS(from_sec=lambda s: s); sys.modules.setdefault('rospy', _rospy)
from pa import push_adapters as pa   # noqa


def stub_result(**kw):
    v = lambda x, y, z: NS(x=x, y=y, z=z)
    r = NS(outcome='EXECUTED_UNVERIFIED', reason='', contact_made=True, frame_id='map', direction=v(1, 0, 0),
           intended_length=0.2, intended_displacement=v(.2, 0, 0), contact_point=v(0, 0, 0.8), contact_strategy='pad',
           pusher_travel=0.25, candidates_evaluated=9, candidates_feasible=4, rejection_reasons=['edge'],
           rejection_counts=[3], plans_tried=1, secondary_objects=[], edge_margin_violated=False, scene_restored=True,
           phase_names=['plan'], phase_seconds=[1.5], unknown_clutter_checked=True, octomap_stamp=NS(to_sec=lambda: 7.0),
           table_polygon=[v(-1, -1, .7), v(1, -1, .7), v(1, 1, .7), v(-1, 1, .7)], edge_margin=0.05)
    r.__dict__.update(kw)
    return r


class RealAdapterBranches(unittest.TestCase):
    def run_with(self, result, before=None, after=None, oid='box_1', **kw):
        f = Fx(before or [obs('box_1', 0, 0)], after if after is not None else [obs('box_1', 0.2, 0)],
               pa.result_to_dict(result, ''))
        return f, f.run(oid=oid, **kw)

    def test_every_branch_survives_a_full_adapter_dict(self):
        for outcome, contact in (('NO_FEASIBLE_PUSH', False), ('INSUFFICIENT_PERCEPTION', False), ('EXECUTION_FAILURE', False),
                                 ('EXECUTION_FAILURE', True), ('EXECUTED_UNVERIFIED', True), ('', True)):
            _, r = self.run_with(stub_result(outcome=outcome, contact_made=contact, reason='why'))
            self.assertNotIn('push_aside failed', r.reason, (outcome, contact))
            self.assertIn(r.outcome, OUTCOMES, (outcome, contact))
        _, r = self.run_with(stub_result(outcome='NO_FEASIBLE_PUSH', contact_made=False, reason='enclosed'))
        self.assertEqual((r.outcome, r.rejections, r.candidates_evaluated), ('NO_FEASIBLE_PUSH', {'edge': 3}, 9))

    def test_the_real_dict_judges_a_success_and_keeps_its_fields(self):
        _, r = self.run_with(stub_result())
        self.assertEqual((r.outcome, r.edge_checked, r.unknown_clutter_checked, r.octomap_stamp, r.reid_rule),
                         ('SUCCESS', True, True, 7.0, 'by place and size (open set)'))
        self.assertEqual((r.view_point, r.contact_strategy, r.pusher_travel, r.phase_durations_s['plan']), ([0.0, 0.0, 1.2], 'pad', 0.25, 1.5))

    def test_f10_another_frame_is_not_judged(self):
        f, r = self.run_with(stub_result(frame_id='odom'))
        self.assertEqual(r.outcome, VERIFICATION_FAILURE)
        self.assertIn("'odom'", r.reason); self.assertIn("'map'", r.reason)

    def test_f8_a_non_finite_intended_length_does_not_store_a_far_object(self):
        far = Observed('box_9', 'box', (3.0, 0, 0.8), BOX)
        f, r = self.run_with(stub_result(intended_length=float('nan')), after=[far])
        self.assertEqual(r.outcome, EXECUTION_FAILURE); self.assertEqual(f.stored, [])

    def test_f9_a_turned_box_is_still_the_same_box(self):
        before = [Observed('box_1', 'box', (0, 0, .8), (0.30, 0.10, 0.1))]
        after = [Observed('box_7', 'box', (0.2, 0, .8), (0.10, 0.30, 0.1))]
        _, r = self.run_with(stub_result(), before=before, after=after)
        self.assertEqual(r.outcome, SUCCESS)

    def test_category_and_size_decide_the_open_set_match(self):
        other_class = [Observed('cup_1', 'cup', (0.2, 0, .8), BOX)]
        self.assertEqual(self.run_with(stub_result(), after=other_class)[1].outcome, VERIFICATION_FAILURE)       # category_any
        bigger = [Observed('box_7', 'box', (0.2, 0, .8), (0.3, 0.3, 0.3))]
        self.assertEqual(self.run_with(stub_result(), after=bigger)[1].outcome, VERIFICATION_FAILURE)            # size_any
        near_size = [Observed('box_7', 'box', (0.2, 0, .8), (0.12, 0.1, 0.1))]
        self.assertEqual(self.run_with(stub_result(), after=near_size)[1].outcome, SUCCESS)

    def test_closed_set_means_same_id_exactly_once(self):
        c = lambda i, x: Observed(i, 'klt', (x, 0, .8), BOX, True)
        ok = self.run_with(stub_result(), before=[c('klt_1', 0)], after=[c('klt_1', 0.2)], oid='klt_1')[1]
        self.assertEqual((ok.outcome, ok.reid_rule), (SUCCESS, 'by id (closed set)'))
        two = self.run_with(stub_result(), before=[c('klt_1', 0)], after=[c('klt_1', 0.2), c('klt_1', 0.25)], oid='klt_1')[1]
        self.assertEqual(two.outcome, VERIFICATION_FAILURE)                                          # closed_two
        other_id = self.run_with(stub_result(), before=[c('klt_1', 0)], after=[c('klt_2', 0.2)], oid='klt_1')[1]
        self.assertEqual(other_id.outcome, VERIFICATION_FAILURE)                                     # closed_off

    def test_the_goal_carries_view_frame_view_point_and_never_side_collisions(self):
        seen = {}
        f = Fx([obs('box_1', 0, 0)], [obs('box_1', 0.2, 0)], pa.result_to_dict(stub_result(), ''))
        f.push = lambda g: (seen.update(g), f.action)[1]
        push_aside_flow('box_1', 'map', f.observe, f.push, f.stored.append, f.removed.append, allow_side_collisions=True,
                        viewpoint=lambda: [0.1, 0.2, 1.0])
        self.assertEqual((seen['view_frame'], seen['view_point'], seen['allow_side_collisions']), ('map', [0.1, 0.2, 1.0], False))

    def test_an_unknown_outcome_and_a_missing_observation_flag(self):
        self.assertEqual(self.run_with(stub_result(outcome='MAYBE'))[1].outcome, EXECUTION_FAILURE)          # unknown_pass
        f, r = self.run_with(stub_result(), observe_before=False)
        self.assertEqual((r.outcome, f.calls), (INSUFFICIENT_PERCEPTION, 0))                                  # before_observe_skipped

    def test_contact_decides_whether_the_old_pose_is_kept(self):
        f, r = self.run_with(stub_result(outcome='EXECUTION_FAILURE', contact_made=True, reason='stopped'), after=[])
        self.assertEqual((r.outcome, f.removed), (EXECUTION_FAILURE, ['box_1']))                              # contact_lost
        f, r = self.run_with(stub_result(outcome='EXECUTION_FAILURE', contact_made=False, reason='stopped'), after=[])
        self.assertEqual((r.outcome, f.removed, f.calls), (EXECUTION_FAILURE, [], 1))

    def test_the_table_polygon_is_used_for_the_off_table_rule(self):
        f, r = self.run_with(stub_result(intended_length=2.0), after=[obs('box_1', 1.5, 0)])
        self.assertEqual((r.outcome, r.edge_margin_violated, r.edge_checked), (EXECUTION_FAILURE, True, True))   # poly_lost
        f, r = self.run_with(stub_result(table_polygon=[]), after=[obs('box_1', 1.5, 0)], )
        self.assertFalse(r.edge_checked)

    def test_along_is_the_displacement_on_the_push_direction_not_the_total(self):
        f, r = self.run_with(stub_result(intended_length=0.4), after=[obs('box_1', 0.0, 0.3)])               # sideways 0.3
        self.assertNotEqual(r.outcome, SUCCESS)                                                                # along_total

    def test_x4_a_zero_or_non_finite_direction_and_bad_arguments_are_refused_before_anything_moves(self):
        for kw in (dict(purpose='reposition', distance=0.1, direction_hint=[0, 0]),
                   dict(purpose='reposition', distance=0.1, direction_hint=[float('nan'), 1]),
                   dict(purpose='reposition', distance=0.1), dict(purpose='reposition', direction_hint=[1, 0]),
                   dict(purpose='sideways'), dict(distance=float('nan')), dict(distance=-1.0)):
            f, r = self.run_with(stub_result(), **kw)
            self.assertEqual((r.outcome, f.calls), (EXECUTION_FAILURE, 0), kw)

    def test_x2_cancel_and_server_not_ready_stop_before_the_first_observation(self):
        f, r = self.run_with(stub_result(), cancelled=lambda: True)
        self.assertEqual((r.outcome, r.reason, f.calls), (EXECUTION_FAILURE, 'cancelled on request', 0))
        f, r = self.run_with(stub_result(), ready=lambda: 'the push action server push_object is not available')
        self.assertEqual((r.outcome, f.calls), (EXECUTION_FAILURE, 0)); self.assertIn('not available', r.reason)
        n = [0]
        def late():                    # the cancel comes during the first observation
            n[0] += 1
            return n[0] > 1
        f, r = self.run_with(stub_result(), cancelled=late)
        self.assertEqual((r.outcome, f.calls), (EXECUTION_FAILURE, 1))


if __name__ == '__main__':
    unittest.main()
