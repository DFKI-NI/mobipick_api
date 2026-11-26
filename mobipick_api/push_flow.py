"""Orchestration of a push-aside: observe, push (motion level), observe again, classify, store the measured pose.
Pure Python: everything that touches ROS is passed in, so all seven outcomes are testable with fakes."""
import math
import time
from typing import Callable, Dict, List, Optional, Sequence

from .push_result import (EXECUTED_UNVERIFIED, EXECUTION_FAILURE, INSUFFICIENT_PERCEPTION, NO_FEASIBLE_PUSH, OUTCOMES,
                          VERIFICATION_FAILURE, Observed, PushResult, classify, inside_polygon, polygon_edge_distance,
                          reidentify, revealed)

LEVEL_TOLERANCE = 0.03     # m, an object whose height changed by more than this after the push is no longer on its table
CANCELLED = 'cancelled on request'

# fields of the motion-level result the flow copies into the PushResult when present
_COPIED = ('unknown_clutter_checked', 'octomap_stamp', 'direction', 'contact_point', 'contact_strategy', 'pusher_travel',
           'candidates_evaluated', 'candidates_feasible', 'rejections', 'plans_tried', 'secondary_objects',
           'scene_restored', 'intended_displacement', 'reachability')
# read by the flow itself and never handed on as they are
_CONSUMED = ('table_polygon', 'edge_margin', 'edge_margin_violated', 'frame_id', 'intended_length', 'contact_made',
             'outcome', 'reason', 'no_observe', 'cancelled', 'phase_seconds')


def _tail(reason: str, text: str) -> str:
    """reason with `text` added after '; ' (no leading '; ' on an empty reason)"""
    return '%s; %s' % (reason, text) if reason else text


def valid_direction(direction: Optional[Sequence[float]]) -> bool:
    """None (no hint) or a finite, non-zero vector"""
    if direction is None:
        return True
    try:
        v = [float(x) for x in direction]
    except (TypeError, ValueError):
        return False
    return len(v) in (2, 3) and all(math.isfinite(x) for x in v) and math.sqrt(sum(x * x for x in v)) > 1e-6


def push_aside_flow(object_id: str, frame_id: str,
                    observe: Callable[[], List[Observed]],
                    push: Callable[[Dict], Dict],
                    store_pose: Callable[[Observed], None],
                    remove_entry: Callable[[str], None],
                    purpose: str = 'reveal', distance: Optional[float] = None,
                    direction_hint: Optional[Sequence[float]] = None, allow_side_collisions: bool = False,
                    allow_unknown_space: bool = False, observe_before: bool = True,
                    viewpoint: Optional[Callable[[], Optional[Sequence[float]]]] = None,
                    ready: Optional[Callable[[], str]] = None,
                    cancelled: Optional[Callable[[], bool]] = None,
                    clock: Callable[[], float] = time.monotonic) -> PushResult:
    """`observe()` returns the current observations (it perceives; an empty list or an exception = no usable observation).
    `push(goal)` runs the motion-level action and returns a dict: `outcome` (NO_FEASIBLE_PUSH, INSUFFICIENT_PERCEPTION,
    EXECUTION_FAILURE or EXECUTED_UNVERIFIED), `reason`, `contact_made`, `frame_id` and the fields in _COPIED.
    `ready()` returns '' when the push action can be reached, else why not (asked before anything moves);
    `cancelled()` tells whether the person asked to stop. Never raises."""
    t0 = clock()
    phases: Dict[str, float] = {}
    extra: Dict = {}

    def done(**kw) -> PushResult:
        phases.setdefault('total', clock() - t0)
        kw = {**extra, **kw}
        return PushResult(object_id=object_id, frame_id=frame_id, duration_s=phases['total'], phase_durations_s=dict(phases),
                          **kw)

    def stopped() -> bool:
        try:
            return bool(cancelled and cancelled())
        except Exception:
            return False

    # 0 refuse what can not work before anything moves (a perceive moves the arm)
    if purpose not in ('reveal', 'reposition'):
        return done(outcome=EXECUTION_FAILURE, reason="purpose must be 'reveal' or 'reposition', got %r" % (purpose,))
    if not valid_direction(direction_hint):
        return done(outcome=EXECUTION_FAILURE, reason='direction_hint must be a finite, non-zero vector or left out')
    if purpose == 'reposition' and (direction_hint is None or distance is None):
        return done(outcome=EXECUTION_FAILURE, reason="purpose 'reposition' needs a distance and a direction")
    if distance is not None and not (math.isfinite(float(distance)) and float(distance) > 0.0):
        return done(outcome=EXECUTION_FAILURE, reason='distance must be a positive number of metres or left out')
    if ready is not None:
        try:
            why_not = ready()
        except Exception as e:
            why_not = 'checking the push action failed: %s' % e
        if why_not:
            return done(outcome=EXECUTION_FAILURE, reason=why_not)
    if stopped():
        return done(outcome=EXECUTION_FAILURE, reason=CANCELLED)

    # 1 observe before
    t = clock()
    try:
        before_all = observe() if observe_before else None
    except Exception as e:                                   # the failure text is the answer, never a guess
        return done(outcome=INSUFFICIENT_PERCEPTION, reason='observing before the push failed: %s' % e)
    phases['observe'] = clock() - t
    if before_all is None:
        return done(outcome=INSUFFICIENT_PERCEPTION,
                    reason='no observation before the push was asked for, and the stored pose has no time stamp')
    target = next((o for o in before_all if o.object_id == object_id), None)
    if target is None:
        return done(outcome=INSUFFICIENT_PERCEPTION, reason='%s was not seen in the observation before the push' % object_id)
    extra['reid_rule'] = 'by id (closed set)' if target.closed_set else 'by place and size (open set)'
    if stopped():
        return done(outcome=EXECUTION_FAILURE, reason=CANCELLED)

    # without the camera position the shadow behind the object is unknown: not 'nothing hidden', so no motion
    try:
        v = viewpoint() if viewpoint else None
    except Exception:
        v = None
    if not v and not allow_unknown_space:        # reposition too: no usable view = refused, as the geometry does
        return done(outcome=INSUFFICIENT_PERCEPTION,
                    reason='the camera position of the observation is unknown, so what the object hides cannot be told')
    view = list(v) if v else None
    if view:
        extra['view_point'] = view
        extra['view_source'] = str(getattr(viewpoint, 'source', '') or '')
    # 2-3 motion level
    goal = dict(object_id=object_id, purpose=purpose, distance=distance, direction_hint=direction_hint,
                allow_side_collisions=False,                  # never from a caller: not supported
                allow_unknown_space=allow_unknown_space,
                target_position=list(target.position), target_size=list(target.size) if target.size else None,
                observations=[o.object_id for o in before_all], view_point=view, view_frame=frame_id)
    t = clock()
    try:
        r = push(goal) or {}
    except Exception as e:       # the state of the arm is unknown: contact assumed, no new motion (no observation)
        r = {'outcome': EXECUTION_FAILURE, 'reason': 'the push action failed: %s' % e, 'contact_made': True,
             'no_observe': True}
    phases['action'] = clock() - t     # the whole motion-level call; the action's own phases come back under their names
    base = {k: r[k] for k in _COPIED if r.get(k) is not None}
    base.update(initial_position=list(target.position))
    poly, margin = r.get('table_polygon'), r.get('edge_margin')            # read here once, never passed on as they are
    edge_violated = bool(r.get('edge_margin_violated', False))
    for k, val in (r.get('phase_seconds') or {}).items():
        phases.setdefault(k, val)
    mo = r.get('outcome')
    if mo not in OUTCOMES and mo != EXECUTED_UNVERIFIED:      # an empty or unknown answer (e.g. after a server exception)
        r = dict(r, contact_made=True, no_observe=True,       # the arm state is unknown: no look (a look moves the arm)
                   reason=r.get('reason') or 'the push action returned an unknown outcome %r' % (mo,))
        mo = EXECUTION_FAILURE
    if r.get('no_observe') or r.get('cancelled'):
        # the arm may still move (not terminal) or the person stopped it: no perceive, which moves the arm
        reason = r.get('reason') or 'the push was stopped'
        if r.get('contact_made'):
            try:
                remove_entry(object_id)
            except Exception as e:
                reason = _tail(reason, 'could not remove the old entry: %s' % e)
            reason = _tail(reason, 'pose unknown after the push, perceive again')
        return done(outcome=EXECUTION_FAILURE, reason=reason, edge_margin_violated=edge_violated, **base)
    if mo in (NO_FEASIBLE_PUSH, INSUFFICIENT_PERCEPTION) or (mo == EXECUTION_FAILURE and not r.get('contact_made')):
        return done(outcome=mo, reason=r.get('reason') or 'no reason given by the push action',
                    edge_margin_violated=edge_violated, **base)

    # 4 observe again (also after an execution failure with contact), 5 classify
    direction = r.get('direction') or [0.0, 0.0, 0.0]
    intended = r.get('intended_length')
    try:
        intended = float(intended)
    except (TypeError, ValueError):
        intended = float('nan')
    if not math.isfinite(intended):
        intended = 0.0                                      # before the prediction: a nan must not move the search area
    base['intended_length'] = intended
    t = clock()
    try:
        after_all = observe()
        obs_err = ''
    except Exception as e:
        after_all, obs_err = [], 'observing after the push failed: %s' % e
    phases['verify'] = clock() - t
    frames_differ = bool(r.get('frame_id')) and r.get('frame_id') != frame_id
    predicted = [a + intended * b for a, b in zip(target.position, direction)]
    match, why = reidentify(target, predicted, after_all)
    why = obs_err or why
    if frames_differ:
        # the action's numbers are in another frame than the observations: no displacement can be judged from them
        outcome = VERIFICATION_FAILURE
        reason = ('the push action works in the frame %r but the observations are in %r: displacement not judged'
                  % (r.get('frame_id'), frame_id))
        disp, along = None, 0.0
    else:
        outcome, reason, disp, along = classify(target, direction, intended, match, why)
    if mo == EXECUTION_FAILURE:                              # contact was made: observe, but the outcome stays
        outcome = EXECUTION_FAILURE
        reason = '%s; afterwards: %s' % (r.get('reason') or 'the motion did not finish', reason or 'object found again')
    # 6 store the measured pose
    final = None
    if match is not None:
        try:
            if match.object_id != object_id:         # an open-set detection gets a new id: the old entry would stay at the old pose
                remove_entry(object_id)
            store_pose(match)
            final = list(match.position)
        except Exception as e:
            reason = (reason + '; ' if reason else '') + 'could not store the measured pose: %s' % e
    else:
        try:
            remove_entry(object_id)
        except Exception as e:
            reason = _tail(reason, 'could not remove the old entry: %s' % e)
        reason = _tail(reason, 'pose unknown after the push, perceive again')
    match_id = match.object_id if match is not None else ''
    new = revealed(before_all, after_all, object_id, match_id)
    # the measured object against its table: off the table or at another height is a failure whatever the displacement says;
    # too close to the edge is a finding that stays in the result
    edge_checked = False
    poly = [list(p) for p in poly] if poly else None
    margin = float(margin or 0.0)
    if match is not None and not frames_differ:
        cx, cy, cz = match.position
        off = abs(cz - target.position[2]) > LEVEL_TOLERANCE
        if poly and len(poly) >= 3:
            edge_checked = True
            off = off or not inside_polygon(cx, cy, poly)
            r_obj = 0.5 * (match.size[0] ** 2 + match.size[1] ** 2) ** 0.5 if match.size else 0.0
            if not off and polygon_edge_distance(cx, cy, poly) - r_obj < margin:
                edge_violated = True
                reason = _tail(reason, 'the object ended closer to the table edge than allowed')
        if off:
            edge_violated = True
            outcome = EXECUTION_FAILURE
            reason = 'the object is no longer on its table after the push; ' + reason
    return done(outcome=outcome, reason=reason, final_position=final, actual_displacement=disp,
                actual_length_along_direction=along, revealed_objects=new, revealed_count=len(new),
                edge_margin_violated=edge_violated, edge_checked=edge_checked, **base)
