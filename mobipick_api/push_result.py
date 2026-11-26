"""Result type and outcome logic of `Manipulation.push_aside` (pure Python, no ROS, so it is unit-testable).

The motion level (the grasplan push action) never decides success: it reports only that nothing was touched or that the
motion ended (`EXECUTED_UNVERIFIED`). The outcome of a push that moved the arm is decided here, from a NEW observation of
the object after the push and the pose observed before it.
"""
import math
from dataclasses import asdict, dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

SUCCESS = 'SUCCESS'
PARTIAL_SUCCESS = 'PARTIAL_SUCCESS'
NO_DISPLACEMENT = 'NO_DISPLACEMENT'
NO_FEASIBLE_PUSH = 'NO_FEASIBLE_PUSH'
INSUFFICIENT_PERCEPTION = 'INSUFFICIENT_PERCEPTION'
EXECUTION_FAILURE = 'EXECUTION_FAILURE'
VERIFICATION_FAILURE = 'VERIFICATION_FAILURE'
OUTCOMES = (SUCCESS, PARTIAL_SUCCESS, NO_DISPLACEMENT, NO_FEASIBLE_PUSH, INSUFFICIENT_PERCEPTION, EXECUTION_FAILURE,
            VERIFICATION_FAILURE)
EXECUTED_UNVERIFIED = 'EXECUTED_UNVERIFIED'      # motion level only, never leaves this module

SUCCESS_FRACTION = 0.8        # displacement along the push direction >= this x intended = SUCCESS
MIN_DISPLACEMENT = 0.02       # m, below it nothing moved
REIDENT_RADIUS = 0.10         # m, an open-set detection counts as the same object within this of the predicted or start pose
REIDENT_SIZE_TOL = 0.30       # relative box size tolerance


@dataclass
class Observed:
    """One object as the observation buffer holds it: position in `frame_id`, optional box size (x, y, z)."""
    object_id: str
    category: str
    position: Tuple[float, float, float]
    size: Optional[Tuple[float, float, float]] = None
    closed_set: bool = False


@dataclass
class PushResult:
    outcome: str
    reason: str = ''
    object_id: str = ''
    frame_id: str = ''
    initial_position: Optional[List[float]] = None
    final_position: Optional[List[float]] = None
    intended_displacement: Optional[List[float]] = None
    intended_length: float = 0.0
    actual_displacement: Optional[List[float]] = None
    actual_length_along_direction: float = 0.0
    direction: Optional[List[float]] = None
    contact_point: Optional[List[float]] = None
    contact_strategy: str = ''
    pusher_travel: float = 0.0
    duration_s: float = 0.0
    phase_durations_s: Dict[str, float] = field(default_factory=dict)
    candidates_evaluated: int = 0
    candidates_feasible: int = 0
    rejections: Dict[str, int] = field(default_factory=dict)
    plans_tried: int = 0
    secondary_objects: List[str] = field(default_factory=list)
    revealed_objects: List[str] = field(default_factory=list)       # seen after, not before; never changes the outcome
    revealed_count: int = 0
    edge_margin_violated: bool = False
    scene_restored: bool = True
    unknown_clutter_checked: bool = False       # the depth cloud / octomap leaves above the table were tested
    reid_rule: str = ''                         # how the object was found again: by id (closed set) or by place and size
    view_point: Optional[List[float]] = None    # camera position the goal was sent with (the shadow is computed from it)
    view_source: str = ''                       # which transform the camera position came from
    edge_checked: bool = False                  # the measured object was tested against the table polygon
    octomap_stamp: Optional[float] = None       # time of the octomap snapshot the push was planned on
    reachability: str = ''                      # whether the arm's reachability ranked the candidates, and why not

    def to_dict(self) -> dict:
        return asdict(self)

    def __post_init__(self):
        if self.outcome not in OUTCOMES:
            raise ValueError('unknown push outcome %r' % (self.outcome,))
        if self.outcome != SUCCESS and not self.reason:
            raise ValueError('a push outcome other than SUCCESS needs a reason sentence')


def _sub(a: Sequence[float], b: Sequence[float]) -> List[float]:
    return [float(x) - float(y) for x, y in zip(a, b)]


def _norm(v: Sequence[float]) -> float:
    return math.sqrt(sum(float(x) ** 2 for x in v))


def _dist_to_segment(p: Sequence[float], a: Sequence[float], b: Sequence[float]) -> float:
    ab = _sub(b, a)
    L2 = sum(x * x for x in ab)
    if L2 < 1e-12:
        return _norm(_sub(p, a))
    t = max(0.0, min(1.0, sum(x * y for x, y in zip(_sub(p, a), ab)) / L2))
    return _norm(_sub(p, [x + t * y for x, y in zip(a, ab)]))


def inside_polygon(x: float, y: float, poly: Sequence[Sequence[float]]) -> bool:
    """even-odd test of the point (x, y) against the polygon (list of (x, y, ...))"""
    inside = False
    n = len(poly)
    for i in range(n):
        x1, y1, x2, y2 = poly[i][0], poly[i][1], poly[(i + 1) % n][0], poly[(i + 1) % n][1]
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            inside = not inside
    return inside


def polygon_edge_distance(x: float, y: float, poly: Sequence[Sequence[float]]) -> float:
    """distance of (x, y) to the nearest polygon edge, positive inside, negative outside"""
    n = len(poly)
    d = min(_dist_to_segment((x, y), poly[i][:2], poly[(i + 1) % n][:2]) for i in range(n))
    return d if inside_polygon(x, y, poly) else -d


def reveal_filter(before_all: Sequence[Observed], after_all: Sequence[Observed], pushed_id: str,
                  match_id: str = '', same_radius: float = 0.05) -> List[str]:
    """ids seen after and not before: an id seen before, or the same category within `same_radius` of an object seen before
    (an open-set object gets a new id on every detection), does not count; the pushed object and its match never do."""
    out = []
    for o in after_all:
        if o.object_id in (pushed_id, match_id):
            continue
        if any(b.object_id == o.object_id or (b.category == o.category and
                                              _norm(_sub(b.position, o.position)) <= same_radius) for b in before_all):
            continue
        out.append(o.object_id)
    return sorted(out)


def reidentify(before: Observed, predicted: Sequence[float], after: Sequence[Observed]) -> Tuple[Optional[Observed], str]:
    """The object again after the push: closed set = the same id; open set = the detection of the same category nearest to
    the predicted position, within REIDENT_RADIUS of it or of the start, box size within REIDENT_SIZE_TOL. Returns
    (match or None, reason when None). Zero or two or more candidates is no match."""
    if before.closed_set:
        same = [o for o in after if o.object_id == before.object_id]
        if len(same) == 1:
            return same[0], ''
        return None, '%d detections with the id %s after the push' % (len(same), before.object_id)
    cands = []
    for o in after:
        if o.category != before.category:
            continue
        near = _dist_to_segment(o.position[:2], before.position[:2], predicted[:2])   # on the table plane; anywhere on the push line
        if near > REIDENT_RADIUS:
            continue
        if before.size and o.size:
            # the box may have turned: compare the two footprint sides sorted, and the height
            sa, sb = sorted(o.size[:2]) + [o.size[2]], sorted(before.size[:2]) + [before.size[2]]
            if any(abs(a - b) > REIDENT_SIZE_TOL * max(b, 1e-6) for a, b in zip(sa, sb)):
                continue
        cands.append((near, o))
    if len(cands) == 1:
        return cands[0][1], ''
    if not cands:
        return None, 'no %s found near the expected place after the push' % before.category
    return None, '%d %s detections near the expected place after the push, cannot tell which is the pushed one' % (
        len(cands), before.category)


def classify(before: Observed, direction: Sequence[float], intended_length: float, match: Optional[Observed],
             why_no_match: str = '') -> Tuple[str, str, Optional[List[float]], float]:
    """(outcome, reason, displacement vector or None, displacement along `direction`) of a push that finished the motion."""
    if not (math.isfinite(intended_length) and intended_length >= MIN_DISPLACEMENT) or _norm(direction) < 1e-9:
        return EXECUTION_FAILURE, ('the push action reported no usable intended displacement (%r m), so success cannot be '
                                   'judged' % (intended_length,)), None, 0.0
    if match is None:
        return VERIFICATION_FAILURE, why_no_match or 'pushed object not found again', None, 0.0
    disp = _sub(match.position, before.position)
    n = _norm(direction)
    d = [x / n for x in direction] if n > 1e-9 else [0.0] * len(direction)
    along = sum(a * b for a, b in zip(disp, d))
    moved = _norm(disp)
    if moved < MIN_DISPLACEMENT:
        return NO_DISPLACEMENT, 'the object moved %.3f m, less than %.2f m' % (moved, MIN_DISPLACEMENT), disp, along
    if along >= SUCCESS_FRACTION * intended_length:
        return SUCCESS, '', disp, along
    return PARTIAL_SUCCESS, 'the object moved %.3f m along the push direction of the %.3f m intended' % (
        along, intended_length), disp, along


def revealed(before_all: Sequence[Observed], after_all: Sequence[Observed], pushed_id: str, match_id: str = '') -> List[str]:
    return reveal_filter(before_all, after_all, pushed_id, match_id)
