"""Position-only intermediate waypoints, shared by UI and H20."""
import math
TOKEN = 'b2w:waypoint-position:v2'

def is_intermediate(mode):
    # Previously deployed senders also marked intermediate goals explicitly.
    return mode in (TOKEN, 'b2w:waypoint-transition:v1')

def goal_for_waypoint(points, index):
    goal = tuple(points[index])
    if not all(math.isfinite(v) for v in goal): raise ValueError('invalid waypoint')
    if index+1 == len(points): return goal, ''
    nxt = points[index+1]
    if not all(math.isfinite(v) for v in nxt): raise ValueError('invalid next waypoint')
    if math.dist(goal[:2], nxt[:2]) < .1: raise ValueError('相邻航点至少间隔10厘米')
    # PoseStamped requires a quaternion. The checked path supplies the approach tangent.
    return (goal[0], goal[1], 0.), TOKEN

def heading_tolerance(mode):
    if is_intermediate(mode): return None
    if mode == '': return .1
    raise ValueError('unsupported navigation mode')
