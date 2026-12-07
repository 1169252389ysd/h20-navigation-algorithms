"""Only explicit obstacle/path-geometry refusals may automatically resume."""
RECOVERABLE = frozenset((
 'route_deviation', 'Local trajectory blocked', 'global reference crosses occupied or unknown cell',
 'exact-goal route fails padded footprint sweep',
 'raw planner failed', 'lattice footprint sweep blocked', 'smac footprint sweep blocked',
 'Terminal rotation collision', 'Path alignment rotation collision',
 'RegulatedPurePursuitController detected collision ahead!'))
def recoverable(reason):return reason in RECOVERABLE

# A first obstruction can replan when the normal stopped/healthy dwell completes.
# A planner error or control-feedback fault still uses the full retry cooldown.
GEOMETRY_BLOCKED = frozenset((
 'Local trajectory blocked', 'smac footprint sweep blocked',
 'exact-goal route fails padded footprint sweep', 'global reference crosses occupied or unknown cell',
))
