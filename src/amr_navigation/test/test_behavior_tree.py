"""The behaviour tree: well formed, uses the nodes it should, and gives up before it moves."""
import os
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
TREE = os.path.join(HERE, '..', '..', 'amr_bt_nodes', 'behavior_trees', 'amr_navigate.xml')
MOVES = {'Spin', 'BackUp', 'DriveOnHeading'}


def planner_branch():
    root = ET.parse(TREE).getroot()
    return next(n for n in root.iter('Sequence') if n.get('name') == 'PlannerFailed')


def test_impossible_goals_are_checked_before_any_recovery():
    order = [n.tag for n in planner_branch().iter()]
    assert 'GoalImpossible' in order
    first = min(order.index(t) for t in MOVES | {'RoundRobin'} if t in order)
    assert order.index('GoalImpossible') < first


def test_blocked_goals_clear_forget_and_wait_before_moving():
    steps = [n.tag for n in planner_branch().find('RoundRobin')]
    assert steps[:3] == ['Sequence', 'ForgetBlockedMemory', 'Wait']
    assert MOVES & set(steps[3:]), 'the last resort is to move'


def test_margins_agree_with_the_planner():
    """Judge the goal with the planner's own tolerance, and never more strictly than its room."""
    import yaml
    with open(os.path.join(HERE, '..', 'config', 'nav2_params.yaml')) as f:
        params = yaml.safe_load(f)
    check = planner_branch().find('.//GoalImpossible')
    planner = params['planner_server']['ros__parameters']['GridBased']
    assert float(check.get('tolerance')) >= planner['tolerance']
    # The largest circle round the axle that fits inside the footprint: what the costmap
    # keeps the robot's centre away from walls.
    outline = yaml.safe_load(params['global_costmap']['global_costmap']['ros__parameters']['footprint'])
    room = 1e9
    for (x1, y1), (x2, y2) in zip(outline, outline[1:] + outline[:1]):
        dx, dy = x2 - x1, y2 - y1
        t = max(0, min(1, -(x1 * dx + y1 * dy) / (dx * dx + dy * dy)))
        room = min(room, ((x1 + t * dx) ** 2 + (y1 + t * dy) ** 2) ** 0.5)
    assert 0 < float(check.get('margin')) <= room
