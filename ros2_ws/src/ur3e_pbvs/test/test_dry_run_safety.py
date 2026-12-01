"""The dry-run node must not be able to command the robot: every publisher is under /pbvs/dry_run/ and no
controller / trajectory / URScript topic or controller-switch service appears in its source."""
import ast
from pathlib import Path

SRC = Path(__file__).resolve().parents[1] / 'ur3e_pbvs' / 'nodes' / 'pbvs_dry_run.py'


def test_publishers_are_dry_run_only():
    tree = ast.parse(SRC.read_text())
    topics = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and getattr(node.func, 'attr', '') == 'create_publisher':
            arg = node.args[1]
            if isinstance(arg, ast.BinOp):                 # DRY_RUN_PREFIX + 'name'
                assert isinstance(arg.left, ast.Name) and arg.left.id == 'DRY_RUN_PREFIX'
                topics.append('/pbvs/dry_run/' + arg.right.value)
            else:
                topics.append(arg.value)
    assert topics and all(t.startswith('/pbvs/dry_run/') for t in topics), topics
    assert "DRY_RUN_PREFIX = '/pbvs/dry_run/'" in SRC.read_text()


def test_no_command_interfaces_in_source():
    text = SRC.read_text()
    for forbidden in ('forward_velocity_controller', 'joint_trajectory', 'switch_controller', 'urscript',
                      'Float64MultiArray', 'servo_node', 'delta_twist_cmds', 'speedj'):
        assert forbidden not in text, forbidden
