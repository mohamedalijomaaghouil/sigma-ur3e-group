"""Last-seen target memory: static marker in the base frame, re-projected with the current camera pose."""
import numpy as np

from ur3e_geometry.transforms import rotvec_to_matrix
from ur3e_pbvs.core.target_memory import TargetMemory


def T(t=(0, 0, 0), rv=(0, 0, 0)):
    M = np.eye(4)
    M[:3, :3], M[:3, 3] = rotvec_to_matrix(np.asarray(rv, float)), t
    return M


def test_prediction_matches_true_pose_after_camera_moves():
    T_base_marker = T((0.3, -0.1, 0.05), (0.1, -0.2, 1.4))
    cam0, cam1 = T((0.2, 0.1, 0.5), (3.0, 0.1, 0.2)), T((0.25, 0.0, 0.4), (2.9, -0.1, 0.5))
    mem = TargetMemory(max_blind_s=10.0)
    mem.remember(np.linalg.inv(cam0) @ T_base_marker, cam0, t_seen=100.0)       # measured from cam0
    pred, why = mem.predict(cam1, now=103.0)                                    # camera moved, marker hidden
    assert why == '' and np.allclose(pred, np.linalg.inv(cam1) @ T_base_marker, atol=1e-12)
    assert mem.blind_s(103.0) == 3.0


def test_no_prediction_when_never_seen_or_blind_too_long():
    mem = TargetMemory(max_blind_s=10.0)
    assert mem.predict(np.eye(4), 0.0) == (None, 'never_seen')
    mem.remember(T((0, 0, 0.3)), np.eye(4), t_seen=0.0)
    assert mem.predict(np.eye(4), 10.5)[0] is None and mem.predict(np.eye(4), 10.5)[1] == 'blind_too_long'


def test_new_measurement_replaces_memory():
    mem = TargetMemory(max_blind_s=10.0)
    mem.remember(T((0, 0, 0.3)), np.eye(4), 0.0)
    mem.remember(T((0.05, 0, 0.3)), np.eye(4), 1.0)
    assert np.allclose(mem.predict(np.eye(4), 1.5)[0][:3, 3], (0.05, 0, 0.3))
