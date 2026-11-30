"""Static jitter of the three PnP methods on the recorded raw videos re-processed offline
(offline_30hz/, offline_60hz/ written by pose_offline) and on the live LM session (static_60hz_lm/).
PHYSICAL, no ground truth; translations in marker sides (side not measured).
  python3 experiments/pose_estimation/2026-11-30_aruco_pose_d435/compare_methods.py  -> methods_comparison.csv
"""
import sys
from pathlib import Path

import numpy as np
import pandas as pd

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[2] / 'ros2_ws/src/ur3e_geometry'))
from ur3e_geometry.transforms import angle_between, average_transforms, make_transform, quat_to_matrix  # noqa: E402


def poses(df):
    return [make_transform(quat_to_matrix(r[['qx', 'qy', 'qz', 'qw']].values.astype(float)),
                           r[['tx', 'ty', 'tz']].values.astype(float)) for _, r in df.iterrows()]


rows = []
runs = [(f'offline_{t}', m, HERE / f'offline_{t}' / f'poses_{m}.csv') for t in ('30hz', '60hz')
        for m in ('ippe_square', 'ippe_square_lm', 'iterative')]
runs.append(('live_60hz_lm', 'ippe_square_lm', HERE / 'static_60hz_lm' / 'poses.csv'))
for run, m, f in runs:
    d = pd.read_csv(f)
    v = d[d.valid == 1]
    Ts = poses(v)
    Tm, ts, rr = average_transforms(Ts)
    dev = [np.degrees(angle_between(Tm[:3, :3], T[:3, :3])) for T in Ts]
    rows.append(dict(run=run, method=m, frames=len(d), valid=round(d.valid.mean(), 4),
                     t_std_x=ts[0], t_std_y=ts[1], t_std_z=ts[2], rot_rms_deg=np.degrees(rr),
                     rot_p95_deg=np.percentile(dev, 95), reproj_rms_px=v.rms_px.median(),
                     ambiguous=v.ambiguous.mean() if v.ambiguous.notna().any() else np.nan,
                     candidate_angle_deg=v.ambiguity_angle_deg.median() if v.ambiguity_angle_deg.notna().any() else np.nan,
                     side_px=v.marker_side_px.median()))
out = pd.DataFrame(rows)
out.to_csv(HERE / 'methods_comparison.csv', index=False, float_format='%.6g')
print(out.round(4).to_string())
