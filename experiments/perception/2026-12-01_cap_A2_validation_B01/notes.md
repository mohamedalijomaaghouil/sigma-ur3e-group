# B01 live validation of cap detection method A (01/12/2026)

**Object.** Bottle B01: a transparent light-blue water bottle with an opaque dark-blue screw cap.

**Setup.**
- Camera: D435 RGB 640×480 @ 60 Hz on the UR3e flange.
- The **robot stayed stationary**; the operator moved the bottle. Lab lighting.

**Detector: A2, with parameters LOCKED for the whole session** (no retuning).
- Profile: `ros2_ws/src/ur3e_perception/config/cap_profiles/dark_blue_cap.yaml`, sha256 `ebb93ba4…dc38f`, the same for all 9 conditions (`session_log.csv`).
- Values: H 103–112, S 70–255, V 30–125; highlight recovery V ≥ 130 or S ≤ 70; recovered share ≤ 30 %.

**How it was recorded.** `hsv_tuner` in session mode (`session_B01.yaml`): one condition at a time, a fixed duration each, recording stopped automatically.

## Data (reusable by every future method)

The raw data is in `data/perception/2026-12-01_B01_A2_validation/` (462 MB, **not in git**: copy to the shared Drive). Per condition:

| Dataset | Content |
| --- | --- |
| `B01_<cond>_<name>_raw/` | Raw RGB PNGs, `frames.csv` (ROS timestamps, frame_id, and the detection columns of the live run), `camera_info.yaml` (intrinsics), `manifest.yaml`, `detector_params.yaml` (exact copy), `labels.yaml` (cap present/absent per frame) |
| `B01_<cond>_<name>_annotated/` | The live annotated outputs, same indices |

- 581 frames in total (49 + 59 + 49 + 49 + 59 + 59 + 59 + 139 + 59): 5 Hz recording, 15 Hz for the motion condition. (Corrected 01/12/2026: an earlier version said 640.)
- The raw images do not depend on the method. Pure geometry (B), the hybrid (C) and a future DL model can be evaluated on the same frames with `cap_eval`.

## Conditions

| Id | Condition | Operator action | Frames |
| --- | --- | --- | --- |
| c01 | top view | bottle upright under the camera (~30 cm), still | 49 |
| c02 | tilted | tilted 30–45°, slowly turned about its axis | 59 |
| c03 | near | cap ~20 cm from the camera, moved slowly | 49 |
| c04 | far | ~50 cm, still | 49 |
| c05 | strong reflections | phone torch / lamp aimed at the cap, light moved | 59 |
| c06 | same-colour distractors | blue objects (pencil case, mouse) next to the bottle | 59 |
| c07 | partial occlusion | 25–50 % of the cap covered by a finger or card | 59 |
| c08 | motion | bottle swept across the image (~10 cm/s), 15 Hz | 139 |
| c09 | cap absent | 6 s empty scene, then 6 s blue objects only | 59 |

## Results

Script: `python3 analyse.py` → `results/`.

| Output | Content |
| --- | --- |
| `per_condition_table.md`, `per_condition_metrics.csv`, `summary.json` | per-condition metrics |
| `per_image/*.csv` | every frame × method |
| `plots/` | the three figures |
| `failures/` | representative A2 failure frames |

**Correct frame:** with the cap present, exactly one detection; with the cap absent, no detection. A2 ran live with the locked parameters. A0 and A1 were re-run offline on the same raw frames, with the same profile and only `recovery` changed. The comparison is fair because the raw images are identical; A2 is not thereby the preferred variant.

| Condition | A0 | A1 | **A2** | A2 failures |
| --- | --- | --- | --- | --- |
| c01 top view | 100 % | 100 % | **100 %** | – |
| c02 tilted | 92 % | 8 % | **73 %** | 16 double detections (dark-blue bottle base) |
| c03 near | 100 % | 88 % | **100 %** | – |
| c04 far | 100 % | 100 % | **100 %** | – |
| c05 reflections | 90 % | 73 % | **88 %** | 4 missed (glare), 3 double |
| c06 distractors | 76 % | 5 % | **32 %** | 40 double detections (dark-blue pencil case) |
| c07 occlusion | 86 % | 100 % | **100 %** | – |
| c08 motion | 100 % | 100 % | **100 %** | – |
| c09 absent | 53 % | 53 % | **53 %** | empty scene: **0/30** false detections; blue objects only: **28/29** |

**Other measurements:**
- **Centroid stability** (static, std of the region centroid): 0.08 px at 30 cm (c01), 0.19 px far (c04).
- **Motion** (c08): 139/139 frames; the centroid trace is continuous (`plots/c08_motion_centroid.png`).
- **Processing time**, 640×480, all frames: A2 median 1.0–2.9 ms per condition, p95 ≤ 3.9 ms (`plots/processing_time.png`). That is negligible against the 16.7 ms frame period at 60 Hz.
- **Recovered share** under reflections (c05, A2): median 3.6 %, max 20.5 % (guard 30 %).

## Representative failure cases (`results/failures/`)

1. **Same-coloured parts of the bottle itself** (`c02_multiple_*`). When tilted, the thick bottom of the transparent bottle looks dark blue and passes as a second "cap".
2. **Same-coloured objects** (`c06_multiple_*`, `c09_false_positive_*`). A dark-blue pencil case is compact enough to pass the shape filters. It is detected with or without the bottle in view. A light-blue mouse is correctly rejected (colour).
3. **Strong glare** (`c05_missed_*`). A torch close to the camera washes out most of the cap's colour. Recovery would have to rebuild 34–89 % of the region, so the guard rejects it: a **miss**, not an invented region. This is the intended fail-safe.
4. **Reflections at moderate strength** are handled (c05: 88 %, against 73 % for A1).

## Conclusions for method A

**No single method-A variant is selected.** A0, A1 and A2 stay **independent experimental baselines** (decision 01/12/2026):
- **A0** is best on same-coloured distractors (76 % vs 32 % for A2) and on tilted views (92 % vs 73 %): without recovery, same-coloured objects stay less compact and fail the shape filter more often.
- **A2** is best on partial occlusion (100 % vs 86 % for A0) and comparable under reflections (88 % vs 90 %).
- **A1** accepts too much (tilted 8 %, distractors 5 %): kept as a reference for what unconditional hull filling does.

**Method A works where colour is unique.** Top view, near, far, motion and occlusion all reach 100 %, with sub-pixel centroid stability.

**It fails, by construction, on anything of the same colour:** parts of the bottle, dark-blue objects. Shape filters alone cannot separate them.
- **Consequence for IBVS/PBVS:** with several detections the common interface returns `AMBIGUOUS` and the consumer refuses to choose. This is safe, but the servo stops.
- **What fixes it is geometry, not colour tuning.** The cap is the end of the bottle and its top is a circle (an ellipse in the image). That is method B, and the colour-plus-geometry hybrid C.

**What retuning would not fix:**
- the bottle base and the pencil case share the cap's colour;
- glare removes the colour altogether.

So no further HSV optimisation is done on B01. Method A (A0, A1, A2) is the colour baseline; its weak conditions (c02, c06, c09 with distractors, c05 glare) are the benchmark for B and C.

## Pending: multi-bottle validation

**Not done:** no other bottles were available on 01/12/2026. When they are:
- each cap colour gets its own profile (a separate YAML, tuned with `hsv_tuner`, no code change) and its own session (B02, B03, …), evaluated separately with all three variants;
- the need for retuning is documented per cap.

Until then, method A is validated on one bottle (B01) only.
