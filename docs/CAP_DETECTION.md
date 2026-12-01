# Bottle-cap detection (WP8): classical methods

**Status (01/12/2026).** Phase A (colour, HSV) is implemented and validated live on bottle B01: variants A0/A1/A2, colour profiles, the interactive tuner (with session mode) and the shared evaluation protocol. **A0, A1 and A2 are kept as independent baselines; none is selected.** **Multi-bottle validation is pending** (no other bottles available yet). Method B (colour-independent geometry) is in planning. 2D detection only: there is no 3D pose and no robot motion. The ArUco pipeline is unchanged.

**Target.** A transparent light-blue bottle with an opaque dark-blue cylindrical screw cap (circular top). Robot stationary, camera on the flange, D435 RGB 640×480 @ 60 Hz.

## Phases

| Phase | Method | Uses the cap colour? | Status |
| --- | --- | --- | --- |
| **A** | HSV colour segmentation + region recovery (A0/A1/A2) | yes (a per-cap **profile**) | implemented, validated on B01; baselines A0/A1/A2 kept; multi-bottle **pending** |
| B | edges, contours, robust ellipse fitting, bottle geometry | **no** (no HSV thresholds) | plan proposed, not implemented |
| C | A and B combined | yes + geometry | later |
| D | comparative evaluation (same datasets, same protocol) | | protocol ready (`cap_eval`) |

**All methods share the common interface** (`ur3e_perception/core/detection.py`): `Detection(method='classical', label='cap', bbox, center, contour, mask, area_px, score)` inside a `DetectionFrame`. IBVS and PBVS can therefore use any of them.

## Method A: HSV colour segmentation

**Pipeline** (`ur3e_perception/core/hsv_cap.py`, pure Python):
1. BGR image → optional blur → HSV.
2. **Colour mask:** the union of the profile's HSV intervals. Hue may wrap around 180, and a profile can have several intervals.
3. Opening, then closing.
4. External contours → **colour blobs**.
5. **Region recovery** (the variant).
6. Geometric features of the final region: area, solidity, extent, aspect.
7. Filters → score.
8. `Detection` objects.

**Score** = 0.5 · solidity + 0.3 · extent + 0.2 · (aspect term).

| Variant | Region | Pros | Cons |
| --- | --- | --- | --- |
| **A0** `none` | the colour blob | simplest | a **specular reflection** on the cap is white, not blue: it punches holes or rim notches into the mask (up to 25 % of the cap) and can get the cap rejected |
| **A1** `hull` | the convex hull of the blob | fills every notch | also fills concavities that are not reflections; the solidity filter becomes meaningless (always 1), so non-convex distractors pass |
| **A2** `highlight` | blob + **highlight pixels inside the blob's convex hull** | fills reflections only; white background elsewhere never enters; the shape filter keeps working | needs a guard (below) |

**A2 details:**
- A **highlight** pixel is bright (`V ≥ hl_v_min`) or washed-out (`S ≤ hl_s_max`).
- **Guard:** a region whose recovered share exceeds `max_recovered_frac` is rejected (`recovery`). Filling the hollow of a blue "L" on a white background needs about 40 %; a reflection on the cap needed at most 22 %.
- Defaults: 130 / 70 / 0.30.

**The centre is the region centroid, not the top-rim centre.** Method A fits **no ellipse**: the region is the visible cap silhouette (top + side). The projected circular top rim will be extracted inside this region later (B/C). An ellipse fitted to the whole silhouette would not be the rim.

**Outputs kept:**
- `CapResult.colour_mask`: before recovery;
- `region_mask`: after recovery;
- `recovered_mask`: what recovery added;
- every candidate, rejected ones included, with metrics and the rejection reason.

### Colour profiles (no hard-coded colours)

- **What a profile is:** a YAML file in `ros2_ws/src/ur3e_perception/config/cap_profiles/`. It holds a primary interval, optional `extra_intervals` (e.g. a two-tone cap), the morphology, the recovery settings and the filters.
- **How it's made:** tuned on the real D435 image with the tuner. There are no thresholds in the code: the code defaults are the full range.
- **Current profile:** `dark_blue_cap.yaml`, with H 103–112, S 70–255, V 30–125, A2.

**Why these values:** measured on a live top-view frame (`experiments/perception/2026-12-01_cap_hsv_tuning/step1_zone_measurement`):

| Zone | H (p5 / p50 / p95) | V |
| --- | --- | --- |
| cap | 103–108 | ≤ 113 |
| transparent bottle ring | 93–102 | ≥ 96 |

Hue separates the two zones. The first range, from clicks on the cap (H ≥ 96), took in **37 %** of the ring.

### Interactive tuner (`hsv_tuner`)

```bash
bash experiments/perception/2026-12-01_cap_hsv_tuning/run_tuner.sh [params_file:=<profile.yaml>]
```

- **Display:** camera 640×480@60 + tuner. The live image shows accepted candidates (green: bbox, score, centroid) and rejected ones (red: reason). The mask view shows the colour mask in white and recovered pixels in magenta. The info bar shows the cursor pixel's BGR/HSV, the variant, the recovered share, processing time and camera rate.
- **Trackbars:** primary HSV interval, blur, opening, closing, **Variant 0/1/2**, highlight V min / S max, max recovered %, area, solidity, extent, aspect, score.
- **Mouse:** left click = HSV sample (5×5 patch); right click = clear samples.
- **Keys:**
  - `a`: interval from the samples (5–95th percentile + margin, a starting point only);
  - `s`: save the YAML;
  - `p`: snapshot (raw, annotated, mask, params);
  - `r`: record raw + annotated images in the D2 dataset format;
  - `f`: freeze the frame;
  - `q`: quit.
- **Autosave** every 5 s and on exit (`hsv_params_autosave.yaml`), reloaded at the next start.
- **Session mode** (`session_file:=<yaml>`, `ur3e_perception/core/session.py`) for validation runs:
  - parameters LOCKED: no controls window, no auto or save; the sha256 is shown and logged;
  - guided conditions: `r` records the current one for its fixed duration, `n` / `b` move between conditions;
  - per take: `labels.yaml`, `detector_params.yaml` and a line in `session_log.csv`;
  - it resumes at the first condition not yet recorded.

The tool never commands the robot.

## Dataset recording and evaluation protocol (all methods)

**Recording:**
- **Datasets:** tuner `r` writes `<record_dir>/<HHMMSS>_raw/` and `_annotated/` (D2: `images/*.png`, `frames.csv` with per-frame detection columns, `camera_info.yaml`, `manifest.yaml`), plus the parameters in force.
- **Snapshots:** `p` writes single frames.
- **Where:** raw datasets go in `data/` (ignored by git, to be copied to the Drive). Only small regression sets go in git.

**Conditions to record**, one dataset per condition, named accordingly:
- cap profile / bottle;
- view (top, tilted 30–45°, side);
- distance (20 / 35 / 50 cm);
- lighting (normal, direct light → reflections, dim);
- distractors (same-colour objects, white background, hand);
- negatives (no cap in view).

**Ground truth** (optional): a `labels.yaml` in the image folder:

```yaml
<image>: {cap: true|false, center: [u, v], mask: <png, white = cap region>}
```

- `cap: false` marks a negative image: any detection on it is a false positive.
- Later (method B) a rim ellipse can be added as a further label.

**Evaluation** (`cap_eval`, `ur3e_perception/core/cap_eval.py`):

```bash
ros2 run ur3e_perception cap_eval --input <D2 dataset | image folder> --params <yaml> --methods A0,A1,A2 --out <dir> --sheet
```

- **Per image:** accepted detections, best score, centroid, area, processing time, method metrics (solidity, extent, aspect, recovered share); with ground truth, also centroid error and IoU.
- **Summary** (`summary.json`): detections on positives, single-detection rate, false-positive images on negatives, processing time p50/p95, median score, centroid-error median/max, mean IoU.
- **Overlay sheet:** one row per image, one column per method.
- **Adding a method:** methods B and C plug in by adding a function to `METHODS`.

## Results so far (01/12/2026, current bottle)

Regression set: 5 real D435 frames, all containing the cap (`experiments/perception/2026-12-01_cap_hsv_tuning/regression_set`):
- 2 top views;
- 3 tilted, hand-held views with reflections, one of them a strong notch.

| | Detected (of 5) | Single detection | Solidity | Recovered share | Processing p50 / p95 |
| --- | --- | --- | --- | --- | --- |
| A0 | **4** (the strong-notch frame rejected) | 4 | 0.81–0.99 | 0 | 1.8 / 3.1 ms |
| A1 | 5 | 5 | 0.99 | 2–25 % | 1.4 / 2.8 ms |
| **A2** | **5** | **5** | 0.97–0.99 | 1–19 % | 1.9 / 2.8 ms |

**Synthetic checks** (unit tests):
- a reflection crossing the rim makes A0 reject the cap, while A2 accepts it (solidity > 0.97, centroid back within 3 px, < 2 % added outside the cap);
- the A2 guard rejects a blue L whose hollow would be filled (40 % recovered);
- A1 accepts that L.

**Limits of method A (by design):**
- it needs a per-cap colour profile;
- same-coloured objects are only rejected by shape;
- strong colour casts or very dim light need re-tuning.

Method B (colour-independent geometry) addresses these.

## Live validation on bottle B01 (01/12/2026)

- **Parameters:** A2, LOCKED for the whole session (`dark_blue_cap.yaml`).
- **Recording:** 9 conditions, 581 frames, robot stationary, recorded with `hsv_tuner` session mode.
- **Raw data:** `data/perception/2026-12-01_B01_A2_validation` (not in git). Raw RGB, intrinsics, timestamps, exact parameters, per-frame labels and annotated outputs; reusable for methods B, C and DL.
- **Analysis:** `experiments/perception/2026-12-01_cap_A2_validation_B01` (`analyse.py`, `results/`, `notes.md`).

**Correct frames** (cap present: exactly one detection; cap absent: none):

| Condition | A0 | A1 | **A2** |
| --- | --- | --- | --- |
| top view | 100 % | 100 % | **100 %** |
| tilted | 92 % | 8 % | **73 %** |
| near | 100 % | 88 % | **100 %** |
| far | 100 % | 100 % | **100 %** |
| reflections | 90 % | 73 % | **88 %** |
| same-colour distractors | 76 % | 5 % | **32 %** |
| occlusion | 86 % | 100 % | **100 %** |
| motion | 100 % | 100 % | **100 %** |
| cap absent (empty / with blue objects) | 0/30 / 28/29 false | same | **0/30 / 28/29 false** |

- **Strong:** centroid stability 0.08–0.19 px; processing ≤ 3.9 ms p95.
- **Failures:**
  - same-coloured bottle parts and objects give extra detections;
  - strong glare gives a miss (the recovery guard rejects it, fail-safe).

  Retuning cannot fix these, because colour is not distinctive there. Geometry (method B) is needed.

## Method B: colour-independent geometry (in progress, 01/12/2026)

**Variants:**

| Variant | Method | Role |
| --- | --- | --- |
| B0 | Canny + contours + direct ellipse fit | simple baseline |
| R1 | Hough circles | frontal-view reference |
| R2 | EDCircles (OpenCV contrib EdgeDrawing) | established detector |
| B1 | EDCircles candidates + verification + bottle context + rim refinement | next |
| B2 | custom arc grouping + RANSAC + LM | only if B1 is insufficient |
| C | colour + geometry hybrid | later |

**No HSV thresholds** in any B variant.

**Rim interface.** `Detection.rim_ellipse` (cx, cy, a ≥ b semi-axes px, θ ∈ [0, π) from +u toward +v), plus `rim_points` (measured edge points), `rim_score`, `rim_valid` and `bottle_axis`. The region fields (`center`, `mask`, `contour`) keep their method-A meaning; rim-only detectors leave them `None`. The ellipse centre is not the projected circle centre (perspective), so pose must use the conic. Code: `core/ellipse.py`.

**Tools:**
- `core/synthetic_cap.py`: synthetic caps with an exact rim conic;
- `rim_annotator`: manual rim references with visibility, confidence, click residual and bootstrap uncertainty, plus a QA rule;
- `cap_eval`: rim metrics that separate **candidate recall** from **selection accuracy**.

**Baselines on B01** (`experiments/perception/2026-12-01_geom_baselines_B01`, 21 accepted reference rims):
- **EDCircles has the rim among its candidates in 76 % of frames:** 100 % of non-tilted frames, **0 % of tilted ones**, where it returns the silhouette.
- **Accuracy:** ~1 px centre and ~1–2.5 px axes when it has the rim.
- **Selection:** naive selection picks the rim in 0 % (largest ellipse = the bottle).
- **Speed:** 12 ms p50.

**Conclusion for B1:** the work is (1) context-based selection and (2) recovering the weak tilted rim edge inside the silhouette. Ellipse detection itself is adequate.

**B1a (EDCircles + geometric selection), B01 development results** (`experiments/perception/2026-12-01_B1a_B01`). Weights are reasoned, not tuned.

| Metric | R2 | B1a |
| --- | --- | --- |
| correct rim selected (21 annotated rims) | 0/21 | **16/21**; every miss is a tilted frame, rejected, never a wrong pick |
| correct rim selected (static propagated sets) | 28/149 | **120/149**, 0 other objects |
| distractor frames: pencil case selected | – | **0/54** |
| cap absent: false positives | 59/59 | **2/59**; both a small ring-shaped part in the orange electronics box |
| rim accuracy, correct selections | – | centre 1.38 px p50 |
| latency p50 / p95 | – | 16.4 / 19.9 ms |

**Weak spots:**
- tilted views: 0 % (B1b);
- far views: 41 %, because the nest context flickers.

**B1b (B1a + localized weak-rim recovery), experimental** (`experiments/perception/2026-12-01_B1b_B01`).
- **Gains:** 2 more correct tilted rims (18/21 annotated vs 16/21).
- **Costs:**
  - its 15 extra detections are only 2/15 correct (fingers, refractions, electronics);
  - cap-absent false positives 7/59 (B1a: 2/59);
  - p95 latency 306 ms.
- **Verdict: not an improvement as it stands.** B1a stays the geometric baseline.
- **Far-context alternatives** (ring support, concentric contours, ring prominence) do not separate caps from clutter in generic mode.
- **Recommended:**
  - rim recovery inside the colour-derived silhouette (Method C);
  - known-bottle priors;
  - more tilted annotations.

## Method C0: hybrid colour + geometry (01/12/2026)

**How it works:** HSV regions (A0 for C0a, A2 for C0b), with all candidates kept. Colour-independent geometry (rim, shape, nest, bottle-wider-than-cap, cylinder) chooses the cap, needs at least one independent cue, and rejects ambiguity. Rim validity is evaluated separately, including a top-vs-bottom check in tilted views. Code: `core/hybrid_cap.py`.

**B01 development results** (`experiments/perception/2026-12-01_C0_B01`):

| | A0 | A2 | B1a | C0a | **C0b** |
| --- | --- | --- | --- | --- | --- |
| correct cap identification (175 referenced) | 157 | 128 | 138 | 140 | **169** |
| wrong / multiple | 0 / 17 | 0 / 46 | 0 / 0 | 0 / 0 | **0 / 0** |
| same-colour distractors correct | 45/59 | 19/59 | 59/59 | 59/59 | **59/59** |
| cap-absent false positives | 28/59 | 28/59 | 2/59 | 0/59 | **0/59** |
| valid rims correct (annotated) | – | – | 16/16 | 16/16 | **16/16** |
| latency p50 / p95 | 1.1 / 2.4 ms | 1.5 / 2.9 ms | 16 / 19 ms | 25 / 38 ms | **26 / 44 ms** |

**Findings:**
- **Highlight recovery is decisive in the hybrid** (far: C0b 49/49 vs C0a 20/49).
- **Remaining misses:** tilted (37 % detected) and occlusion (54 %). They are misses, never wrong picks.
- **Reproducible evaluation:** every evaluation calls `cap_eval.reproducible()` (one OpenCV thread, fixed seeds; settings stored in the results). Multi-threaded OpenCV flipped a threshold-borderline B1b decision between processes.

## State of method A (decision 01/12/2026)

1. **Baselines.** A0, A1 and A2 stay independent experimental baselines, with no variant selected:
   - A0 is best with same-coloured distractors (76 % vs 32 %) and on tilted views;
   - A2 is best under partial occlusion (100 % vs 86 %);
   - A1 is a reference.
2. **No further HSV optimisation on B01.** Its strengths and limits are established.
3. **Multi-bottle validation: PENDING.** When other bottles are available, each cap colour gets its own profile and session (B02, …), evaluated with all three variants; the need for retuning is documented per cap.
