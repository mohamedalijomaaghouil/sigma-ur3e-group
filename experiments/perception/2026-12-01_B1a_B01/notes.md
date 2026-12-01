# B1a: EDCircles + geometric candidate selection, on B01 (development data, 01/12/2026)

**Not an independent validation.** B01 is the development set. The B1a weights are **reasoned defaults, not tuned on B01** (`config/cap_geometry/generic.yaml`, `rim_b1` section), and no HSV thresholds are used.

**Method.**
- **Candidates:** the same as R2 (EDCircles), so any change in selection is a pure selection gain.
- **Scores:** soft scores (edge support with gradient/normal consistency, coverage, size, shape, interior uniformity, nested bottle context, axis lines), combined as a weighted mean.
- **Decision:** gates on edge, coverage and size; reject if the score is below 0.70 or the result is ambiguous.
- **Mode:** generic (unknown-bottle). The known-bottle mode is implemented and tested on synthetic data, but cannot be evaluated until the B01 dimensions are measured.

Script: `python3 analyse.py` → `results/` (`table.md`, `summary.json`, `per_frame.csv` for every frame × method, `qualitative/`).

**References** (match = IoU ≥ 0.80; "other object" = IoU < 0.30):
- the 21 **accepted** manual annotations;
- a **propagated** static reference for c01, c04 and c06, where the bottle did not move: annotated rims within ~2 px, live centroid std ≤ 0.2 px;
- c09: the **cap is absent**;
- the 5 **rejected** annotations: qualitative only, never counted as absent.

## Results

| | B0 | R1 | R2 | **B1a** |
| --- | --- | --- | --- | --- |
| candidate recall, annotated (21) | 0.76 | 0.52 | 0.76 | **0.76** (same generator as R2) |
| correct rim selected, annotated | 3/21 | 7/21 | 0/21 | **16/21** |
| ↳ other object / inaccurate / no detection | 18 / 0 / 0 | 5 / 9 / 0 | 3 / 18 / 0 | **0 / 0 / 5** |
| correct rim selected, propagated static (c01 + c04 + c06) | 18/149 | 2/149 | 28/149 | **120/149** |
| distractor frames c06 (54): correct / **other object** / none | 0 / 54 / 0 | 0 / 2 / 0 | 0 / 0 / 0 | **54 / 0 / 0** |
| cap absent c09 (59): false positives (empty half / blue-object half) | 59 (29 / 30) | 59 (29 / 30) | 59 (29 / 30) | **2 (1 / 1)** |
| rim accuracy, correct selections: centre p50 / p95 [px] | 1.76 / 3.73 | 4.05 / 6.65 | 3.78 / 4.46 | **1.38 / 3.80** |
| ↳ semi-axis abs. error a / b, p50 [px] | 1.70 / 1.88 | 0.80 / 1.54 | 2.48 / 5.08 | **1.44 / 2.79** |
| latency p50 / p95 [ms] | 77.1 / 94.0 | 14.5 / 16.2 | 11.3 / 12.6 | **16.4 / 19.9** |

Notes on the baseline columns:
- R2's c06 row counts no "other object" because its picks there are mostly *inaccurate* (the large shoulder ellipse overlaps the cap by IoU 0.3–0.8), never correct.
- The baselines' c09 false positives are 100 % by construction: they always select something.

**B1a detection rate by condition** (all frames):

| top | tilted | near | far | reflections | distractors | occlusion | motion | absent |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 1.00 | **0.00** | 0.86 | **0.41** | 0.93 | 1.00 | 0.78 | 0.97 | 0.03 |

## Findings

1. **Selection is solved where the rim is a candidate.**
   - B1a selects the rim in **16/16** annotated frames where EDCircles has it, and **0** other objects.
   - On the static propagated sets: 120/149, with **0 other objects** (c01 47/47, c06 54/54, c04 19/48).
2. **Distractors.**
   - The dark-blue pencil case is never selected (c06: 54/54 correct).
   - With the cap absent, 2/59 false positives (0/59 is the target). Both are a small round part inside the orange electronics box: a disc in a concentric ring, i.e. bottle-like context for pure geometry.
   - Likely removable by the known-bottle size prior (FP semi-axis ~10 px).
3. **Misses are rejections, never wrong picks.**
   - **Tilted (c02): 0 %.** EDCircles only offers the silhouette, and B1a correctly **rejects** it (low score) instead of returning it. **This is B1b's job.**
   - **Far (c04): 41 %.** The shoulder ellipse (nest context) flickers in and out of the EDCircles candidates. When it is missing, the rim scores just under 0.70 (with it: 0.79).
   - Occlusion (78 %) and near (86 %) misses are low-score rejections of the same kind.
4. **Accuracy** on correct selections: centre 1.38 px p50 (3.8 p95), axes 1.4–2.8 px. That is the order of the annotation uncertainty.
5. **Latency:** 16.4 ms p50, 19.9 ms p95 (Python). EdgeDrawing runs twice, once for ellipses and once for lines; sharing it is an easy saving. No 60 Hz optimisation was done yet, by decision.

## Open for B1a (not done, decisions needed)

- **Context flicker at distance.** Options:
  - add nested context from more than EDCircles (e.g. contour rings);
  - lower the context weight in known-bottle mode, where the size prior carries more weight.
- **Known-bottle mode** needs the B01 measurements (caliper).
- **Weights are reasoned, not fitted.** Any fitting must use a split of B01 and be reported as development tuning.
