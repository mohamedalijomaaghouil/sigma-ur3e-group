# B1b (B1a + localized weak-rim recovery) on B01: development results (01/12/2026)

**Not an independent validation.** B01 is the development set. No HSV thresholds are used. B1a is unchanged and stays a separate variant.

## Steps

1. **EdgeDrawing deduplicated in B1a.** One run now serves both ellipses and lines. Old vs new on all 581 frames:
   - 581/581 identical selections;
   - 1 rejection reason changed (no detection in both);
   - latency p50 17.8 → 15.8 ms.
   (Commit be4c1f9; it also fixes the B01 frame count: 581, not 640.)
2. **Far-distance context flicker** (B1a misses in c04).
   - Three alternative geometric evidences of the bottle neck and body were tested in generic mode (`far_context_investigation.py`). **None separates caps from clutter:**

     | Evidence | Caps (median) | Non-caps (median) | Verdict |
     | --- | --- | --- | --- |
     | ring support (scaled concentric ellipses) | 0.62 | **0.88** | measures clutter |
     | concentric closed contours | none found | none found | ring too faint |
     | ring-profile prominence | 0.25 | 0.48 | c09 false positives (0.21–0.23) ≈ rejected far caps (0.24–0.28) |

   - **B1a is left unchanged.** What would work:
     - the far caps show a stable ring at **×1.64–1.70** of the rim (shoulder): an *expected-ratio* test in **known-bottle mode**, once B01 is measured;
     - colour context (Method C).
3. **B1b**, as implemented in `core/rim_b1.py` (`detect_rim_b1b`), runs only when B1a accepts nothing.
   - **Seeds:**
     - silhouette seeds: EDCircles candidates rejected by B1a;
     - arc seeds: ellipses fitted to long curved EdgeDrawing segments.
   - **Search, per seed:**
     - local ROI with CLAHE on L and a multi-channel (Lab) gradient;
     - adaptive local Canny (percentile thresholds per channel);
     - RANSAC (5-point direct fits, Sampson distance + gradient/normal consistency), refit on inliers.
   - **Verification:**
     - local edge support ≥ 0.55, coverage ≥ 0.60, inlier RMS ≤ 1.2 px;
     - not the silhouette (IoU < 0.85 with every silhouette seed);
     - silhouette seeds: 25–75 % of the rim perimeter shared with the seed boundary;
     - **cylinder consistency** with some silhouette seed, measured along the rim's own axes:
       - silhouette width ≈ rim width (±15 %);
       - silhouette longer along the rim's minor axis;
       - small lateral offset;
     - ambiguity rejection;
     - then the same scoring as B1a (≥ 0.70).
   - **Iterations, all measured on B01:**
     - without the cylinder test, cap-absent false positives were 13/59;
     - a first cylinder test compared semi-axes by label, which is wrong for strongly tilted caps (the fitted silhouette's major axis then lies along the rim's minor axis); fixed by comparing extents along the rim's own directions.

   **Synthetic tilted caps** (weak top/side contrast): recovered with IoU 0.93–0.95.

## Results (R2 / B1a / B1b)

| | R2 | B1a | B1b |
| --- | --- | --- | --- |
| candidate recall, annotated (21) | 0.76 | 0.76 | **0.86** |
| correct rim selected, annotated (21) | 0/21 | 16/21 | **18/21** |
| ↳ other object / inaccurate / none | 3 / 18 / 0 | 0 / 0 / 5 | **1** / 0 / 2 |
| correct rim, propagated static (c01 + c04 + c06) | 28/149 | 120/149 | 120/149 |
| distractor frames c06: correct / other object / none | 0 / 0 / 0 | 54 / 0 / 0 | 54 / 0 / 0 |
| **cap absent c09: false positives** (empty / blue objects) | 59 (29 / 30) | **2** (1 / 1) | **7** (3 / 4); **5** in reproducible single-threaded mode (see the C0 notes) |
| rim accuracy, correct selections: centre p50 / p95 | 3.78 / 4.46 px | 1.38 / 3.80 px | 1.38 / 3.80 px |
| latency p50 / **p95** | 11.3 / 12.8 ms | 14.4 / 17.4 ms | 16.1 / **306 ms** |

**Frames where B1b detects and B1a does not: 15. Only 2 are correct** (`results/b1b_gains_vs_b1a.jpg`):
- correct: c02 000007 (IoU 0.89) and c02 000052 (IoU 0.82);
- wrong:
  - c02 000029: a refraction ellipse on the transparent bottle body;
  - c04 000047: a part in the electronics box;
  - **c07: all 6 extra detections are fingers or knuckles**, so B1b's apparent occlusion gain (0.78 → 0.88) is false;
  - c09: 5 frames.

Overall, B1b detects something in 3/59 tilted frames.

## Conclusion

**B1b, as it stands, is not an improvement over B1a.** It recovers some weakly visible tilted rims: 2 more correct, on 5 annotated tilted frames. But its additional detections are only **2/15 correct**: cap-absent false positives rise from 2 to 7/59, there is 1 wrong pick in the annotated set, and p95 latency is 306 ms.

**Why:**
1. The weak near-half rim edge (dark top face on dark side wall) is often not measurable at all, even with local enhancement.
2. Generic geometry cannot tell a cap silhouette from small ring-like structures (fingers, refractions, electronics) without a size or object prior.

Thresholds were not tightened further: correct recoveries score 0.73–0.79 and false positives 0.70–0.94, so they overlap. Tightening on 5 annotated tilted frames would also be over-fitting.

B1b stays as a documented **experimental** variant (`B1b` in `cap_eval`). B1a remains the geometric selection baseline.

## Recommended next steps (decisions for the team)

1. **Weak-rim recovery inside a COLOUR-derived silhouette (Method C).** Method A's cap region *is* the cap silhouette (top + side). Searching for the rim inside it removes the silhouette-proposal problem and most false positives (fingers, refractions, electronics).
2. **Known-bottle mode** (measure B01): a size prior and an expected shoulder ratio would reject the small ring-like structures and stabilise the far context.
3. **More tilted annotations:** only 5 accepted tilted references exist, too few to tune or judge B1b.
