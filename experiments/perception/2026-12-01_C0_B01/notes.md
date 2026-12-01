# C0: hybrid colour-geometry cap detector, on B01 (development data, 01/12/2026)

**Not an independent validation.** B01 is the development set. C0's weights and thresholds are reasoned defaults (`core/hybrid_cap.py`, `C0Params`), not fitted.

**Principle.** HSV gives the cap **regions** (method A, all area-plausible candidates kept, colour-only and recovered masks both kept). Colour-independent **geometry** decides which region is a cap. The geometric scores (weights in brackets):

| Score | Weight | What it measures |
| --- | --- | --- |
| `rim` | 0.30 | an associated EDCircles ellipse, scored on gradient-consistent edge support and coverage |
| `shape` | 0.15 | how well the region outline fits an ellipse, × aspect plausibility |
| `nest` | 0.20 | larger concentric ellipses (neck, shoulder) |
| `bottle` | 0.20 | the bottle is **wider** than the candidate: axis lines on both sides at 1.3–4.5× its half-width |
| `cyl` | 0.15 | an associated rim inside the region like the top of a short cylinder |

**Localisation** needs at least one independent cue among rim / nest / bottle / cyl, a score ≥ 0.45, and no ambiguity between distinct regions.

**Rim validity is separate.** For the selected cap only, the rim candidates are:
- EDCircles ellipses;
- an ellipse fitted to the measured edges along the region boundary;
- B1b recovery inside the colour silhouette.

Each is verified on edge support, coverage, RMS and cylinder consistency, plus two rules when tilted:
- never the whole silhouette;
- **top vs bottom**: the top rim is offset from the silhouette centre *away* from the bottle body (direction from the bottle lines). When the body direction is unknown, no tilted rim is reported.

**Variants:** **C0a** = A0 + geometry; **C0b** = A2 (highlight recovery) + geometry. Script: `analyse.py` → `results/` (`table.md`, `summary.json`, `per_frame.csv`, `images/`).

**Cap-location references** (175 frames):

| Reference | Frames |
| --- | --- |
| accepted rim annotations | 21 |
| rejected annotations, location only | 5 |
| static propagated (c01 + c04 + c06) | 149 |

c09 is cap-absent (59 frames). **Correct** = exactly one detection, on the cap (inside the reference ellipse ×1.5).

## Results

| | A0 | A2 | B1a | B1b | C0a | **C0b** |
| --- | --- | --- | --- | --- | --- | --- |
| **correct cap identification** (175 referenced) | 157 | 128 | 138 | 140 | 140 | **169** |
| ↳ wrong object / multiple / missed | 0 / 17 / 1 | 0 / 46 / 1 | 0 / 0 / 37 | 3 / 0 / 32 | 0 / 0 / 35 | **0 / 0 / 6** |
| ↳ annotated / approx / propagated | 16/21, 4/5, 137/149 | 12/21, 4/5, 112/149 | 16/21, 2/5, 120/149 | 18/21, 2/5, 120/149 | 18/21, 2/5, 120/149 | **18/21, 2/5, 149/149** |
| same-colour distractors c06: correct / wrong / multiple / missed | 45 / 0 / 14 / 0 | 19 / 0 / 40 / 0 | 59 / 0 / 0 / 0 | 59 / 0 / 0 / 0 | 59 / 0 / 0 / 0 | **59 / 0 / 0 / 0** |
| **cap absent c09: false-positive frames** | 28/59 | 28/59 | 2/59 | 5/59 (reproducible mode; 6-7 with multi-threaded OpenCV) | **0/59** | **0/59** |
| rim valid, share of single detections | – | – | (rim-only) | (rim-only) | 95 % | 95 % |
| **rim valid / rim correct** (21 annotated) | – | – | 16 / 16 | 19 / 18 | 16 / 16 | **16 / 16** |
| rim accuracy, correct rims: centre p50 / p95 | – | – | 1.18 / 2.50 px | 1.44 / 3.12 px | 1.18 / 2.39 px | 1.18 / 2.39 px |
| ↳ semi-axis abs. error a / b, p50 | – | – | | | 1.07 / 2.47 px | 1.07 / 2.47 px |
| latency p50 / p95 | 1.1 / 2.4 ms | 1.5 / 2.9 ms | 16.3 / 19.4 ms | 17.8 / 312 ms | 25.1 / 38.2 ms | **25.6 / 43.6 ms** |

**Per condition**, detected share of all frames; correct where a reference exists:

| Condition | A0 | A2 | B1a | C0a | **C0b** |
| --- | --- | --- | --- | --- | --- |
| top view | 100 %; 49/49 | 100 %; 49/49 | 100 %; 49/49 | 100 %; 49/49 | **100 %; 49/49** |
| tilted | 100 %; 4/6 | 100 %; 2/6 | 0 %; 0/6 | 37 %; 3/6 | **37 %; 3/6** |
| near | 100 %; 1/1 | 100 %; 1/1 | 86 %; 1/1 | 100 %; 1/1 | **100 %; 1/1** |
| far | 100 %; 49/49 | 100 %; 49/49 | 41 %; 20/49 | 41 %; 20/49 | **100 %; 49/49** |
| reflections | 92 %; 4/6 | 93 %; 3/6 | 93 %; 5/6 | 83 %; 5/6 | **90 %; 5/6** |
| distractors | 100 %; 45/59 | 100 %; 19/59 | 100 %; 59/59 | 100 %; 59/59 | **100 %; 59/59** |
| occlusion | 86 %; 5/5 | 100 %; 5/5 | 78 %; 4/5 | 54 %; 3/5 | **54 %; 3/5** |
| motion | 100 % | 100 % | 97 % | 100 % | **100 %** |
| absent | 47 % | 47 % | 3 % | 0 % | **0 %** |

## Findings

1. **C0b identifies the cap best:** 169/175 referenced frames, **with no wrong object and no double detection**.
   - Every same-colour distractor frame is handled: the pencil case and the mouse are never selected.
   - The cap-absent frames give **0/59** false positives.
2. **Highlight recovery helps the hybrid** (C0b vs C0a), unlike in method A alone. It is decisive at distance: far 49/49 vs 20/49. Without it, the far cap's colour region is broken up by reflections and loses its geometric evidence. Elsewhere C0a = C0b.
3. **Separating localisation from rim validity works.**
   - Every rim C0 declares valid on the annotated frames is correct (16/16, centre 1.18 px p50).
   - Where the rim cannot be verified (most tilted views), the cap is still localised with `rim_valid = False` (`images/*cap_no_rim*`).
   - **Iteration:** a first version reported the cap's **bottom edge** as the rim on a tilted frame (rim valid but IoU 0.31). The top-vs-bottom rule fixed it. Rims recovered inside the silhouette are now rare (2 frames) and only reported when the body direction is known.
4. **Weak spots are misses, never wrong picks:**
   - tilted: 37 % detected, 3/6 referenced;
   - occlusion: 54 %, 3/5;
   - one glare frame (c05 000005).

   The rejected tilted caps often carry only one weak cue (e.g. bottle score 0.29 < 0.45: `images/C0b_failure_missed_c02_000015.jpg`). By design, no geometry-only fallback or temporal tracking was used (C1).
5. **Latency:** 25.6 ms p50 / 43.6 ms p95 (Python, A2 + EDCircles + geometry), which is above the 16.7 ms of 60 Hz; accuracy was prioritised.
6. **Reproducibility (investigated 01/12/2026).** B1b's cap-absent false positives varied between runs (6/59, 7/59).
   - **Cause:** with multi-threaded OpenCV (20 threads), the decision on c09 000054 flipped between *processes*: 4/6 detected vs 2/6 none, even with PYTHONHASHSEED fixed. Every component was bit-identical within one process. The recovered candidate's score sits right at the 0.70 threshold, and tiny floating-point differences from multi-threaded OpenCV routines tip it. With **one OpenCV thread** the result was always the same (6/6).
   - **Fix:** every evaluation script now calls `cap_eval.reproducible()` (one OpenCV thread, fixed seeds) and stores the settings and library versions in `summary.json`. Two full runs of this evaluation gave **0 differing decisions out of 3486**.
   - **Reproducible numbers:** B1b 5/59. All other numbers are unchanged. Latency is not worse single-threaded.
   - **Robustness implication:** decisions within ~1e-3 of a threshold are fragile. A minimum decision margin, or hysteresis in tracking (C1), should be considered.

## Representative images (`results/images/`)

- **success_distractor:** the cap is chosen, the pencil case and the mouse rejected ("no-ev").
- **success_far, success_reflection:** cap and rim.
- **success_tilted_rim:** the cap is localised (and a rim, when one passes all checks).
- **cap_no_rim:** a tilted cap is localised, with the rim reported as not measurable.
- **failure_missed:** a tilted cap whose geometric evidence is below threshold.

## Open for C1 (not done, by decision)

- **Temporal tracking:** the tilted and occluded misses are isolated frames inside sequences where the cap is detected.
- **Geometry-only fallback** when no colour candidate exists (e.g. other cap colours).
- **Known-bottle mode:** size prior and shoulder ratio. B01 still needs measuring.
- **More tilted and occluded annotations:** 6 and 5 referenced frames are too few for firm conclusions.
- **Latency:** share edge maps between A and the geometry; consider a C++ path if 60 Hz is needed.
