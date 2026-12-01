# Geometric baselines B0 / R1 / R2 on B01 (01/12/2026)

**Data.** The B01 development data: 581 frames, 9 conditions (`data/perception/2026-12-01_B01_A2_validation`).

**Rim references.** Rims annotated manually on 26 representative frames, weighted to the hard conditions (`../2026-12-01_rim_annotation_B01`). The annotation quality rule (`qa_annotations.py`) accepts **21**:
- click residual ≤ 3 px;
- bootstrap centre std ≤ 3 px.

The 5 rejected annotations (1 tilted, 1 glare, 3 occlusion) mixed rim points with finger or glare edges. They are kept in the file but excluded.

The annotations are **references with uncertainty**:
- click residual 1.1–2.8 px (the cap edge itself is 2–3 px soft);
- centre std 0.3–2.1 px.

**No colour thresholds** in any B method. Generic (unknown-bottle) pixel limits only. Selection rules are deliberately naive (no context):

| Method | Selection rule |
| --- | --- |
| B0 | best edge support |
| R1 | strongest circle |
| R2 (EDCircles) | largest ellipse |

Script: `analyse.py` → `results/` (`table.md`, `summary.json`, `per_image/`).

## Results

**Candidate recall vs selection** (21 accepted reference rims; a match means IoU ≥ 0.80):

| | B0 contours + fit | R1 Hough circles | R2 EDCircles |
| --- | --- | --- | --- |
| candidate recall (rim among the candidates) | 0.76 | 0.52 | **0.76** |
| selection accuracy (rim selected) | 0.14 | 0.33 | **0.00** |
| selection, given the rim is a candidate | 0.19 | 0.64 | 0.00 |
| time p50 / p95 per frame | 78.5 / 95.9 ms | 15.2 / 18.1 ms | **12.1 / 14.1 ms** |
| candidates per frame (median) | 42 | 5 | 5 |

**By condition**, candidate recall (EDCircles):
- **100 %**: top view, near, far, reflections, distractors, occlusion (accepted frames);
- **0 % on tilted views** (0/5), for all three methods.

**Accuracy of the matching candidate** (16/21 rims, independent of selection):

| | centre error, median (max) | semi-axis error a / b (median) | IoU (median) |
| --- | --- | --- | --- |
| R2 | **1.18 px** (3.80) | 1.07 / 2.56 px | 0.956 |
| B0 | 2.12 px (3.63) | 2.17 / 2.15 px | 0.941 |

These errors are of the same order as the annotation uncertainty, so the references cannot resolve anything finer.

**Presence on all frames.** The B baselines select some ellipse in every frame: "100 % correct" with the cap present and **0 % with the cap absent**. Presence alone is therefore meaningless for them; only the rim metrics count.

## Answers to the milestone questions

1. **Does EDCircles find the actual rim?**
   - **Yes in non-tilted views:** 16/16 accepted rims across top, near, far, reflections, distractors and occlusion.
   - **No in tilted views** (0/5). There it returns the whole cap silhouette (top + side) or nothing near the cap. The real rim, the boundary between the top face and the side wall, is a weak dark-on-dark edge.
2. **Can geometric context reject distractors?** Not answered yet. The naive selection is the dominant failure: R2 has the rim in 76 % of frames but selects it in 0 %, choosing the largest ellipse, which is the bottle shoulder or body. This is a **candidate-selection failure**, B1's job.
3. **Is the extracted ellipse accurate enough?**
   - **For non-tilted views:** EDCircles' matching candidate is within ~1 px (centre) and ~1–2.5 px (axes) of the references, i.e. within the reference uncertainty.
   - **Rough pose impact:** at 30 cm (rim semi-axis ~60 px), 1 px of centre error ≈ 0.5 mm laterally, and 1 px of semi-axis error ≈ 1.7 % of depth ≈ 5 mm.
   - Better references (sub-pixel edges, more annotations) will be needed to go further.

## Implications for B1

- **Candidate generation: EDCircles** (recall 0.76, ~12 ms, accurate). B0 is too slow (79 ms) for no recall gain. Hough circles can't model tilt.
- **Main work 1, selection:** edge support, size prior (known/unknown bottle), and bottle context:
  - concentric or nested ellipses (cap rim inside the neck ring inside the shoulder in top views);
  - a cylinder side;
  - bottle-body lines.

  All are soft cues, scored rather than used as hard filters.
- **Main work 2, the tilted rim:**
  - the far half of the silhouette coincides with the rim, but the near half does not;
  - a rim-recovery step should search for the weak top-face/side-wall edge inside the silhouette candidate (along predicted normals) and refit the rim from the far silhouette arc plus that inner arc;
  - otherwise it should report the rim as invalid rather than return the silhouette.
- **Budget:** EDCircles at ~12 ms leaves ~4 ms for B1's logic inside a 60 Hz frame (Python). Otherwise drop to 30 Hz, or move parts to C++.
