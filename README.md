# Rubik's Cube solver v3 — G1-sandwich, 6-view portfolio, two stages

My own implementation of Kociemba's two-phase algorithm (the public
algorithm named in the kit's RULES.txt), written from the algorithm's
description: cubie coordinates, move tables, pruning tables built by BFS,
phase 1 into the subgroup &lt;U,D,R2,F2,L2,B2&gt;, phase 2 inside it.

On top of the plain two-phase search, a G1-sandwich search: a forward
phase-1 DFS (pruned by the sliceTwist/sliceFlip tables), and at every node
whose state is in G1, a lookup in a precomputed G1 ball of radius 8
(5,068,603 states) — a forward path ending in the ball is a solution whose
length is forward depth + ball distance. The sandwich runs in a 6-view
portfolio (the cube, its inverse, and two other U/D axes — R up, F up —
each also inverted, i.e. normal-inverse scramble search), in two stages:
stage 1 searches forward depth 11 and stops a cube at 17; stage 2 searches
forward depth 12, only for cubes still above 17, starting from the stage-1
best. Node budgets are fixed constants and depths are fixed, never the
clock, so two runs on the same set write identical bytes. If the sandwich
finds nothing for a cube, the two-phase portfolio (v1) answers it instead.

## Local results (practice set, kit's own checker)

- Practice score: **740,829** (lengths 16, 17, 16, 20, 17, 19, 20, 19, 20, 17;
  optimal ceiling on this set is 843,270; v2 scored 728,407, v1 694,033)
- Two held-out sets drawn from the kit's generator: **760,421** and **773,916**
  (average 767,169; v2's claimed average was 760,587, v1's 750,072)
- Runtime: ~36 s for 10 cubes on the practice set, ~46 s on held-out sets
  (limit 60 s); heap fits in 400 MB
- Determinism: two runs produce byte-identical outputs

## Why it is not optimal

The two cubes that stay above optimal are i008 (19, optimal 17) and i009
(20, optimal 17): their optimal splits need forward depth 14, and a
depth-13 search is already 9–15 s per variant — depth 14 cannot fit the
60 s set budget. A meet-in-the-middle tail on the G1 suffix was measured
and gives no improvement (the ball already covers every suffix up to 8,
and the bottleneck is forward depth, not the tail). Closing the remaining
gap needs a fundamentally faster search (the winners' 1–13 s runtimes come
from symmetry-compressed embedded pruning data and a much leaner inner
loop), which this entry does not attempt. The score above is the honest
result of the two-stage 6-view sandwich.

## License

MIT (see LICENSE).
