# Rubik's Cube solver — two-phase portfolio

My own implementation of Kociemba's two-phase algorithm (the public
algorithm named in the kit's RULES.txt), written from the algorithm's
description: cubie coordinates, move tables, pruning tables built by BFS,
phase 1 into the subgroup &lt;U,D,R2,F2,L2,B2&gt;, phase 2 inside it.

On top of the plain two-phase search, a portfolio: for each cube I search
the cube itself, its inverse, and two axis-changed views (a different pair
of faces as U/D), each with a fixed node budget, and keep the shortest
solution. The node budgets are fixed constants, never the clock, so two
runs on the same set write identical bytes.

## Local results (practice set, kit's own checker)

- Practice score: **694,033** (lengths 16, 19, 18, 20, 17, 20, 20, 19, 20, 20;
  optimal ceiling on this set is 843,270)
- Two held-out sets drawn from the kit's generator: **756,190** and **743,953**
- Runtime: ~27 s for 10 cubes on this machine (limit 60 s); heap fits in 400 MB
- Determinism: two runs produce byte-identical outputs

## Why it is not optimal

A plain two-phase search bottoms out around 20 moves on the hard cubes of
this set (e.g. i004: phase-1 distance 10, two-phase minimum 20, optimal 15).
Closing the remaining gap needs an optimal solver (pattern databases and a
much faster search), which this entry does not attempt. The score above is
the honest result of the two-phase portfolio.

## License

MIT (see LICENSE).
