# makefun-rubiks-cube-solver-01

Entry for make.fun bounty `rubiks-cube-solver-01-run-20261129` ("Build the best Rubik's Cube solver").

`main.ts` (Node 22, run as `node /bot/main.ts`) solves each `/input/<id>/cube.txt` and writes
`/output/<id>/solution.txt`.

Approach: Kociemba's two-phase algorithm (the kit's baseline solver, cubejs-derived, MIT — see
NOTICE), extended in three ways:

- the search keeps going after the first solution within a deterministic node budget
  (node counts only, never the clock, so runs are byte-identical);
- all 24 whole-cube rotations of the cube are tried as symmetry views (conjugation by
  facelet-level rotation + colour relabelling, `views.mjs`), and later searches are capped
  at one move under the best solution so far;
- all 24 rotations of the inverse cube are tried as well, mapping solutions back by
  inversion.

Practice set (kit): score 703,035 vs house baseline 564,967.
