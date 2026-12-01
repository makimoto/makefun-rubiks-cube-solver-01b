# makefun-rubiks-cube-solver-01

Entry for make.fun bounty `rubiks-cube-solver-01-run-20261129` ("Build the best Rubik's Cube solver").

`main.ts` (Node 22, run as `node /bot/main.ts`) solves each `/input/<id>/cube.txt` and writes
`/output/<id>/solution.txt`.

Approach: Kociemba two-phase search over the 6 distinct coordinate systems
({UD, RL, FB} axes × forward/inverse), pruned by an exact phase-1 distance table
(FlipSlice under the 16 D4h symmetries × Twist, 140.9M states) built at startup in
~4 s: exact distances 0–9, "≥10" elsewhere. Phase 1 uses an IDA* bounded by that
table; phase 2 finishes inside the G1 subgroup. A second, globally node-capped
pass revisits the worst cubes first. All budgets are node counts, never the
clock, so two runs are byte-identical.

Practice set (kit): score 828,887 vs house baseline 564,967 (v2: 720,319).
Local wall time ~19 s for all 10 cubes, peak RSS ~236 MB.

`cube.mjs` is derived from the kit's cube implementation (MIT — see NOTICE/LICENSE).
