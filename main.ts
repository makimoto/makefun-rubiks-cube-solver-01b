// rubiks-cube-solver-01 entry v2: Kociemba two-phase search (kit baseline solver, MIT,
// see NOTICE) extended with whole-cube symmetry views and inverse-cube views, plus a
// deep-dive pass that concentrates a large node budget on the cubes the first pass
// left long. Deterministic by construction: every search is bounded by node counts,
// never by the clock, and views are tried in a fixed order, so two runs write
// identical bytes.
//
// Pass 1: all 24 rotations of the cube, then all 24 rotations of its inverse, each
// with a fixed node budget, keeping the shortest solution found (later searches are
// capped at best-1 moves, which prunes them hard). Stop early for a cube at 16 moves.
// Pass 2 (only for cubes still at 19+ moves): the same 48 views, inverse views first,
// with a much larger per-view budget, drawn from a fixed per-cube node pool, until
// the cube reaches 17 moves or its pool runs out. (Measured: wins of this kind, when
// they exist, arrive within the first ~50M nodes; cubes that resist 100M nodes in
// every view do not yield to a bigger pool either, so the pool stays small and the
// whole run keeps a wide margin under the time limit.)
// If no view yields a solution (not seen on the practice set), fall back to a deep
// canonical-orientation search, then to a node-capped first-solution search.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { Cube, moveName } from './cube.mjs';
import { initTables, solve } from './twophase.mjs';
import { ROTATIONS, applyRotation, moveFaceBack } from './views.mjs';

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

const VIEW_NODES = 600000;
const TARGET = 16;
const DEEP_VIEW_NODES = 25000000;
const DEEP_TARGET = 17;
const DEEP_MIN_BEST = 19;
const DEEP_POOL_PER_CUBE = 60000000;

function inverseCube(c) {
  const inv = new Cube();
  for (let i = 0; i < 8; i++) { inv.cp[c.cp[i]] = i; inv.co[c.cp[i]] = (3 - c.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { inv.ep[c.ep[i]] = i; inv.eo[c.ep[i]] = c.eo[i]; }
  return inv;
}

function scanViews(facelets, best, nodesPerView, target, invFirst, pool) {
  for (const invFlag of invFirst ? [true, false] : [false, true]) {
    for (const M of ROTATIONS) {
      if (best !== null && best.length <= target) return best;
      if (pool !== null && pool.left <= 0) return best;
      let cube = Cube.fromFacelets(applyRotation(facelets, M));
      if (cube === null) continue;
      if (invFlag) cube = inverseCube(cube);
      const cap = best === null ? 22 : Math.min(22, best.length - 1);
      if (cap < 1) return best;
      const budget = pool === null ? nodesPerView : Math.min(nodesPerView, pool.left);
      const r = solve(cube, { maxLength: cap, nodes: budget, first: false });
      if (pool !== null) pool.left -= r.nodes;
      if (r.moves) {
        let mv = r.moves.map((m) => {
          const face = 'URFDLB'[(m / 3) | 0];
          return 'URFDLB'.indexOf(moveFaceBack(face, M)) * 3 + (m % 3);
        });
        if (invFlag) mv = mv.reverse().map((m) => ((m / 3) | 0) * 3 + [2, 1, 0][m % 3]);
        if (best === null || mv.length < best.length) best = mv;
      }
    }
  }
  return best;
}

function solveCube(facelets) {
  let best = scanViews(facelets, null, VIEW_NODES, TARGET, false, null);
  if (best !== null && best.length >= DEEP_MIN_BEST) {
    best = scanViews(facelets, best, DEEP_VIEW_NODES, DEEP_TARGET, true, { left: DEEP_POOL_PER_CUBE });
  }
  if (best !== null) return best;
  const cube = Cube.fromFacelets(facelets);
  const deep = solve(cube, { maxLength: 22, nodes: 20000000, first: false });
  if (deep.moves) return deep.moves;
  const first = solve(cube, { maxLength: 25, nodes: 200000000, first: true });
  return first.moves ?? [];
}

initTables();
for (const id of readdirSync(I).sort()) {
  const facelets = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
  const moves = solveCube(facelets);
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), moves.map(moveName).join(' ') + '\n');
}
