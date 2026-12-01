// Exact-Phase-1 (FlipSlice_sym x Twist exact distances 0..9, >=10 elsewhere) 6-axis two-phase solver
// with L1-cache fsMinDist/twMinDist pre-filter, deferred Phase-2 edge updates,
// and globally-capped worst-first Pass 2 (strictly bounded worst-case runtime, 100% deterministic).
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { BASIC, Cube, moveName } from './cube.mjs';

const tStart = performance.now();

// --- Coordinates ---
const Cnk = (n, k) => {
  if (n < k) return 0;
  if (k > n / 2) k = n - k;
  let s = 1;
  for (let i = n, j = 1; i !== n - k; i--, j++) { s *= i; s /= j; }
  return s;
};
const factorial = (n) => { let r = 1; for (let i = 2; i <= n; i++) r *= i; return r; };
const rotateLeft = (a, l, r) => { const t = a[l]; for (let i = l; i < r; i++) a[i] = a[i + 1]; a[r] = t; };
const rotateRight = (a, l, r) => { const t = a[r]; for (let i = r; i > l; i--) a[i] = a[i - 1]; a[l] = t; };

function permutationIndex(corners, start, end, fromEnd = false) {
  const maxOur = end - start, maxB = factorial(maxOur + 1), maxAll = corners ? 7 : 11, name = corners ? 'cp' : 'ep';
  const our = new Int8Array(maxOur + 1);
  return {
    set(cube, index) {
      for (let i = 0; i <= maxOur; i++) our[i] = i + start;
      let b = index % maxB, a = (index / maxB) | 0;
      const perm = cube[name];
      for (let i = 0; i <= maxAll; i++) perm[i] = -1;
      for (let j = 1; j <= maxOur; j++) {
        let k = b % (j + 1); b = (b / (j + 1)) | 0;
        while (k-- > 0) rotateRight(our, 0, j);
      }
      let x = maxOur;
      if (fromEnd) { for (let j = 0; j <= maxAll; j++) { const c = Cnk(maxAll - j, x + 1); if (a >= c) { perm[j] = our[maxOur - x]; a -= c; x--; } } }
      else { for (let j = maxAll; j >= 0; j--) { const c = Cnk(j, x + 1); if (a >= c) { perm[j] = our[x]; a -= c; x--; } } }
      return cube;
    },
    get(cube) {
      const perm = cube[name];
      for (let i = 0; i <= maxOur; i++) our[i] = -1;
      let a = 0, b = 0, x = 0;
      if (fromEnd) { for (let j = maxAll; j >= 0; j--) if (start <= perm[j] && perm[j] <= end) { a += Cnk(maxAll - j, x + 1); our[maxOur - x] = perm[j]; x++; } }
      else { for (let j = 0; j <= maxAll; j++) if (start <= perm[j] && perm[j] <= end) { a += Cnk(j, x + 1); our[x] = perm[j]; x++; } }
      for (let j = maxOur; j >= 0; j--) { let k = 0; while (our[j] !== start + j) { rotateLeft(our, 0, j); k++; } b = (j + 1) * b + k; }
      return a * maxB + b;
    },
  };
}

const COORD = {
  URFtoDLF: permutationIndex(true, 0, 5),
  URtoUL: permutationIndex(false, 0, 2),
  UBtoDF: permutationIndex(false, 3, 5),
  URtoDF: permutationIndex(false, 0, 5),
  FRtoBR: permutationIndex(false, 8, 11, true),
};
function getTwist(c) { let v = 0; for (let i = 0; i < 7; i++) v = 3 * v + c.co[i]; return v; }
function setTwist(c, t) { let p = 0; for (let i = 6; i >= 0; i--) { const o = t % 3; t = (t / 3) | 0; c.co[i] = o; p += o; } c.co[7] = (3 - (p % 3)) % 3; }
function getFlip(c) { let v = 0; for (let i = 0; i < 11; i++) v = 2 * v + c.eo[i]; return v; }
function setFlip(c, f) { let p = 0; for (let i = 10; i >= 0; i--) { const o = f & 1; f >>= 1; c.eo[i] = o; p ^= o; } c.eo[11] = p; }
function getSlice(c) { let a = 0, x = 0; for (let j = 11; j >= 0; j--) if (c.ep[j] >= 8) { a += Cnk(11 - j, x + 1); x++; } return a; }
function setSlice(c, sl) { for (let i = 0; i < 12; i++) c.ep[i] = 0; let a = sl, x = 3; for (let j = 0; j < 12; j++) { const k = Cnk(11 - j, x + 1); if (a >= k) { c.ep[j] = 8 + (3 - x); a -= k; x--; } } }
function cornerParity(c) { let s = 0; for (let i = 7; i >= 1; i--) for (let j = i - 1; j >= 0; j--) if (c.cp[j] > c.cp[i]) s++; return s & 1; }
function inverseCube(c) {
  const inv = new Cube();
  for (let i = 0; i < 8; i++) { inv.cp[c.cp[i]] = i; inv.co[c.cp[i]] = (3 - c.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { inv.ep[c.ep[i]] = i; inv.eo[c.ep[i]] = c.eo[i]; }
  return inv;
}

// --- 3D Geometry, 3 Axis Rotations, D4h Symmetries ---
const FACES = 'URFDLB';
const NORMAL = { U:[0,1,0], R:[1,0,0], F:[0,0,1], D:[0,-1,0], L:[-1,0,0], B:[0,0,-1] };
const FACE_OF_NORMAL = {};
for (const f of FACES) FACE_OF_NORMAL[NORMAL[f].join(',')] = f;
function faceletPos(idx) {
  const face = FACES[(idx/9)|0], k = idx%9, r = (k/3)|0, c = k%3;
  switch (face) {
    case 'U': return { p:[c-1, 1, r-1], n:[0,1,0] };
    case 'D': return { p:[c-1,-1, 1-r], n:[0,-1,0] };
    case 'F': return { p:[c-1, 1-r, 1], n:[0,0,1] };
    case 'B': return { p:[1-c, 1-r,-1], n:[0,0,-1] };
    case 'R': return { p:[1, 1-r, 1-c], n:[1,0,0] };
    case 'L': return { p:[-1, 1-r, c-1], n:[-1,0,0] };
  }
}
const POS = [], KEY2IDX = new Map();
for (let i = 0; i < 54; i++) { const {p,n} = faceletPos(i); POS.push({p,n}); KEY2IDX.set(p.join(',')+'|'+n.join(','), i); }
const matVec = (M,v)=>[ M[0][0]*v[0]+M[0][1]*v[1]+M[0][2]*v[2], M[1][0]*v[0]+M[1][1]*v[1]+M[1][2]*v[2], M[2][0]*v[0]+M[2][1]*v[1]+M[2][2]*v[2] ];
const matMul = (A,B)=>A.map((row,i)=>[0,1,2].map(j=>A[i][0]*B[0][j]+A[i][1]*B[1][j]+A[i][2]*B[2][j]));
const matT = (M)=>M[0].map((_,j)=>M.map(row=>row[j]));
const matDet = (M)=> M[0][0]*(M[1][1]*M[2][2]-M[1][2]*M[2][1]) - M[0][1]*(M[1][0]*M[2][2]-M[1][2]*M[2][0]) + M[0][2]*(M[1][0]*M[2][1]-M[1][1]*M[2][0]);
const matPow = (M, k) => { let r = [[1,0,0],[0,1,0],[0,0,1]]; for (let i = 0; i < k; i++) r = matMul(r, M); return r; };

function makeFaceletMap(M) {
  const perm = new Int8Array(54);
  for (let i = 0; i < 54; i++) { const {p, n} = POS[i]; perm[KEY2IDX.get(matVec(M,p).join(',')+'|'+matVec(M,n).join(','))] = i; }
  const relabel = {};
  for (const f of FACES) relabel[f] = FACE_OF_NORMAL[matVec(M, NORMAL[f]).join(',')];
  const Minv = matT(M);
  const moveBack = new Int8Array(18);
  for (let m = 0; m < 18; m++) moveBack[m] = FACES.indexOf(FACE_OF_NORMAL[matVec(Minv, NORMAL[FACES[(m/3)|0]]).join(',')]) * 3 + (m % 3);
  return { M, det: matDet(M), perm, relabel, moveBack };
}
function applyMapFacelets(s, map) { let out = ''; for (let j = 0; j < 54; j++) out += map.relabel[s[map.perm[j]]]; return out; }

const URF3 = [[0,1,0],[0,0,1],[1,0,0]];
const AXIS_MAPS = [makeFaceletMap(matPow(URF3, 0)), makeFaceletMap(matPow(URF3, 1)), makeFaceletMap(matPow(URF3, 2))];

const S_F2  = [[-1,0,0],[0,-1,0],[0,0,1]];
const S_U4  = [[0,0,-1],[0,1,0],[1,0,0]];
const S_LR2 = [[-1,0,0],[0,1,0],[0,0,1]];
const SYM_MAPS = [];
for (let a = 0; a < 2; a++) for (let b = 0; b < 4; b++) for (let c = 0; c < 2; c++) SYM_MAPS.push(makeFaceletMap(matMul(matMul(matPow(S_F2, a), matPow(S_U4, b)), matPow(S_LR2, c))));
const matKey = (M) => M.flat().join(',');
const matIdx = new Map(SYM_MAPS.map((x, i) => [matKey(x.M), i]));
const SYM_MUL = new Int8Array(256), SYM_INV = new Int8Array(16);
for (let i = 0; i < 16; i++) for (let j = 0; j < 16; j++) { const k = matIdx.get(matKey(matMul(SYM_MAPS[i].M, SYM_MAPS[j].M))); SYM_MUL[i * 16 + j] = k; if (k === 0) SYM_INV[i] = j; }
const CONJ_MOVE = new Int8Array(16 * 18);
for (let s = 0; s < 16; s++) {
  const { M, det } = SYM_MAPS[s];
  for (let m = 0; m < 18; m++) CONJ_MOVE[s * 18 + m] = FACES.indexOf(FACE_OF_NORMAL[matVec(M, NORMAL[FACES[(m/3)|0]]).join(',')]) * 3 + (det === 1 ? (m % 3) : (2 - (m % 3)));
}

const N_TWIST = 2187, N_FLIP = 2048, N_SLICE = 495, N_SLICE2 = 24;
const N_FRtoBR = 11880, N_URFtoDLF = 20160, N_URtoDF = 20160, N_URtoUL = 1320, N_UBtoDF = 1320;
const MOVES2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];
const IN_MOVES2 = new Uint8Array(18); for (const m of MOVES2) IN_MOVES2[m] = 1;
const PARITY_MOVE = [Int8Array.from([1,0,1,1,0,1,1,0,1,1,0,1,1,0,1,1,0,1]), Int8Array.from([0,1,0,0,1,0,0,1,0,0,1,0,0,1,0,0,1,0])];

function moveTable(corners, coord, size) {
  const table = new Int32Array(size * 18), c = new Cube(), apply = corners ? 'cornerMultiply' : 'edgeMultiply';
  for (let i = 0; i < size; i++) {
    COORD[coord].set(c, i);
    for (let j = 0; j < 6; j++) { for (let k = 0; k < 3; k++) { c[apply](BASIC[j]); table[i * 18 + j * 3 + k] = COORD[coord].get(c); } c[apply](BASIC[j]); }
  }
  return table;
}
const T_URtoDF10 = new Uint16Array(N_URtoDF * 10);
{
  const c = new Cube();
  for (let i = 0; i < N_URtoDF; i++) {
    COORD.URtoDF.set(c, i);
    // U (0,1,2)
    for (let k = 0; k < 3; k++) { c.edgeMultiply(BASIC[0]); T_URtoDF10[i*10 + k] = COORD.URtoDF.get(c); } c.edgeMultiply(BASIC[0]);
    // R2 (3)
    c.edgeMultiply(BASIC[1]).edgeMultiply(BASIC[1]); T_URtoDF10[i*10 + 3] = COORD.URtoDF.get(c); c.edgeMultiply(BASIC[1]).edgeMultiply(BASIC[1]);
    // F2 (4)
    c.edgeMultiply(BASIC[2]).edgeMultiply(BASIC[2]); T_URtoDF10[i*10 + 4] = COORD.URtoDF.get(c); c.edgeMultiply(BASIC[2]).edgeMultiply(BASIC[2]);
    // D (5,6,7)
    for (let k = 0; k < 3; k++) { c.edgeMultiply(BASIC[3]); T_URtoDF10[i*10 + 5 + k] = COORD.URtoDF.get(c); } c.edgeMultiply(BASIC[3]);
    // L2 (8)
    c.edgeMultiply(BASIC[4]).edgeMultiply(BASIC[4]); T_URtoDF10[i*10 + 8] = COORD.URtoDF.get(c); c.edgeMultiply(BASIC[4]).edgeMultiply(BASIC[4]);
    // B2 (9)
    c.edgeMultiply(BASIC[5]).edgeMultiply(BASIC[5]); T_URtoDF10[i*10 + 9] = COORD.URtoDF.get(c); c.edgeMultiply(BASIC[5]).edgeMultiply(BASIC[5]);
  }
}

const twistMove = new Uint16Array(N_TWIST * 18), flipMove = new Uint16Array(N_FLIP * 18), sliceMove = new Uint16Array(N_SLICE * 18);
{
  const c = new Cube();
  for (let i = 0; i < N_TWIST; i++) { setTwist(c, i); for (let j = 0; j < 6; j++) { for (let k = 0; k < 3; k++) { c.cornerMultiply(BASIC[j]); twistMove[i*18+j*3+k] = getTwist(c); } c.cornerMultiply(BASIC[j]); } }
  for (let i = 0; i < N_FLIP; i++) { setFlip(c, i); for (let j = 0; j < 6; j++) { for (let k = 0; k < 3; k++) { c.edgeMultiply(BASIC[j]); flipMove[i*18+j*3+k] = getFlip(c); } c.edgeMultiply(BASIC[j]); } }
  for (let i = 0; i < N_SLICE; i++) { setSlice(c, i); for (let j = 0; j < 6; j++) { for (let k = 0; k < 3; k++) { c.edgeMultiply(BASIC[j]); sliceMove[i*18+j*3+k] = getSlice(c); } c.edgeMultiply(BASIC[j]); } }
}
const T_FRtoBR = moveTable(false, 'FRtoBR', N_FRtoBR);
const T_URFtoDLF = moveTable(true, 'URFtoDLF', N_URFtoDLF);
const T_URtoUL = moveTable(false, 'URtoUL', N_URtoUL);
const T_UBtoDF = moveTable(false, 'UBtoDF', N_UBtoDF);
const T_FRtoBR24_10 = new Uint8Array(24 * 10);
for (let sl = 0; sl < 24; sl++) for (let k = 0; k < 10; k++) T_FRtoBR24_10[sl * 10 + k] = T_FRtoBR[sl * 18 + MOVES2[k]];
const T_URFtoDLF10 = new Uint16Array(N_URFtoDLF * 10);
for (let c = 0; c < N_URFtoDLF; c++) for (let k = 0; k < 10; k++) T_URFtoDLF10[c * 10 + k] = T_URFtoDLF[c * 18 + MOVES2[k]];
const PARITY_M10 = [Int8Array.from(MOVES2.map(m => PARITY_MOVE[0][m])), Int8Array.from(MOVES2.map(m => PARITY_MOVE[1][m]))];

const T_merge = new Int32Array(336 * 336);
{
  const a = new Cube(), b = new Cube();
  for (let x = 0; x < 336; x++) for (let y = 0; y < 336; y++) {
    COORD.URtoUL.set(a, x); COORD.UBtoDF.set(b, y);
    let ok = true;
    for (let i = 0; i < 8; i++) if (a.ep[i] !== -1) { if (b.ep[i] !== -1) { ok = false; break; } b.ep[i] = a.ep[i]; }
    T_merge[x * 336 + y] = ok ? COORD.URtoDF.get(b) : -1;
  }
}

function buildP2(size, coordMove10) {
  const table = new Uint8Array(size).fill(255);
  table[0] = 0;
  const q = new Int32Array(size);
  let head = 0, tail = 1;
  const pm0 = PARITY_M10[0], pm1 = PARITY_M10[1];
  while (head < tail) {
    const i = q[head++];
    const nd = table[i] + 1;
    const p = i & 1, t = i >> 1, c = (t / 24) | 0, sl = t - c * 24;
    const cOff = c * 10, sOff = sl * 10, pm = p ? pm1 : pm0;
    for (let k = 0; k < 10; k++) {
      const j = ((coordMove10[cOff + k] * 24 + T_FRtoBR24_10[sOff + k]) << 1) | pm[k];
      if (table[j] === 255) { table[j] = nd; q[tail++] = j; }
    }
  }
  return table;
}
const T_p2Corner = buildP2(N_SLICE2 * N_URFtoDLF * 2, T_URFtoDLF10);
const T_p2Edge = buildP2(N_SLICE2 * N_URtoDF * 2, T_URtoDF10);

// --- FlipSlice_sym x Twist (exact 0..9, >=10) + L1-cache fsMinDist & twMinDist ---
const fIdx = (face, n) => 9 * FACES.indexOf(face) + n - 1;
const CORNER_F0 = [fIdx('U',9), fIdx('U',7), fIdx('U',1), fIdx('U',3), fIdx('D',3), fIdx('D',1), fIdx('D',7), fIdx('D',9)];
const EDGE_F0   = [fIdx('U',6), fIdx('U',8), fIdx('U',4), fIdx('U',2), fIdx('D',6), fIdx('D',2), fIdx('D',4), fIdx('D',8), fIdx('F',6), fIdx('F',4), fIdx('B',6), fIdx('B',4)];
const EDGE_F1   = [fIdx('R',2), fIdx('F',2), fIdx('L',2), fIdx('B',2), fIdx('R',8), fIdx('F',8), fIdx('L',8), fIdx('B',8), fIdx('R',4), fIdx('L',6), fIdx('L',4), fIdx('R',6)];

const twistConj = new Uint16Array(16 * N_TWIST), sliceMask = new Uint16Array(N_SLICE), maskToSlice = new Int16Array(4096).fill(-1);
{ const c = new Cube(); for (let sl = 0; sl < N_SLICE; sl++) { setSlice(c, sl); let m = 0; for (let i = 0; i < 12; i++) if (c.ep[i] >= 8) m |= (1 << i); sliceMask[sl] = m; maskToSlice[m] = sl; } }
const sliceConj = new Uint16Array(16 * N_SLICE), sliceFlipXor = new Uint16Array(16 * N_SLICE), flipPerm = new Uint16Array(16 * N_FLIP);
const coTmp = new Int8Array(8), eoTmp = new Int8Array(12);
for (let s = 0; s < 16; s++) {
  const { M, det, perm } = SYM_MAPS[s];
  const cmap = new Int8Array(8), emap = new Int8Array(12), sflip = new Int8Array(12);
  const fImg = FACE_OF_NORMAL[matVec(M, NORMAL['F']).join(',')];
  const cflip = (fImg === 'R' || fImg === 'L') ? 1 : 0;
  for (let j = 0; j < 8; j++) cmap[j] = CORNER_F0.indexOf(perm[CORNER_F0[j]]);
  for (let j = 0; j < 12; j++) { const src = perm[EDGE_F0[j]]; let i = EDGE_F0.indexOf(src); if (i >= 0) { emap[j] = i; sflip[j] = 0; } else { emap[j] = EDGE_F1.indexOf(src); sflip[j] = 1; } }
  const neg = det === -1, tOff = s * N_TWIST;
  for (let t = 0; t < N_TWIST; t++) {
    let x = t, p = 0; for (let i = 6; i >= 0; i--) { const o = x % 3; x = (x / 3) | 0; coTmp[i] = o; p += o; } coTmp[7] = (3 - (p % 3)) % 3;
    let nt = 0; for (let j = 0; j < 7; j++) { let o = coTmp[cmap[j]]; if (neg && o !== 0) o = 3 - o; nt = 3 * nt + o; }
    twistConj[tOff + t] = nt;
  }
  const sOff = s * N_SLICE;
  for (let sl = 0; sl < N_SLICE; sl++) {
    const oldM = sliceMask[sl]; let newM = 0, xBits = 0;
    for (let j = 0; j < 12; j++) { const isSl = (oldM >> emap[j]) & 1; if (isSl) newM |= (1 << j); if (j < 11) xBits = (xBits << 1) | (sflip[j] ^ (isSl ? cflip : 0)); }
    sliceConj[sOff + sl] = maskToSlice[newM]; sliceFlipXor[sOff + sl] = xBits;
  }
  const fOff = s * N_FLIP;
  for (let f = 0; f < N_FLIP; f++) {
    let x = f, p = 0; for (let i = 10; i >= 0; i--) { const o = x & 1; x >>= 1; eoTmp[i] = o; p ^= o; } eoTmp[11] = p;
    let nf = 0; for (let j = 0; j < 11; j++) nf = (nf << 1) | eoTmp[emap[j]];
    flipPerm[fOff + f] = nf;
  }
}
const rawToSym = new Int32Array(N_FLIP * N_SLICE).fill(-1), symToRaw = new Int32Array(64430), selfSymList = new Array(64430);
let nCls = 0;
for (let sl = 0; sl < N_SLICE; sl++) for (let fl = 0; fl < N_FLIP; fl++) {
  const raw = sl * N_FLIP + fl;
  if (rawToSym[raw] !== -1) continue;
  const cls = nCls++; symToRaw[cls] = raw;
  const ss = [];
  for (let s = 0; s < 16; s++) {
    const raw2 = sliceConj[s * N_SLICE + sl] * N_FLIP + (flipPerm[s * N_FLIP + fl] ^ sliceFlipXor[s * N_SLICE + sl]);
    if (raw2 === raw && s > 0) ss.push(s);
    if (rawToSym[raw2] === -1) rawToSym[raw2] = (cls << 4) | SYM_INV[s];
  }
  if (ss.length) selfSymList[cls] = Int8Array.from(ss);
}
const fsMove = new Int32Array(nCls * 18);
for (let cls = 0; cls < nCls; cls++) {
  const raw = symToRaw[cls], sl = (raw / N_FLIP) | 0, fl = raw % N_FLIP, base = cls * 18;
  for (let m = 0; m < 18; m++) fsMove[base + m] = rawToSym[sliceMove[sl * 18 + m] * N_FLIP + flipMove[fl * 18 + m]];
}

// L1/L2-cache exact lower bounds: fsMinDist (64 KB) and twMinDist (2 KB)
const fsMinDist = new Uint8Array(nCls).fill(255);
{
  fsMinDist[0] = 0;
  const q = new Int32Array(nCls); let h = 0, t = 1;
  while (h < t) {
    const cls = q[h++], nd = fsMinDist[cls] + 1, base = cls * 18;
    for (let m = 0; m < 18; m++) { const nc = fsMove[base + m] >>> 4; if (fsMinDist[nc] === 255) { fsMinDist[nc] = nd; q[t++] = nc; } }
  }
}
const twMinDist = new Uint8Array(N_TWIST).fill(255);
{
  twMinDist[0] = 0;
  const q = new Int32Array(N_TWIST); let h = 0, t = 1;
  while (h < t) {
    const tw = q[h++], nd = twMinDist[tw] + 1, base = tw * 18;
    for (let m = 0; m < 18; m++) { const nt = twistMove[base + m]; if (twMinDist[nt] === 255) { twMinDist[nt] = nd; q[t++] = nt; } }
  }
}

const twistMoveConj = Array.from({ length: 18 * 16 }, (_, idx) => {
  const m = (idx / 16) | 0, s = idx % 16, arr = new Uint16Array(N_TWIST), sOff = s * N_TWIST;
  for (let t = 0; t < N_TWIST; t++) arr[t] = twistConj[sOff + twistMove[t * 18 + m]];
  return arr;
});

const TOTAL = nCls * N_TWIST;
const prunP1 = new Uint8Array(TOTAL);
prunP1.fill(10);
prunP1[0] = 0;
let frontier = new Int32Array([0]);
for (let depth = 0; depth < 7; depth++) {
  const nextDepth = depth + 1, nextF = depth < 6 ? new Int32Array(depth < 5 ? 100000 : 900000) : null;
  let nLen = 0;
  for (let idx = 0; idx < frontier.length; idx++) {
    const state = frontier[idx], cls = (state / N_TWIST) | 0, t = state - cls * N_TWIST, fmBase = cls * 18;
    for (let m = 0; m < 18; m++) {
      const code = fsMove[fmBase + m], nCls2 = code >>> 4, sym = code & 15, nt = twistMoveConj[m * 16 + sym][t], dst = nCls2 * N_TWIST + nt;
      if (prunP1[dst] === 10) {
        prunP1[dst] = nextDepth; if (nextF !== null) nextF[nLen++] = dst;
        const ss = selfSymList[nCls2];
        if (ss !== undefined) for (let si = 0; si < ss.length; si++) { const d2 = nCls2 * N_TWIST + twistConj[ss[si] * N_TWIST + nt]; if (prunP1[d2] === 10) { prunP1[d2] = nextDepth; if (nextF !== null) nextF[nLen++] = d2; } }
      }
    }
  }
  if (nextF !== null) frontier = nextF.subarray(0, nLen);
}
frontier = null;
const twList = new Uint16Array(N_TWIST);
for (let depth = 7; depth < 9; depth++) {
  const nextDepth = depth + 1;
  for (let cls = 0; cls < nCls; cls++) {
    const srcBase = cls * N_TWIST; let cnt = 0;
    for (let t = 0; t < N_TWIST; t++) if (prunP1[srcBase + t] === depth) twList[cnt++] = t;
    if (cnt === 0) continue;
    const fmBase = cls * 18;
    for (let m = 0; m < 18; m++) {
      const code = fsMove[fmBase + m], nCls2 = code >>> 4, sym = code & 15, dstBase = nCls2 * N_TWIST, tmc = twistMoveConj[m * 16 + sym], ss = selfSymList[nCls2];
      if (ss === undefined) { for (let k = 0; k < cnt; k++) { const d = dstBase + tmc[twList[k]]; if (prunP1[d] === 10) prunP1[d] = nextDepth; } }
      else { for (let k = 0; k < cnt; k++) { const nt = tmc[twList[k]], d = dstBase + nt; if (prunP1[d] === 10) { prunP1[d] = nextDepth; for (let si = 0; si < ss.length; si++) { const d2 = dstBase + twistConj[ss[si] * N_TWIST + nt]; if (prunP1[d2] === 10) prunP1[d2] = nextDepth; } } } }
    }
  }
}

const tInit = performance.now() - tStart;

const NEXT1 = Array.from({ length: 7 }, (_, last) => { const o = []; for (let f = 0; f < 6; f++) if (last === 6 || (f !== last && f !== last - 3)) for (let p = 0; p < 3; p++) o.push(f * 3 + p); return Int8Array.from(o); });
const NEXT1_LAST = Array.from({ length: 7 }, (_, last) => { const o = []; for (let f = 0; f < 6; f++) if (last === 6 || (f !== last && f !== last - 3)) for (let p = 0; p < 3; p++) if (!IN_MOVES2[f*3+p]) o.push(f * 3 + p); return Int8Array.from(o); });
const NEXT2_IDX = Array.from({ length: 7 }, (_, last) => { const o = []; for (let k = 0; k < 10; k++) { const f = (MOVES2[k]/3)|0; if (last === 6 || (f !== last && f !== last - 3)) o.push(k); } return Int8Array.from(o); });
const MOVES2_FACE = Int8Array.from(MOVES2.map(m => (m/3)|0));

export function solveView(cube, maxLength, nodeBudget) {
  const frtobr0 = COORD.FRtoBR.get(cube);
  const code0 = rawToSym[((frtobr0 / 24) | 0) * N_FLIP + getFlip(cube)];
  const fs0 = code0 >>> 4, sym0 = code0 & 15, tw0 = getTwist(cube);
  const path = new Int8Array(64);
  // Separate lazy depth for corners+slice (always checked) vs edges (deferred until corner bound passes!)
  const p2_c = new Int32Array(32), p2_f = new Int32Array(32), p2_p = new Int8Array(32);
  const p2_u = new Int32Array(32), p2_b = new Int32Array(32);
  p2_c[0] = COORD.URFtoDLF.get(cube); p2_f[0] = frtobr0; p2_p[0] = cornerParity(cube);
  p2_u[0] = COORD.URtoUL.get(cube); p2_b[0] = COORD.UBtoDF.get(cube);
  let validCF = 0, validUB = 0;
  let best = null, bestLen = maxLength + 1, spent = 0, stop = false;

  function phase2(depth, togo, urtodf, urftodlf, frtobr, parity, last) {
    if (++spent > nodeBudget) { stop = true; return false; }
    if (togo === 0) return urtodf === 0 && urftodlf === 0 && frtobr === 0 && parity === 0;
    const next = NEXT2_IDX[last], ntogo = togo - 1;
    const uOff = urtodf * 10, cOff = urftodlf * 10, fOff = frtobr * 10, pm = PARITY_M10[parity];
    for (let i = 0; i < next.length; i++) {
      const k = next[i];
      const nu = T_URtoDF10[uOff + k], nf = T_FRtoBR24_10[fOff + k], np = pm[k];
      if (T_p2Edge[((nu * 24 + nf) << 1) | np] > ntogo) continue;
      const nc = T_URFtoDLF10[cOff + k];
      if (T_p2Corner[((nc * 24 + nf) << 1) | np] > ntogo) continue;
      path[depth] = MOVES2[k];
      if (ntogo === 0) return true;
      if (phase2(depth + 1, ntogo, nu, nc, nf, np, MOVES2_FACE[k])) return true;
      if (stop) return false;
    }
    return false;
  }

  function startPhase2(d1) {
    let c = p2_c[validCF], f = p2_f[validCF], p = p2_p[validCF];
    for (let i = validCF; i < d1; i++) {
      const m = path[i];
      c = T_URFtoDLF[c * 18 + m]; f = T_FRtoBR[f * 18 + m]; p = PARITY_MOVE[p][m];
      p2_c[i + 1] = c; p2_f[i + 1] = f; p2_p[i + 1] = p;
    }
    validCF = d1;
    const d2c = T_p2Corner[((c * 24 + f) << 1) | p];
    if (d1 + d2c >= bestLen) return;
    // Only compute URtoUL/UBtoDF/merge when corner bound passes!
    let u = p2_u[validUB], b = p2_b[validUB];
    for (let i = validUB; i < d1; i++) {
      const m = path[i];
      u = T_URtoUL[u * 18 + m]; b = T_UBtoDF[b * 18 + m];
      p2_u[i + 1] = u; p2_b[i + 1] = b;
    }
    validUB = d1;
    const urtodf = T_merge[u * 336 + b];
    const d2e = T_p2Edge[((urtodf * 24 + f) << 1) | p];
    const d2min = d2c > d2e ? d2c : d2e;
    if (d1 + d2min >= bestLen) return;
    if (d2min === 0) { best = Array.from(path.subarray(0, d1)); bestLen = d1; return; }
    const last = d1 === 0 ? 6 : (path[d1 - 1] / 3) | 0;
    for (let d2 = d2min; d1 + d2 < bestLen; d2++) {
      if (phase2(d1, d2, urtodf, c, f, p, last)) {
        best = Array.from(path.subarray(0, d1 + d2));
        bestLen = d1 + d2;
        return;
      }
      if (stop) return;
    }
  }

  function phase1(depth, togo, fs, sym, tw, last) {
    if (++spent > nodeBudget) { stop = true; return; }
    if (togo === 0) { if (fs === 0 && tw === 0 && (depth === 0 || !IN_MOVES2[path[depth - 1]])) startPhase2(depth); return; }
    if (togo === 1) {
      const next = NEXT1_LAST[last], fOff = fs * 18, sOff = sym * 18, tOff = tw * 18;
      for (let k = 0; k < next.length; k++) {
        const m = next[k];
        if ((fsMove[fOff + CONJ_MOVE[sOff + m]] >>> 4) !== 0) continue;
        if (twistMove[tOff + m] !== 0) continue;
        if (depth < validCF) validCF = depth;
        if (depth < validUB) validUB = depth;
        path[depth] = m;
        startPhase2(depth + 1);
        if (stop || depth + 1 >= bestLen) return;
      }
      return;
    }
    const next = NEXT1[last], ntogo = togo - 1, fOff = fs * 18, sOff = sym * 18, tOff = tw * 18;
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      const code = fsMove[fOff + CONJ_MOVE[sOff + m]];
      const nfs = code >>> 4;
      if (fsMinDist[nfs] > ntogo) continue;
      const ntw = twistMove[tOff + m];
      if (twMinDist[ntw] > ntogo) continue;
      const nsym = SYM_MUL[(code & 15) * 16 + sym];
      const d = prunP1[nfs * N_TWIST + twistConj[nsym * N_TWIST + ntw]];
      if (d > ntogo || d === 0) continue;
      if (depth < validCF) validCF = depth;
      if (depth < validUB) validUB = depth;
      path[depth] = m;
      phase1(depth + 1, ntogo, nfs, nsym, ntw, (m / 3) | 0);
      if (stop || depth + togo >= bestLen) return;
    }
  }

  const h0 = prunP1[fs0 * N_TWIST + twistConj[sym0 * N_TWIST + tw0]];
  for (let d1 = h0; d1 < bestLen && !stop; d1++) {
    validCF = 0; validUB = 0;
    phase1(0, d1, fs0, sym0, tw0, 6);
  }
  return { moves: best, nodes: Math.min(spent, nodeBudget) };
}

export function solveSet(faceletsList, { p1ViewNodes = 350000, p1StopLen = 15, p2GlobalNodes = 12000000, p2PerCubeCap = 12000000, p2ViewNodes = 2000000, p2StopLen = 16 } = {}) {
  const n = faceletsList.length;
  // Precompute 6 distinct Kociemba views ({UD, RL, FB} x {fwd, inv}) per cube
  const viewsList = faceletsList.map((fl) => {
    const arr = [];
    for (let inv = 0; inv < 2; inv++) {
      for (let a = 0; a < 3; a++) {
        let c = Cube.fromFacelets(a === 0 ? fl : applyMapFacelets(fl, AXIS_MAPS[a]));
        if (c === null) continue;
        if (inv) c = inverseCube(c);
        arr.push({ cube: c, a, inv });
      }
    }
    return arr;
  });

  const bests = new Array(n).fill(null);
  let totNodes = 0;

  // Pass 1: all cubes, 6 views each
  for (let i = 0; i < n; i++) {
    const orig = Cube.fromFacelets(faceletsList[i]);
    if (orig !== null && orig.isSolved()) { bests[i] = []; continue; }
    for (const v of viewsList[i]) {
      if (bests[i] !== null && bests[i].length <= p1StopLen) break;
      const cap = bests[i] === null ? 22 : Math.min(22, bests[i].length - 1);
      if (cap < 1) break;
      const r = solveView(v.cube, cap, p1ViewNodes);
      totNodes += r.nodes;
      if (r.moves) {
        let mv = r.moves.map((m) => AXIS_MAPS[v.a].moveBack[m]);
        if (v.inv) mv = mv.reverse().map((m) => ((m / 3) | 0) * 3 + [2, 1, 0][m % 3]);
        if (bests[i] === null || mv.length < bests[i].length) bests[i] = mv;
      }
    }
  }

  // Pass 2: globally capped, worst-cubes-first!
  let globalLeft = p2GlobalNodes;
  const order = Array.from({ length: n }, (_, i) => i).sort((a, b) => {
    const la = bests[a] ? bests[a].length : 99;
    const lb = bests[b] ? bests[b].length : 99;
    return lb !== la ? lb - la : a - b;
  });
  for (const i of order) {
    if (globalLeft <= 0) break;
    if (bests[i] !== null && bests[i].length <= p2StopLen) continue;
    let cubeLeft = Math.min(p2PerCubeCap, globalLeft);
    for (const v of viewsList[i]) {
      if (cubeLeft <= 0 || globalLeft <= 0) break;
      if (bests[i] !== null && bests[i].length <= p2StopLen) break;
      const cap = bests[i] === null ? 25 : Math.min(25, bests[i].length - 1);
      if (cap < 1) break;
      const budget = Math.min(p2ViewNodes, cubeLeft, globalLeft);
      const r = solveView(v.cube, cap, budget);
      totNodes += r.nodes;
      cubeLeft -= r.nodes;
      globalLeft -= r.nodes;
      if (r.moves) {
        let mv = r.moves.map((m) => AXIS_MAPS[v.a].moveBack[m]);
        if (v.inv) mv = mv.reverse().map((m) => ((m / 3) | 0) * 3 + [2, 1, 0][m % 3]);
        if (bests[i] === null || mv.length < bests[i].length) bests[i] = mv;
      }
    }
  }
  // Safe node-capped fallback if any cube remained unsolved
  for (let i = 0; i < n; i++) {
    if (bests[i] === null && viewsList[i].length > 0) {
      const r = solveView(viewsList[i][0].cube, 28, 1000000);
      totNodes += r.nodes;
      bests[i] = r.moves ?? [];
    }
  }
  return { bests, totNodes };
}

// Entry main: read every instance under the input dir, solve, write solutions.
const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
const ids = readdirSync(I).sort();
const fls = ids.map((id) => readFileSync(join(I, id, 'cube.txt'), 'utf8').trim());
const { bests } = solveSet(fls);
for (let i = 0; i < ids.length; i++) {
  mkdirSync(join(O, ids[i]), { recursive: true });
  writeFileSync(join(O, ids[i], 'solution.txt'), bests[i].map(moveName).join(' ') + '\n');
}
