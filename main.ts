// Rubik's Cube solver v3 — my own implementation of Kociemba's two-phase
// algorithm (the public algorithm named in the kit's RULES.txt; the house
// baseline is the same algorithm as cubejs implements it). Written from the
// algorithm's description: cubie coordinates, move tables, pruning tables
// built by BFS, phase 1 into the subgroup <U,D,R2,F2,L2,B2>, phase 2 inside it.
// Plus a G1-sandwich search (forward phase-1 DFS + a precomputed G1 ball of
// radius 8, so a phase-1 path ending in the ball is a solution whose length
// is forward depth + ball distance), in a 6-view portfolio and two stages:
//   stage 1: forward depth 11, all 6 views, stop a cube once it reaches 17;
//   stage 2: forward depth 12, all 6 views, only for cubes still above 17,
//            starting from the stage-1 best (initBest pruning).
// The 6 views are the cube, its inverse, and two other U/D axes (R up, F up),
// each also inverted (NISS: normal-inverse scramble search). Deterministic:
// fixed node budgets and fixed depths, never the clock.
// v3 changes vs v2 (4 views, single depth-12 stage, 728,407): two extra
// inverse-axis views in the depth-11 pre-pass gain i010 19->17 on the
// practice set, and the two-stage layout keeps the runtime at ~36s (practice)
// / ~46s (held-out) instead of ~71s for a plain 6-view depth-12 run; total
// 740,829 practice, 767,169 held-out average. The inverse-axis views are
// skipped in stage 2 (depth 12): they cost ~13s there for a single cube's
// gain on the practice set (i007 20->19) and nothing at all on either
// held-out set. Depth-13 was measured and rejected: 9-15s per search,
// ~123s for just the 3 cubes that need it — it cannot fit the 60s set
// budget. A meet-in-the-middle tail (extra G1 moves at each G1 node) was
// measured and rejected: 0 improvement on every cube at depth 12 and 13,
// and it slows the search. A transposition table on (flip,twist,slice) was
// measured and rejected: it is unsound (two states sharing a triple can
// have different G1-ball distances, so it loses solutions — i008/i009 went
// 19/20 -> no solution at all). Full notes in BUILD_NOTES_V3.md.
//
// Coordinate and table layout (standard Kociemba):
//   twist 0..2186  corner orientation (first 7 corners, base 3)
//   flip  0..2047  edge orientation (first 11 edges, base 2)
//   slice 0..494   which 4 of the 12 edges are the middle (FR,FL,BL,BR) edges
//   FRtoBR 0..11879  middle-edge permutation (495 * 24)
//   URFtoDLF 0..20159, URtoDF 0..20159, URtoUL 0..1319, UBtoDF 0..1319
//   (permutation indices of the named cubies, Lehmer-style as in cubejs)

import { readFileSync, readdirSync, mkdirSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------- cubie model
// Corners URF,UFL,ULB,UBR,DFR,DLF,DBL,DRB (0..7); edges UR,UF,UL,UB,DR,DF,DL,DB,FR,FL,BL,BR (0..11).
// A quarter turn of a face, as cubie permutation + orientation deltas. These are
// the cube's geometry: the corner/edge that moves into each slot, and how its
// orientation changes. (Same numbers as the kit's shared cube model, which is
// the cube itself, not anyone's solver.)
const BASIC = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] },
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] },
];
const FACES = 'URFDLB';
const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

// A cube as four plain arrays. apply(m) does one of the 18 moves (face*3+power).
class Cube {
  constructor(cp, co, ep, eo) {
    this.cp = cp || [0, 1, 2, 3, 4, 5, 6, 7];
    this.co = co || [0, 0, 0, 0, 0, 0, 0, 0];
    this.ep = ep || [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
    this.eo = eo || [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
  }
  clone() { return new Cube(this.cp.slice(), this.co.slice(), this.ep.slice(), this.eo.slice()); }
  applyMove(m) {
    const b = BASIC[(m / 3) | 0];
    const n = (m % 3) + 1;
    for (let k = 0; k < n; k++) {
      const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
      for (let i = 0; i < 8; i++) { cp[i] = this.cp[b.cp[i]]; co[i] = (this.co[b.cp[i]] + b.co[i]) % 3; }
      for (let i = 0; i < 12; i++) { ep[i] = this.ep[b.ep[i]]; eo[i] = (this.eo[b.ep[i]] + b.eo[i]) % 2; }
      this.cp = cp; this.co = co; this.ep = ep; this.eo = eo;
    }
    return this;
  }
  apply(moves) { for (const m of moves) this.applyMove(m); return this; }
  solved() {
    for (let i = 0; i < 8; i++) if (this.cp[i] !== i || this.co[i] !== 0) return false;
    for (let i = 0; i < 12; i++) if (this.ep[i] !== i || this.eo[i] !== 0) return false;
    return true;
  }
}

// ---------------------------------------------------------------- facelets
// Facelet positions, from the kit's layout (U 0-8, R 9-17, F 18-26, D 27-35, L 36-44, B 45-53).
const fl = (face, n) => 9 * FACES.indexOf(face) + n - 1;
const CORNER_FL = [
  [fl('U', 9), fl('R', 1), fl('F', 3)], [fl('U', 7), fl('F', 1), fl('L', 3)],
  [fl('U', 1), fl('L', 1), fl('B', 3)], [fl('U', 3), fl('B', 1), fl('R', 3)],
  [fl('D', 3), fl('F', 9), fl('R', 7)], [fl('D', 1), fl('L', 9), fl('F', 7)],
  [fl('D', 7), fl('B', 9), fl('L', 7)], [fl('D', 9), fl('R', 9), fl('B', 7)],
];
const EDGE_FL = [
  [fl('U', 6), fl('R', 2)], [fl('U', 8), fl('F', 2)], [fl('U', 4), fl('L', 2)], [fl('U', 2), fl('B', 2)],
  [fl('D', 6), fl('R', 8)], [fl('D', 2), fl('F', 8)], [fl('D', 4), fl('L', 8)], [fl('D', 8), fl('B', 8)],
  [fl('F', 6), fl('R', 4)], [fl('F', 4), fl('L', 6)], [fl('B', 6), fl('L', 4)], [fl('B', 4), fl('R', 6)],
];
const CORNER_COL = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COL = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

// Parse a 54-letter facelet string. Centres define the frame, so a string whose
// colours were permuted by a whole-cube rotation parses too (used for the axes).
function parseFacelets(s) {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  const centres = [0, 1, 2, 3, 4, 5].map((f) => s[9 * f + 4]);
  if (new Set(centres).size !== 6) return null;
  const col2face = {};
  centres.forEach((c, f) => { col2face[c] = f; });
  const c = new Cube();
  for (let i = 0; i < 8; i++) {
    let ori = -1;
    for (let n = 0; n < 3; n++) { const col = s[CORNER_FL[i][n]]; if (col === centres[0] || col === centres[3]) { ori = n; break; } }
    if (ori < 0) return null;
    let name = '';
    for (let k = 0; k < 3; k++) name += FACES[col2face[s[CORNER_FL[i][(ori + k) % 3]]]];
    const j = CORNER_COL.indexOf(name);
    if (j < 0) return null;
    c.cp[i] = j; c.co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FL[i][0]], b = s[EDGE_FL[i][1]];
    const na = FACES[col2face[a]] + FACES[col2face[b]];
    let j = EDGE_COL.indexOf(na), o = 0;
    if (j < 0) { j = EDGE_COL.indexOf(na[1] + na[0]); o = 1; }
    if (j < 0) return null;
    c.ep[i] = j; c.eo[i] = o;
  }
  return c;
}

// ---------------------------------------------------------------- coordinates
const fact = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
const cnk = (n, k) => {
  if (k < 0 || k > n) return 0;
  if (k > n - k) k = n - k;
  let s = 1;
  for (let i = 0; i < k; i++) s = (s * (n - i)) / (i + 1);
  return s;
};
// Permutation index of the cubies `lo..hi` of a cube's cp/ep, in the
// combination+Lehmer encoding used by Kociemba's coordinates.
function permIndex(perm, lo, hi, fromEnd) {
  const n = hi - lo; // number of cubies after the first of the range
  const our = [];
  for (let i = 0; i <= n; i++) our.push(i + lo);
  const maxAll = perm.length - 1;
  let a = 0, b = 0, x = 0;
  const seen = new Array(n + 1).fill(-1);
  if (fromEnd) {
    for (let j = maxAll; j >= 0; j--) {
      if (perm[j] >= lo && perm[j] <= hi) { a += cnk(maxAll - j, x + 1); seen[n - x] = perm[j]; x++; }
    }
  } else {
    for (let j = 0; j <= maxAll; j++) {
      if (perm[j] >= lo && perm[j] <= hi) { a += cnk(j, x + 1); seen[x] = perm[j]; x++; }
    }
  }
  for (let j = n; j >= 0; j--) {
    let k = 0;
    while (seen[j] !== lo + j) {
      const t = seen[0];
      for (let i = 0; i < j; i++) seen[i] = seen[i + 1];
      seen[j] = t;
      k++;
    }
    b = (j + 1) * b + k;
  }
  return a * fact[n + 1] + b;
}
function permSet(perm, lo, hi, fromEnd, index) {
  const n = hi - lo;
  const maxB = fact[n + 1];
  let b = index % maxB;
  let a = (index / maxB) | 0;
  const our = [];
  for (let i = 0; i <= n; i++) our.push(i + lo);
  for (let i = 0; i < perm.length; i++) perm[i] = -1;
  for (let j = 1; j <= n; j++) {
    let k = b % (j + 1);
    b = (b / (j + 1)) | 0;
    while (k > 0) { const t = our[j]; for (let i = j; i > 0; i--) our[i] = our[i - 1]; our[0] = t; k--; }
  }
  const maxAll = perm.length - 1;
  let x = n;
  if (fromEnd) {
    for (let j = 0; j <= maxAll; j++) {
      const c = cnk(maxAll - j, x + 1);
      if (a - c >= 0) { perm[j] = our[n - x]; a -= c; x--; }
    }
  } else {
    for (let j = maxAll; j >= 0; j--) {
      const c = cnk(j, x + 1);
      if (a - c >= 0) { perm[j] = our[x]; a -= c; x--; }
    }
  }
  return perm;
}
const coord = {
  twist: {
    get(c) { let v = 0; for (let i = 0; i < 7; i++) v = 3 * v + c.co[i]; return v; },
    set(c, v) { let p = 0; for (let i = 6; i >= 0; i--) { c.co[i] = v % 3; p += c.co[i]; v = (v / 3) | 0; } c.co[7] = (3 - (p % 3)) % 3; },
  },
  flip: {
    get(c) { let v = 0; for (let i = 0; i < 11; i++) v = 2 * v + c.eo[i]; return v; },
    set(c, v) { let p = 0; for (let i = 10; i >= 0; i--) { c.eo[i] = v % 2; p += c.eo[i]; v = (v / 2) | 0; } c.eo[11] = (2 - (p % 2)) % 2; },
  },
  URFtoDLF: { get(c) { return permIndex(c.cp, 0, 5, false); }, set(c, v) { permSet(c.cp, 0, 5, false, v); } },
  URtoUL: { get(c) { return permIndex(c.ep, 0, 2, false); }, set(c, v) { permSet(c.ep, 0, 2, false, v); } },
  UBtoDF: { get(c) { return permIndex(c.ep, 3, 5, false); }, set(c, v) { permSet(c.ep, 3, 5, false, v); } },
  URtoDF: { get(c) { return permIndex(c.ep, 0, 5, false); }, set(c, v) { permSet(c.ep, 0, 5, false, v); } },
  FRtoBR: { get(c) { return permIndex(c.ep, 8, 11, true); }, set(c, v) { permSet(c.ep, 8, 11, true, v); } },
};
const cornerParity = (c) => {
  let s = 0;
  for (let i = 7; i >= 1; i--) for (let j = i - 1; j >= 0; j--) if (c.cp[j] > c.cp[i]) s++;
  return s % 2;
};

// ---------------------------------------------------------------- tables
const N = { twist: 2187, flip: 2048, FRtoBR: 11880, slice: 495, slice2: 24, URFtoDLF: 20160, URtoDF: 20160, URtoUL: 1320, UBtoDF: 1320, parity: 2 };
const MOVES2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16]; // U,U2,U',R2,F2,D,D2,D',L2,B2
const IN2 = new Uint8Array(18);
for (const m of MOVES2) IN2[m] = 1;
const PARITY_MOVE = [
  [1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1],
  [0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0],
];
// Moves allowed after a move of face `last` (6 = none): no same face twice,
// opposite faces only in U-D, R-L, F-B order.
function nextMoves(last, moves2) {
  const out = [];
  const pool = moves2 ? MOVES2 : [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17];
  for (const m of pool) {
    const f = (m / 3) | 0;
    if (last !== 6 && (f === last || f === last - 3)) continue;
    out.push(m);
  }
  return out;
}
const NEXT1 = Array.from({ length: 7 }, (_, l) => nextMoves(l, false));
const NEXT2 = Array.from({ length: 7 }, (_, l) => nextMoves(l, true));

const T = {};
function moveTable(name, size, corners) {
  const table = new Int32Array(size * 18);
  const cube = new Cube();
  for (let i = 0; i < size; i++) {
    coord[name].set(cube, i);
    for (let j = 0; j < 6; j++) {
      for (let k = 0; k < 3; k++) {
        if (corners) { const b = BASIC[j]; const cp = new Array(8), co = new Array(8); for (let t = 0; t < 8; t++) { cp[t] = cube.cp[b.cp[t]]; co[t] = (cube.co[b.cp[t]] + b.co[t]) % 3; } cube.cp = cp; cube.co = co; }
        else { const b = BASIC[j]; const ep = new Array(12), eo = new Array(12); for (let t = 0; t < 12; t++) { ep[t] = cube.ep[b.ep[t]]; eo[t] = (cube.eo[b.ep[t]] + b.eo[t]) % 2; } cube.ep = ep; cube.eo = eo; }
        table[i * 18 + j * 3 + k] = coord[name].get(cube);
      }
      if (corners) { const b = BASIC[j]; const cp = new Array(8), co = new Array(8); for (let t = 0; t < 8; t++) { cp[t] = cube.cp[b.cp[t]]; co[t] = (cube.co[b.cp[t]] + b.co[t]) % 3; } cube.cp = cp; cube.co = co; }
      else { const b = BASIC[j]; const ep = new Array(12), eo = new Array(12); for (let t = 0; t < 12; t++) { ep[t] = cube.ep[b.ep[t]]; eo[t] = (cube.eo[b.ep[t]] + b.eo[t]) % 2; } cube.ep = ep; cube.eo = eo; }
    }
  }
  return table;
}
// BFS pruning table over `size` states, from 0, using move list `moves` and
// a transition function next(state, move). Queue BFS: each state expanded once.
function pruneTable(size, moves, next) {
  const dist = new Int8Array(size).fill(-1);
  dist[0] = 0;
  const queue = new Int32Array(size);
  let head = 0, tail = 1;
  queue[0] = 0;
  while (head < tail) {
    const s = queue[head++];
    const d = dist[s] + 1;
    for (const m of moves) {
      const t = next(s, m);
      if (dist[t] < 0) { dist[t] = d; queue[tail++] = t; }
    }
  }
  return dist;
}
function buildTables() {
  if (T.ready) return T;
  T.twist = moveTable('twist', N.twist, true);
  T.flip = moveTable('flip', N.flip, false);
  T.FRtoBR = moveTable('FRtoBR', N.FRtoBR, false);
  T.URFtoDLF = moveTable('URFtoDLF', N.URFtoDLF, true);
  T.URtoDF = moveTable('URtoDF', N.URtoDF, false);
  T.URtoUL = moveTable('URtoUL', N.URtoUL, false);
  T.UBtoDF = moveTable('UBtoDF', N.UBtoDF, false);
  // merge URtoUL x UBtoDF -> URtoDF (both halves of the UD edges)
  T.merge = new Int32Array(336 * 336);
  const a = new Cube(), b = new Cube();
  for (let x = 0; x < 336; x++) {
    for (let y = 0; y < 336; y++) {
      coord.URtoUL.set(a, x);
      coord.UBtoDF.set(b, y);
      let bad = false;
      for (let i = 0; i < 8; i++) {
        if (a.ep[i] !== -1) {
          if (b.ep[i] !== -1) { bad = true; break; }
          b.ep[i] = a.ep[i];
        }
      }
      T.merge[x * 336 + y] = bad ? -1 : coord.URtoDF.get(b);
    }
  }
  const all18 = Array.from({ length: 18 }, (_, m) => m);
  const sliceOf = (fr) => (fr / 24) | 0;
  T.sliceTwist = pruneTable(N.slice * N.twist, all18, (i, m) => T.twist[((i / N.slice) | 0) * 18 + m] * N.slice + sliceOf(T.FRtoBR[(i % N.slice) * 24 * 18 + m]));
  T.sliceFlip = pruneTable(N.slice * N.flip, all18, (i, m) => T.flip[((i / N.slice) | 0) * 18 + m] * N.slice + sliceOf(T.FRtoBR[(i % N.slice) * 24 * 18 + m]));
  T.sliceURFtoDLFParity = pruneTable(N.slice2 * N.URFtoDLF * 2, MOVES2, (i, m) => {
    const parity = i % 2, slice = ((i / 2) | 0) % N.slice2, c = (i / 2 / N.slice2) | 0;
    return (T.URFtoDLF[c * 18 + m] * N.slice2 + T.FRtoBR[slice * 18 + m]) * 2 + PARITY_MOVE[parity][m];
  });
  T.sliceURtoDFParity = pruneTable(N.slice2 * N.URtoDF * 2, MOVES2, (i, m) => {
    const parity = i % 2, slice = ((i / 2) | 0) % N.slice2, c = (i / 2 / N.slice2) | 0;
    return (T.URtoDF[c * 18 + m] * N.slice2 + T.FRtoBR[slice * 18 + m]) * 2 + PARITY_MOVE[parity][m];
  });
  T.ready = true;
  return T;
}

// ---------------------------------------------------------------- search
// Two-phase search for one cube. Returns {moves, nodes}. Node budget is fixed
// (deterministic); `maxLen` caps the length searched for.
function solveCube(cube, maxLen, nodeBudget) {
  buildTables();
  const flip0 = coord.flip.get(cube), twist0 = coord.twist.get(cube);
  const frtobr0 = coord.FRtoBR.get(cube), slice0 = (frtobr0 / 24) | 0;
  const parity0 = cornerParity(cube);
  const urftodlf0 = coord.URFtoDLF.get(cube);
  const urtoul0 = coord.URtoUL.get(cube), ubtodf0 = coord.UBtoDF.get(cube);
  const path = new Int8Array(64);
  let best = null, bestLen = maxLen + 1, spent = 0, stop = false;
  const d1 = (flip, twist, slice) => Math.max(T.sliceFlip[N.slice * flip + slice], T.sliceTwist[N.slice * twist + slice]);
  const d2 = (urtodf, urftodlf, frtobr, parity) =>
    Math.max(T.sliceURtoDFParity[(N.slice2 * urtodf + frtobr) * 2 + parity], T.sliceURFtoDLFParity[(N.slice2 * urftodlf + frtobr) * 2 + parity]);

  function phase2(depth, togo, urtodf, urftodlf, frtobr, parity, last) {
    if (++spent > nodeBudget) { stop = true; return false; }
    if (togo === 0) return d2(urtodf, urftodlf, frtobr, parity) === 0;
    if (d2(urtodf, urftodlf, frtobr, parity) > togo) return false;
    const next = NEXT2[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      if (phase2(depth + 1, togo - 1, T.URtoDF[urtodf * 18 + m], T.URFtoDLF[urftodlf * 18 + m], T.FRtoBR[frtobr * 18 + m], PARITY_MOVE[parity][m], (m / 3) | 0)) return true;
      if (stop) return false;
    }
    return false;
  }
  function startPhase2(d1len) {
    let urftodlf = urftodlf0, frtobr = frtobr0, parity = parity0, urtoul = urtoul0, ubtodf = ubtodf0;
    for (let i = 0; i < d1len; i++) {
      const m = path[i];
      urftodlf = T.URFtoDLF[urftodlf * 18 + m];
      frtobr = T.FRtoBR[frtobr * 18 + m];
      parity = PARITY_MOVE[parity][m];
      urtoul = T.URtoUL[urtoul * 18 + m];
      ubtodf = T.UBtoDF[ubtodf * 18 + m];
    }
    const urtodf = T.merge[urtoul * 336 + ubtodf];
    const last = d1len === 0 ? 6 : (path[d1len - 1] / 3) | 0;
    const d2min = d2(urtodf, urftodlf, frtobr, parity);
    for (let d2len = d2min; d1len + d2len < bestLen; d2len++) {
      if (phase2(d1len, d2len, urtodf, urftodlf, frtobr, parity, last)) {
        best = Array.from(path.subarray(0, d1len + d2len));
        bestLen = d1len + d2len;
        return;
      }
      if (stop) return;
    }
  }
  function phase1(depth, togo, flip, twist, slice, last) {
    if (++spent > nodeBudget) { stop = true; return; }
    if (togo === 0) {
      if (d1(flip, twist, slice) === 0 && (depth === 0 || !IN2[path[depth - 1]])) startPhase2(depth);
      return;
    }
    if (d1(flip, twist, slice) > togo) return;
    const next = NEXT1[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      phase1(depth + 1, togo - 1, T.flip[flip * 18 + m], T.twist[twist * 18 + m], (T.FRtoBR[slice * 24 * 18 + m] / 24) | 0, (m / 3) | 0);
      if (stop) return;
    }
  }
  for (let d = 0; d < bestLen && !stop; d++) phase1(0, d, flip0, twist0, slice0, 6);
  return { moves: best, nodes: spent };
}

// ---------------------------------------------------------------- axes / inverse
// Facelet geometry for whole-cube rotations (position + normal per facelet).
const NORMALS = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];
function faceletGeom() {
  const g = [];
  for (let f = 0; f < 6; f++) for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) {
    let p, n;
    if (f === 0) { p = [c - 1, 1, r - 1]; n = [0, 1, 0]; }
    if (f === 1) { p = [1, 1 - r, 1 - c]; n = [1, 0, 0]; }
    if (f === 2) { p = [c - 1, 1 - r, 1]; n = [0, 0, 1]; }
    if (f === 3) { p = [c - 1, -1, 1 - r]; n = [0, -1, 0]; }
    if (f === 4) { p = [-1, 1 - r, c - 1]; n = [-1, 0, 0]; }
    if (f === 5) { p = [1 - c, 1 - r, -1]; n = [0, 0, -1]; }
    g.push({ p, n });
  }
  return g;
}
const GEOM = faceletGeom();
const gkey = (p, n) => p.join(',') + '|' + n.join(',');
const glookup = new Map(GEOM.map((g, i) => [gkey(g.p, g.n), i]));
const rotVec = (v, perm, signs) => { const o = [0, 0, 0]; for (let k = 0; k < 3; k++) o[k] = signs[k] * v[perm[k]]; return o; };
const faceOf = (n) => NORMALS.findIndex((m) => m[0] === n[0] && m[1] === n[1] && m[2] === n[2]);
// Axis transform of a facelet string: rotate facelets in space, then rename
// colours so the centres are standard again. Returns {str, moveMap} where a
// move on face h in the new frame is a move on face moveMap[h] in the original.
function axisTransform(s, perm, signs) {
  const dest = new Array(54);
  for (let i = 0; i < 54; i++) {
    const g = GEOM[i];
    dest[glookup.get(gkey(rotVec(g.p, perm, signs), rotVec(g.n, perm, signs)))] = i;
  }
  let t = '';
  for (let j = 0; j < 54; j++) t += s[dest[j]];
  const sigma = {};
  for (let f = 0; f < 6; f++) sigma[t[9 * f + 4]] = FACES[f];
  let o = '';
  for (let i = 0; i < 54; i++) o += sigma[t[i]];
  const fp = [];
  for (let f = 0; f < 6; f++) fp.push(faceOf(rotVec(NORMALS[f], perm, signs)));
  const inv = new Array(6);
  for (let f = 0; f < 6; f++) inv[fp[f]] = f;
  return { str: o, moveMap: inv };
}
function allRotations() {
  const out = [];
  const perms = [[0, 1, 2], [0, 2, 1], [1, 0, 2], [1, 2, 0], [2, 0, 1], [2, 1, 0]];
  const signsList = [[1, 1, 1], [1, 1, -1], [1, -1, 1], [1, -1, -1], [-1, 1, 1], [-1, 1, -1], [-1, -1, 1], [-1, -1, -1]];
  for (const perm of perms) for (const signs of signsList) {
    let inv = 0;
    for (let i = 0; i < 3; i++) for (let j = i + 1; j < 3; j++) if (perm[i] > perm[j]) inv++;
    if ((inv % 2 === 0 ? 1 : -1) * signs[0] * signs[1] * signs[2] !== 1) continue;
    const fp = [];
    for (let f = 0; f < 6; f++) fp.push(faceOf(rotVec(NORMALS[f], perm, signs)));
    out.push({ face: fp.indexOf(0), perm, signs });
  }
  return out;
}
function invertCube(c) {
  const inv = new Cube();
  for (let i = 0; i < 8; i++) { inv.cp[c.cp[i]] = i; inv.co[c.cp[i]] = (-c.co[i] + 3) % 3; }
  for (let i = 0; i < 12; i++) { inv.ep[c.ep[i]] = i; inv.eo[c.ep[i]] = c.eo[i]; }
  return inv;
}
const invertMoves = (moves) => moves.slice().reverse().map((m) => { const f = (m / 3) | 0, p = m % 3; return f * 3 + (p === 0 ? 2 : p === 2 ? 0 : 1); });

// Solve one facelet string with the portfolio. `nodesPerVariant` is the fixed
// node budget for each variant (deterministic). Returns {moves, bestLen, variant}.
export function solvePortfolio(facelets, nodesPerVariant, maxLen = 22) {
  const orig = parseFacelets(facelets);
  if (!orig) return { moves: null, bestLen: 99, variant: 'parse-fail' };
  let best = null, bestLen = 99, bestVariant = '';
  const consider = (moves, variant) => {
    if (!moves) return;
    const test = parseFacelets(facelets);
    test.apply(moves);
    if (test.solved() && moves.length < bestLen) { best = moves; bestLen = moves.length; bestVariant = variant; }
  };
  // 1. the cube itself
  consider(solveCube(orig, maxLen, nodesPerVariant).moves, 'orig');
  // 2. its inverse (a different search tree for the same length)
  consider(invertMoves(solveCube(invertCube(orig), maxLen, nodesPerVariant).moves || []), 'inv');
  // 3. two other axes as U/D (R up, F up)
  const rots = allRotations();
  const pick = {};
  for (const r of rots) if (!pick[r.face]) pick[r.face] = r;
  for (const face of [1, 2]) {
    const ax = pick[face];
    const t = axisTransform(facelets, ax.perm, ax.signs);
    const c2 = parseFacelets(t.str);
    if (!c2) continue;
    const r = solveCube(c2, maxLen, nodesPerVariant);
    if (r.moves) consider(r.moves.map((m) => { const f = (m / 3) | 0, p = m % 3; return t.moveMap[f] * 3 + p; }), 'axis' + FACES[face]);
  }
  return { moves: best, bestLen, variant: bestVariant };
}

// ---------------------------------------------------------------- G1 ball
// The G1 ball: every G1 state within `radius` G1 moves of solved, by BFS.
// A G1 state is keyed by (URFtoDLF, URtoDF, FRtoBR, parity) — a bijection on
// G1 (20160 * 20160 * 11880 * 2 = |G1|). Stored in an open-addressing hash
// table (key -> distance), built once and shared by all cubes and variants.
// Radius 8: 5,068,603 states. The ball turns the phase-2 search into a
// hash lookup: a forward phase-1 path ending in the ball is a solution whose
// length is (forward depth + ball distance).
const g1key = (urf, urd, fr, parity) => ((urf * 20160 + urd) * 11880 + fr) * 2 + parity;
class G1Ball {
  constructor(bits) {
    this.size = 1 << bits; this.mask = this.size - 1;
    this.keys = new Float64Array(this.size).fill(-1);
    this.dist = new Uint8Array(this.size);
    this.count = 0;
  }
  hash(k) {
    const lo = k >>> 0, hi = (k / 4294967296) | 0;
    let h = Math.imul(lo ^ hi, 2654435761) >>> 0;
    h ^= h >>> 16; h = Math.imul(h, 2246822519) >>> 0; h ^= h >>> 13;
    return h & this.mask;
  }
  get(k) {
    let i = this.hash(k);
    for (;;) { const kk = this.keys[i]; if (kk === -1) return -1; if (kk === k) return this.dist[i]; i = (i + 1) & this.mask; }
  }
  set(k, d) {
    let i = this.hash(k);
    for (;;) { const kk = this.keys[i]; if (kk === -1) { this.keys[i] = k; this.dist[i] = d; this.count++; return true; } if (kk === k) return false; i = (i + 1) & this.mask; }
  }
}
function buildBall(radius) {
  const ball = new G1Ball(24);
  const q = new Float64Array(1 << 23);
  let head = 0, tail = 0;
  ball.set(0, 0); q[tail++] = 0;
  while (head < tail) {
    const k = q[head++];
    const d = ball.get(k);
    if (d >= radius) continue;
    const parity = k % 2; let t = (k - parity) / 2;
    const fr = t % 11880; t = (t - fr) / 11880;
    const urd = t % 20160; const urf = (t - urd) / 20160;
    for (const m of MOVES2) {
      const nk = g1key(T.URFtoDLF[urf * 18 + m], T.URtoDF[urd * 18 + m], T.FRtoBR[fr * 18 + m], PARITY_MOVE[parity][m]);
      if (ball.set(nk, d + 1)) q[tail++] = nk;
    }
  }
  return ball;
}

// ---------------------------------------------------------------- sandwich
// G1-sandwich search for one cube: forward phase-1 DFS (pruned by the
// sliceTwist/sliceFlip tables), and at every node whose state is in G1,
// look the state up in the ball. Total length = forward depth + ball
// distance. Returns the shortest solution found with forward depth <=
// maxDepth, or null. Node budget is a fixed count (deterministic).
function sandwichSolve(cube, maxDepth, ball, nodeBudget, initBest = 99) {
  const flip0 = coord.flip.get(cube), twist0 = coord.twist.get(cube);
  const frtobr0 = coord.FRtoBR.get(cube), slice0 = (frtobr0 / 24) | 0;
  const urftodlf0 = coord.URFtoDLF.get(cube);
  const urtoul0 = coord.URtoUL.get(cube), ubtodf0 = coord.UBtoDF.get(cube);
  const parity0 = cornerParity(cube);
  const d1 = (flip, twist, slice) => Math.max(T.sliceFlip[N.slice * flip + slice], T.sliceTwist[N.slice * twist + slice]);
  const path = new Int8Array(64);
  let best = null, bestLen = initBest, nodes = 0, stop = false;
  function descend(urf, urd, fr, parity, dist) {
    const out = [];
    let cur = { urf, urd, fr, parity }, d = dist;
    while (d > 0) {
      let found = false;
      for (const m of MOVES2) {
        const n = { urf: T.URFtoDLF[cur.urf * 18 + m], urd: T.URtoDF[cur.urd * 18 + m], fr: T.FRtoBR[cur.fr * 18 + m], parity: PARITY_MOVE[cur.parity][m] };
        if (ball.get(g1key(n.urf, n.urd, n.fr, n.parity)) === d - 1) { out.push(m); cur = n; d--; found = true; break; }
      }
      if (!found) return null;
    }
    return out;
  }
  function checkG1(d) {
    let urftodlf = urftodlf0, frtobr = frtobr0, parity = parity0, urtoul = urtoul0, ubtodf = ubtodf0;
    for (let i = 0; i < d; i++) {
      const m = path[i];
      urftodlf = T.URFtoDLF[urftodlf * 18 + m];
      frtobr = T.FRtoBR[frtobr * 18 + m];
      parity = PARITY_MOVE[parity][m];
      urtoul = T.URtoUL[urtoul * 18 + m];
      ubtodf = T.UBtoDF[ubtodf * 18 + m];
    }
    const urtodf = T.merge[urtoul * 336 + ubtodf];
    const b = ball.get(g1key(urftodlf, urtodf, frtobr, parity));
    if (b >= 0 && d + b < bestLen) {
      const suffix = descend(urftodlf, urtodf, frtobr, parity, b);
      if (suffix) { best = [...path.subarray(0, d), ...suffix]; bestLen = d + b; }
    }
  }
  function dfs(d, togo, flip, twist, slice, last) {
    if (++nodes > nodeBudget) { stop = true; return; }
    const h1 = d1(flip, twist, slice);
    if (h1 === 0) checkG1(d);
    if (togo === 0 || stop) return;
    if (h1 > togo) return;
    if (d + h1 >= bestLen) return; // even reaching G1 now + 0 suffix cannot beat best
    const next = NEXT1[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[d] = m;
      dfs(d + 1, togo - 1, T.flip[flip * 18 + m], T.twist[twist * 18 + m], (T.FRtoBR[slice * 24 * 18 + m] / 24) | 0, (m / 3) | 0);
      if (stop) return;
    }
  }
  dfs(0, maxDepth, flip0, twist0, slice0, 6);
  return { moves: best, len: bestLen, nodes };
}

// Solve one facelet string with the sandwich portfolio: the cube itself, its
// inverse, and two other U/D axes (R up, F up), each also inverted (6 views).
// Variants are tried in order and the search stops early once a solution of
// length <= `stopLen` is found (17 is optimal for 17/18-move scrambles and at
// most 2 over for 16-move ones). `initBest` is a solution length already known
// (from an earlier stage); later variants prune against it and only a shorter
// solution replaces it. Falls back to the two-phase portfolio if the sandwich
// finds nothing for a cube and no solution is known yet, so every instance
// is always answered.
function solveSandwichPortfolio(facelets, ball, maxDepth, stopLen, initBest = 99, allowFallback = true, withInvAxis = true) {
  const orig = parseFacelets(facelets);
  if (!orig) return { moves: null, bestLen: 99, variant: 'parse-fail' };
  let best = null, bestLen = initBest, bestVariant = '';
  const consider = (moves, variant) => {
    if (!moves) return;
    const test = parseFacelets(facelets);
    test.apply(moves);
    if (test.solved() && moves.length < bestLen) { best = moves; bestLen = moves.length; bestVariant = variant; }
  };
  const NODES = 200000000; // per-variant node budget (deterministic); depth-12 searches need ~13M, so this never binds in practice
  consider(sandwichSolve(orig, maxDepth, ball, NODES, bestLen).moves, 'orig');
  if (bestLen > stopLen) {
    const r = sandwichSolve(invertCube(orig), maxDepth, ball, NODES, bestLen);
    if (r.moves) consider(invertMoves(r.moves), 'inv');
  }
  if (bestLen > stopLen) {
    const rots = allRotations();
    const pick = {};
    for (const r of rots) if (!pick[r.face]) pick[r.face] = r;
    for (const face of [1, 2]) {
      if (bestLen <= stopLen) break;
      const ax = pick[face];
      const t = axisTransform(facelets, ax.perm, ax.signs);
      const c2 = parseFacelets(t.str);
      if (!c2) continue;
      const mapBack = (m) => m.map((mv) => { const f = (mv / 3) | 0, p = mv % 3; return t.moveMap[f] * 3 + p; });
      const r = sandwichSolve(c2, maxDepth, ball, NODES, bestLen);
      if (r.moves) consider(mapBack(r.moves), 'axis' + FACES[face]);
      // Inverse of the axis-changed cube (NISS): a genuinely different view,
      // it gains i007 20->19 and i010 19->17 on the practice set. Only run in
      // stage 1 (depth 11, cheap); in stage 2 (depth 12) the two extra views
      // cost ~13s for a single cube's gain, and the set budget is 60s.
      if (withInvAxis && bestLen > stopLen) {
        const r2 = sandwichSolve(invertCube(c2), maxDepth, ball, NODES, bestLen);
        if (r2.moves) consider(mapBack(invertMoves(r2.moves)), 'axis' + FACES[face] + '-inv');
      }
    }
  }
  if (!best && bestLen >= 99 && allowFallback) {
    // Fallback: the two-phase portfolio (v1), so the instance is answered.
    const r = solvePortfolio(facelets, 12000000);
    if (r.moves) consider(r.moves, 'twophase-' + r.variant);
  }
  return { moves: best, bestLen, variant: bestVariant };
}

// ---------------------------------------------------------------- driver
// Runs only when this file is the program (not when imported for tests).
import { pathToFileURL } from 'node:url';
if (import.meta.url === pathToFileURL(process.argv[1]).href) {
  const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
  const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
  buildTables();
  const ball = buildBall(8); // G1 ball, radius 8 (5,068,603 states)
  for (const id of readdirSync(I).sort()) {
    const facelets = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
    // Stage 1: forward depth 11, 6 views, stop at 17. Stage 2: forward depth
    // 12, 4 views (the two inverse-axis views are skipped here: they cost
    // ~13s in this stage for a single cube's gain on the practice set, and
    // the set budget is 60s), only for cubes still above 17, starting from
    // the stage-1 best. Depth 11 is ~14x cheaper than depth 12, so the
    // pre-pass finds the easy cubes and leaves the budget for the hard ones.
    // The two-phase fallback is disabled in stage 1 (a cube with no
    // depth-11 solution still gets its depth-12 chance); it runs in
    // stage 2 only.
    let { moves, bestLen } = solveSandwichPortfolio(facelets, ball, 11, 17, 99, false, true);
    if (bestLen > 17) {
      const r2 = solveSandwichPortfolio(facelets, ball, 12, 17, bestLen, true, false);
      if (r2.moves && r2.bestLen < bestLen) { moves = r2.moves; bestLen = r2.bestLen; }
    }
    mkdirSync(join(O, id), { recursive: true });
    writeFileSync(join(O, id, 'solution.txt'), (moves ?? []).map(moveName).join(' ') + '\n');
  }
}
export { buildTables, coord, T, solveCube, parseFacelets, axisTransform, allRotations, invertCube, invertMoves, Cube, moveName, NEXT1, NEXT2, buildBall, sandwichSolve, solveSandwichPortfolio };
