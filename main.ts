// Rubik's Cube solver: Herbert Kociemba's two-phase algorithm, implemented from
// scratch in this file. No dependencies, no network, no clock reads.
//
// Phase 1 drives the cube into the subgroup where every corner and edge is
// oriented and the four UD-slice edges sit in the slice (coordinates: corner
// twist, edge flip, UD-slice positions). Phase 2 solves inside that subgroup
// with the ten moves U/D quarter and half turns and R/L/F/B half turns
// (coordinates: corner permutation, U/D-edge permutation, slice permutation).
//
// Pruning uses combined tables built once at startup by breadth-first search:
// flip x slice and twist x slice for phase 1, corner-perm x slice-perm and
// edge-perm x slice-perm for phase 2. The search is iterative-deepening A*
// with a fixed node budget per cube, so the two graded executions always
// write byte-identical output.
//
// Input:  /input/<id>/cube.txt (or $MAKEFUN_INPUT_DIR/<id>/cube.txt), a
// 54-letter facelet string, faces U R F D L B, Kociemba's order.
// Output: /output/<id>/solution.txt (or $MAKEFUN_OUTPUT_DIR), moves separated
// by single spaces, half-turn metric.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------------------
// Cube model: the six face quarter-turns as cubie permutations.
// Faces: 0=U 1=R 2=F 3=D 4=L 5=B. Corners URF UFL ULB UBR DFR DLF DBL DRB
// (0..7), edges UR UF UL UB DR DF DL DB FR FL BL BR (0..11). A move number is
// face*3+power (power 0 quarter, 1 half, 2 counter-quarter).
// ---------------------------------------------------------------------------
const BASIC = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2],
    ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0],
    ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] },
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0],
    ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1],
    ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] },
];
const FACES = 'URFDLB';
const OPP = [3, 4, 5, 0, 1, 2];
const MOVE_NAME = [];
for (let f = 0; f < 6; f++) for (let p = 0; p < 3; p++) MOVE_NAME.push(FACES[f] + ['', '2', "'"][p]);
// Phase 2 moves: U U2 U' R2 F2 D D2 D' L2 B2 (move numbers).
const P2MOVES = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];

// Facelet tables for parsing a 54-letter facelet string (faces U R F D L B,
// nine facelets each, row by row as seen from outside).
const CORNER_FACELET = [
  [8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11],
  [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51],
];
const EDGE_FACELET = [
  [5, 10], [7, 19], [3, 37], [1, 46], [32, 16], [28, 25],
  [30, 43], [34, 52], [23, 12], [21, 41], [50, 39], [48, 14],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

// Parse a facelet string into cubie form {cp, co, ep, eo}; null if invalid.
function fromFacelets(s) {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  const seenC = new Set(), seenE = new Set();
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const col1 = s[CORNER_FACELET[i][(ori + 1) % 3]];
    const col2 = s[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex((cc) => cc[0] === s[CORNER_FACELET[i][ori]] && cc[1] === col1 && cc[2] === col2);
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    cp[i] = j; co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]], b = s[EDGE_FACELET[i][1]];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) { j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a); o = 1; }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j);
    ep[i] = j; eo[i] = o;
  }
  return { cp, co, ep, eo };
}

// Apply one basic quarter-turn of `face` to cubie arrays, in place.
function applyBasic(cp, co, ep, eo, face) {
  const m = BASIC[face];
  const ncp = new Array(8), nco = new Array(8), nep = new Array(12), neo = new Array(12);
  for (let to = 0; to < 8; to++) { const f = m.cp[to]; ncp[to] = cp[f]; nco[to] = (co[f] + m.co[to]) % 3; }
  for (let to = 0; to < 12; to++) { const f = m.ep[to]; nep[to] = ep[f]; neo[to] = (eo[f] + m.eo[to]) % 2; }
  for (let i = 0; i < 8; i++) { cp[i] = ncp[i]; co[i] = nco[i]; }
  for (let i = 0; i < 12; i++) { ep[i] = nep[i]; eo[i] = neo[i]; }
}

// Apply move number m (face*3+power) to cubie arrays, in place.
function applyMove(cp, co, ep, eo, m) {
  const face = (m / 3) | 0;
  const times = (m % 3) + 1;
  for (let k = 0; k < times; k++) applyBasic(cp, co, ep, eo, face);
}

// ---------------------------------------------------------------------------
// Coordinates. Binomial coefficients, colex ranking for the slice coordinate,
// Lehmer codes for permutations.
// ---------------------------------------------------------------------------
const C = [];
for (let n = 0; n <= 12; n++) {
  C.push(new Array(13).fill(0));
  C[n][0] = 1; C[n][n] = 1;
  for (let k = 1; k < n; k++) C[n][k] = C[n - 1][k - 1] + C[n - 1][k];
}
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];

// Corner twist: base-3 number of co[0..6]; co[7] is determined.
function twistEncode(co) {
  let t = 0;
  for (let i = 6; i >= 0; i--) t = t * 3 + co[i];
  return t;
}
function twistDecode(t, co) {
  let sum = 0;
  for (let i = 0; i < 7; i++) { co[i] = t % 3; sum += co[i]; t = (t / 3) | 0; }
  co[7] = (3 - (sum % 3)) % 3;
}
// Edge flip: base-2 number of eo[0..10]; eo[11] is determined.
function flipEncode(eo) {
  let f = 0;
  for (let i = 10; i >= 0; i--) f = f * 2 + eo[i];
  return f;
}
function flipDecode(f, eo) {
  let sum = 0;
  for (let i = 0; i < 11; i++) { eo[i] = f & 1; sum += eo[i]; f >>= 1; }
  eo[11] = sum % 2;
}
// UD-slice: colex rank of the positions of the four slice edges (edge indices
// 8..11), counted from the D end so the solved cube (slice edges at positions
// 8, 9, 10, 11) has rank 0: slice 0 is exactly the phase-2 subgroup.
function sliceEncode(ep) {
  let idx = 0, k = 0;
  for (let i = 11; i >= 0; i--) if (ep[i] >= 8) { idx += C[11 - i][k + 1]; k++; }
  return idx;
}
function sliceDecode(idx, pos) {
  const q = new Array(4);
  for (let k = 3; k >= 0; k--) {
    let p = k;
    while (C[p + 1][k + 1] <= idx) p++;
    q[k] = p;
    idx -= C[p][k + 1];
  }
  for (let k = 0; k < 4; k++) pos[k] = 11 - q[3 - k];
}
// Lehmer code of a permutation of 0..n-1.
function permEncode(a, n) {
  let idx = 0;
  for (let i = 0; i < n; i++) {
    let cnt = 0;
    for (let j = i + 1; j < n; j++) if (a[j] < a[i]) cnt++;
    idx += cnt * FACT[n - 1 - i];
  }
  return idx;
}
function permDecode(idx, n, a) {
  const pool = [];
  for (let i = 0; i < n; i++) pool.push(i);
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const q = (idx / f) | 0;
    idx -= q * f;
    a[i] = pool.splice(q, 1)[0];
  }
}
function cpEncode(cp) { return permEncode(cp, 8); }
// Permutation of the eight U/D edges (edge indices 0..7) over positions 0..7.
function ep8Encode(ep) { return permEncode(ep.slice(0, 8), 8); }
// Permutation of the four slice edges over the slice positions 8..11.
function spEncode(ep) { return permEncode(ep.slice(8, 12).map((e) => e - 8), 4); }

// ---------------------------------------------------------------------------
// Move tables: how each coordinate changes under each move.
// ---------------------------------------------------------------------------
function buildMoveTables() {
  const cp = [0, 1, 2, 3, 4, 5, 6, 7], co = new Array(8).fill(0);
  const ep = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo = new Array(12).fill(0);
  const cp2 = cp.slice(), co2 = co.slice(), ep2 = ep.slice(), eo2 = eo.slice();

  const twistMove = new Int16Array(2187 * 18);
  for (let t = 0; t < 2187; t++) {
    twistDecode(t, co2);
    for (let i = 0; i < 8; i++) cp2[i] = i;
    for (let m = 0; m < 18; m++) {
      const cpc = cp2.slice(), coc = co2.slice(), epc = ep2.slice(), eoc = eo2.slice();
      applyMove(cpc, coc, epc, eoc, m);
      twistMove[t * 18 + m] = twistEncode(coc);
    }
  }
  const flipMove = new Int16Array(2048 * 18);
  for (let f = 0; f < 2048; f++) {
    flipDecode(f, eo2);
    for (let i = 0; i < 12; i++) ep2[i] = i;
    for (let m = 0; m < 18; m++) {
      const cpc = cp2.slice(), coc = co2.slice(), epc = ep2.slice(), eoc = eo2.slice();
      applyMove(cpc, coc, epc, eoc, m);
      flipMove[f * 18 + m] = flipEncode(eoc);
    }
  }
  const sliceMove = new Int16Array(495 * 18);
  const pos = new Array(4);
  for (let s = 0; s < 495; s++) {
    sliceDecode(s, pos);
    for (let i = 0; i < 12; i++) ep2[i] = i;
    // Put slice edges 8..11 at the decoded positions, other edges elsewhere.
    const used = new Array(12).fill(false);
    for (let k = 0; k < 4; k++) { ep2[pos[k]] = 8 + k; used[pos[k]] = true; }
    let e = 0;
    for (let i = 0; i < 12; i++) if (!used[i]) ep2[i] = e++;
    for (let m = 0; m < 18; m++) {
      const cpc = cp2.slice(), coc = co2.slice(), epc = ep2.slice(), eoc = eo2.slice();
      applyMove(cpc, coc, epc, eoc, m);
      sliceMove[s * 18 + m] = sliceEncode(epc);
    }
  }
  // Phase-2 move tables (ten moves only).
  const cpMove = new Int32Array(40320 * 10);
  const perm = new Array(8);
  for (let c = 0; c < 40320; c++) {
    permDecode(c, 8, perm);
    for (let pi = 0; pi < 10; pi++) {
      const cpc = perm.slice(), coc = new Array(8).fill(0);
      const epc = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eoc = new Array(12).fill(0);
      applyMove(cpc, coc, epc, eoc, P2MOVES[pi]);
      cpMove[c * 10 + pi] = cpEncode(cpc);
    }
  }
  const ep8Move = new Int32Array(40320 * 10);
  for (let e = 0; e < 40320; e++) {
    permDecode(e, 8, perm);
    for (let pi = 0; pi < 10; pi++) {
      const epc = perm.concat([8, 9, 10, 11]);
      const cpc = [0, 1, 2, 3, 4, 5, 6, 7], coc = new Array(8).fill(0), eoc = new Array(12).fill(0);
      applyMove(cpc, coc, epc, eoc, P2MOVES[pi]);
      ep8Move[e * 10 + pi] = ep8Encode(epc);
    }
  }
  const spMove = new Int16Array(24 * 10);
  const perm4 = new Array(4);
  for (let s = 0; s < 24; s++) {
    permDecode(s, 4, perm4);
    for (let pi = 0; pi < 10; pi++) {
      const epc = [0, 1, 2, 3, 4, 5, 6, 7].concat(perm4.map((x) => x + 8));
      const cpc = [0, 1, 2, 3, 4, 5, 6, 7], coc = new Array(8).fill(0), eoc = new Array(12).fill(0);
      applyMove(cpc, coc, epc, eoc, P2MOVES[pi]);
      spMove[s * 10 + pi] = spEncode(epc);
    }
  }
  return { twistMove, flipMove, sliceMove, cpMove, ep8Move, spMove };
}

// ---------------------------------------------------------------------------
// Pruning tables by breadth-first search from the solved state.
// ---------------------------------------------------------------------------
function bfs(table, size, nMoves, trans) {
  table.fill(-1);
  const queue = new Int32Array(size);
  table[0] = 0;
  queue[0] = 0;
  let head = 0, tail = 1;
  while (head < tail) {
    const s = queue[head++];
    const d = table[s];
    for (let m = 0; m < nMoves; m++) {
      const ns = trans(s, m);
      if (table[ns] < 0) { table[ns] = d + 1; queue[tail++] = ns; }
    }
  }
  return table;
}

function buildPruningTables(mt) {
  // Phase 1: flip x slice (2048*495) and twist x slice (2187*495).
  const flipSlice = new Int8Array(2048 * 495);
  const flipBase = new Int32Array(2048);
  for (let f = 0; f < 2048; f++) flipBase[f] = f * 495;
  bfs(flipSlice, 2048 * 495, 18, (s, m) => {
    const f = (s / 495) | 0, sl = s % 495;
    return flipBase[mt.flipMove[f * 18 + m]] + mt.sliceMove[sl * 18 + m];
  });
  const twistSlice = new Int8Array(2187 * 495);
  const twistBase = new Int32Array(2187);
  for (let t = 0; t < 2187; t++) twistBase[t] = t * 495;
  bfs(twistSlice, 2187 * 495, 18, (s, m) => {
    const t = (s / 495) | 0, sl = s % 495;
    return twistBase[mt.twistMove[t * 18 + m]] + mt.sliceMove[sl * 18 + m];
  });
  // Phase 1 extra: flip x twist (2048*2187).
  const flipTwist = new Int8Array(2048 * 2187);
  const flipBase2187 = new Int32Array(2048);
  for (let f = 0; f < 2048; f++) flipBase2187[f] = f * 2187;
  bfs(flipTwist, 2048 * 2187, 18, (s, m) => {
    const f = (s / 2187) | 0, t = s % 2187;
    return flipBase2187[mt.flipMove[f * 18 + m]] + mt.twistMove[t * 18 + m];
  });
  // Phase 2: corner-perm x slice-perm and edge-perm x slice-perm (40320*24).
  const cpSlice = new Int8Array(40320 * 24);
  const cpBase = new Int32Array(40320);
  for (let c = 0; c < 40320; c++) cpBase[c] = c * 24;
  bfs(cpSlice, 40320 * 24, 10, (s, pi) => {
    const c = (s / 24) | 0, sp = s % 24;
    return cpBase[mt.cpMove[c * 10 + pi]] + mt.spMove[sp * 10 + pi];
  });
  const epSlice = new Int8Array(40320 * 24);
  const epBase = new Int32Array(40320);
  for (let e = 0; e < 40320; e++) epBase[e] = e * 24;
  bfs(epSlice, 40320 * 24, 10, (s, pi) => {
    const e = (s / 24) | 0, sp = s % 24;
    return epBase[mt.ep8Move[e * 10 + pi]] + mt.spMove[sp * 10 + pi];
  });
  return { flipSlice, twistSlice, flipTwist, cpSlice, epSlice };
}

// ---------------------------------------------------------------------------
// Search. Fixed node budgets only; no clock, no environment reads.
// ---------------------------------------------------------------------------
const NODE_BUDGET = 20000000;   // per cube, main search
const NODE_BUDGET_FALLBACK = 60000000;
const P1_LIMIT = 100000;         // phase-1 solutions tried per phase-1 depth
const P1_LIMIT_FALLBACK = 200;

let MT, PT;
let nodes = 0;
let nodeLimit = NODE_BUDGET;
let p1Limit = P1_LIMIT;
let bestLen = Infinity;
let bestSeq = null;
const p1seq = new Int16Array(16);
const p2seq = new Int16Array(20);
let p1Found = 0;
let startCube = null;

function h1(twist, flip, slice) {
  let m = PT.flipSlice[flip * 495 + slice];
  const b = PT.twistSlice[twist * 495 + slice];
  if (b > m) m = b;
  const c = PT.flipTwist[flip * 2187 + twist];
  if (c > m) m = c;
  return m;
}
function h2(cp, ep, sp) {
  const a = PT.cpSlice[cp * 24 + sp];
  const b = PT.epSlice[ep * 24 + sp];
  return a > b ? a : b;
}

// Phase-2 depth-first search; on success p2seq[0..depth-1] holds the moves.
function dfs2(cp, ep, sp, depthLeft, lastFace, pos) {
  if (++nodes > nodeLimit) return false;
  if (depthLeft <= 0) return depthLeft === 0 && cp === 0 && ep === 0 && sp === 0;
  if (h2(cp, ep, sp) > depthLeft) return false;
  for (let pi = 0; pi < 10; pi++) {
    const m = P2MOVES[pi];
    const face = (m / 3) | 0;
    if (face === lastFace) continue;
    if (lastFace >= 0 && OPP[face] === lastFace && face < lastFace) continue;
    p2seq[pos] = m;
    if (dfs2(MT.cpMove[cp * 10 + pi], MT.ep8Move[ep * 10 + pi], MT.spMove[sp * 10 + pi],
      depthLeft - 1, face, pos + 1)) return true;
    if (nodes > nodeLimit) return false;
  }
  return false;
}

// Phase-2 iterative deepening, up to maxDepth; returns the move list or null.
function searchPhase2(cp, ep, sp, maxDepth) {
  const h = h2(cp, ep, sp);
  for (let d = h; d <= maxDepth; d++) {
    if (nodes > nodeLimit) return null;
    if (dfs2(cp, ep, sp, d, -1, 0)) return Array.from(p2seq.slice(0, d));
  }
  return null;
}

// Called for every phase-1 solution found (p1seq[0..len-1]).
function processPhase1(len) {
  const cp = startCube.cp.slice(), co = startCube.co.slice();
  const ep = startCube.ep.slice(), eo = startCube.eo.slice();
  for (let i = 0; i < len; i++) applyMove(cp, co, ep, eo, p1seq[i]);
  const c = cpEncode(cp), e = ep8Encode(ep), s = spEncode(ep);
  const maxD2 = Math.min(bestLen - 1 - len, 18);
  if (maxD2 < 0 || h2(c, e, s) > maxD2) return;
  const p2 = searchPhase2(c, e, s, maxD2);
  if (p2 !== null && len + p2.length < bestLen) {
    bestLen = len + p2.length;
    bestSeq = Array.from(p1seq.slice(0, len)).concat(p2);
  }
}

// Phase-1 depth-first search at exact depth `depthLeft`.
function dfs1(twist, flip, slice, depthLeft, lastFace, pos) {
  if (++nodes > nodeLimit || p1Found >= p1Limit) return;
  if (depthLeft === 0) {
    if (twist === 0 && flip === 0 && slice === 0) { p1Found++; processPhase1(pos); }
    return;
  }
  if (h1(twist, flip, slice) > depthLeft) return;
  for (let m = 0; m < 18; m++) {
    const face = (m / 3) | 0;
    if (face === lastFace) continue;
    if (lastFace >= 0 && OPP[face] === lastFace && face < lastFace) continue;
    p1seq[pos] = m;
    dfs1(MT.twistMove[twist * 18 + m], MT.flipMove[flip * 18 + m], MT.sliceMove[slice * 18 + m],
      depthLeft - 1, face, pos + 1);
    if (nodes > nodeLimit || p1Found >= p1Limit) return;
  }
}

function solveCube(cube) {
  startCube = cube;
  bestLen = Infinity;
  bestSeq = null;
  nodes = 0;
  nodeLimit = NODE_BUDGET;
  p1Limit = P1_LIMIT;
  const tw0 = twistEncode(cube.co), fl0 = flipEncode(cube.eo), sl0 = sliceEncode(cube.ep);
  const h = h1(tw0, fl0, sl0);
  for (let d1 = h; d1 <= 13; d1++) {
    if (d1 >= bestLen || nodes > nodeLimit) break;
    p1Found = 0;
    dfs1(tw0, fl0, sl0, d1, -1, 0);
  }
  if (bestSeq === null) {
    // Near-impossible fallback: the node budget ran out before any solution.
    // Search again with a much larger fixed budget.
    nodes = 0;
    nodeLimit = NODE_BUDGET_FALLBACK;
    p1Limit = P1_LIMIT_FALLBACK;
    for (let d1 = h; d1 <= 13; d1++) {
      if (d1 >= bestLen || nodes > nodeLimit) break;
      p1Found = 0;
      dfs1(tw0, fl0, sl0, d1, -1, 0);
      if (bestSeq !== null) break;
    }
  }
  return bestSeq;
}

// ---------------------------------------------------------------------------
// Driver: build tables once, solve every instance, write the answers.
// ---------------------------------------------------------------------------
MT = buildMoveTables();
PT = buildPruningTables(MT);

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
for (const id of readdirSync(I).sort()) {
  const text = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
  const cube = fromFacelets(text);
  let moves = [];
  if (cube !== null) {
    const seq = solveCube(cube);
    if (seq !== null) moves = seq;
  }
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), moves.map((m) => MOVE_NAME[m]).join(' ') + '\n');
}
