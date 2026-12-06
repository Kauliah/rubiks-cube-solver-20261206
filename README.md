# Rubik's Cube Solver

A from-scratch implementation of Herbert Kociemba's two-phase algorithm that
solves a set of ten scrambled 3x3x3 cubes as short as it can, in the
half-turn metric. Written for the make.fun bounty
"Build the best Rubik's Cube solver, 6 December 2026"
(`rubiks-cube-solver-01-run-20261206`).

[![make.fun bounty](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/Kauliah/rubiks-cube-solver-20261206/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/Kauliah/rubiks-cube-solver-20261206/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)

## How it works

`main.ts` (Node 22, no dependencies, no network) reads
`/input/<id>/cube.txt` for `i001`..`i010` — each a 54-letter facelet string,
faces U R F D L B in Kociemba's order — and writes
`/output/<id>/solution.txt` for each, a space-separated move string.

The solver is a two-phase search:

- **Phase 1** drives the cube into the subgroup where every corner and edge
  is oriented and the four UD-slice edges sit in the slice. Coordinates are
  corner twist (2187), edge flip (2048) and UD-slice positions (495).
- **Phase 2** solves inside that subgroup with the ten moves U/D quarter and
  half turns and R/L/F/B half turns. Coordinates are corner permutation
  (40320), U/D-edge permutation (40320) and slice permutation (24).

Both phases are iterative-deepening A* over pruning tables that are built
once at startup by breadth-first search:

- phase 1: flip x slice, twist x slice, and flip x twist (combined tables);
- phase 2: corner-perm x slice-perm and edge-perm x slice-perm.

Phase 1 is searched to depth 13 and, for every phase-1 solution found, phase
2 is solved optimally for that leaf; the shortest total wins. The search is
budgeted by **fixed node counts** (20,000,000 nodes per cube in the main
search), never by the wall clock, so two executions of the program always
write byte-identical output. The program reads no clock, no environment
variable for variation, and nothing outside `/bot`, `/input`, `/output`,
`/tmp`.

On the kit's practice set it averages 19.7 moves per cube (practice score
about 667,000, versus the house baseline's 585,405) in about 18 seconds for
the whole set of ten, well inside the 60-second wall budget.

## Running it locally

```
mkdir -p out
MAKEFUN_INPUT_DIR=<kit>/practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

## Files

- `main.ts` — the whole solver and driver.
- `README.md` — this file.
- `LICENSE` — MIT.
- `.makefun/owner.json` — the payout wallet claim file.
