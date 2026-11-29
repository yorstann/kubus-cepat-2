# Kubus Cepat 2

A from-scratch two-phase Rubik's Cube solver, written for the
[make.fun Rubik's Cube solver bounty](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129)
(`rubiks-cube-solver-01-run-20261129`, $175 over 50 places).

It beats our v1 entry ("Kubus Cepat", practice score 662,198) on the practice
set: **670,078** (average 19.3 moves per cube, vs v1's 19.5).

## How it works

Kociemba two-phase search, implemented from first principles:

- **Move tables derived from 3D geometry.** A quarter turn is a rotation of
  the cube net; the cubie permutation/orientation tables follow from it
  mechanically, so no hand-written table can be wrong.
- **Coordinates.** Phase 1 tracks twist (3^7), flip (2^11) and slice (C(12,4))
  with two combined BFS pruning tables (slice+twist, slice+flip). Phase 2
  works inside G1 = <U, D, R2, L2, F2, B2> over corner/edge/slice-perm
  coordinates with two more combined pruning tables. All tables are generated
  at runtime from the geometry — nothing is shipped.
- **Phase 1 is iterative deepening (IDA\*)**, not a fixed-depth DFS. The best
  G1 states live shallow: a depth-8 state can already give a 16-move total,
  while a fixed-depth search only ever samples the deepest states. Each pass
  re-traverses the cheap shallow tree; the improving `best` bound keeps the
  deeper passes small.
- **Diversification.** Attempt 0 uses the standard move order; later attempts
  shuffle it with fixed seeds, and only run the deepest pass (their value is
  diversity among depth-12 states). The G1 cap is effectively removed — the
  good states live deep in the DFS tree, and capping the count per pass stops
  the search before it reaches them.
- **Adaptive second pass.** After solving all ten cubes, the three worst
  cubes are retried with a deeper phase-1 split (d1 = 13 instead of 12),
  aiming to beat their first-pass result by at least one move. Depth 13 costs
  ~5x the nodes per G1 state, so it runs only where it can pay off.
- **Deterministic.** Every budget is a count of work (nodes), never the wall
  clock; no environment input affects the output. Two runs produce
  byte-identical solutions.

## Practice results (10 cubes)

| cube | moves | v1 moves |
|------|------:|---------:|
| i001 | 16 | 16 |
| i002 | 20 | 20 |
| i003 | 19 | 20 |
| i004 | 20 | 21 |
| i005 | 19 | 19 |
| i006 | 20 | 20 |
| i007 | 20 | 20 |
| i008 | 19 | 19 |
| i009 | 20 | 20 |
| i010 | 20 | 20 |

Practice score **670,078** vs v1's 662,198 and the house baseline's 564,967.
Total wall time ~46 s for all ten cubes on one CPU (limit 60 s).

## Usage

Single file, Node 22+, standard library only. No dependencies, no build step.

```sh
node main.ts
```

Reads `/input/<id>/cube.txt` (54-letter facelet string, Kociemba order
U,R,F,D,L,B) for `i001`..`i010` and writes `/output/<id>/solution.txt`
(whitespace-separated moves, HTM notation).

## License

MIT. See [LICENSE](LICENSE).
