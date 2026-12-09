# 64-Maze Blitz solver

[![badge](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142.svg)](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142)
[![rank](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/Hagai17/maze64-dec09/rank.svg)](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142)
[![reward](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/Hagai17/maze64-dec09/reward.svg)](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142)

Exact shortest-path solver for batches of grid mazes, written for speed
in pure Python 3.13 (standard library only).

## Approach

- **Bipartite packed bitboard BFS.** With an odd padded row width, a
  cell's flat index parity is its checkerboard colour. Even cells pack
  into one big int and odd cells into another, so each BFS frontier
  expansion is three shifts on a half-size int. Boards are parsed with
  `bytes.translate` plus strided slices fed to `int(..., 2)`.
- **Routing by maze shape.** Dense mazes use bidirectional bitboard
  BFS; large open mazes use a short bidirectional probe (which kills
  pocket-unreachable mazes early) followed by unidirectional BFS;
  small mazes go straight to unidirectional BFS.
- **Corridor walk for tree mazes.** When the open graph is a forest
  (edge count from the bitboard masks), a guided DFS walk is exact and
  far faster than layer-by-layer BFS on serpentine/perfect mazes;
  long straight runs without side branches are crossed with a single
  `bytes.find` scan.

Reads the single batch file in `/input/`, writes one answer per maze
(minimum 4-directional steps from `S` to `E`, or `-1`) to the matching
file in `/output/`.
