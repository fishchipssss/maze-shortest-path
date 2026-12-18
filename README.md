# maze-shortest-path

![competition](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)
![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/fishchipssss/maze-shortest-path/rank.svg)
![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/fishchipssss/maze-shortest-path/reward.svg)

Entry for the [Fastest Python 3.13 Maze Shortest-Path Solver](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447) bounty on make.fun.

`main.py` reads the mazes from `$MAKEFUN_INPUT_DIR` (falling back to
`/input`), one maze after another separated by a blank line, and writes
one shortest-path length (or `-1`) per maze to `$MAKEFUN_OUTPUT_DIR`
(falling back to `/output`).

The grid is kept as a padded `bytearray` (newlines and the padding act
as walls, so neighbours never wrap), and visited cells are marked in
the grid itself. Each maze is routed by a cheap sampled wall-density
classification:

- Open / random-wall mazes use A* with the Manhattan heuristic in two
  buckets — a move toward the goal keeps `f = g + h`, a move away
  raises it by 2 — with a LIFO current bucket that dives along an
  `f` plateau. If the detour or expansion count grows too large, it
  restarts with BFS instead.
- Wall-dense mazes (perfect/looped mazes, dense no-path grids) use
  bidirectional BFS expanding the smaller frontier; long wall runs
  (serpentines) use plain level-by-level BFS, whose per-cell cost is
  lowest when the frontier is narrow.
- Moderately dense mazes first probe whether `E` sits in a small
  sealed component.
