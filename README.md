# Maze Shortest-Path Solver

Entry for the make.fun bounty [Fastest Python 3.13 Maze Shortest-Path Solver](https://make.fun/c/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447): given several grid mazes in one input file, write the length of the shortest path from `S` to `E` for each maze, or `-1` when no path exists. Entries that pass every hidden test are ranked by least total CPU time.

[![status](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/c/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/marwankickup/maze-shortest-path/rank.svg)](https://make.fun/c/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/marwankickup/maze-shortest-path/reward.svg)](https://make.fun/c/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)

## Approach

The input file is read as bytes and split into mazes on the blank-line separator. Each maze keeps its raw layout: with `stride = C + 1`, a cell's flat index `r * stride + c` is exactly its byte offset in the chunk (the newline of each row becomes a padding wall column), so parsing is a few C-speed `find`/`count` calls and no per-cell Python work.

Cheap cases are answered directly: `S` next to `E`, single-row or single-column mazes, and wall-free grids (Manhattan distance).

For the rest, the solver picks between two breadth-first searches:

- **Bitset BFS** for open mazes: the whole grid becomes one big integer (via `bytes.translate` plus `int(..., 2)`), and each BFS level widens the frontier in all four directions with a few big-int shifts and ANDs. Level cost is proportional to grid size, which is ideal when paths are short relative to the area.
- **Cell BFS** for corridor mazes: a flat bytearray grid with wall padding (so neighbour indices never wrap and need no bounds checks), a list queue read through a head index, and `-1` sentinels marking level boundaries. Every cell is visited once, which wins on perfect mazes and serpentines where paths run to tens of thousands of steps.

The choice is driven by the maze's corridor share — the fraction of open cells with at most two open neighbours, computed from the bitmask with a few big-int operations. Above 55% corridors the cell search runs directly; otherwise the bitset search runs, but it bails out to the cell search if its frontier is still tiny after 128 or 512 levels, or if its accumulated work passes a budget tied to the open-cell count. Small mazes skip the bitmask entirely.

## Running

`main.py` (Python 3.13, standard library only) reads the single `.in` file from `MAKEFUN_INPUT_DIR` (default `/input`) and writes the matching `.out` file to `MAKEFUN_OUTPUT_DIR` (default `/output`), one answer per line in maze order.
