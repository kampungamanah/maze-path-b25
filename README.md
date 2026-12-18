# Fastest Python 3.13 Maze Shortest-Path Solver

[![make.fun](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/kampungamanah/maze-path-b25/rank.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/kampungamanah/maze-path-b25/reward.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)

Reads the mazes in `/input/<id>.in` (one or more rectangular grids of
`#`, `.`, `S`, `E`, separated by a blank line) and writes to
`/output/<id>.out` one line per maze: the number of moves in a
shortest 4-directional path from `S` to `E`, or `-1` when `E` cannot
be reached.

## Approach

- Each maze is embedded in a padded byte grid whose border cells are
  walls, so neighbour steps need no bounds checks and can never wrap
  around an edge or from the end of a row to the start of the next.
- A maze with no walls is answered directly with the Manhattan
  distance.
- Sparse mazes run A* with the Manhattan heuristic and a Dial bucket
  queue (`f = g + h` only grows by 0 or 2 per step, so buckets are
  indexed by `(f - h0) // 2`), under a pop cap scaled by wall density.
- Everything else — and any maze where A* exceeds its cap — runs a
  bidirectional breadth-first search that expands the smaller
  frontier one level at a time, with both distance fields packed into
  one signed list. It stops as soon as the two frontier depths prove
  no shorter meeting edge can exist, and a frontier that runs dry
  proves there is no path.

Both searches return exact shortest-path lengths; the hybrid only
chooses which exact search runs.

## Verification

- All three public examples (`ex1-brief`, `ex2-edges`, `p1-practice`)
  match their reference outputs byte for byte, in a clean-copy run
  under `python3 -P -s main.py` reading `/input` with stdin closed,
  twice with identical bytes.
- 3,765 generated mazes checked against an independent plain BFS
  reference with zero mismatches: exhaustive wall subsets of small
  grids (3,072 mazes, including 1×N and N×1), 600 random mazes at
  densities from 0% to 70%, perfect and looped mazes, serpentines,
  pillar lattices, wall lines with and without gaps, diagonal walls,
  enclosed exits with and without doors, and edge-wrap traps —
  2,461 of them unsolvable. A further 38 large mazes (up to
  300×300) across every density band and structure also match.
- Timing (local CPU, median of 5): the six practice mazes solve in
  about 61 ms in total; the largest practice maze (573×285,
  163,305 cells) takes about 41 ms.
