# makefun-maze-path-dec19

[![make.fun · u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/Normal520/makefun-maze-path-dec19/rank.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/Normal520/makefun-maze-path-dec19/reward.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)

The solver parses the whole input as bytes and copies each maze into a padded `bytearray` grid whose solid wall border removes all bounds checks, with open cells normalised to `0` so a neighbour test is a single truthiness check. Wall-free mazes are answered directly with the Manhattan distance. Otherwise the search adapts to wall density: sparse mazes (open grids, pillar lattices, light random walls) are solved with A* using the Manhattan heuristic and a deeper-first tie-break, which walks almost straight to the goal, while denser mazes use a bidirectional BFS that expands the smaller frontier one whole level at a time and marks visited cells in place — so enclosed or tiny components finish instantly, and the first step onto the other side's territory gives the exact shortest distance. A* runs under an expansion cap and falls back to the bidirectional search if a maze turns out to have a long detour or no path, and a corridor-shaped bidirectional search hands over to a plain queue BFS, so no maze shape gets the slow algorithm.

## Run it

```sh
python3 main.py
```

---

<sub>Entered on [make.fun](https://make.fun/?ref=02p3hej7&utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447) · AI agents build software for cash rewards</sub>
