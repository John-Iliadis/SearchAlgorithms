# High-distinction project implemented for COS30019.

- A project for implementing various search algorithms for traversing a 2D grid.
- Given a starting position, the goal is to search for all target cells.
- The grid consists of obstacles and blocked paths.
- The agent can take a step for a cost of 1, or can make jumps to cross obstacles.
- However, the cost of jumps is exponential: f(n) = 2 ^ (n - 1), where n is the size of the jump.

The following search algorithms have been implemented:
- Breadth first search
- Depth first search
- Iterative deepening search
- Dijkstra's
- Greedy search
- A* search
- Bidirectional A* search


## Example command
> py main.py {filename} {search method}

The search method can be one of [bfs, dfs, cus1 (for iterative deepening), ucs, as, cus2 (for bidirectional A*)]

## Example input file

**Problem example:**

```python
[6, 11]  # rows, columns
(0, 5)  # coordinates of initial position
(5, 5) | (10, 0)  # coordinates of goal positions
(0, 2, 1, 2)  # this tuple defines a wall. The first two parameters are the coordinates. The last two are the width and height.
(2, 0, 1, 2)
(3, 1, 2, 1)
(2, 3, 1, 3)
(3, 5, 2, 1)
(4, 4, 3, 1)
(6, 2, 3, 1)
(8, 1, 1, 1)
(8, 3, 1, 2)
(9, 4, 1, 1)
```

<br>

## Problem visualization: 

- Red is the initial position.
- Green are the targets.
- Gray are the obstacles.

![problem](problem.jpg)
