"""Small world model: grid, robots and tasks.

Cells are numbered 1..rows*cols row by row (as in lab 3 and the lecture).
"""

from collections import deque
from dataclasses import dataclass, field

NUM_ROBOTS = 4


@dataclass
class Grid:
    rows: int
    cols: int
    obstacles: set[int] = field(default_factory=set)

    def free_cells(self):
        return [
            c for c in range(1, self.rows * self.cols + 1) if c not in self.obstacles
        ]

    def neighbours(self, cell):
        r, c = divmod(cell - 1, self.cols)
        out = []
        for nr, nc in ((r - 1, c), (r, c + 1), (r + 1, c), (r, c - 1)):
            n = nr * self.cols + nc + 1
            if 0 <= nr < self.rows and 0 <= nc < self.cols and n not in self.obstacles:
                out.append(n)
        return out

    def shortest_paths(self):
        """paths[(a, b)] = [a, ..., b] for every pair of free cells.

        Every each move is just cost 1 (not weighted) we can just use BFS."""
        paths = {}
        for start in self.free_cells():
            prev = {start: None}
            queue = deque([start])
            while queue:
                u = queue.popleft()
                for v in self.neighbours(u):
                    if v not in prev:
                        prev[v] = u
                        queue.append(v)
            for end in prev:
                path = [end]
                while path[-1] != start:
                    path.append(prev[path[-1]])
                paths[(start, end)] = path[::-1]
        return paths


@dataclass
class Robot:
    id: int
    position: int
    battery: int  # one move costs one unit


@dataclass
class Task:
    """Bring a box from `pickup` to `dropoff`."""

    pickup: int
    dropoff: int
