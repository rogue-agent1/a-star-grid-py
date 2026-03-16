#!/usr/bin/env python3
"""A* pathfinding on weighted grid with visualization."""
import heapq, sys

def astar(grid, start, goal):
    rows, cols = len(grid), len(grid[0])
    open_set = [(0, start)]; came_from = {}; g = {start: 0}
    def h(a, b): return abs(a[0]-b[0]) + abs(a[1]-b[1])
    while open_set:
        _, current = heapq.heappop(open_set)
        if current == goal:
            path = []
            while current in came_from: path.append(current); current = came_from[current]
            path.append(start); return path[::-1]
        for dr, dc in [(-1,0),(1,0),(0,-1),(0,1)]:
            nr, nc = current[0]+dr, current[1]+dc
            if 0<=nr<rows and 0<=nc<cols and grid[nr][nc] != -1:
                ng = g[current] + max(1, grid[nr][nc])
                if ng < g.get((nr,nc), float('inf')):
                    g[(nr,nc)] = ng; came_from[(nr,nc)] = current
                    heapq.heappush(open_set, (ng + h((nr,nc), goal), (nr,nc)))
    return None

if __name__ == "__main__":
    grid = [
        [1, 1, 1, 1, 5, 1],
        [1,-1,-1, 1,-1, 1],
        [1, 1, 1, 1, 1, 1],
        [1,-1, 5, 5,-1, 1],
        [1, 1, 1, 1, 1, 1],
    ]
    path = astar(grid, (0,0), (4,5))
    if path:
        display = [['.' if c>=0 else '#' for c in row] for row in grid]
        for r,c in path: display[r][c] = '*'
        display[0][0] = 'S'; display[4][5] = 'G'
        for row in display: print(' '.join(row))
        print(f"Path length: {len(path)} steps")
