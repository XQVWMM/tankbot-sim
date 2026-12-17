"""B3: peta grid gudang, A* / Dijkstra / Greedy best-first, dan penghindaran rintangan tak terduga."""
import heapq
import numpy as np
from scipy.ndimage import binary_dilation

SQ2 = np.sqrt(2.0)
NBRS = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
        (1, 1, SQ2), (1, -1, SQ2), (-1, 1, SQ2), (-1, -1, SQ2)]


def make_warehouse(n=40):
    """Grid n x n (default 40x40 sel; sel = 0,15 m -> arena 6x6 m). 1 = rintangan.
    Indeks (baris=y, kolom=x). Rak = blok panjang dengan lorong di antaranya."""
    g = np.zeros((n, n), dtype=np.uint8)
    g[0, :] = g[-1, :] = g[:, 0] = g[:, -1] = 1
    shelves = [(5, 15, 8, 9), (22, 34, 8, 9), (5, 15, 18, 19), (22, 34, 18, 19),
               (5, 15, 28, 29), (22, 34, 28, 29)]  # (x0, x1, y0, y1) inklusif
    for x0, x1, y0, y1 in shelves:
        g[y0:y1 + 1, x0:x1 + 1] = 1
    return g


def inflate(grid, cells=1):
    return binary_dilation(grid, structure=np.ones((3, 3)), iterations=cells).astype(np.uint8)


def _h(a, b):
    dx, dy = abs(a[0] - b[0]), abs(a[1] - b[1])
    return (dx + dy) + (SQ2 - 2) * min(dx, dy)  # jarak oktil


def search(grid, start, goal, mode="astar"):
    """start, goal = (kolom x, baris y). mode: 'astar' | 'dijkstra' | 'greedy'.
    Return dict: path, cost (satuan sel), expanded (jumlah sel diekspansi), order (urutan ekspansi)."""
    n_r, n_c = grid.shape
    g = {start: 0.0}
    parent = {start: None}
    pq = [(0.0, 0, start)]
    cnt = 0
    closed = set()
    order = []
    while pq:
        _, _, u = heapq.heappop(pq)
        if u in closed:
            continue
        closed.add(u)
        order.append(u)
        if u == goal:
            break
        for dx, dy, c in NBRS:
            v = (u[0] + dx, u[1] + dy)
            if not (0 <= v[0] < n_c and 0 <= v[1] < n_r) or grid[v[1], v[0]]:
                continue
            if dx and dy and (grid[u[1], u[0] + dx] or grid[u[1] + dy, u[0]]):
                continue  # larang memotong sudut rintangan
            ng = g[u] + c
            if v not in g or ng < g[v]:
                g[v] = ng
                parent[v] = u
                f = {"astar": ng + _h(v, goal), "dijkstra": ng, "greedy": _h(v, goal)}[mode]
                cnt += 1
                heapq.heappush(pq, (f, cnt, v))
    if goal not in parent:
        return dict(path=None, cost=np.inf, expanded=len(order), order=order)
    path, u = [], goal
    while u is not None:
        path.append(u)
        u = parent[u]
    path = path[::-1]
    cost = sum(np.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path[:-1], path[1:]))
    return dict(path=path, cost=cost, expanded=len(order), order=order)


def grid_to_world(cell, res=0.15, n=40, arena=6.0):
    """Pusat sel (x,y) -> koordinat dunia (m), titik asal di tengah arena."""
    return np.array([(cell[0] + 0.5) * res - arena / 2, (cell[1] + 0.5) * res - arena / 2])


def place_hidden_obstacle(true_grid, path, frac=0.45, size=3, inflate_cells=1):
    """Taruh blok size x size (tak ada di peta) pada jalur terencana pada posisi `frac`."""
    g = true_grid.copy()
    cx, cy = path[int(frac * len(path))]
    h = size // 2
    g[cy - h:cy + h + 1, cx - h:cx + h + 1] = 1
    return g, (cx, cy)


def follow_with_replanning(known_grid, true_grid, start, goal, sense_r=4.0, inflate_cells=1, mode="astar"):
    """Robot (abstraksi sel) mengikuti jalur; sensor jarak (radius sense_r sel) menemukan rintangan baru
    -> peta diperbarui -> replan. Return jalur yang ditempuh, kejadian replan, jalur awal."""
    known = known_grid.copy()
    pos = start
    plan = search(inflate(known, inflate_cells), pos, goal, mode)
    first_plan = plan["path"]
    path = plan["path"]
    executed = [pos]
    events = []
    yy, xx = np.mgrid[0:true_grid.shape[0], 0:true_grid.shape[1]]
    guard = 0
    while pos != goal and guard < 5000:
        guard += 1
        # sensing
        near = ((xx - pos[0]) ** 2 + (yy - pos[1]) ** 2) <= sense_r ** 2
        new = near & (true_grid == 1) & (known == 0)
        if new.any():
            known[new] = 1
            blocked = any(inflate(known, inflate_cells)[c[1], c[0]] for c in path[path.index(pos):])
            if blocked:
                plan = search(inflate(known, inflate_cells), pos, goal, mode)
                events.append(dict(at=pos, n_new=int(new.sum()), new_cells=np.argwhere(new)[:, ::-1],
                                   expanded=plan["expanded"]))
                if plan["path"] is None:
                    break
                path = plan["path"]
        i = path.index(pos)
        pos = path[i + 1]
        assert true_grid[pos[1], pos[0]] == 0, "robot menabrak rintangan sebenarnya"
        executed.append(pos)
    return dict(executed=executed, events=events, first_plan=first_plan, known=known, reached=pos == goal)
