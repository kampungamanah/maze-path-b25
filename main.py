import os
import sys

# Byte translation: '#' -> 1 (wall), every other byte -> 0 (open).
_TABLE = bytes(1 if i == 35 else 0 for i in range(256))


def _bidir(grid, width, start, goal):
    """Bidirectional BFS on a padded grid, one level at a time.

    The smaller frontier is expanded each round.  Distance encoding:
        0      open, not visited yet
        1      wall (including the padding border)
        d + 2  visited from S at distance d
        -(d+2) visited from E at distance d
    Returns the shortest path length, or -1.
    """
    dist = list(grid)
    dist[start] = 2
    dist[goal] = -2
    front_f = [start]
    front_b = [goal]
    depth_f = 0
    depth_b = 0
    best = 1 << 30
    d = dist
    w = width

    while front_f and front_b:
        if len(front_f) <= len(front_b):
            nd = depth_f + 1
            code = nd + 2
            nxt = []
            append = nxt.append
            for u in front_f:
                n = u - w
                v = d[n]
                if v == 0:
                    d[n] = code
                    append(n)
                elif v <= -2:
                    cand = nd - v - 2
                    if cand < best:
                        best = cand
                n = u + w
                v = d[n]
                if v == 0:
                    d[n] = code
                    append(n)
                elif v <= -2:
                    cand = nd - v - 2
                    if cand < best:
                        best = cand
                n = u - 1
                v = d[n]
                if v == 0:
                    d[n] = code
                    append(n)
                elif v <= -2:
                    cand = nd - v - 2
                    if cand < best:
                        best = cand
                n = u + 1
                v = d[n]
                if v == 0:
                    d[n] = code
                    append(n)
                elif v <= -2:
                    cand = nd - v - 2
                    if cand < best:
                        best = cand
            front_f = nxt
            depth_f = nd
        else:
            nd = depth_b + 1
            code = -(nd + 2)
            nxt = []
            append = nxt.append
            for u in front_b:
                n = u - w
                v = d[n]
                if v == 0:
                    d[n] = code
                    append(n)
                elif v >= 2:
                    cand = nd + v - 2
                    if cand < best:
                        best = cand
                n = u + w
                v = d[n]
                if v == 0:
                    d[n] = code
                    append(n)
                elif v >= 2:
                    cand = nd + v - 2
                    if cand < best:
                        best = cand
                n = u - 1
                v = d[n]
                if v == 0:
                    d[n] = code
                    append(n)
                elif v >= 2:
                    cand = nd + v - 2
                    if cand < best:
                        best = cand
                n = u + 1
                v = d[n]
                if v == 0:
                    d[n] = code
                    append(n)
                elif v >= 2:
                    cand = nd + v - 2
                    if cand < best:
                        best = cand
            front_b = nxt
            depth_b = nd
        if depth_f + depth_b >= best:
            break

    return best if best != (1 << 30) else -1


def _astar(grid, width, start, goal, sr, sc, er, ec, cap):
    """A* with Manhattan heuristic and Dial bucket queue.

    f = g + h only ever grows by 0 or 2 along a step, so buckets are
    indexed by (f - h0) // 2.  Returns the shortest path length, -1
    when no path exists, or None when the pop cap is exceeded (the
    caller then falls back to bidirectional BFS).
    sr/sc/er/ec are padded-grid coordinates.
    """
    size = len(grid)
    g = [-1] * size
    g[start] = 0
    closed = bytearray(size)
    h0 = abs(sr - er) + abs(sc - ec)
    buckets = [[start]]
    cur = 0
    pops = 0
    w = width
    gr = grid
    gg = g
    cl = closed

    while True:
        while cur < len(buckets) and not buckets[cur]:
            cur += 1
        if cur >= len(buckets):
            return -1
        u = buckets[cur].pop()
        if cl[u]:
            continue
        cl[u] = 1
        pops += 1
        if pops > cap:
            return None
        gu = gg[u]
        if u == goal:
            return gu
        r, c = divmod(u, w)
        ng = gu + 1
        # up
        n = u - w
        if not gr[n] and not cl[n] and (gg[n] < 0 or ng < gg[n]):
            gg[n] = ng
            f = ng + abs(r - 1 - er) + abs(c - ec)
            idx = (f - h0) >> 1
            while idx >= len(buckets):
                buckets.append([])
            buckets[idx].append(n)
        # down
        n = u + w
        if not gr[n] and not cl[n] and (gg[n] < 0 or ng < gg[n]):
            gg[n] = ng
            f = ng + abs(r + 1 - er) + abs(c - ec)
            idx = (f - h0) >> 1
            while idx >= len(buckets):
                buckets.append([])
            buckets[idx].append(n)
        # left
        n = u - 1
        if not gr[n] and not cl[n] and (gg[n] < 0 or ng < gg[n]):
            gg[n] = ng
            f = ng + abs(r - er) + abs(c - 1 - ec)
            idx = (f - h0) >> 1
            while idx >= len(buckets):
                buckets.append([])
            buckets[idx].append(n)
        # right
        n = u + 1
        if not gr[n] and not cl[n] and (gg[n] < 0 or ng < gg[n]):
            gg[n] = ng
            f = ng + abs(r - er) + abs(c + 1 - ec)
            idx = (f - h0) >> 1
            while idx >= len(buckets):
                buckets.append([])
            buckets[idx].append(n)


def solve_block(block):
    """Shortest S->E path length in one maze block, or -1."""
    lines = block.split(b"\n")
    if lines and lines[-1] == b"":
        lines.pop()
    if not lines:
        return None
    rows = len(lines)
    cols = len(lines[0])
    flat = b"".join(lines)
    s_flat = flat.find(b"S")
    e_flat = flat.find(b"E")
    sr, sc = divmod(s_flat, cols)
    er, ec = divmod(e_flat, cols)

    # No walls at all: the Manhattan distance is the answer.
    walls = flat.count(b"#")
    if walls == 0:
        return abs(sr - er) + abs(sc - ec)

    width = cols + 2
    grid = bytearray(b"\x01" * ((rows + 2) * width))
    table = _TABLE
    for r, row in enumerate(lines):
        base = (r + 1) * width + 1
        grid[base:base + cols] = row.translate(table)

    start = (sr + 1) * width + sc + 1
    goal = (er + 1) * width + ec + 1

    cells = rows * cols
    if cells >= 3000:
        density = walls / cells
        if density <= 0.20:
            cap = max(4000, cells // 8)
        elif density <= 0.35:
            cap = max(3000, cells // 20)
        else:
            cap = 0
        if cap:
            ans = _astar(grid, width, start, goal,
                         sr + 1, sc + 1, er + 1, ec + 1, cap)
            if ans is not None:
                return ans

    return _bidir(grid, width, start, goal)


def main():
    in_path = None
    out_path = None
    try:
        names = sorted(os.listdir("/input"))
    except OSError:
        names = []
    for name in names:
        if name.endswith(".in"):
            in_path = os.path.join("/input", name)
            out_path = os.path.join("/output", name[:-3] + ".out")
            break
    if in_path is None and names:
        in_path = os.path.join("/input", names[0])
        out_path = os.path.join("/output", names[0] + ".out")

    if in_path is not None:
        with open(in_path, "rb") as fh:
            data = fh.read()
    else:
        data = sys.stdin.buffer.read()

    answers = []
    for block in data.split(b"\n\n"):
        if not block.strip():
            continue
        ans = solve_block(block)
        if ans is not None:
            answers.append(str(ans))

    out = ("\n".join(answers) + ("\n" if answers else "")).encode()
    if out_path is not None:
        os.makedirs("/output", exist_ok=True)
        with open(out_path, "wb") as fh:
            fh.write(out)
    else:
        sys.stdout.buffer.write(out)


if __name__ == "__main__":
    main()
