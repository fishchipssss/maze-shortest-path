import os


def _fresh(chunk):
    # Pad with a wall row above and below.  Newlines inside the chunk act
    # as the wall column at the end of each row, so no neighbour of an
    # open cell can wrap to another row or leave the padded grid.
    # Open cells are '.', 'S' and 'E' (all > 35); '#' is 35, '\n' is 10.
    # Searches mark visited cells in the grid itself with values <= 35.
    nl = chunk.find(10)
    width = len(chunk) if nl < 0 else nl
    stride = width + 1
    grid = bytearray(b"#" * stride)
    grid += chunk
    grid += b"#" * stride
    return grid, stride, grid.find(83), grid.find(69)


def _plain(grid, stride, start, goal):
    # Level-by-level BFS; cheapest per cell when the frontier is narrow
    # (long corridors, serpentines) or most of the grid must be visited.
    grid[start] = 1
    front = [start]
    depth = 0
    while front:
        depth += 1
        nxt = []
        append = nxt.append
        for cell in front:
            nb = cell - 1
            if grid[nb] > 35:
                if nb == goal:
                    return depth
                grid[nb] = 1
                append(nb)
            nb = cell + 1
            if grid[nb] > 35:
                if nb == goal:
                    return depth
                grid[nb] = 1
                append(nb)
            nb = cell - stride
            if grid[nb] > 35:
                if nb == goal:
                    return depth
                grid[nb] = 1
                append(nb)
            nb = cell + stride
            if grid[nb] > 35:
                if nb == goal:
                    return depth
                grid[nb] = 1
                append(nb)
        front = nxt
    return -1


def _bidir(grid, stride, start, goal):
    # Bidirectional BFS expanding the smaller frontier one level at a
    # time.  Marks: 1 = reached from S, 2 = reached from E; dist[i] is
    # the distance from whichever end reached i.  A meeting edge gives a
    # candidate path; stop once no undiscovered path can beat it, which
    # is when best <= depth_a + depth_b + 1.
    dist = [0] * len(grid)
    grid[start] = 1
    grid[goal] = 2
    front_a = [start]
    front_b = [goal]
    depth_a = 0
    depth_b = 0
    best = -1
    while front_a and front_b:
        if best >= 0 and best <= depth_a + depth_b + 1:
            break
        if len(front_a) <= len(front_b):
            nxt = []
            append = nxt.append
            nd = depth_a + 1
            for cell in front_a:
                nb = cell - 1
                v = grid[nb]
                if v > 35:
                    grid[nb] = 1
                    dist[nb] = nd
                    append(nb)
                elif v == 2:
                    cand = nd + dist[nb]
                    if best < 0 or cand < best:
                        best = cand
                nb = cell + 1
                v = grid[nb]
                if v > 35:
                    grid[nb] = 1
                    dist[nb] = nd
                    append(nb)
                elif v == 2:
                    cand = nd + dist[nb]
                    if best < 0 or cand < best:
                        best = cand
                nb = cell - stride
                v = grid[nb]
                if v > 35:
                    grid[nb] = 1
                    dist[nb] = nd
                    append(nb)
                elif v == 2:
                    cand = nd + dist[nb]
                    if best < 0 or cand < best:
                        best = cand
                nb = cell + stride
                v = grid[nb]
                if v > 35:
                    grid[nb] = 1
                    dist[nb] = nd
                    append(nb)
                elif v == 2:
                    cand = nd + dist[nb]
                    if best < 0 or cand < best:
                        best = cand
            front_a = nxt
            depth_a = nd
        else:
            nxt = []
            append = nxt.append
            nd = depth_b + 1
            for cell in front_b:
                nb = cell - 1
                v = grid[nb]
                if v > 35:
                    grid[nb] = 2
                    dist[nb] = nd
                    append(nb)
                elif v == 1:
                    cand = nd + dist[nb]
                    if best < 0 or cand < best:
                        best = cand
                nb = cell + 1
                v = grid[nb]
                if v > 35:
                    grid[nb] = 2
                    dist[nb] = nd
                    append(nb)
                elif v == 1:
                    cand = nd + dist[nb]
                    if best < 0 or cand < best:
                        best = cand
                nb = cell - stride
                v = grid[nb]
                if v > 35:
                    grid[nb] = 2
                    dist[nb] = nd
                    append(nb)
                elif v == 1:
                    cand = nd + dist[nb]
                    if best < 0 or cand < best:
                        best = cand
                nb = cell + stride
                v = grid[nb]
                if v > 35:
                    grid[nb] = 2
                    dist[nb] = nd
                    append(nb)
                elif v == 1:
                    cand = nd + dist[nb]
                    if best < 0 or cand < best:
                        best = cand
            front_b = nxt
            depth_b = nd
    return best


def _restart(chunk, to_bidir):
    grid, stride, start, goal = _fresh(chunk)
    if to_bidir:
        return _bidir(grid, stride, start, goal)
    return _plain(grid, stride, start, goal)


def _astar(grid, stride, start, goal, chunk, to_bidir, limit):
    # A* with the Manhattan heuristic in two buckets.  A move toward the
    # goal keeps f = g + h unchanged; a move away raises f by 2, so the
    # open list is just the current-f stack and the next-f stack.  The
    # current stack is LIFO, which dives deep along an f plateau (in an
    # open grid it walks almost straight to E).  Neighbours along the
    # longer axis are pushed last so they are popped first.  Duplicate
    # pushes are allowed; a cell is closed when first popped, which is
    # optimal for a consistent heuristic, and E is returned on first
    # discovery because its f is then the smallest possible.
    # If the detour (f - Manhattan) grows past 128, or expansions pass
    # the limit, this maze is not A*-shaped (serpentine, wall line, ...):
    # restart with plain or bidirectional BFS on a fresh grid.
    sr, sc = divmod(start, stride)
    er, ec = divmod(goal, stride)
    f0 = abs(sr - er) + abs(sc - ec)
    f = f0
    cur = [start]
    nxt = []
    expanded = 0
    if abs(sc - ec) >= abs(sr - er):
        while cur:
            pop = cur.pop
            cap = cur.append
            nap = nxt.append
            while cur:
                cell = pop()
                if grid[cell] <= 35:
                    continue
                grid[cell] = 1
                expanded += 1
                if expanded > limit:
                    return _restart(chunk, to_bidir)
                r, c = divmod(cell, stride)
                nb = cell - stride
                if grid[nb] > 35:
                    if nb == goal:
                        return f
                    (cap if r > er else nap)(nb)
                nb = cell + stride
                if grid[nb] > 35:
                    if nb == goal:
                        return f
                    (cap if r < er else nap)(nb)
                nb = cell - 1
                if grid[nb] > 35:
                    if nb == goal:
                        return f
                    (cap if c > ec else nap)(nb)
                nb = cell + 1
                if grid[nb] > 35:
                    if nb == goal:
                        return f
                    (cap if c < ec else nap)(nb)
            if not nxt:
                return -1
            f += 2
            if f - f0 > 128:
                return _restart(chunk, to_bidir)
            cur = nxt
            nxt = []
    else:
        while cur:
            pop = cur.pop
            cap = cur.append
            nap = nxt.append
            while cur:
                cell = pop()
                if grid[cell] <= 35:
                    continue
                grid[cell] = 1
                expanded += 1
                if expanded > limit:
                    return _restart(chunk, to_bidir)
                r, c = divmod(cell, stride)
                nb = cell - 1
                if grid[nb] > 35:
                    if nb == goal:
                        return f
                    (cap if c > ec else nap)(nb)
                nb = cell + 1
                if grid[nb] > 35:
                    if nb == goal:
                        return f
                    (cap if c < ec else nap)(nb)
                nb = cell - stride
                if grid[nb] > 35:
                    if nb == goal:
                        return f
                    (cap if r > er else nap)(nb)
                nb = cell + stride
                if grid[nb] > 35:
                    if nb == goal:
                        return f
                    (cap if r < er else nap)(nb)
            if not nxt:
                return -1
            f += 2
            if f - f0 > 128:
                return _restart(chunk, to_bidir)
            cur = nxt
            nxt = []
    return -1


def solve_one(chunk):
    grid, stride, start, goal = _fresh(chunk)
    n = len(chunk)
    if n <= 8000:
        return _astar(grid, stride, start, goal, chunk, False, 30000)
    # Classify from a 12 KiB sample (start, middle, end): counting the
    # whole maze would cost more than the classification saves.
    sample = chunk[:4096] + chunk[n // 2 - 2048:n // 2 + 2048] + chunk[-4096:]
    slen = len(sample)
    walls = sample.count(b"#")
    if walls * 5 >= slen * 2:
        # Wall-dense: perfect/looped mazes and dense no-path grids suit
        # bidirectional BFS, except long wall runs (serpentines) where
        # plain BFS's cheaper per-cell cost wins.
        if walls * 50 < slen * 27 and sample.count(b"##") * 100 > slen * 19:
            return _plain(grid, stride, start, goal)
        return _bidir(grid, stride, start, goal)
    if walls * 25 >= slen * 7:
        # Moderately dense: E may sit in a small sealed component, which
        # A* from S would only discover after exploring S's whole side.
        # Probe E's component with a small BFS budget (continuing while
        # its frontier stays narrow, as in a corridor).
        probe = bytearray(grid)
        probe[goal] = 1
        front = [goal]
        seen = 1
        depth = 0
        while front and (seen <= 600 or (len(front) <= 16 and seen <= 30000)):
            depth += 1
            nxt = []
            append = nxt.append
            for cell in front:
                for nb in (cell - 1, cell + 1, cell - stride, cell + stride):
                    if probe[nb] > 35:
                        if nb == start:
                            return depth
                        probe[nb] = 1
                        append(nb)
                        seen += 1
            front = nxt
        if not front:
            return -1
    limit = n // 8
    if limit < 30000:
        limit = 30000
    return _astar(grid, stride, start, goal, chunk, walls * 25 >= slen * 9, limit)


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR", "/input")
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR", "/output")
    name = os.listdir(in_dir)[0]
    with open(os.path.join(in_dir, name), "rb") as fh:
        data = fh.read()
    answers = [str(solve_one(chunk)) for chunk in data.split(b"\n\n")]
    os.makedirs(out_dir, exist_ok=True)
    out_name = name[:-3] + ".out" if name.endswith(".in") else name + ".out"
    with open(os.path.join(out_dir, out_name), "w") as fh:
        fh.write("\n".join(answers) + "\n")


main()
