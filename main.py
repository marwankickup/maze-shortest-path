import os

# Byte translation for the cell grid: wall / newline -> 1 (blocked),
# open cell -> 0 (free); visited cells are marked 1 as the search runs.
_TAB_GRID = bytes.maketrans(b"#\n.SE", b"\x01\x01\x00\x00\x00")
# Byte translation for the bitset grid: wall / newline -> '0', open -> '1'.
_TAB_BITS = bytes.maketrans(b"#\n.SE", b"00111")


def solve(chunk):
    """Shortest S->E path length in one maze chunk, or -1.

    chunk: the maze rows joined by b'\n' (no trailing newline).
    Cell index i = r * stride + c with stride = C + 1, matching the raw
    byte offsets in chunk (the newline of each row is the padding column).
    """
    nl = chunk.find(b"\n")
    if nl < 0:
        rows = 1
        cols = len(chunk)
    else:
        cols = nl
        rows = chunk.count(b"\n") + 1
    stride = cols + 1
    s = chunk.find(b"S")
    e = chunk.find(b"E")

    # S next to E.
    diff = s - e
    if diff == 1 or diff == -1 or diff == stride or diff == -stride:
        return 1

    sr, sc = divmod(s, stride)
    er, ec = divmod(e, stride)
    manhattan = abs(sr - er) + abs(sc - ec)

    # Single row or single column: the only route is the straight segment.
    if rows == 1 or cols == 1:
        lo, hi = (s, e) if s < e else (e, s)
        return -1 if b"#" in chunk[lo:hi] else manhattan

    # No walls at all: the Manhattan distance is the answer.
    if b"#" not in chunk:
        return manhattan

    # Small mazes: the cell search finishes before a bitset would pay off.
    if len(chunk) < 4096:
        return _cell_bfs(chunk, stride, s, e)

    # Build the open-cell bitmask once; it drives the strategy choice.
    # Bit position of cell i is L-1-i (int() reads the leftmost bit first).
    mask = int(chunk.translate(_TAB_BITS), 2)
    open_count = mask.bit_count()

    # Corridor share: fraction of open cells with at most two open
    # neighbours. Corridor mazes (perfect mazes, serpentines) have long
    # paths, where a level-at-a-time bitset search pays whole-grid cost
    # per step; the cell search visits each cell once and wins there.
    a = mask & (mask << 1)
    b = mask & (mask >> 1)
    c = mask & (mask << stride)
    d = mask & (mask >> stride)
    ge3 = (a & b & c) | (a & b & d) | (a & c & d) | (b & c & d)
    if ge3.bit_count() * 20 < open_count * 9:  # corridor share above 55%
        return _cell_bfs(chunk, stride, s, e)

    ans = _bitset(mask, len(chunk), stride, s, e, open_count)
    if ans is None:  # bitset search gave up: restart with the cell search
        return _cell_bfs(chunk, stride, s, e)
    return ans


def _bitset(mask, length, stride, s, e, open_count):
    """Level-at-a-time BFS over the whole grid as one big integer.

    Each level widens the frontier by one step in all four directions with
    a handful of C-speed big-int operations. Returns the distance, -1 when
    E is unreachable, or None when the search looks corridor-bound (the
    frontier stays tiny while the level count grows, or the work done
    already rivals a full cell search), so the caller can restart with
    the cell search instead of paying whole-grid cost per step.
    """
    s_bit = 1 << (length - 1 - s)
    e_bit = 1 << (length - 1 - e)
    frontier = s_bit
    avail = mask ^ s_bit  # open cells not yet reached
    dist = 0
    digits = (length + 29) // 30  # big-int size unit, ~ level cost
    budget = open_count * 60  # switch when dist * digits passes this
    while frontier:
        dist += 1
        frontier = (
            (frontier << 1) | (frontier >> 1) | (frontier << stride) | (frontier >> stride)
        ) & avail
        if frontier & e_bit:
            return dist
        avail ^= frontier
        # Corridor check, early only: a frontier still tiny after 128
        # steps (or after 512) means a long winding path, where the cell
        # search is far cheaper. Late in the search a shrinking frontier
        # is normal (it closes in on E), so no checks past 512 besides
        # the overall work budget.
        if dist == 128:
            if frontier.bit_count() < 16:
                return None
        elif dist == 512:
            if frontier.bit_count() < 24:
                return None
        elif dist & 255 == 0 and dist * digits > budget:
            return None
    return -1


def _cell_bfs(chunk, stride, s, e):
    """Breadth-first search over flat cell indices, one cell at a time.

    The grid is a bytearray (0 = open and unreached, 1 = wall or reached)
    padded with one wall row at the top and bottom; the newline column
    and those rows make every neighbour index land on a wall instead of
    wrapping, so the inner loop needs no bounds checks. The queue is a
    list read through a head index, with -1 sentinels marking level
    boundaries, which keeps the per-level overhead near zero even when a
    corridor maze has tens of thousands of one-cell levels.
    """
    grid = bytearray(b"\x01" * stride + chunk.translate(_TAB_GRID) + b"\x01" * stride)
    s += stride
    e += stride
    grid[s] = 1
    queue = [s, -1]
    ap = queue.append
    head = 0
    dist = 0
    g = grid
    while head < len(queue):
        cell = queue[head]
        head += 1
        if cell < 0:
            dist += 1
            if head < len(queue):
                ap(-1)
            continue
        if cell == e:
            return dist
        n = cell - 1
        if not g[n]:
            g[n] = 1
            ap(n)
        n = cell + 1
        if not g[n]:
            g[n] = 1
            ap(n)
        n = cell - stride
        if not g[n]:
            g[n] = 1
            ap(n)
        n = cell + stride
        if not g[n]:
            g[n] = 1
            ap(n)
    return -1


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR", "/input")
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR", "/output")
    name = None
    for entry in sorted(os.listdir(in_dir)):
        if entry.endswith(".in"):
            name = entry
            break
    if name is None:
        name = sorted(os.listdir(in_dir))[0]
    with open(os.path.join(in_dir, name), "rb") as fh:
        data = fh.read()
    if data.endswith(b"\n"):
        data = data[:-1]
    answers = [solve(chunk) for chunk in data.split(b"\n\n")]
    os.makedirs(out_dir, exist_ok=True)
    out_name = name[:-3] + ".out" if name.endswith(".in") else name + ".out"
    with open(os.path.join(out_dir, out_name), "wb") as fh:
        fh.write(("\n".join(map(str, answers)) + "\n").encode())


if __name__ == "__main__":
    main()
