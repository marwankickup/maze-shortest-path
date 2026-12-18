import os

# Byte translation for the cell grid: wall / newline -> 0, open cell -> 1.
_TAB_GRID = bytes.maketrans(b"#\n.SE", b"\x00\x00\x01\x01\x01")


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

    return _bidir_cell(chunk, stride, s, e)


def _bidir_cell(chunk, stride, s, e):
    """Bidirectional BFS over flat cell indices.

    da/db encode per cell: 0 = wall, 1 = open unvisited, k >= 2 = distance
    k - 2 from that side's start. The grid is padded with one wall row at
    the top and bottom (indices offset by stride); the newline column and
    those rows make every neighbour index land on a wall instead of wrapping.
    """
    grid = b"\x00" * stride + chunk.translate(_TAB_GRID) + b"\x00" * stride
    da = list(grid)
    db = list(grid)
    s += stride
    e += stride
    da[s] = 2
    db[e] = 2
    fa = [s]
    fb = [e]
    la = 0
    lb = 0
    while fa and fb:
        if len(fa) <= len(fb):
            la += 1
            nd = la + 2
            nfa = []
            ap = nfa.append
            for cell in fa:
                n = cell - 1
                if da[n] == 1:
                    bv = db[n]
                    if bv > 1:
                        return la + bv - 2
                    da[n] = nd
                    ap(n)
                n = cell + 1
                if da[n] == 1:
                    bv = db[n]
                    if bv > 1:
                        return la + bv - 2
                    da[n] = nd
                    ap(n)
                n = cell - stride
                if da[n] == 1:
                    bv = db[n]
                    if bv > 1:
                        return la + bv - 2
                    da[n] = nd
                    ap(n)
                n = cell + stride
                if da[n] == 1:
                    bv = db[n]
                    if bv > 1:
                        return la + bv - 2
                    da[n] = nd
                    ap(n)
            fa = nfa
        else:
            lb += 1
            nd = lb + 2
            nfb = []
            ap = nfb.append
            for cell in fb:
                n = cell - 1
                if db[n] == 1:
                    av = da[n]
                    if av > 1:
                        return lb + av - 2
                    db[n] = nd
                    ap(n)
                n = cell + 1
                if db[n] == 1:
                    av = da[n]
                    if av > 1:
                        return lb + av - 2
                    db[n] = nd
                    ap(n)
                n = cell - stride
                if db[n] == 1:
                    av = da[n]
                    if av > 1:
                        return lb + av - 2
                    db[n] = nd
                    ap(n)
                n = cell + stride
                if db[n] == 1:
                    av = da[n]
                    if av > 1:
                        return lb + av - 2
                    db[n] = nd
                    ap(n)
            fb = nfb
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
