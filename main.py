import gc
import os
from collections import deque

# All structures built below are acyclic, so reference counting alone
# reclaims them; the cyclic collector only adds scanning overhead.
gc.disable()

# '#' -> '0', '.' -> '1', '\n' -> '0', 'S' -> '1', 'E' -> '1'
_TBL_BITS = bytes.maketrans(b"#.\nSE", b"01011")
# '#' -> 1, anything else -> 0
_TBL_ST = bytes(1 if i == 35 else 0 for i in range(256))


def _deque_finish(st, W, frontier, depth, E):
    """Plain BFS continuation from one side's frontier (level markers
    in the deque). st holds 1/2 for walls and visited cells."""
    q = deque(frontier)
    q.append(-1)
    d = depth
    ap = q.append
    pp = q.popleft
    while q:
        v = pp()
        if v < 0:
            d += 1
            if q:
                ap(-1)
            continue
        nd = d + 1
        nv = v - 1
        if st[nv] == 0:
            if nv == E:
                return nd
            st[nv] = 2
            ap(nv)
        nv = v + 1
        if st[nv] == 0:
            if nv == E:
                return nd
            st[nv] = 2
            ap(nv)
        nv = v - W
        if st[nv] == 0:
            if nv == E:
                return nd
            st[nv] = 2
            ap(nv)
        nv = v + W
        if st[nv] == 0:
            if nv == E:
                return nd
            st[nv] = 2
            ap(nv)
    return -1


def solve_cell(chunk, R, C, si, ei):
    """Bidirectional level BFS on a wall-padded grid.

    stA marks walls and S-side cells (2); stB marks walls and E-side
    cells (2). A neighbour with stA 0 is free for the S side unless
    stB is 2, which means the searches meet there. The exact meeting
    distance comes from scanning the other side's retained frontier
    levels for the contacted cell. If both frontiers stay narrow
    (corridor mazes), per-level list overhead dominates, so the
    search switches to a deque BFS continuing from the S side.
    """
    W = C + 2
    H = R + 2
    grid = bytearray(b"#" * W)
    grid *= H
    mv = memoryview(chunk)
    base = W + 1
    off = 0
    step = C + 1
    for _ in range(R):
        grid[base:base + C] = mv[off:off + C]
        base += W
        off += step
    stA = grid.translate(_TBL_ST)
    stB = bytearray(stA)
    sr, sc = divmod(si, step)
    er, ec = divmod(ei, step)
    S = (sr + 1) * W + sc + 1
    E = (er + 1) * W + ec + 1
    stA[S] = 2
    stB[E] = 2
    fa = [S]
    fb = [E]
    hista = [fa]
    histb = [fb]
    da = 0
    db = 0
    last_a_db = 0
    last_b_da = 0
    gen = 2
    checked = False
    while fa and fb:
        if not checked and da + db >= 300:
            checked = True
            if gen < 3000:
                return _deque_finish(stA, W, fa, da, E)
        if len(fa) <= len(fb):
            nf = []
            ap = nf.append
            contacts = None
            for v in fa:
                nv = v - 1
                if stA[nv] == 0:
                    if stB[nv] == 2:
                        if contacts is None:
                            contacts = [nv]
                        else:
                            contacts.append(nv)
                    else:
                        stA[nv] = 2
                        ap(nv)
                nv = v + 1
                if stA[nv] == 0:
                    if stB[nv] == 2:
                        if contacts is None:
                            contacts = [nv]
                        else:
                            contacts.append(nv)
                    else:
                        stA[nv] = 2
                        ap(nv)
                nv = v - W
                if stA[nv] == 0:
                    if stB[nv] == 2:
                        if contacts is None:
                            contacts = [nv]
                        else:
                            contacts.append(nv)
                    else:
                        stA[nv] = 2
                        ap(nv)
                nv = v + W
                if stA[nv] == 0:
                    if stB[nv] == 2:
                        if contacts is None:
                            contacts = [nv]
                        else:
                            contacts.append(nv)
                    else:
                        stA[nv] = 2
                        ap(nv)
            da += 1
            gen += len(nf)
            if contacts is not None:
                cs = set(contacts)
                k = last_a_db
                while True:
                    hit = False
                    for x in histb[k]:
                        if x in cs:
                            hit = True
                            break
                    if hit:
                        break
                    k += 1
                return da + k
            last_a_db = db
            hista.append(nf)
            fa = nf
        else:
            nf = []
            ap = nf.append
            contacts = None
            for v in fb:
                nv = v - 1
                if stB[nv] == 0:
                    if stA[nv] == 2:
                        if contacts is None:
                            contacts = [nv]
                        else:
                            contacts.append(nv)
                    else:
                        stB[nv] = 2
                        ap(nv)
                nv = v + 1
                if stB[nv] == 0:
                    if stA[nv] == 2:
                        if contacts is None:
                            contacts = [nv]
                        else:
                            contacts.append(nv)
                    else:
                        stB[nv] = 2
                        ap(nv)
                nv = v - W
                if stB[nv] == 0:
                    if stA[nv] == 2:
                        if contacts is None:
                            contacts = [nv]
                        else:
                            contacts.append(nv)
                    else:
                        stB[nv] = 2
                        ap(nv)
                nv = v + W
                if stB[nv] == 0:
                    if stA[nv] == 2:
                        if contacts is None:
                            contacts = [nv]
                        else:
                            contacts.append(nv)
                    else:
                        stB[nv] = 2
                        ap(nv)
            db += 1
            gen += len(nf)
            if contacts is not None:
                cs = set(contacts)
                k = last_b_da
                while True:
                    hit = False
                    for x in hista[k]:
                        if x in cs:
                            hit = True
                            break
                    if hit:
                        break
                    k += 1
                return db + k
            last_b_da = da
            histb.append(nf)
            fb = nf
    return -1


def solve_bits(chunk, R, C, si, ei, cap):
    """Bidirectional bit-parallel BFS over one big int.

    Bit layout: stride W=C+1 bits per row, the extra bit per row is
    the newline translated to '0', acting as a guard so horizontal
    shifts never wrap. Returns None if the level cap is exceeded
    (caller falls back to the cell solver).
    """
    W = C + 1
    total = R * W
    bits = chunk.translate(_TBL_BITS)
    if len(bits) < total:
        bits += b"0" * (total - len(bits))
    openm = int(bits, 2)
    fa = 1 << (total - 1 - si)
    fb = 1 << (total - 1 - ei)
    va = fa
    vb = fb
    ava = openm & ~va
    avb = openm & ~vb
    hista = [fa]
    histb = [fb]
    bca = 1
    bcb = 1
    da = 0
    db = 0
    while True:
        if da + db > cap:
            return None
        if bca <= bcb:
            nf = ((fa << 1) | (fa >> 1) | (fa << W) | (fa >> W)) & ava
            if not nf:
                return -1
            da += 1
            contact = nf & vb
            if contact:
                k = 0
                for h in histb:
                    if contact & h:
                        break
                    k += 1
                return da + k
            va |= nf
            ava ^= nf
            hista.append(nf)
            fa = nf
            bca = nf.bit_count()
        else:
            nf = ((fb << 1) | (fb >> 1) | (fb << W) | (fb >> W)) & avb
            if not nf:
                return -1
            db += 1
            contact = nf & va
            if contact:
                k = 0
                for h in hista:
                    if contact & h:
                        break
                    k += 1
                return db + k
            vb |= nf
            avb ^= nf
            histb.append(nf)
            fb = nf
            bcb = nf.bit_count()


def solve_maze(chunk):
    C = chunk.find(b"\n")
    if C < 0:
        C = len(chunk)
        R = 1
    else:
        R = chunk.count(b"\n") + (0 if chunk.endswith(b"\n") else 1)
    si = chunk.find(b"S")
    ei = chunk.find(b"E")
    step = C + 1
    sr, sc = divmod(si, step)
    er, ec = divmod(ei, step)
    man = abs(sr - er) + abs(sc - ec)
    if man == 1:
        return 1
    walls = chunk.count(b"#")
    if walls == 0:
        return man
    cells = R * C
    if cells >= 8000 and man <= 2500:
        density = walls / cells
        if density < 0.42:
            # Cost model from local benchmarks: bit-parallel cost grows
            # with path length x grid bits, cell BFS cost with the
            # explored area (about 0.6 * L^2, capped at open cells).
            lest = man * (1.0 + 1.5 * density)
            nsb = 0.15 + 0.75 * cells / 400000.0
            bits_cost = cells * 1.4 + lest * cells * nsb
            explored = 0.6 * lest * lest
            open_cells = cells - walls
            if explored > open_cells:
                explored = open_cells
            cell_cost = 400.0 * (explored + 500)
            if bits_cost < 0.8 * cell_cost:
                cap = int(1.3 * lest) + 100
                if cap < 300:
                    cap = 300
                elif cap > 2500:
                    cap = 2500
                ans = solve_bits(chunk, R, C, si, ei, cap)
                if ans is not None:
                    return ans
    return solve_cell(chunk, R, C, si, ei)


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR") or "/input"
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR") or "/output"
    name = None
    for fn in os.listdir(in_dir):
        if fn.endswith(".in"):
            name = fn
            break
    if name is None:
        name = os.listdir(in_dir)[0]
    with open(os.path.join(in_dir, name), "rb") as f:
        data = f.read()
    out = []
    ap = out.append
    for chunk in data.split(b"\n\n"):
        if chunk:
            ap(str(solve_maze(chunk)))
    out_name = name[:-3] + ".out" if name.endswith(".in") else name + ".out"
    with open(os.path.join(out_dir, out_name), "wb") as f:
        f.write(("\n".join(out) + "\n").encode())


main()
