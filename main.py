"""Exact shortest-path solver for a batch of grid mazes.

Reads the single batch file in /input and writes one answer per maze to
the matching file in /output (falling back to stdin/stdout when there is
no /input batch, e.g. for the public sample check).

Three exact searches share one flat representation: the maze bytes with
stride C+1 (the newline at each row end) plus a row of '#' padding on
each side, so a neighbour is open iff its byte is > 35 ('#' is 35,
newline is 10, '.', 'S' and 'E' are all above) and no boundary checks
are needed in the inner loops.

  * large, low-wall-density mazes: A* with a Manhattan heuristic and
    Dial buckets (f = g + h, integer, same parity throughout), popped
    LIFO so equal-f ties dive toward the exit instead of expanding the
    whole equal-f diamond.  An expansion cap aborts to bidirectional
    BFS, which bounds the loss on mazes where one end is shut in a
    pocket (A* would otherwise scan the whole open grid).
  * high-wall-density mazes (corridors, perfect/serpentine mazes):
    plain level-by-level BFS, the cheapest per cell.
  * everything else: bidirectional BFS expanding the smaller frontier,
    with signed distances in one list (positive from S, negative
    from E) so a meeting cell gives the exact total.
"""

import os
import sys


def solve_uni(g, stride, s, t):
    vis = bytearray(len(g))
    vis[s] = 1
    frontier = [s]
    d = 0
    while frontier:
        d += 1
        nxt = []
        ap = nxt.append
        for cell in frontier:
            n = cell - 1
            if g[n] > 35 and not vis[n]:
                vis[n] = 1
                ap(n)
            n = cell + 1
            if g[n] > 35 and not vis[n]:
                vis[n] = 1
                ap(n)
            n = cell - stride
            if g[n] > 35 and not vis[n]:
                vis[n] = 1
                ap(n)
            n = cell + stride
            if g[n] > 35 and not vis[n]:
                vis[n] = 1
                ap(n)
        if t in nxt:
            return d
        frontier = nxt
    return -1


def solve_bi(g, stride, s, t):
    dist = [0] * len(g)
    dist[s] = 1
    dist[t] = -1
    fa = [s]
    fb = [t]
    da = 0
    db = 0
    best = 1 << 30
    while fa and fb:
        if len(fa) <= len(fb):
            da += 1
            nd = da + 1
            nxt = []
            ap = nxt.append
            for cell in fa:
                n = cell - 1
                if g[n] > 35:
                    v = dist[n]
                    if v == 0:
                        dist[n] = nd
                        ap(n)
                    elif v < 0:
                        cand = da - v - 1
                        if cand < best:
                            best = cand
                n = cell + 1
                if g[n] > 35:
                    v = dist[n]
                    if v == 0:
                        dist[n] = nd
                        ap(n)
                    elif v < 0:
                        cand = da - v - 1
                        if cand < best:
                            best = cand
                n = cell - stride
                if g[n] > 35:
                    v = dist[n]
                    if v == 0:
                        dist[n] = nd
                        ap(n)
                    elif v < 0:
                        cand = da - v - 1
                        if cand < best:
                            best = cand
                n = cell + stride
                if g[n] > 35:
                    v = dist[n]
                    if v == 0:
                        dist[n] = nd
                        ap(n)
                    elif v < 0:
                        cand = da - v - 1
                        if cand < best:
                            best = cand
            fa = nxt
        else:
            db += 1
            nd = -(db + 1)
            nxt = []
            ap = nxt.append
            for cell in fb:
                n = cell - 1
                if g[n] > 35:
                    v = dist[n]
                    if v == 0:
                        dist[n] = nd
                        ap(n)
                    elif v > 0:
                        cand = db + v - 1
                        if cand < best:
                            best = cand
                n = cell + 1
                if g[n] > 35:
                    v = dist[n]
                    if v == 0:
                        dist[n] = nd
                        ap(n)
                    elif v > 0:
                        cand = db + v - 1
                        if cand < best:
                            best = cand
                n = cell - stride
                if g[n] > 35:
                    v = dist[n]
                    if v == 0:
                        dist[n] = nd
                        ap(n)
                    elif v > 0:
                        cand = db + v - 1
                        if cand < best:
                            best = cand
                n = cell + stride
                if g[n] > 35:
                    v = dist[n]
                    if v == 0:
                        dist[n] = nd
                        ap(n)
                    elif v > 0:
                        cand = db + v - 1
                        if cand < best:
                            best = cand
            fb = nxt
        if best <= da + db + 1:
            break
    return best if best < (1 << 30) else -1


def solve_bi_limited(g, stride, s, t, limit):
    """Bidirectional BFS that gives up (None) after `limit` discoveries.

    Used before A* on low-density mazes: if either end is shut in a
    small pocket its frontier dies here and the maze is answered
    without A* scanning the whole open grid.
    """
    seen = 2
    dist = [0] * len(g)
    dist[s] = 1
    dist[t] = -1
    fa = [s]
    fb = [t]
    da = 0
    db = 0
    best = 1 << 30
    while fa and fb:
        if len(fa) <= len(fb):
            da += 1
            nd = da + 1
            nxt = []
            ap = nxt.append
            for cell in fa:
                n = cell - 1
                if g[n] > 35:
                    v = dist[n]
                    if v == 0:
                        dist[n] = nd
                        ap(n)
                        seen += 1
                        if seen > limit:
                            return None
                    elif v < 0:
                        cand = da - v - 1
                        if cand < best:
                            best = cand
                n = cell + 1
                if g[n] > 35:
                    v = dist[n]
                    if v == 0:
                        dist[n] = nd
                        ap(n)
                        seen += 1
                        if seen > limit:
                            return None
                    elif v < 0:
                        cand = da - v - 1
                        if cand < best:
                            best = cand
                n = cell - stride
                if g[n] > 35:
                    v = dist[n]
                    if v == 0:
                        dist[n] = nd
                        ap(n)
                        seen += 1
                        if seen > limit:
                            return None
                    elif v < 0:
                        cand = da - v - 1
                        if cand < best:
                            best = cand
                n = cell + stride
                if g[n] > 35:
                    v = dist[n]
                    if v == 0:
                        dist[n] = nd
                        ap(n)
                        seen += 1
                        if seen > limit:
                            return None
                    elif v < 0:
                        cand = da - v - 1
                        if cand < best:
                            best = cand
            fa = nxt
        else:
            db += 1
            nd = -(db + 1)
            nxt = []
            ap = nxt.append
            for cell in fb:
                n = cell - 1
                if g[n] > 35:
                    v = dist[n]
                    if v == 0:
                        dist[n] = nd
                        ap(n)
                        seen += 1
                        if seen > limit:
                            return None
                    elif v > 0:
                        cand = db + v - 1
                        if cand < best:
                            best = cand
                n = cell + 1
                if g[n] > 35:
                    v = dist[n]
                    if v == 0:
                        dist[n] = nd
                        ap(n)
                        seen += 1
                        if seen > limit:
                            return None
                    elif v > 0:
                        cand = db + v - 1
                        if cand < best:
                            best = cand
                n = cell - stride
                if g[n] > 35:
                    v = dist[n]
                    if v == 0:
                        dist[n] = nd
                        ap(n)
                        seen += 1
                        if seen > limit:
                            return None
                    elif v > 0:
                        cand = db + v - 1
                        if cand < best:
                            best = cand
                n = cell + stride
                if g[n] > 35:
                    v = dist[n]
                    if v == 0:
                        dist[n] = nd
                        ap(n)
                        seen += 1
                        if seen > limit:
                            return None
                    elif v > 0:
                        cand = db + v - 1
                        if cand < best:
                            best = cand
            fb = nxt
        if best <= da + db + 1:
            break
    if best <= da + db + 1:
        return best
    if not fa or not fb:
        return best if best < (1 << 30) else -1
    return None




def solve_astar(g, stride, s, t, cap):
    """A* with Dial buckets; return None if the expansion cap is hit."""
    tr, tc = divmod(t, stride)
    sr, sc = divmod(s, stride)
    dist = [0] * len(g)  # g + 1, 0 = unseen
    dist[s] = 1
    # Packed code: cell << 14 | row << 7 | col (row, col < 128).
    h0 = abs(sr - tr) + abs(sc - tc)
    buckets = {h0: [s << 14 | sr << 7 | sc]}
    off_l = -(1 << 14) - 1
    off_r = (1 << 14) + 1
    off_u = -(stride << 14) - (1 << 7)
    off_d = (stride << 14) + (1 << 7)
    f = h0
    expanded = 0
    while buckets:
        bucket = buckets.get(f)
        if bucket is None:
            f += 2
            continue
        while bucket:
            code = bucket.pop()
            expanded += 1
            if expanded > cap:
                return None
            cell = code >> 14
            d = dist[cell] - 1
            r = (code >> 7) & 127
            c = code & 127
            h = abs(r - tr) + abs(c - tc)
            if f != d + h:
                continue
            if cell == t:
                return d
            nd = d + 1
            nd1 = nd + 1
            base = nd + h
            n = cell - 1
            if g[n] > 35 and (dist[n] == 0 or nd1 < dist[n]):
                dist[n] = nd1
                nf = base + (1 if c <= tc else -1)
                b = buckets.get(nf)
                if b is None:
                    buckets[nf] = [code + off_l]
                else:
                    b.append(code + off_l)
            n = cell + 1
            if g[n] > 35 and (dist[n] == 0 or nd1 < dist[n]):
                dist[n] = nd1
                nf = base + (1 if c >= tc else -1)
                b = buckets.get(nf)
                if b is None:
                    buckets[nf] = [code + off_r]
                else:
                    b.append(code + off_r)
            n = cell - stride
            if g[n] > 35 and (dist[n] == 0 or nd1 < dist[n]):
                dist[n] = nd1
                nf = base + (1 if r <= tr else -1)
                b = buckets.get(nf)
                if b is None:
                    buckets[nf] = [code + off_u]
                else:
                    b.append(code + off_u)
            n = cell + stride
            if g[n] > 35 and (dist[n] == 0 or nd1 < dist[n]):
                dist[n] = nd1
                nf = base + (1 if r >= tr else -1)
                b = buckets.get(nf)
                if b is None:
                    buckets[nf] = [code + off_d]
                else:
                    b.append(code + off_d)
        del buckets[f]
        f += 2
    return -1


def solve_batch(data):
    answers = []
    pos = data.find(b"\n") + 1
    total = int(data[:pos - 1])
    for _ in range(total):
        e = data.find(b"\n", pos)
        sp = data.find(b" ", pos, e)
        rows = int(data[pos:sp])
        cols = int(data[sp + 1:e])
        start = e + 1
        stride = cols + 1
        end = start + rows * stride
        pos = end
        pad = b"#" * stride
        g = pad + data[start:end] + pad
        s = g.find(83)  # 'S'
        t = g.find(69)  # 'E'
        cells = rows * cols
        ans = None
        if cells >= 1600:
            density = (g.count(35) - 2 * stride) / cells
            if density >= 0.44:
                ans = solve_uni(g, stride, s, t)
            elif cells >= 2500 and density <= 0.15:
                sr, sc = divmod(s, stride)
                tr, tc = divmod(t, stride)
                manhattan = abs(sr - tr) + abs(sc - tc)
                if manhattan >= 20:
                    ans = solve_bi_limited(g, stride, s, t, 120)
                    if ans is None:
                        ans = solve_astar(g, stride, s, t, 350 + 3 * manhattan)
        if ans is None:
            ans = solve_bi(g, stride, s, t)
        answers.append(ans)
    return answers


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR", "/input")
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR", "/output")
    name = None
    try:
        for entry in os.listdir(in_dir):
            if entry.endswith(".in"):
                name = entry
                break
    except OSError:
        name = None
    if name is not None:
        with open(os.path.join(in_dir, name), "rb") as fh:
            data = fh.read()
        out = "\n".join(map(str, solve_batch(data))) + "\n"
        os.makedirs(out_dir, exist_ok=True)
        with open(os.path.join(out_dir, name[:-3] + ".out"), "w") as fh:
            fh.write(out)
    else:
        data = sys.stdin.buffer.read()
        if data.strip():
            sys.stdout.write("\n".join(map(str, solve_batch(data))) + "\n")


if __name__ == "__main__":
    main()
