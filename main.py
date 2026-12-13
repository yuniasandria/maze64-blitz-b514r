import os
import sys

# Translate maze bytes to a bit string: open cells -> '1', walls/pad -> '0'.
_TABLE = bytes.maketrans(b".SE#", b"1110")


def bitset_distance(rows, cols):
    """Bidirectional BFS with one big integer holding one bit per cell.

    Rows are joined with a '#' padding column so horizontal shifts can
    never wrap into the next row; the padding bits are 0 in `avail`,
    so any frontier bit shifted onto them is masked away.
    """
    joined = b"#".join(rows)
    total = len(joined)
    stride = cols + 1
    avail = int(joined.translate(_TABLE), 2)
    start = 1 << (total - 1 - joined.find(83))   # 'S'
    goal = 1 << (total - 1 - joined.find(69))    # 'E'
    fa, fb = start, goal
    va, vb = start, goal
    da = db = 0
    while fa and fb:
        if fa & fb:
            return da + db
        # Expand whichever frontier is smaller.
        if fa.bit_count() <= fb.bit_count():
            fa = ((fa << 1) | (fa >> 1) | (fa << stride) | (fa >> stride)) & avail & ~va
            da += 1
            if fa & fb:
                return da + db
            if fa & vb:
                return da + db - 1
            va |= fa
        else:
            fb = ((fb << 1) | (fb >> 1) | (fb << stride) | (fb >> stride)) & avail & ~vb
            db += 1
            if fb & fa:
                return da + db
            if fb & va:
                return da + db - 1
            vb |= fb
    return -1


def flat_distance(rows, cols):
    """Level BFS over a flat padded byte grid (corridor-heavy mazes)."""
    stride = cols + 1
    grid = b"#" * stride + b"#".join(rows) + b"#" * (stride + 1)
    start = grid.find(83)
    goal = grid.find(69)
    seen = bytearray(len(grid))
    seen[start] = 1
    queue = [start]
    append = queue.append
    head = 0
    dist = 0
    while head < len(queue):
        dist += 1
        level_end = len(queue)
        while head < level_end:
            pos = queue[head]
            head += 1
            nb = pos - 1
            if not seen[nb] and grid[nb] != 35:  # '#'
                if nb == goal:
                    return dist
                seen[nb] = 1
                append(nb)
            nb = pos + 1
            if not seen[nb] and grid[nb] != 35:
                if nb == goal:
                    return dist
                seen[nb] = 1
                append(nb)
            nb = pos - stride
            if not seen[nb] and grid[nb] != 35:
                if nb == goal:
                    return dist
                seen[nb] = 1
                append(nb)
            nb = pos + stride
            if not seen[nb] and grid[nb] != 35:
                if nb == goal:
                    return dist
                seen[nb] = 1
                append(nb)
    return -1


def solve(data):
    tokens = data.split()
    if not tokens:
        return b""
    t = int(tokens[0])
    idx = 1
    out = []
    for _ in range(t):
        r = int(tokens[idx])
        c = int(tokens[idx + 1])
        idx += 2
        rows = tokens[idx:idx + r]
        idx += r
        cells = r * c
        if cells > 400:
            walls = b"".join(rows).count(35)
            if walls * 100 > cells * 47:
                out.append(str(flat_distance(rows, c)))
                continue
        out.append(str(bitset_distance(rows, c)))
    return ("\n".join(out) + "\n").encode()


def main():
    data = None
    out_path = None
    try:
        names = os.listdir("/input")
    except OSError:
        names = []
    for name in names:
        if name.endswith(".in"):
            with open(os.path.join("/input", name), "rb") as fh:
                data = fh.read()
            out_path = os.path.join("/output", name[:-3] + ".out")
            break
    if data is None:
        data = sys.stdin.buffer.read()
    result = solve(data)
    if out_path is None:
        sys.stdout.buffer.write(result)
    else:
        os.makedirs("/output", exist_ok=True)
        with open(out_path, "wb") as fh:
            fh.write(result)


if __name__ == "__main__":
    main()
