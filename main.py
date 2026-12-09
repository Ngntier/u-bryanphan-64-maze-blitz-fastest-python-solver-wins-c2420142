import os

# Map each cell byte to a binary digit: open cells become 1, walls 0.
_TAB = bytes.maketrans(b".SE#", b"1110")


def _cell_solve(rows, r, c):
    # Plain level-by-level BFS on a padded flat grid. Wins when the
    # frontier stays tiny for thousands of layers (long corridors),
    # where bigint ops sized to the whole maze would dominate.
    w = c + 2
    wall_row = b"#" * w
    parts = [wall_row]
    start = goal = -1
    for i, row in enumerate(rows):
        parts.append(b"#" + row + b"#")
        if start < 0:
            s = row.find(b"S")
            if s >= 0:
                start = (i + 1) * w + 1 + s
        if goal < 0:
            e = row.find(b"E")
            if e >= 0:
                goal = (i + 1) * w + 1 + e
    parts.append(wall_row)
    grid = bytearray(b"".join(parts))
    grid[start] = 35  # visited cells become walls
    queue = [start]
    push = queue.append
    head = 0
    dist = 0
    while head < len(queue):
        level_end = len(queue)
        while head < level_end:
            pos = queue[head]
            head += 1
            if pos == goal:
                return dist
            nb = pos - w
            if grid[nb] != 35:
                grid[nb] = 35
                push(nb)
            nb = pos + w
            if grid[nb] != 35:
                grid[nb] = 35
                push(nb)
            nb = pos - 1
            if grid[nb] != 35:
                grid[nb] = 35
                push(nb)
            nb = pos + 1
            if grid[nb] != 35:
                grid[nb] = 35
                push(nb)
        dist += 1
    return -1


def solve(data):
    lines = data.split(b"\n")
    t = int(lines[0])
    idx = 1
    out = []
    tab = _TAB
    for _ in range(t):
        head = lines[idx].split()
        idx += 1
        r = int(head[0])
        c = int(head[1])
        w = c + 1  # one padding bit per row stops left/right wrap
        rows = lines[idx:idx + r]
        open_mask = 0
        start = 0
        goal = 0
        for row_i in range(r):
            row = lines[idx]
            idx += 1
            # Leftmost cell is the highest bit of the row's segment.
            open_mask |= int(row.translate(tab), 2) << (row_i * w)
            if not start:
                s = row.find(b"S")
                if s >= 0:
                    start = 1 << (row_i * w + (c - 1 - s))
            if not goal:
                e = row.find(b"E")
                if e >= 0:
                    goal = 1 << (row_i * w + (c - 1 - e))
        # Bit-parallel BFS from both ends: each whole frontier expands in a
        # few bigint ops. Alternating layers keeps the meeting distance
        # exact, and a boxed-in S or E makes its frontier die at once.
        seen_a = start
        front_a = start
        free_a = open_mask ^ start
        dist_a = 0
        seen_b = goal
        front_b = goal
        free_b = open_mask ^ goal
        dist_b = 0
        answer = -1
        while front_a and front_b:
            front_a = (
                (front_a << 1) | (front_a >> 1) | (front_a << w) | (front_a >> w)
            ) & free_a
            dist_a += 1
            if front_a & seen_b:
                answer = dist_a + dist_b
                break
            seen_a |= front_a
            free_a ^= front_a
            if not front_a:
                break
            front_b = (
                (front_b << 1) | (front_b >> 1) | (front_b << w) | (front_b >> w)
            ) & free_b
            dist_b += 1
            if front_b & seen_a:
                answer = dist_a + dist_b
                break
            seen_b |= front_b
            free_b ^= front_b
            if (
                dist_a == 41
                and r * c >= 1024
                and front_a
                and front_b
                and front_a.bit_count() <= 6
                and front_b.bit_count() <= 6
            ):
                # Corridor maze: per-cell BFS beats whole-maze bigint ops.
                answer = _cell_solve(rows, r, c)
                break
        out.append(str(answer))
    return "\n".join(out) + "\n"


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR", "/input")
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR", "/output")
    name = os.listdir(in_dir)[0]
    with open(os.path.join(in_dir, name), "rb") as fh:
        data = fh.read()
    result = solve(data)
    out_name = name[:-3] + ".out" if name.endswith(".in") else name + ".out"
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, out_name), "w") as fh:
        fh.write(result)


if __name__ == "__main__":
    main()
