import os

# Byte -> '0'/'1' table for the monotone DP: open cells (. S E) become
# '1', everything else (walls included) becomes '0'.
_TO_BITS = bytearray(b"0" * 256)
for _c in b".SE":
    _TO_BITS[_c] = 49  # ord('1')
_TO_BITS = bytes(_TO_BITS)


def walk(state, w, pa, pb, depth_a, depth_b):
    """Advance two single-cell frontiers through forced corridors.

    Each step is an ordinary one-cell BFS level, so the meeting total
    depth_a + depth_b + 1 stays exact. Returns an int answer, or
    (front_a, front_b, depth_a, depth_b) once a frontier branches.
    Sides alternate in chunks so a dead end on one side is found
    without walking the whole of the other.
    """
    while True:
        for _ in range(128):
            found = -1
            branch = False
            nb = pa - 1
            cell = state[nb]
            if cell == 46:
                found = nb
            elif cell == 2:
                return depth_a + depth_b + 1
            nb = pa + 1
            cell = state[nb]
            if cell == 46:
                if found < 0:
                    found = nb
                else:
                    branch = True
            elif cell == 2:
                return depth_a + depth_b + 1
            nb = pa - w
            cell = state[nb]
            if cell == 46:
                if found < 0:
                    found = nb
                else:
                    branch = True
            elif cell == 2:
                return depth_a + depth_b + 1
            nb = pa + w
            cell = state[nb]
            if cell == 46:
                if found < 0:
                    found = nb
                else:
                    branch = True
            elif cell == 2:
                return depth_a + depth_b + 1
            depth_a += 1
            if found < 0:
                return -1
            if branch:
                front = []
                for nb in (pa - 1, pa + 1, pa - w, pa + w):
                    if state[nb] == 46:
                        state[nb] = 1
                        front.append(nb)
                return front, [pb], depth_a, depth_b
            state[found] = 1
            pa = found
        for _ in range(128):
            found = -1
            branch = False
            nb = pb - 1
            cell = state[nb]
            if cell == 46:
                found = nb
            elif cell == 1:
                return depth_a + depth_b + 1
            nb = pb + 1
            cell = state[nb]
            if cell == 46:
                if found < 0:
                    found = nb
                else:
                    branch = True
            elif cell == 1:
                return depth_a + depth_b + 1
            nb = pb - w
            cell = state[nb]
            if cell == 46:
                if found < 0:
                    found = nb
                else:
                    branch = True
            elif cell == 1:
                return depth_a + depth_b + 1
            nb = pb + w
            cell = state[nb]
            if cell == 46:
                if found < 0:
                    found = nb
                else:
                    branch = True
            elif cell == 1:
                return depth_a + depth_b + 1
            depth_b += 1
            if found < 0:
                return -1
            if branch:
                front = []
                for nb in (pb - 1, pb + 1, pb - w, pb + w):
                    if state[nb] == 46:
                        state[nb] = 2
                        front.append(nb)
                return [pa], front, depth_a, depth_b
            state[found] = 2
            pb = found


def solve(chunk):
    nl = chunk.find(b"\n")
    width = (nl if nl >= 0 else len(chunk)) + 1
    s_pos = chunk.find(b"S")
    e_pos = chunk.find(b"E")
    sr, sc = divmod(s_pos, width)
    er, ec = divmod(e_pos, width)
    manhattan = abs(sr - er) + abs(sc - ec)
    walls = chunk.count(b"#")
    if walls == 0:
        return manhattan

    if walls * 3 <= len(chunk) and manhattan > 20:
        # Row-bitset monotone DP: is there a path whose every step moves
        # towards E (row step towards er, column step towards ec)? If so
        # its length is the Manhattan distance, which no path can beat.
        # Each row between sr and er contributes the column segment
        # between sc and ec as a bitset where bit j is the j-th column in
        # progress order (j=0 at sc, j=span-1 at ec): int(seg, 2) puts
        # the last character in bit 0, so the segment is reversed when
        # ec >= sc; when ec < sc the lo..hi slice already runs from ec
        # back to sc, which is exactly the order int() needs. A cell is
        # reachable if the same column was reachable on the previous row
        # (seeded with bit 0, the S column, on the first row), then
        # reachability floods in the +j direction along open cells.
        # The flood is a doubling closure: after the 1-step, mm marks
        # destinations whose intervening cells are all open, so a jump
        # of `step` can never cross a wall; mm doubles its certified
        # run each round. The DP only reads chunk, so on failure the
        # BFS below starts from a clean grid.
        lo = sc if sc < ec else ec
        span = abs(ec - sc) + 1
        to_bits = _TO_BITS
        base = sr * width + lo
        row_step = width if er >= sr else -width
        reach = 1
        for _ in range(abs(er - sr) + 1):
            seg = chunk[base:base + span].translate(to_bits)
            if ec >= sc:
                seg = seg[::-1]
            open_bits = int(seg, 2)
            x = open_bits & reach
            if not x:
                break
            if x != open_bits:
                x |= (x << 1) & open_bits
                mm = open_bits & (open_bits << 1)
                step = 2
                while step < span:
                    x |= (x << step) & mm
                    mm &= mm << step
                    step <<= 1
            reach = x
            base += row_step
        else:
            if (reach >> (span - 1)) & 1:
                return manhattan

    # Padded grid: a wall row above and below; the newline at each row end
    # is itself a wall cell, so +-1 / +-width moves can never wrap.
    pad = b"#" * width
    state = bytearray(pad)
    state += chunk
    state += b"\n"
    state += pad
    start = s_pos + width
    goal = e_pos + width
    state[start] = 1
    state[goal] = 2
    w = width

    # Bidirectional BFS, expanding the smaller frontier one level at a
    # time. No per-cell distance array is needed: before an expansion to
    # depth nd against an opposing depth od, every S-E path has length
    # at least nd + od (otherwise the previous expansion would already
    # have met the other side), so the first meeting edge gives exactly
    # nd + od.
    front_a = [start]
    front_b = [goal]
    depth_a = 0
    depth_b = 0

    while front_a and front_b:
        if len(front_a) == 1 and len(front_b) == 1:
            result = walk(state, w, front_a[0], front_b[0], depth_a, depth_b)
            if type(result) is int:
                return result
            front_a, front_b, depth_a, depth_b = result
            continue
        if len(front_a) <= len(front_b):
            depth_a += 1
            total = depth_a + depth_b
            nxt = []
            append = nxt.append
            for pos in front_a:
                nb = pos - 1
                cell = state[nb]
                if cell == 46:
                    state[nb] = 1
                    append(nb)
                elif cell == 2:
                    return total
                nb = pos + 1
                cell = state[nb]
                if cell == 46:
                    state[nb] = 1
                    append(nb)
                elif cell == 2:
                    return total
                nb = pos - w
                cell = state[nb]
                if cell == 46:
                    state[nb] = 1
                    append(nb)
                elif cell == 2:
                    return total
                nb = pos + w
                cell = state[nb]
                if cell == 46:
                    state[nb] = 1
                    append(nb)
                elif cell == 2:
                    return total
            front_a = nxt
        else:
            depth_b += 1
            total = depth_a + depth_b
            nxt = []
            append = nxt.append
            for pos in front_b:
                nb = pos - 1
                cell = state[nb]
                if cell == 46:
                    state[nb] = 2
                    append(nb)
                elif cell == 1:
                    return total
                nb = pos + 1
                cell = state[nb]
                if cell == 46:
                    state[nb] = 2
                    append(nb)
                elif cell == 1:
                    return total
                nb = pos - w
                cell = state[nb]
                if cell == 46:
                    state[nb] = 2
                    append(nb)
                elif cell == 1:
                    return total
                nb = pos + w
                cell = state[nb]
                if cell == 46:
                    state[nb] = 2
                    append(nb)
                elif cell == 1:
                    return total
            front_b = nxt
    return -1


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR") or "/input"
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR") or "/output"
    name = os.listdir(in_dir)[0]
    with open(os.path.join(in_dir, name), "rb") as f:
        data = f.read()
    answers = [str(solve(chunk)) for chunk in data.rstrip(b"\n").split(b"\n\n")]
    out_name = name[:-3] + ".out" if name.endswith(".in") else name + ".out"
    with open(os.path.join(out_dir, out_name), "w") as f:
        f.write("\n".join(answers))
        f.write("\n")


main()
