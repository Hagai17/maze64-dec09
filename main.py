import os

# Translate grid bytes to '0'/'1' (wall/open) for int(..., 2) bitboard parsing,
# and to 0/1 bytes for the corridor walker.
TABLE = bytes.maketrans(b'#.\nSE', b'01011')
TABLE01 = bytes.maketrans(b'#.\nSE', b'\x00\x01\x00\x01\x01')
ZEROS = b'\x00' * 200


def masks(R, C, seg, si0=-1, ei0=-1):
    """Split the board into even/odd checkerboard colours.

    The padded row width W is odd, so a cell's flat index parity is its
    colour.  Even-index cells pack into one int (bit i//2), odd-index
    cells into another: each mask is half the board size.  Neighbours of
    an even cell at packed slot p are odd slots p, p-1, p+k, p-k-1
    (k=(W-1)//2), which gives a 3-shift expansion per BFS layer.
    """
    if si0 < 0:
        si0 = seg.find(b'S'); ei0 = seg.find(b'E')
    if C & 1:
        W = C + 2
        padded = seg.replace(b'\n', b'##')
        sr, sc = divmod(si0, C + 1); er, ec = divmod(ei0, C + 1)
        si = sr * W + sc; ei = er * W + ec
    else:
        W = C + 1
        padded = seg
        si = si0; ei = ei0
    t = padded.translate(TABLE)
    mA = int(t[::-2], 2); mB = int(t[-2::-2], 2)
    if (R * W - 1) & 1:
        return W, mB, mA, si, ei
    return W, mA, mB, si, ei


def bip_uni(W, even, odd, si, ei):
    if si < ei:
        si, ei = ei, si
    k = (W - 1) // 2; sc = si & 1; tc = ei & 1
    target = 1 << (ei // 2); f = 1 << (si // 2)
    t1 = target if tc != sc else 0
    t2 = target if tc == sc else 0
    d = 0
    if sc == 0:
        av_e = even ^ f; av_o = odd
        while True:
            g = (f | (f << k) | ((f | (f >> k)) >> 1)) & av_o
            if g & t1:
                return d + 1
            if not g:
                return -1
            av_o ^= g
            h = (g | (g >> k) | ((g | (g << k)) << 1)) & av_e
            if h & t2:
                return d + 2
            if not h:
                return -1
            av_e ^= h; f = h; d += 2
    else:
        av_o = odd ^ f; av_e = even
        while True:
            g = (f | (f >> k) | ((f | (f << k)) << 1)) & av_e
            if g & t1:
                return d + 1
            if not g:
                return -1
            av_e ^= g
            h = (g | (g << k) | ((g | (g >> k)) >> 1)) & av_o
            if h & t2:
                return d + 2
            if not h:
                return -1
            av_o ^= h; f = h; d += 2


def bip_bidir(W, even, odd, si, ei):
    k = (W - 1) // 2
    fa = 1 << (si // 2); fb = 1 << (ei // 2); ca = si & 1; cb = ei & 1
    ava_e = even ^ fa if ca == 0 else even
    ava_o = odd ^ fa if ca == 1 else odd
    avb_e = even ^ fb if cb == 0 else even
    avb_o = odd ^ fb if cb == 1 else odd
    da = db = 0
    while True:
        if ca == 0:
            fa = (fa | (fa << k) | ((fa | (fa >> k)) >> 1)) & ava_o; ca = 1
            if not fa:
                return -1
            if (fa & avb_o) != fa:
                return da + 1 + db
            ava_o ^= fa
        else:
            fa = (fa | (fa >> k) | ((fa | (fa << k)) << 1)) & ava_e; ca = 0
            if not fa:
                return -1
            if (fa & avb_e) != fa:
                return da + 1 + db
            ava_e ^= fa
        da += 1
        if cb == 0:
            fb = (fb | (fb << k) | ((fb | (fb >> k)) >> 1)) & avb_o; cb = 1
            if not fb:
                return -1
            if (fb & ava_o) != fb:
                return da + db + 1
            avb_o ^= fb
        else:
            fb = (fb | (fb >> k) | ((fb | (fb << k)) << 1)) & avb_e; cb = 0
            if not fb:
                return -1
            if (fb & ava_e) != fb:
                return da + db + 1
            avb_e ^= fb
        db += 1


def bip_probe(W, even, odd, si, ei, rounds=6):
    """Bidirectional probe for a few layers (kills pocket-unreachable
    mazes fast), then plain unidirectional BFS from the first side."""
    if si < ei:
        si, ei = ei, si
    k = (W - 1) // 2
    fa = 1 << (si // 2); fb = 1 << (ei // 2); ca = si & 1; cb = ei & 1
    ava_e = even ^ fa if ca == 0 else even
    ava_o = odd ^ fa if ca == 1 else odd
    avb_e = even ^ fb if cb == 0 else even
    avb_o = odd ^ fb if cb == 1 else odd
    da = db = 0
    for _ in range(rounds):
        if ca == 0:
            fa = (fa | (fa << k) | ((fa | (fa >> k)) >> 1)) & ava_o; ca = 1
            if not fa:
                return -1
            if (fa & avb_o) != fa:
                return da + 1 + db
            ava_o ^= fa
        else:
            fa = (fa | (fa >> k) | ((fa | (fa << k)) << 1)) & ava_e; ca = 0
            if not fa:
                return -1
            if (fa & avb_e) != fa:
                return da + 1 + db
            ava_e ^= fa
        da += 1
        if cb == 0:
            fb = (fb | (fb << k) | ((fb | (fb >> k)) >> 1)) & avb_o; cb = 1
            if not fb:
                return -1
            if (fb & ava_o) != fb:
                return da + db + 1
            avb_o ^= fb
        else:
            fb = (fb | (fb >> k) | ((fb | (fb << k)) << 1)) & avb_e; cb = 0
            if not fb:
                return -1
            if (fb & ava_e) != fb:
                return da + db + 1
            avb_e ^= fb
        db += 1
    target = 1 << (ei // 2); tc = ei & 1; f = fa; d = da
    t1 = target if tc != ca else 0
    t2 = target if tc == ca else 0
    if ca == 0:
        av_e, av_o = ava_e, ava_o
        while True:
            g = (f | (f << k) | ((f | (f >> k)) >> 1)) & av_o
            if g & t1:
                return d + 1
            if not g:
                return -1
            av_o ^= g
            h = (g | (g >> k) | ((g | (g << k)) << 1)) & av_e
            if h & t2:
                return d + 2
            if not h:
                return -1
            av_e ^= h; f = h; d += 2
    else:
        av_e, av_o = ava_e, ava_o
        while True:
            g = (f | (f >> k) | ((f | (f << k)) << 1)) & av_e
            if g & t1:
                return d + 1
            if not g:
                return -1
            av_e ^= g
            h = (g | (g << k) | ((g | (g >> k)) >> 1)) & av_o
            if h & t2:
                return d + 2
            if not h:
                return -1
            av_o ^= h; f = h; d += 2


def dfs_guided(R, C, seg, jump=False, si0=-1, ei0=-1):
    """Exact corridor walk for tree mazes (edges <= open-1, checked by
    the caller): guided DFS, branches pushed with their distance.
    With jump=True, long straight runs with no side branches are
    crossed in one bytes.find scan."""
    W = C + 1
    grid = bytearray(b'\x00' * W + seg.translate(TABLE01) + b'\x00' * W)
    if si0 < 0:
        si0 = seg.find(b'S'); ei0 = seg.find(b'E')
    pos = si0 + W; ei = ei0 + W
    sr, sc = divmod(pos, W); er, ec = divmod(ei, W)
    vo = W if er >= sr else -W; ho = 1 if ec >= sc else -1
    if abs(er - sr) >= abs(ec - sc):
        o1, o2, o3, o4 = vo, ho, -ho, -vo
    else:
        o1, o2, o3, o4 = ho, vo, -vo, -ho
    dist = 0; stack = []; ap = stack.append; pop = stack.pop
    fail_r = 0; fail_l = 1 << 30
    while True:
        if pos == ei:
            return dist
        grid[pos] = 0; nxt = -1
        y = pos + o1
        if grid[y]:
            nxt = y
        y = pos + o2
        if grid[y]:
            if nxt < 0:
                nxt = y
            else:
                ap((y, dist + 1))
        y = pos + o3
        if grid[y]:
            if nxt < 0:
                nxt = y
            else:
                ap((y, dist + 1))
        y = pos + o4
        if grid[y]:
            if nxt < 0:
                nxt = y
            else:
                ap((y, dist + 1))
        if nxt < 0:
            if stack:
                pos, dist = pop()
                continue
            return -1
        if jump:
            if nxt == pos + 1 and pos >= fail_r and grid[pos + 11]:
                end = grid.find(0, pos + 1)
                if (end - pos > 12 and not (pos < ei < end)
                        and grid.find(1, pos + 1 - W, end - 1 - W) < 0
                        and grid.find(1, pos + 1 + W, end - 1 + W) < 0):
                    grid[pos + 1:end] = ZEROS[:end - pos - 1]
                    dist += end - 1 - pos; pos = end - 1
                    continue
                fail_r = end
            elif nxt == pos - 1 and pos <= fail_l and grid[pos - 11]:
                start = grid.rfind(0, 0, pos - 1) + 1
                if (pos - start > 12 and not (start < ei < pos)
                        and grid.find(1, start + 1 - W, pos - W) < 0
                        and grid.find(1, start + 1 + W, pos + W) < 0):
                    grid[start:pos] = ZEROS[:pos - start]
                    dist += pos - start; pos = start
                    continue
                fail_l = start
        pos = nxt; dist += 1


def degree(seg, C, p):
    # Open iff byte > 35 ('#' is 35, '\n' is 10; '.', 'S', 'E' are above).
    n = len(seg); W = C + 1; d = 0
    if p > 0 and seg[p - 1] > 35:
        d += 1
    if p + 1 < n and seg[p + 1] > 35:
        d += 1
    if p >= W and seg[p - W] > 35:
        d += 1
    if p + W < n and seg[p + W] > 35:
        d += 1
    return d


def solve(R, C, seg):
    cells = R * C
    si0 = ei0 = -1
    if cells >= 2500:
        # Find S/E once here; masks()/dfs_guided() reuse the positions
        # instead of rescanning the whole segment each.
        si0 = seg.find(b'S'); ei0 = seg.find(b'E')
        if degree(seg, C, si0) == 0 or degree(seg, C, ei0) == 0:
            return -1
    W, even, odd, si, ei = masks(R, C, seg, si0, ei0)
    open_c = even.bit_count() + odd.bit_count()
    if cells >= 2500 and open_c * 25 <= cells * 14:  # wall density >= 0.44
        k = (W - 1) // 2
        # Forest test, accumulated with early exit: every term is
        # non-negative, so once the partial sum passes open_c - 1 the
        # remaining AND/bit_count pairs cannot change the verdict.
        limit = open_c - 1
        edges = (even & odd).bit_count() + (even & (odd << 1)).bit_count()
        if edges <= limit:
            edges += (even & (odd >> k)).bit_count()
            if edges <= limit:
                edges += (even & (odd << (k + 1))).bit_count()
        if edges <= limit:  # forest: corridor walk is exact
            return dfs_guided(R, C, seg, jump=seg.find(b'.' * 24) >= 0,
                              si0=si0, ei0=ei0)
        return bip_bidir(W, even, odd, si, ei)
    if open_c * 25 <= cells * 18 and (cells <= 4000 or open_c * 50 <= cells * 31):
        return bip_bidir(W, even, odd, si, ei)
    if cells >= 4000:
        return bip_probe(W, even, odd, si, ei)
    return bip_uni(W, even, odd, si, ei)


def main():
    name = os.listdir('/input')[0]
    with open('/input/' + name, 'rb', buffering=65536) as fh:
        data = fh.read()
    nl = data.find(b'\n')
    total = int(data[:nl]); pos = nl + 1
    ans = []; ap = ans.append; find = data.find
    for _ in range(total):
        nl = find(b'\n', pos); sp = find(b' ', pos)
        R = int(data[pos:sp]); C = int(data[sp + 1:nl]); pos = nl + 1
        seg = data[pos:pos + R * (C + 1)]; pos += R * (C + 1)
        ap(solve(R, C, seg))
    stem = name.rsplit('.', 1)[0] if '.' in name else name
    with open('/output/' + stem + '.out', 'wb', buffering=65536) as fh:
        fh.write(('\n'.join(map(str, ans)) + '\n').encode())


if __name__ == '__main__':
    main()
