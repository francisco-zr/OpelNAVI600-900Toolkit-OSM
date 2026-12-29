import os as _os, sys as _sys; _sys.path.insert(0, _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), '..')); import navpaths  # noqa
from l1_expand import expand_dir
def compare(mine, seq, canon):
    """radio elements (detail links, level-1 links expanded) must appear in order in my path; extra links of
    mine are allowed only inside level-1 stretches (gaps of the member lists)."""
    exp = []
    for k, r, lv in seq:
        if lv == 1: exp += [(canon(kk), None, 1) for kk, dr in expand_dir(k, r)]
        else: exp.append((canon(k), int(r), 0))
    j = 0; in_l1 = False
    for k, r, lv in exp:
        q = j
        while q < len(mine) and mine[q][0] != k: q += 1
        if q == len(mine): return False, f'radio link {k} not found after my index {j}'
        if q > j and not (lv == 1 or in_l1): return False, f'extra links of mine {mine[j:q]} before {k}'
        if lv == 0 and mine[q][1] != r: return False, f'direction differs on {k}'
        j = q + 1; in_l1 = lv == 1
    return j == len(mine), f'tail {mine[j:]}'
