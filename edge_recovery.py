"""Estimate a short inward correction from a clipped paper lane."""
import numpy as np


def left_path(rows, z):
    # The near right edge must continue into the fully visible section.
    if len(rows)<13 or any(not r for r in rows[:13]):
        return
    n = 11 if rows[11][-1]>rows[10][-1] and rows[12][-1]>rows[11][-1] else 13
    # At the inflection the far edge sweeps away. Use the near span
    # only if the two edges and guide are already visible together.
    turning = (all(rows[i][-1] < rows[i+1][-1] for i in range(7,11))
               and all(len(r) in (2,3) and .65<r[-1]-r[0]<.89 for r in rows[2:8])
               and sum(len(r)==3 for r in rows[2:8])>=3
               and min(r[-1] for r in rows[:8])>.05)
    if turning:
        n = 8
    right = np.array([r[-1] for r in rows[:n]])
    if not .05 < right[0] < .26 or max(abs(np.diff(right)))>.05:
        return
    if max(abs(np.polyval(np.polyfit(z[:n],right,2),z[:n])-right))>.018:
        return
    pairs = [i for i,r in enumerate(rows[:n]) if len(r) in (2,3) and .59<r[-1]-r[0]<.89]
    if len(pairs)<(6 if turning else 8) or pairs[0]>4 or max(np.diff(pairs))>2:
        return
    widths = [right[i]-rows[i][0] for i in pairs]
    width = np.median(widths)
    if max(abs(widths-width))>.065:
        return
    guide = [i for i in pairs if len(rows[i])==3 and abs(rows[i][1]-right[i]+width/2)<.10]
    if len(guide)<3 or guide[-1]-guide[0]<3:
        return
    if pairs[0]>=3 and not any(len(r)==2 and abs(r[-1]-r[0]-width/2)<.085
                              for r in rows[:pairs[0]]):
        return
    left = right-width
    left[pairs] = [rows[i][0] for i in pairs]
    mid = (left+right)/2
    if not -.38<mid[0]<-.11 or mid[-1]-mid[0]>.08:
        return
    return left,right,mid,z[:n]




def right_guide(rows,z):
    """Short right-turn target from a continuous left edge and separated dashes."""
    rows = rows[:13]
    if len(rows)<13 or any(len(r) not in (1,2,3) for r in rows):
        return
    # When the right border re-enters the view, require a separated
    # middle guide and exclude the outer stripe from guide tracking.
    if any(len(r)==3 and not .17<r[2]-r[1]<.55 for r in rows):
        return
    triples = [r for r in rows if len(r)==3]
    def guide_row(r):
        if len(r)==2 and any(abs(q[2]-r[1])<.10 and r[1]-q[1]>.17 for q in triples):
            return r[:1]
        return r[:2]
    rows = [guide_row(r) for r in rows]
    left = np.array([r[0] for r in rows])
    if not -.52<left[0]<-.24 or np.min(left[:4])>-.24:
        return
    max_shift = .56 if len(triples)>=3 else .48
    if not .2<left[8]-left[0]<max_shift or not np.all((np.diff(left)>-.01)&(np.diff(left)<.14)):
        return
    i = np.array([j for j,r in enumerate(rows) if len(r)==2])
    if len(i)<6 or i[0]>1 or i[-1]<8 or sum(np.diff(i)>1)<2:
        return
    guide = np.array([rows[j][-1] for j in i])
    if not .22<guide[0]<.58 or np.any(np.diff(guide)<-.03):
        return
    gap = guide-left[i]
    # Directly observed triples also bound the guide on the outside
    # as the turn opens and projected separation shrinks.
    min_gap = .42 if len(triples)>=4 and all(.17<r[2]-r[1]<.45 for r in triples) else .57
    if min(gap)<min_gap or max(gap)>1.1 or max(abs(np.diff(gap)))>.16:
        return
    return float(np.interp(5,i,guide)),float(z[5])
