#!/usr/bin/env python3
"""Generates assets/jbeam/b150.jbeam (the Bramford B-150 node-beam body).
Run:  python3 tools/gen_b150.py > assets/jbeam/b150.jbeam
v5 (2000 Hz): the engine, gearbox, fuel tank and radiator are now real 3D blocks (8/8/8/4 nodes) with skin triangles, so they collide with the body and
with each other, and a driveshaft links gearbox and rear axle. Coordinates: +x = left, +y up, +z forward, origin = mesh origin of webng_truck.glb. Ground y=-0.785."""
import json, math, itertools, sys

VARS_DEFAULT = dict(lift=0, track=0, ballast=0, attDef=14000, attStr=22000, cage=0, kF=52000, kR=60000, cF=3300, cR=3200, preF=5200, preR=3500, tr=.385, arbF=1500, arbR=900)
nodes = {}
order = []
beams = []
tris = []
seen = set()

def N(name, x, y, z, g, m, col=1):
    assert name not in nodes, name
    nodes[name] = dict(x=x, y=y, z=z, g=g, m=m, col=col); order.append(name)

def num(v):
    if isinstance(v, str):
        s = v
        for k, d in VARS_DEFAULT.items(): s = s.replace('$' + k, str(d))
        return eval(s)
    return v
def P(n): d = nodes[n]; return (num(d['x']), num(d['y']), num(d['z']))
def dist(a, b): return math.dist(P(a), P(b))

PRE = dict(
    frame=(1.2e6, 350, 110e3, 520e3), frontrail=(1.0e6, 300, 80e3, 330e3),
    cab=(8e5, 250, 75e3, 260e3), cage=(1.2e6, 300, 90e3, 320e3),
    panel=(3e5, 80, 14e3, 50e3), attach=(3e5, 90, '$attDef', '$attStr'),
    mount=(5e5, 160, 70e3, 190e3), rigid=(2e6, 220, 140e3, 450e3), arm=(1.4e6, 200, 50e3, 110e3), tower=(9e5, 250, 110e3, 280e3),
    hanger=(2e5, 60, 3e3, 7e3), pipe=(3e5, 80, 5e3, 14e3), tie=(1.0e6, 200, 26e3, 60e3), bump=(4e5, 120, 20e3, 70e3))

def B(a, b, pre, g=None):
    if a == b: return
    key = (min(a, b), max(a, b))
    if key in seen: return
    seen.add(key); beams.append((a, b, pre, g or nodes[a]['g']))
def pairs(names, pre, g=None):
    for a, b in itertools.combinations(names, 2): B(a, b, pre, g)
def knn(n, cands, k, pre, g=None):
    c = sorted([x for x in cands if x != n], key=lambda x: dist(n, x))[:k]
    for x in c: B(n, x, pre, g)
def T(a, b, c, g): tris.append((a, b, c, g))
def Q(a, b, c, d, g): T(a, b, c, g); T(a, c, d, g)

def block(prefix, X, Y, Z, g, mass, pre):
    """an 8-node box (corner index = ix + 2*iy + 4*iz + 1), all pairs braced, skin triangles on the six faces"""
    nm = lambda ix, iy, iz: f'{prefix}{ix + 2 * iy + 4 * iz + 1}'
    for iz in (0, 1):
        for iy in (0, 1):
            for ix in (0, 1): N(nm(ix, iy, iz), X[ix], Y[iy], Z[iz], g, mass)
    allc = [nm(ix, iy, iz) for iz in (0, 1) for iy in (0, 1) for ix in (0, 1)]
    pairs(allc, pre, g)
    for s in (0, 1):
        Q(nm(s, 0, 0), nm(s, 1, 0), nm(s, 1, 1), nm(s, 0, 1), g)
        Q(nm(0, s, 0), nm(1, s, 0), nm(1, s, 1), nm(0, s, 1), g)
        Q(nm(0, 0, s), nm(1, 0, s), nm(1, 1, s), nm(0, 1, s), g)
    return nm, allc

S = {'L': 1, 'R': -1}
LIFT, TRK = '-$lift', '+$track'
def sx(s, v):
    return f"{s*v}+{s}*$track" if s > 0 else f"{s*v}-$track"

FZ = [2.2, 1.608, .85, .1, -.7, -1.608, -2.62]
for i, z in enumerate(FZ):
    for sn, s in S.items():
        N(f'f{i}{sn}b', s * .5, -.46, z, 'frame', '9+$ballast'); N(f'f{i}{sn}t', s * .5, -.26, z, 'frame', 9)
fr = lambda i: [f'f{i}{s}{l}' for s in 'LR' for l in 'bt']
for i in range(len(FZ) - 1): pairs(fr(i) + fr(i + 1), 'frontrail' if i == 0 else 'frame', 'frame')
fall = [n for i in range(len(FZ)) for n in fr(i)]
ftop = [n for n in fall if n.endswith('t')]; fbot = [n for n in fall if n.endswith('b')]
for i in range(len(FZ) - 1):
    for a, b, c, d in [(f'f{i}Lb', f'f{i}Rb', f'f{i+1}Rb', f'f{i+1}Lb')]: Q(a, b, c, d, 'frame')

for sn, s in S.items():
    zf = 1.608
    N(f'lmf{sn}', s * .5, '-.46' + LIFT, 1.95, 'sus', 6); N(f'lmr{sn}', s * .5, '-.46' + LIFT, 1.25, 'sus', 6)
    N(f'umf{sn}', s * .50, '-.08' + LIFT, 1.85, 'sus', 5); N(f'umr{sn}', s * .50, '-.08' + LIFT, 1.35, 'sus', 5); N(f'st{sn}', s * .60, .12, 1.62, 'sus', 5); N(f'rk{sn}', s * .39, -.42, 1.65, 'sus', 14)
    g = 'wF' + sn
    N(f'hi{sn}', sx(s, .62), '-.40' + LIFT, zf, g, 11, 0); N(f'ho{sn}', sx(s, .92), '-.40' + LIFT, zf, g, 13, 0)
    N(f'kt{sn}', sx(s, .775), '-.12' + LIFT, 1.62, g, 5, 0); N(f'kb{sn}', sx(s, .77), '-.50' + LIFT, 1.60, g, 6, 0); N(f'ka{sn}', sx(s, .66), '-.46' + LIFT, 1.46, g, 8, 0)
    sus = [f'lmf{sn}', f'lmr{sn}', f'umf{sn}', f'umr{sn}', f'st{sn}', f'rk{sn}']
    for n in sus:
        if n != f'rk{sn}': knn(n, ftop + fbot, 4, 'tower', 'sus')
    for n in (f'umf{sn}', f'umr{sn}', f'st{sn}'): knn(n, [x for x in ftop + fbot if x[2] != sn], 3, 'tower', 'sus')
    for n in (f'lmf{sn}', f'lmr{sn}'): knn(n, [x for x in fbot if x[2] != sn], 2, 'tower', 'sus')
    knn(f'rk{sn}', ftop + fbot + [f'lmf{sn}', f'lmr{sn}'], 6, 'rigid', 'sus')
    pairs([f'umf{sn}', f'umr{sn}', f'st{sn}'], 'tower', 'sus'); pairs([f'lmf{sn}', f'lmr{sn}', f'rk{sn}'], 'tower', 'sus')
    N(f'kf{sn}', sx(s, .77), '-.40' + LIFT, zf + .20, g, 3.5, 0)
    pairs([f'hi{sn}', f'ho{sn}', f'kt{sn}', f'kb{sn}', f'ka{sn}', f'kf{sn}'], 'rigid', g)
    B(f'kb{sn}', f'lmf{sn}', 'arm', g); B(f'kb{sn}', f'lmr{sn}', 'arm', g); B(f'kt{sn}', f'umf{sn}', 'arm', g); B(f'kt{sn}', f'umr{sn}', 'arm', g)
    beams.append((f'kb{sn}', f'st{sn}', 'shockF', g)); beams.append((f'ka{sn}', f'rk{sn}', 'hydro' + sn, 'steer'))
    seen.add((min(f'kb{sn}', f'st{sn}'), max(f'kb{sn}', f'st{sn}'))); seen.add((min(f'ka{sn}', f'rk{sn}'), max(f'ka{sn}', f'rk{sn}')))
    N(f'rkf{sn}', s * .50, -.36, 1.50, 'sus', 14)
    knn(f'rkf{sn}', ftop + fbot + [f'lmf{sn}', f'umf{sn}'], 6, 'rigid', 'sus'); B(f'rkf{sn}', f'rk{sn}', 'rigid', 'sus')
    beams.append((f'kf{sn}', f'rkf{sn}', 'hydro' + sn + 'B', 'steer'))

zr = -1.608
for sn, s in S.items():
    g = 'wR' + sn
    N(f'h{sn}', sx(s, .92), '-.40' + LIFT, zr, g, 17, 0); N(f'hi{sn}r', sx(s, .62), '-.40' + LIFT, zr, g, 11, 0)
    N(f'rst{sn}', s * .56, .10, -1.45, 'sus', 5)
N('dc', 0, '-.40' + LIFT, zr, 'diff', 42, 0); N('dt', 0, '-.14' + LIFT, zr, 'diff', 9, 0)
N('dn', 0, '-.40' + LIFT, zr + .32, 'diff', 8, 0)
for sn, s_ in S.items(): N(f'bk{sn}', sx(s_, .77), '-.62' + LIFT, zr + .12, 'wR' + sn, 5, 0)
ax = ['hL', 'hiLr', 'hR', 'hiRr', 'dc', 'dt', 'dn', 'bkL', 'bkR']; pairs(ax, 'rigid', 'diff')
for sn, s in S.items():
    knn(f'rst{sn}', ftop, 3, 'tower', 'sus'); knn(f'rst{sn}', [x for x in ftop + fbot if x[2] != sn], 3, 'tower', 'sus')
    beams.append((f'hi{sn}r', f'rst{sn}', 'shockR', 'wR' + sn)); seen.add((min(f'hi{sn}r', f'rst{sn}'), max(f'hi{sn}r', f'rst{sn}')))
    B(f'hi{sn}r', f'f4{sn}b', 'arm', 'wR' + sn); B('dt', f'f4{sn}t', 'arm', 'diff')
B('hL', 'f5Rb', 'arm', 'wRL'); B('hR', 'f5Lb', 'arm', 'wRR'); B('dc', 'f5Lt', 'arm', 'diff'); B('dc', 'f5Rt', 'arm', 'diff')
pairs(['rstL', 'rstR'], 'tower', 'sus'); B('rkL', 'rkR', 'rigid', 'sus')

CZ = [.62, .05, -.40]
for i, z in enumerate(CZ):
    for sn, s in S.items():
        N(f'cs{i}{sn}', s * .90, -.10, z, 'cab', 8); N(f'cb{i}{sn}', s * .90, .50, z, 'cab', 7); N(f'cr{i}{sn}', s * .80, 1.03, z, 'cab', 6)
cab = lambda i: [f'c{l}{i}{s}' for s in 'LR' for l in 'sbr']
for i in range(2):
    for lv in range(2):
        grp = [f'c{l}{i+j}{s}' for j in (0, 1) for s in 'LR' for l in ('sbr'[lv], 'sbr'[lv + 1])]
        pairs(grp, 'cab', 'cab')
for i, z in enumerate(CZ):
    for sn, s_ in S.items(): N(f'cl{i}{sn}', s_ * .55, -.12, z, 'cab', 6)
for i in range(3):
    pairs([f'cl{i}L', f'cl{i}R'] + [f'{l}{i}{s_}' for s_ in 'LR' for l in ('cs', 'cb')] , 'cab', 'cab')
    for s_ in 'LR': pairs([f'cl{i}{s_}', f'cs{i}{s_}', f'cb{i}{s_}'], 'cab', 'cab')
for i in range(2):
    pairs([f'cl{i}L', f'cl{i}R', f'cl{i+1}L', f'cl{i+1}R'], 'cab', 'cab'); Q(f'cl{i}L', f'cl{i}R', f'cl{i+1}R', f'cl{i+1}L', 'cab')
for i in range(3):
    for s_ in 'LR': knn(f'cl{i}{s_}', ftop, 3, 'mount', 'cab')
call = [n for i in range(3) for n in cab(i)]
for n in [x for x in call if x.startswith('cs')]: knn(n, ftop, 3, 'mount', 'cab')
pairs(cab(0) + cab(2), 'cab', 'cab')
for i in range(3):
    for s in 'LR':
        for j in range(3):
            if j != i: B(f'cr{i}{s}', f'cb{j}{"R" if s=="L" else "L"}', 'cage')
CAGE = [(a, b) for (a, b, p, g) in beams if p == 'cage']
beams[:] = [x for x in beams if x[2] != 'cage']
for a, b in CAGE: beams.append((a, b, 'cageif', 'cab'))
for i in range(2):
    for s in 'LR':
        Q(f'cs{i}{s}', f'cs{i+1}{s}', f'cb{i+1}{s}', f'cb{i}{s}', 'cab'); Q(f'cb{i}{s}', f'cb{i+1}{s}', f'cr{i+1}{s}', f'cr{i}{s}', 'cab')
    Q(f'cr{i}L', f'cr{i}R', f'cr{i+1}R', f'cr{i+1}L', 'cab')
for i in (0, 2):
    Q(f'cs{i}L', f'cs{i}R', f'cb{i}R', f'cb{i}L', 'cab'); Q(f'cb{i}L', f'cb{i}R', f'cr{i}R', f'cr{i}L', 'cab')
for sn, s in S.items():
    g = 'door' + sn
    N(f'dda{sn}', s * .95, .05, .45, g, 4); N(f'ddb{sn}', s * .95, .05, -.25, g, 4); N(f'ddc{sn}', s * .95, .48, .45, g, 3.5); N(f'ddd{sn}', s * .95, .48, -.25, g, 3.5); N(f'dde{sn}', s * .84, .28, .1, g, 3)
    dn = [f'dd{c}{sn}' for c in 'abcde']; pairs(dn, 'panel', g)
    cands = [f'cs{i}{sn}' for i in range(3)] + [f'cb{i}{sn}' for i in range(3)]
    for n in (dn[0], dn[2], dn[1]): knn(n, cands, 3, 'attach', g)
    Q(dn[0], dn[1], dn[3], dn[2], g)

HZ = [.80, 1.5, 2.15]; HY = [.62, .60, .55]
for i, z in enumerate(HZ):
    for j, x in enumerate([.6, 0, -.6]): N(f'ho{i}{j}', x, HY[i], z, 'hood', 2.5)
for i in range(2):
    for j in range(2): pairs([f'ho{i}{j}', f'ho{i}{j+1}', f'ho{i+1}{j}', f'ho{i+1}{j+1}'], 'panel', 'hood'); Q(f'ho{i}{j}', f'ho{i}{j+1}', f'ho{i+1}{j+1}', f'ho{i+1}{j}', 'hood')
for sn, s in S.items():
    g = 'fender' + sn
    for k, (x, y, z) in enumerate([(.88, .20, 2.15), (.88, .48, 2.05), (.88, .52, 1.5), (.88, .52, .9), (.88, .20, 1.0)], 1): N(f'fd{sn}{k}', s * x, y, z, g, 2.6)
    fn = [f'fd{sn}{k}' for k in range(1, 6)]; pairs(fn, 'panel', g)
    T(fn[0], fn[1], fn[4], g); T(fn[1], fn[2], fn[4], g); T(fn[2], fn[3], fn[4], g)
for i, z in enumerate([2.35]):
    for j, x in enumerate([.6, 0, -.6]):
        for k, y in enumerate([.05, .42]): N(f'gr{j}{k}', x, y, z, 'grille', 3)
for j in range(2): pairs([f'gr{j}0', f'gr{j}1', f'gr{j+1}0', f'gr{j+1}1'], 'panel', 'grille'); Q(f'gr{j}0', f'gr{j+1}0', f'gr{j+1}1', f'gr{j}1', 'grille')
for j, x in enumerate([.82, 0, -.82]): N(f'fb{j}', x, -.10 if j != 1 else -.08, 2.45 if j != 1 else 2.48, 'fbump', 8)
pairs(['fb0', 'fb1', 'fb2'], 'panel', 'fbump'); T('fb0', 'fb1', 'fb2', 'fbump')
for j, x in enumerate([.82, 0, -.82]): N(f'rb{j}', x, -.22, -2.80, 'rbump', 7)
pairs(['rb0', 'rb1', 'rb2'], 'panel', 'rbump'); T('rb0', 'rb1', 'rb2', 'rbump')

BZ = [-.55, -1.3, -2.05, -2.7]
for i, z in enumerate(BZ):
    for j, x in enumerate([.8, 0, -.8]): N(f'bf{i}{j}', x, -.12, z, 'bed', 8)
for i in range(3):
    for j in range(2): pairs([f'bf{i}{j}', f'bf{i}{j+1}', f'bf{i+1}{j}', f'bf{i+1}{j+1}'], 'cab', 'bed'); Q(f'bf{i}{j}', f'bf{i}{j+1}', f'bf{i+1}{j+1}', f'bf{i+1}{j}', 'bed')
for i, z in enumerate(BZ):
    N(f'bc{i}', 0, -.26, z, 'bed', 5); N(f'boL{i}', .8, -.26, z, 'bed', 4); N(f'boR{i}', -.8, -.26, z, 'bed', 4)
    pairs([f'bc{i}', f'boL{i}', f'boR{i}'], 'frame', 'bed')
    for n in (f'bc{i}', f'boL{i}', f'boR{i}'): knn(n, ftop, 3, 'mount', 'bed')
    for j, n in enumerate((f'boL{i}', f'bc{i}', f'boR{i}')): B(n, f'bf{i}{j}', 'mount', 'bed')
    for j, n in enumerate((f'boL{i}', f'bc{i}', f'boR{i}')): pairs([n, f'bf{i}{j}', f'bf{i}{1}'], 'cab', 'bed')
for i in range(3): pairs([f'bc{i}', f'bc{i+1}', f'boL{i}', f'boL{i+1}', f'boR{i}', f'boR{i+1}'], 'cab', 'bed')
bfa = [f'bf{i}{j}' for i in range(4) for j in range(3)]
for n in bfa: knn(n, ftop, 2, 'mount', 'bed')
for sn, s in S.items():
    g = 'bed' + sn
    for i, z in enumerate(BZ): N(f'bw{i}{sn}', s * .93, .50, z, g, 2.4); N(f'bm{i}{sn}', s * .93, .20, z, g, 2.4)
    for i in range(3):
        pairs([f'bw{i}{sn}', f'bm{i}{sn}', f'bw{i+1}{sn}', f'bm{i+1}{sn}'], 'panel', g); Q(f'bm{i}{sn}', f'bm{i+1}{sn}', f'bw{i+1}{sn}', f'bw{i}{sn}', g)
    cands = [f'bf{j}{0 if s > 0 else 2}' for j in range(4)] + [f'bf{j}1' for j in range(4)] + [f'cb2{sn}', f'cr2{sn}', f'cs2{sn}']
    for i in range(4):
        knn(f'bm{i}{sn}', cands, 4, 'mount', g); knn(f'bw{i}{sn}', cands, 3, 'mount', g)
for k, (x, y) in enumerate([(.6, .30), (-.6, .30), (.6, -.05), (-.6, -.05)]): N(f'tg{k}', x, y, -2.78, 'tailgate', 4.5)
pairs([f'tg{k}' for k in range(4)], 'panel', 'tailgate'); Q('tg1', 'tg0', 'tg2', 'tg3', 'tailgate')
for k in (2, 3): knn(f'tg{k}', ['bf30', 'bf31', 'bf32', 'bm3L', 'bm3R', 'rb0', 'rb1', 'rb2'], 3, 'attach', 'tailgate')
for k in (0, 1): knn(f'tg{k}', ['bw3L', 'bw3R', 'bm3L', 'bm3R'], 2, 'attach', 'tailgate')

# ---------------------------------------------------------------- mechanics: engine block, radiator, gearbox, driveshaft, fuel tank (real 3D blocks)
enm, eall = block('e', [.30, -.30], [-.06, .24], [1.18, 1.92], 'eng', 28.1, 'rigid')
for n in eall: knn(n, ftop + fbot, 3, 'mount', 'eng')
rn = ['r1', 'r2', 'r3', 'r4']
for n, (x, y) in zip(rn, [(.4, .05), (-.4, .05), (.4, .35), (-.4, .35)]): N(n, x, y, 2.12, 'rad', 3.5)
pairs(rn, 'panel', 'rad'); Q('r1', 'r2', 'r4', 'r3', 'rad')
for n in rn: knn(n, [x for x in order if nodes[x]['g'] in ('frame', 'grille', 'sus') and nodes[x]['z'] > 1.9], 4, 'mount', 'rad')
tnm, tall = block('t', [.16, -.16], [-.40, -.20], [.90, .20], 'trans', 7.5, 'rigid')
for n in tall: knn(n, ftop + fbot, 2, 'mount', 'trans')
for ix in (0, 1):
    for iy in (0, 1):
        B(enm(ix, iy, 0), tnm(ix, iy, 1), 'rigid', 'trans'); B(enm(ix, iy, 0), tnm(1 - ix, iy, 1), 'rigid', 'trans'); B(enm(ix, iy, 0), tnm(ix, 1 - iy, 1), 'rigid', 'trans')   # bell housing
N('ds1', 0, -.30, -.30, 'trans', 6); N('ds2', 0, -.34, -.80, 'trans', 6)
for n in [tnm(ix, iy, 0) for ix in (0, 1) for iy in (0, 1)]: B('ds1', n, 'arm', 'trans')
B('ds1', 'ds2', 'arm', 'trans'); B('ds2', 'dn', 'arm', 'trans'); B('ds2', 'dc', 'arm', 'trans'); B('ds1', 'dn', 'arm', 'trans')
for n in ('ds1', 'ds2'): knn(n, ftop + fbot, 3, 'mount', 'trans')
knm, kall = block('k', [.30, -.30], [-.43, -.20], [-1.95, -2.30], 'tank', 5, 'panel')
for n in kall: knn(n, ftop + fbot, 2, 'mount', 'tank')
for k, z in enumerate([.1, -1.4, -2.55], 1): N(f'x{k}', -.38, -.42, z, 'exh', 6)
B('x1', 'x2', 'pipe', 'exh'); B('x2', 'x3', 'pipe', 'exh')
for n in ['x1', 'x2', 'x3']: knn(n, [f for f in fbot if f.endswith('b') and 'R' in f], 2, 'hanger', 'exh')

cabn = [n for n in order if nodes[n]['g'] == 'cab']; frn = ftop + fbot
for n in ('ho00', 'ho02'): knn(n, cabn + ['fdL4', 'fdR4'], 3, 'attach', 'hood')
knn('ho21', [g for g in order if g.startswith('gr')] + ['r3', 'r4'], 3, 'attach', 'hood')
for sn in 'LR':
    for k in range(1, 6): knn(f'fd{sn}{k}', frn + cabn + [f'umf{sn}', f'umr{sn}', f'st{sn}'], 3, 'mount', 'fender' + sn)
for n in [g for g in order if g.startswith('gr')]: knn(n, frn + ['r1', 'r2', 'r3', 'r4'] + [enm(ix, 1, 1) for ix in (0, 1)], 3, 'mount', 'grille')
for n in ['fb0', 'fb1', 'fb2']: knn(n, [f'f0{s}{l}' for s in 'LR' for l in 'bt'] + ['gr00', 'gr10', 'gr20'], 3, 'mount', 'fbump')
for n in ['rb0', 'rb1', 'rb2']: knn(n, [f'f6{s}{l}' for s in 'LR' for l in 'bt'], 3, 'mount', 'rbump')

# ---------------------------------------------------------------- tyre carcass: an 8-node ring on each sidewall (16 per wheel), rigid in the wheel frame (the spin itself is a solver state),
# with skin triangles for both sidewalls and the tread. Radius .96 of the tyre so the contact probes act first and the carcass only takes hits from walls, rocks and fenders.
TIRE_PRE = (4e5, 80, 60e3, 150e3); PRE['tire'] = TIRE_PRE
TW = [('FL', 'hiL', 'hoL', 'wFL', ['ktL'], ['kbL']), ('FR', 'hiR', 'hoR', 'wFR', ['ktR'], ['kbR']), ('RL', 'hiLr', 'hL', 'wRL', [], ['bkL']), ('RR', 'hiRr', 'hR', 'wRR', [], ['bkR'])]
RN = 8
for nm, hi, ho, g, top, bot in TW:
    ring = {}
    for side, hub in (('I', hi), ('O', ho)):
        for k in range(RN):
            th = 2 * math.pi * k / RN; cy_, cz_ = .96 * math.sin(th), .96 * math.cos(th)
            ring[(side, k)] = n = f'tw{nm}{side}{k}'
            N(n, nodes[hub]['x'], f"{nodes[hub]['y']}{cy_:+.4f}*$tr", f"{nodes[hub]['z']:+}{cz_:+.4f}*$tr".lstrip('+') if False else (f"{nodes[hub]['z']}{cz_:+.4f}*$tr"), g, .9, 0)
    for k in range(RN):
        for side, hub in (('I', hi), ('O', ho)):
            B(ring[(side, k)], hub, 'tire', g); B(ring[(side, k)], ring[(side, (k + 1) % RN)], 'tire', g)
        B(ring[('I', k)], ring[('O', k)], 'tire', g); B(ring[('I', k)], ring[('O', (k + 1) % RN)], 'tire', g); B(ring[('O', k)], ring[('I', (k + 1) % RN)], 'tire', g)
        Q(ring[('I', k)], ring[('I', (k + 1) % RN)], ring[('O', (k + 1) % RN)], ring[('O', k)], g)
        T(hi, ring[('I', k)], ring[('I', (k + 1) % RN)], g); T(ho, ring[('O', k)], ring[('O', (k + 1) % RN)], g)
    for sd in 'IO':
        for t_ in top: B(ring[(sd, 0)], t_, 'tire', g)
        for b_ in bot: B(ring[(sd, 4)], b_, 'tire', g)

fixed = lambda n: num(nodes[n]['m']) if isinstance(nodes[n]['m'], str) else nodes[n]['m']
tot = sum(fixed(n) for n in order); sc = 1600.0 / tot

def mass_str(m):
    if isinstance(m, str):
        base = eval(m.replace('$ballast', '0')) * sc
        return f"{base:.2f}+$ballast"
    return round(m * sc, 2)

def fmt(v): return json.dumps(v) if isinstance(v, str) else (str(int(v)) if float(v).is_integer() else repr(v))
out = []
out.append('// Bramford B-150 body for the WebNG JBeam solver. Generated by tools/gen_b150.py, editable by hand.')
out.append('// Coordinates: +x left, +y up, +z forward, origin = truck mesh origin. Ground contact is at y = -0.785.')
out.append('{"bramford_b150": {')
out.append(' "information": {"name": "Bramford B-150", "authors": "WebNG"},')
out.append(' "variables": ' + json.dumps(VARS_DEFAULT) + ',')
out.append(' "core": ["frame", "cab"],')
out.append(' "components": {"eng":["eng"],"rad":["rad"],"trans":["trans"],"tank":["tank"],"exh":["exh"],"diff":["diff"],"w0":["wFL"],"w1":["wFR"],"w2":["wRL"],"w3":["wRR"]},')
out.append(' "wheels": [')
W = [('FL', 'hiL', 'hoL', 1, 1, 1, 0, 'stL'), ('FR', 'hiR', 'hoR', -1, 1, 1, 0, 'stR'), ('RL', 'hiLr', 'hL', 1, 0, 0, 1, 'rstL'), ('RR', 'hiRr', 'hR', -1, 0, 0, 1, 'rstR')]
for nm, a, b, side, steer, front, drive, top in W:
    out.append('  {"name":"%s","n1":"%s","n2":"%s","top":"%s","side":%d,"radius":"$tr","width":0.31,"steer":%d,"front":%d,"drive":%d,"hand":%d,"brake":%s,"inertia":1.3},' % (nm, a, b, top, side, steer, front, 1 if drive else 0, 0 if front else 1, '1' if front else '0.62'))
out.append(' ],')
out.append(' "arb": [{"a":"FL","b":"FR","k":"$arbF"},{"a":"RL","b":"RR","k":"$arbR"}],')
out.append(' "nodes": [["id","posX","posY","posZ"],')
for n in order:
    d = nodes[n]
    mod = {"group": d['g'], "nodeWeight": mass_str(d['m']), "collision": bool(d['col'])}
    out.append('  ' + json.dumps(mod) + ',')
    out.append('  [%s,%s,%s,%s],' % (json.dumps(n), fmt(d['x']), fmt(d['y']), fmt(d['z'])))
out.append(' ],')
txt = '\n'.join(out)
lines = txt.split('\n'); res = []; prev = None
for ln in lines:
    if ln.startswith('  {"group"'):
        if ln == prev: continue
        prev = ln
    res.append(ln)
out = res
out.append(' "beams": [["id1:","id2:"],')
def emit_beams():
    groups = {}
    for a, b, pre, g in beams:
        groups.setdefault((pre, g), []).append((a, b))
    for (pre, g), lst in groups.items():
        if pre == 'shockF': mod = {"beamType": "|BOUNDED", "beamSpring": "$kF", "beamDamp": "$cF", "beamPreload": "$preF", "beamDroop": .07, "beamBump": .22, "beamLimitSpring": 400000, "beamDeform": 90000, "beamStrength": 200000}
        elif pre == 'shockR': mod = {"beamType": "|BOUNDED", "beamSpring": "$kR", "beamDamp": "$cR", "beamPreload": "$preR", "beamDroop": .07, "beamBump": .21, "beamLimitSpring": 400000, "beamDeform": 90000, "beamStrength": 200000}
        elif pre.startswith('hydro'): mod = {"beamType": "|HYDRO", "hydro": "steer" + pre[5], "hydroRange": (-.05 if pre.endswith('B') else .05), "beamSpring": 1000000, "beamDamp": 200, "beamDeform": 60000, "beamStrength": 130000}
        elif pre == 'cageif': k, c, d, s = PRE['cage']; mod = {"if": "$cage", "beamSpring": k, "beamDamp": c, "beamDeform": d, "beamStrength": s}
        else: k, c, d, s = PRE[pre]; mod = {"beamSpring": k, "beamDamp": c, "beamDeform": d, "beamStrength": s}
        mod = dict(mod); mod["group"] = g
        if pre not in ('shockF', 'shockR'): mod["beamPreload"] = 0
        if pre != 'cageif': mod["if"] = True
        if not pre.startswith('hydro') and pre not in ('shockF', 'shockR', 'cageif'): mod["beamType"] = "|NORMAL"
        out.append('  ' + json.dumps(mod) + ',')
        for a, b in lst: out.append('  [%s,%s],' % (json.dumps(a), json.dumps(b)))
emit_beams()
out.append(' ],')
out.append(' "triangles": [["id1:","id2:","id3:"],')
tg = {}
for a, b, c, g in tris: tg.setdefault(g, []).append((a, b, c))
for g, lst in tg.items():
    out.append('  {"group":%s},' % json.dumps(g))
    for a, b, c in lst: out.append('  [%s,%s,%s],' % (json.dumps(a), json.dumps(b), json.dumps(c)))
out.append(' ]')
out.append('}}')
sys.stdout.write('\n'.join(out) + '\n')
sys.stderr.write('nodes %d beams %d tris %d scale %.3f\n' % (len(order), len(beams), len(tris), sc))
