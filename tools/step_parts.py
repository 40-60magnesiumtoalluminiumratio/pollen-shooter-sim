"""List every part in a STEP assembly with its bounding box in world coordinates.

No CAD kernel needed: reads the STEP text, rebuilds the assembly tree and transforms,
and collects each part's points. Units are whatever the file uses (check the printout).

usage: python tools/step_parts.py model.step [name-filter]
"""
import re, sys
import numpy as np

STR = re.compile(r"'(?:[^']|'')*'")
strip = lambda s: STR.sub("''", s)
refs = lambda s: [int(x) for x in re.findall(r'#(\d+)', strip(s))]
nums = lambda s: [float(x) for x in re.findall(r'[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?', strip(s))]

def load(path):
    src = open(path, encoding='latin-1').read()
    data = src[src.index('DATA;') + 5: src.rindex('ENDSEC;')]
    E = {}
    for m in re.finditer(r'#(\d+)\s*=\s*(.*?);\s*(?=#\d+\s*=|$)', data, re.S):
        body = m.group(2).replace('\n', '').replace('\r', '')
        mm = re.match(r'([A-Z0-9_]+)\s*\((.*)\)\s*$', body, re.S)
        E[int(m.group(1))] = (mm.group(1), mm.group(2)) if mm else ('COMPLEX', body)
    return E

def axis(E, i):
    r = refs(E[i][1]); o = np.array(nums(E[r[0]][1])[-3:])
    z = np.array(nums(E[r[1]][1])[-3:]) if len(r) > 1 else np.array([0, 0, 1.])
    x = np.array(nums(E[r[2]][1])[-3:]) if len(r) > 2 else np.array([1, 0, 0.])
    z /= np.linalg.norm(z); x -= z * x.dot(z); x /= np.linalg.norm(x)
    M = np.eye(4); M[:3, 0], M[:3, 1], M[:3, 2], M[:3, 3] = x, np.cross(z, x), z, o
    return M

def main(path, filt=''):
    E = load(path)
    for t, a in E.values():
        if t == 'COMPLEX' and 'LENGTH_UNIT' in a: print('unit:', a.strip()[:90])
    prod = {i: re.findall(r"'((?:[^']|'')*)'", a)[1] for i, (t, a) in E.items() if t == 'PRODUCT'}
    pdf = {i: refs(a)[0] for i, (t, a) in E.items() if t == 'PRODUCT_DEFINITION_FORMATION'}
    pd = {i: prod[pdf[refs(a)[0]]] for i, (t, a) in E.items() if t == 'PRODUCT_DEFINITION'}
    pds = {i: refs(a)[0] for i, (t, a) in E.items() if t == 'PRODUCT_DEFINITION_SHAPE'}
    sr = {pds[refs(a)[0]]: refs(a)[1] for t, a in E.values() if t == 'SHAPE_DEFINITION_REPRESENTATION'}
    brep = {}
    for t, a in E.values():
        if t == 'SHAPE_REPRESENTATION_RELATIONSHIP':
            r1, r2 = refs(a)[:2]
            for x, y in ((r1, r2), (r2, r1)):
                if E[y][0] == 'ADVANCED_BREP_SHAPE_REPRESENTATION': brep.setdefault(x, []).append(y)
    nauo = {i: refs(a)[:2] for i, (t, a) in E.items() if t == 'NEXT_ASSEMBLY_USAGE_OCCURRENCE'}
    kids = {}
    for t, a in E.values():
        if t == 'CONTEXT_DEPENDENT_SHAPE_REPRESENTATION':
            rr, p = refs(a)[:2]; parent, child = nauo[pds[p]]
            idt = int(re.search(r'WITH_TRANSFORMATION\s*\(\s*#(\d+)', strip(E[rr][1])).group(1))
            a1, a2 = refs(E[idt][1])[:2]
            kids.setdefault(parent, []).append((child, axis(E, a2) @ np.linalg.inv(axis(E, a1))))
    children = {c for v in kids.values() for c, _ in v}
    def points(b):
        seen, st, out = set(), [b], []
        while st:
            i = st.pop()
            if i in seen: continue
            seen.add(i); t, a = E[i]
            if t == 'CARTESIAN_POINT': out.append(nums(a)[-3:]); continue
            if t not in ('AXIS2_PLACEMENT_3D', 'DIRECTION', 'VECTOR'): st.extend(refs(a))
        return np.array(out)
    def walk(p, T, path):
        name = ' / '.join(path)
        bs = brep.get(sr.get(p), [])
        if bs and filt.lower() in name.lower():
            P = np.vstack([points(b) for b in bs]); W = P @ T[:3, :3].T + T[:3, 3]
            print(f'{name[-70:]:70s} min {np.round(W.min(0), 1)} max {np.round(W.max(0), 1)}')
        for c, Tc in kids.get(p, []): walk(c, T @ Tc, path + [pd[c]])
    for r in pd:
        if r not in children: walk(r, np.eye(4), [pd[r]])

if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else '')
