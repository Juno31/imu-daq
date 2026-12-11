"""Fit the logo drawing of gen_logo.py to the PNG, or check it against the PNG.

    python tools/logo/fit_logo.py --check     prints the differences, exit 1 when a criterion fails
    python tools/logo/fit_logo.py             refits params.json (start values = the current params.json)

Needs Pillow, numpy, and resvg-py (rasteriser); the fit also needs scipy. None of them is needed by the GUI or by
gen_logo.py. The fit minimises the squared difference between the drawing's alpha and the PNG's alpha, one letter
(wordmark) or one letter shape with all its instances (tagline) at a time.

Criteria of --check (set 2026-12-11 before the drawing was made; lab thresholds, no source): at the PNG's size the
mean absolute alpha difference is below 2 % of full scale, the overlap (intersection over union of alpha > 0.5) is
at least 0.97, and fewer than 0.1 % of the pixels differ by more than half of full scale.
"""
import io, json, os, sys
import numpy as np
from PIL import Image
import resvg_py
import gen_logo as model

HERE = os.path.dirname(os.path.abspath(__file__))
A = np.asarray(Image.open(os.path.join(HERE, 'sidlab_logo_source.png')).convert('RGBA')).astype(float)[..., 3] / 255
H, W = A.shape

def render(P):
    b = resvg_py.svg_to_bytes(svg_string=model.svg(P), width=W, height=H)
    return np.asarray(Image.open(io.BytesIO(bytes(b))).convert('RGBA')).astype(float)[..., 3] / 255

def check(P):
    R = render(P); d = np.abs(R - A)
    mean = d.mean() * 100; big = (d > .5).mean() * 100
    iou = ((R > .5) & (A > .5)).sum() / ((R > .5) | (A > .5)).sum()
    ok = mean < 2 and iou >= 0.97 and big < 0.1
    print('mean |alpha difference| %.2f %% of full scale (< 2)   overlap %.4f (>= 0.97)   pixels differing by more '
          'than half %.3f %% (< 0.1)   %s' % (mean, iou, big, 'PASS' if ok else 'FAIL'))
    return ok

def fit(P, part, names, region, iters=6):
    from scipy.optimize import minimize
    x0, x1, y0, y1 = region
    def loss(v):
        q = {'w': dict(P['w']), 't': dict(P['t'])}; q[part].update(zip(names, v))
        try: R = render(q)
        except Exception: return 1e3
        return float(((R[y0:y1, x0:x1] - A[y0:y1, x0:x1]) ** 2).sum())
    v0 = [P[part][n] for n in names]; l0 = loss(v0)
    r = minimize(loss, v0, method='Powell', options=dict(xtol=0.01, ftol=1e-5, maxiter=iters, direc=np.eye(len(v0)) * 0.5))
    P[part].update(zip(names, [round(float(x), 4 if n.endswith('_s') else 2) for n, x in zip(names, r.x)]))
    print('%-3s %2d parameters  squared difference %.2f -> %.2f' % (names[0].split('_')[0], len(names), l0, r.fun), flush=True)

if __name__ == '__main__':
    P = model.load()
    if '--check' in sys.argv:
        sys.exit(0 if check(P) else 1)
    for _ in range(2):
        fit(P, 'w', ['T', 'B', 'H1', 'H2', 'H3', 'H4'], (0, W, 0, 102))            # lines shared by the letters
        for pre, x in (('S_', (0, 124)), ('I_', (124, 162)), ('D_', (164, 296)), ('L_', (296, 398)), ('A_', (396, 532)), ('B_', (532, W))):
            fit(P, 'w', [k for k in P['w'] if k.startswith(pre)], (x[0], x[1], 0, 102))
        fit(P, 't', ['xt', 'tb', 'ct'], (0, W, 106, H))
        fit(P, 't', ['x%d' % k for k in range(len(model.TAG_TEXT))], (0, W, 106, H))   # where each letter stands
        for pre in ('n_', 'o_', 'i_', 'I_', 't_', 'v_', 'a_', 'M_'):
            fit(P, 't', [k for k in P['t'] if k.startswith(pre)], (0, W, 106, H))
    with open(os.path.join(HERE, 'params.json'), 'w', newline='\n') as fh:
        json.dump(P, fh, indent=1, sort_keys=True); fh.write('\n')
    check(P)
