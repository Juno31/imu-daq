"""SIDLAB logo as vector drawings for the GUI (host/static/img/).

    python tools/logo/gen_logo.py            writes the SVG files from params.json (standard library only)
    python tools/logo/fit_logo.py --check    compares the drawing with sidlab_logo_source.png

The lab's logo existed only as a 655 x 160 px PNG (sidlab_logo_source.png, given by the lab on 2026-12-11). An
automatic outline trace of so small an image follows the pixel noise (wobbly edges when enlarged), and none of the
40 open fonts tried matched the letters, so the logo is redrawn here: every glyph is a polygon whose corners may be
rounded (cubic Bezier from `din` before the corner to `dout` after it), and the tagline uses one drawing per letter
for all its instances. The numbers in params.json were fitted to the PNG's alpha channel by fit_logo.py (least
squares, Powell). Coordinates are those of the PNG, so the drawing can be laid over it.

Colours: the wordmark orange #fe6905 is the most frequent opaque colour of the PNG's wordmark. The tagline is white in
the PNG; in sidlab_logo.svg it takes `currentColor` so that the GUI can draw it in the theme's text colour.
"""
import json, math, os

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, '..', '..', 'host', 'static', 'img')

K = 0.6   # how far the Bezier handles reach towards the corner (0.552 = circular arc, 1 = sharper)

def f(v): return ('%.2f' % v).rstrip('0').rstrip('.')

def rpoly(verts):
    n = len(verts); out = []
    for i, v in enumerate(verts):
        x, y = v[0], v[1]
        din = v[2] if len(v) > 2 else 0; dout = v[3] if len(v) > 3 else din
        k = v[4] if len(v) > 4 else K
        if din <= 0 and dout <= 0:
            out.append(('L', x, y)); continue
        px, py = verts[i - 1][0], verts[i - 1][1]; nx, ny = verts[(i + 1) % n][0], verts[(i + 1) % n][1]
        lp = math.hypot(px - x, py - y); ln = math.hypot(nx - x, ny - y)
        din = min(max(din, 0.01), lp); dout = min(max(dout, 0.01), ln)
        ax, ay = x + (px - x) / lp * din, y + (py - y) / lp * din
        bx, by = x + (nx - x) / ln * dout, y + (ny - y) / ln * dout
        out.append(('L', ax, ay))
        out.append(('C', ax + (x - ax) * k, ay + (y - ay) * k, bx + (x - bx) * k, by + (y - by) * k, bx, by))
    d = ''
    for j, s in enumerate(out):
        c = 'M' if j == 0 else s[0]
        d += c + ' '.join(f(q) for q in s[1:])
    return d + 'Z'

def circle(cx, cy, r):
    c = 0.5523 * r
    return ('M%s %s' % (f(cx - r), f(cy)) +
            'C%s %s %s %s %s %s' % (f(cx - r), f(cy - c), f(cx - c), f(cy - r), f(cx), f(cy - r)) +
            'C%s %s %s %s %s %s' % (f(cx + c), f(cy - r), f(cx + r), f(cy - c), f(cx + r), f(cy)) +
            'C%s %s %s %s %s %s' % (f(cx + r), f(cy + c), f(cx + c), f(cy + r), f(cx), f(cy + r)) +
            'C%s %s %s %s %s %s' % (f(cx - c), f(cy + r), f(cx - r), f(cy + c), f(cx - r), f(cy)) + 'Z')

# ---------------------------------------------------------------- wordmark
def word(p):
    T, B, H1, H2, H3, H4 = p['T'], p['B'], p['H1'], p['H2'], p['H3'], p['H4']
    g = {}
    g['S'] = [rpoly([
        (p['S_r'], T), (p['S_r'], H1),
        (p['S_e1'], H1, p['S_e1d']), (p['S_e1'], H2, p['S_e1d']),
        (p['S_R'], H2, p['S_Rh'], p['S_Rv'], p['S_Rk']), (p['S_R'], B, p['S_Rv'], p['S_Rh2'], p['S_Rk']),
        (p['S_l'], B), (p['S_l'], H4),
        (p['S_e2'], H4, p['S_e2d']), (p['S_e2'], H3, p['S_e2d']),
        (p['S_L'], H3, p['S_Lh'], p['S_Lv'], p['S_Lk']), (p['S_L'], T, p['S_Lv'], p['S_Lh2'], p['S_Lk'])])]
    g['I'] = [rpoly([(p['I_l'], T), (p['I_r'], T), (p['I_r'], B), (p['I_l'], B)])]
    g['D'] = [rpoly([(p['D_l'], T), (p['D_R'], T, p['D_Rh'], p['D_Rv'], p['D_Rk']),
                     (p['D_R'], B, p['D_Rv'], p['D_Rh'], p['D_Rk']), (p['D_l'], B)]),
              rpoly([(p['D_il'], H1), (p['D_il'], H4), (p['D_iR'], H4, p['D_ih'], p['D_iv'], p['D_ik']),
                     (p['D_iR'], H1, p['D_iv'], p['D_ih'], p['D_ik'])])]
    g['L'] = [rpoly([(p['L_l'], T), (p['L_s'], T), (p['L_s'], H4), (p['L_r'], H4), (p['L_r'], B), (p['L_l'], B)])]
    xc, s = p['A_c'], p['A_s']
    wo = lambda y: (y - p['A_yo']) * s      # outer half width at height y
    wi = lambda y: (y - p['A_yi']) * s      # inner half width
    g['A'] = [rpoly([(xc - wo(B), B), (xc - wo(T), T, p['A_td1'], p['A_td2']), (xc + wo(T), T, p['A_td2'], p['A_td1']),
                     (xc + wo(B), B), (xc + wi(B), B), (xc, p['A_yi'], p['A_id']), (xc - wi(B), B)])]
    # B outline by hand: the waist between the two lobes is a notch that both lobes run into as curves
    k1, k2 = p['B_k1'], p['B_k2']; R1, R2, wx, wy = p['B_R1'], p['B_R2'], p['B_wx'], p['B_wy']
    a1, a2 = math.radians(p['B_a1']), math.radians(p['B_a2'])
    seg = ['M', p['B_l'], T, 'L', R1 - p['B_h1'], T,
           'C', R1 - p['B_h1'] * (1 - k1), T, R1, T + p['B_v1'] * (1 - k1), R1, T + p['B_v1'],
           'L', R1, p['B_y1'],
           'C', R1, p['B_y1'] + p['B_c1'], wx + p['B_c2'] * math.sin(a1), wy - p['B_c2'] * math.cos(a1), wx, wy,
           'C', wx + p['B_c3'] * math.sin(a2), wy + p['B_c3'] * math.cos(a2), R2, p['B_y2'] - p['B_c4'], R2, p['B_y2'],
           'L', R2, B - p['B_v2'],
           'C', R2, B - p['B_v2'] * (1 - k2), R2 - p['B_h2'] * (1 - k2), B, R2 - p['B_h2'], B, 'L', p['B_l'], B, 'Z']
    d = ''; prev_cmd = False
    for q in seg:
        if isinstance(q, str): d += q; prev_cmd = True
        else: d += ('' if prev_cmd else ' ') + f(q); prev_cmd = False
    g['B'] = [d,
              rpoly([(p['B_il'], H1), (p['B_il'], H2), (p['B_i1'], H2, p['B_i1d']), (p['B_i1'], H1, p['B_i1d'])]),
              rpoly([(p['B_il'], H3), (p['B_il'], H4), (p['B_i2'], H4, p['B_i2d']), (p['B_i2'], H3, p['B_i2d'])])]
    return g

# ---------------------------------------------------------------- tagline
def tag(p):
    xt, B, ct = p['xt'], p['tb'], p['ct']
    def n(x):
        w, s, it = p['n_w'], p['n_s'], p['n_it']
        return [rpoly([(x, xt), (x + p['n_n1'], xt), (x + p['n_nx'], p['n_ny']), (x + p['n_n2'], xt),
                       (x + w, xt, p['n_rh'], p['n_rv']), (x + w, B), (x + w - p['n_s2'], B),
                       (x + w - p['n_s2'], it, p['n_id']), (x + s, it, p['n_id']), (x + s, B), (x, B)])]
    def o(x):
        w, s = p['o_w'], p['o_s']
        return [rpoly([(x, xt, p['o_rv'], p['o_rh'], p['o_k']), (x + w, xt, p['o_rh'], p['o_rv'], p['o_k']),
                       (x + w, B, p['o_rv'], p['o_rh'], p['o_k']), (x, B, p['o_rh'], p['o_rv'], p['o_k'])]),
                rpoly([(x + s, p['o_it'], p['o_iv'], p['o_ih']), (x + s, p['o_ib'], p['o_ih'], p['o_iv']),
                       (x + w - s, p['o_ib'], p['o_iv'], p['o_ih']), (x + w - s, p['o_it'], p['o_ih'], p['o_iv'])])]
    def i(x):
        return [rpoly([(x, xt), (x + p['i_w'], xt), (x + p['i_w'], B), (x, B)]),
                circle(x + p['i_w'] / 2, p['i_dy'], p['i_dr'])]
    def I(x):
        return [rpoly([(x, ct), (x + p['I_w'], ct), (x + p['I_w'], B), (x, B)])]
    def t(x):
        s = p['t_s']; r = x + p['t_r']
        return [rpoly([(x, p['t_top']), (x + s, p['t_top']), (x + s, xt), (r, xt), (r, p['t_cb']), (x + s, p['t_cb']),
                       (x + s, p['t_ft'], p['t_id']), (r, p['t_ft']), (r, B), (x, B, p['t_od']),
                       (x, p['t_cb']), (x - p['t_l'], p['t_cb']), (x - p['t_l'], xt), (x, xt)])]
    def v(x):
        c = x + p['v_w'] / 2; s = p['v_s']; hb = p['v_hb']
        ho = hb + (B - xt) * s                 # outer half width at the top
        hi = ho - p['v_t']                     # inner half width at the top
        return [rpoly([(c - ho, xt), (c - hi, xt), (c, xt + hi / s, p['v_id']), (c + hi, xt), (c + ho, xt),
                       (c + hb, B, p['v_bd']), (c - hb, B, p['v_bd'])])]
    def a(x):
        w = p['a_w']
        return [rpoly([(x + p['a_bl'], xt, p['a_bld']), (x + w, xt, p['a_rh'], p['a_rv']), (x + w, B),
                       (x, B, p['a_bh'], p['a_bv']), (x, p['a_bt'], p['a_bv2'], p['a_bh2']),
                       (x + w - p['a_s'], p['a_bt']), (x + w - p['a_s'], p['a_tb'], p['a_gd']),
                       (x + p['a_bl'], p['a_tb'], p['a_bld'])]),
                rpoly([(x + p['a_hl'], p['a_ht'], p['a_hd']), (x + p['a_hl'], p['a_hb'], p['a_hd']),
                       (x + w - p['a_s'], p['a_hb'], p['a_hd2']), (x + w - p['a_s'], p['a_ht'], p['a_hd2'])])]
    def M(x):
        w = p['M_w']; c = x + w / 2; s1, s2 = p['M_s1'], p['M_s2']
        return [rpoly([(x, ct), (x + p['M_t'], ct), (c, p['M_vy'], p['M_vd']), (x + w - p['M_t'], ct), (x + w, ct),
                       (x + w, B), (x + w - s2, B), (x + w - s2, p['M_jy']),
                       (c + p['M_bh'], p['M_by'], p['M_bd']), (c - p['M_bh'], p['M_by'], p['M_bd']),
                       (x + s1, p['M_jy']), (x + s1, B), (x, B)])]
    G = dict(n=n, o=o, i=i, I=I, t=t, v=v, a=a, M=M)
    out = []
    for k, ch in enumerate(TAG_TEXT):
        out.append((ch, G[ch](p['x%d' % k])))
    return out

TAG_TEXT = 'InnovationinMotion'      # letter k is placed at params 't' / 'x<k>'

ORANGE = '#fe6905'
VIEWBOX = '0 0 655 160'            # the PNG's pixel frame
LIGHT_TEXT = '#1b1a19'             # text colour of theme E, light mode (tools/themes/themes.json)

def paths(P):
    dw = ''.join(''.join(v) for v in word(P['w']).values())
    dt = ''.join(''.join(v) for _, v in tag(P['t']))
    return dw, dt

def svg(P, tagfill='#ffffff'):
    """Plain drawing with fixed colours (used by fit_logo.py and for the light variant)."""
    dw, dt = paths(P)
    return ('<svg xmlns="http://www.w3.org/2000/svg" viewBox="%s" role="img" aria-label="SIDLAB, Innovation in Motion">\n'
            '<title>SIDLAB, Innovation in Motion</title>\n'
            '<path fill="%s" fill-rule="evenodd" d="%s"/>\n<path fill="%s" fill-rule="evenodd" d="%s"/>\n</svg>\n'
            % (VIEWBOX, ORANGE, dw, tagfill, dt))

def svg_themed(P):
    """The GUI's file: <use href="/static/img/sidlab_logo.svg#logo"> draws the tagline in the page's `color`.
    Opened on its own, the tagline is white (the root's color), as in the PNG."""
    dw, dt = paths(P)
    return ('<svg xmlns="http://www.w3.org/2000/svg" viewBox="%s" role="img" aria-label="SIDLAB, Innovation in Motion" color="#ffffff">\n'
            '<title>SIDLAB, Innovation in Motion</title>\n<g id="logo">\n'
            '<path id="wordmark" fill="%s" fill-rule="evenodd" d="%s"/>\n'
            '<path id="tagline" fill="currentColor" fill-rule="evenodd" d="%s"/>\n</g>\n</svg>\n' % (VIEWBOX, ORANGE, dw, dt))

def load():
    with open(os.path.join(HERE, 'params.json')) as fh: return json.load(fh)

def outputs(P):
    return {'sidlab_logo.svg': svg_themed(P), 'sidlab_logo_light.svg': svg(P, LIGHT_TEXT)}

if __name__ == '__main__':
    for name, text in outputs(load()).items():
        with open(os.path.join(OUT, name), 'w', newline='\n') as fh: fh.write(text)
        print('wrote', os.path.normpath(os.path.join(OUT, name)), len(text), 'bytes')
