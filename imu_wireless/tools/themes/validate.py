"""Colour checks for every palette x mode in themes.json (run after any edit; also run by host/tests/test_themes.py).
WCAG 2.1 contrast (text >=7, secondary/status/accent text >=4.5, plot lines >=3 [1.4.11]) and CIEDE2000 separation
of roll/pitch/yaw (>=25 normal vision, >=12 under Machado et al. 2009 protan/deutan/tritan simulation).
Usage: python validate.py [themes.json] [-v] [--json out.json]. Exit code 1 if any hard check fails."""
import json, math, itertools, sys, os
import numpy as np
_args = [a for a in sys.argv[1:] if not a.startswith('-') and not a.endswith('validation.json')]
T = json.load(open(_args[0] if _args else os.path.join(os.path.dirname(os.path.abspath(__file__)), 'themes.json'), encoding='utf-8'))
def hex2rgb(h): h=h.lstrip('#'); return np.array([int(h[i:i+2],16)/255 for i in (0,2,4)])
def lin(c): return np.where(c<=0.04045, c/12.92, ((c+0.055)/1.055)**2.4)
def delin(c): c=np.clip(c,0,1); return np.where(c<=0.0031308, c*12.92, 1.055*c**(1/2.4)-0.055)
def lum(h): r,g,b=lin(hex2rgb(h)); return 0.2126*r+0.7152*g+0.0722*b
def cr(a,b): la,lb=sorted([lum(a),lum(b)],reverse=True); return (la+0.05)/(lb+0.05)
M = {  # Machado, Oliveira & Fernandes 2009, severity 1.0 (linear RGB)
 'protan':np.array([[0.152286,1.052583,-0.204868],[0.114503,0.786281,0.099216],[-0.003882,-0.048116,1.051998]]),
 'deutan':np.array([[0.367322,0.860646,-0.227968],[0.280085,0.672501,0.047413],[-0.011820,0.042940,0.968881]]),
 'tritan':np.array([[1.255528,-0.076749,-0.178779],[-0.078411,0.930809,0.147602],[0.004733,0.691367,0.303900]])}
def sim(rgb,k): return rgb if k=='normal' else delin(M[k]@lin(rgb))
def lab(rgb):
    l=lin(rgb); X=np.array([[0.4124564,0.3575761,0.1804375],[0.2126729,0.7151522,0.0721750],[0.0193339,0.1191920,0.9503041]])@l
    X=X/np.array([0.95047,1.0,1.08883]); f=np.where(X>216/24389, np.cbrt(X), (24389/27*X+16)/116)
    return np.array([116*f[1]-16, 500*(f[0]-f[1]), 200*(f[1]-f[2])])
def de00(l1,l2):
    L1,a1,b1=l1; L2,a2,b2=l2; C1=math.hypot(a1,b1); C2=math.hypot(a2,b2); Cb=(C1+C2)/2
    G=0.5*(1-math.sqrt(Cb**7/(Cb**7+25**7))); a1p,a2p=(1+G)*a1,(1+G)*a2
    C1p,C2p=math.hypot(a1p,b1),math.hypot(a2p,b2); h1=math.degrees(math.atan2(b1,a1p))%360; h2=math.degrees(math.atan2(b2,a2p))%360
    dL=L2-L1; dC=C2p-C1p
    dh=0 if C1p*C2p==0 else (h2-h1 if abs(h2-h1)<=180 else (h2-h1-360 if h2-h1>180 else h2-h1+360))
    dH=2*math.sqrt(C1p*C2p)*math.sin(math.radians(dh/2)); Lb=(L1+L2)/2; Cbp=(C1p+C2p)/2
    hb=h1+h2 if C1p*C2p==0 else ((h1+h2)/2 if abs(h1-h2)<=180 else ((h1+h2+360)/2 if h1+h2<360 else (h1+h2-360)/2))
    Tt=1-0.17*math.cos(math.radians(hb-30))+0.24*math.cos(math.radians(2*hb))+0.32*math.cos(math.radians(3*hb+6))-0.20*math.cos(math.radians(4*hb-63))
    dth=30*math.exp(-((hb-275)/25)**2); Rc=2*math.sqrt(Cbp**7/(Cbp**7+25**7)); Sl=1+0.015*(Lb-50)**2/math.sqrt(20+(Lb-50)**2)
    Sc=1+0.045*Cbp; Sh=1+0.015*Cbp*Tt; Rt=-math.sin(math.radians(2*dth))*Rc
    return math.sqrt((dL/Sl)**2+(dC/Sc)**2+(dH/Sh)**2+Rt*(dC/Sc)*(dH/Sh))
def de(a,b,k='normal'): return de00(lab(sim(hex2rgb(a),k)),lab(sim(hex2rgb(b),k)))
fails=0; out=[]; J={}
def chk(label,val,thr,hard=True):
    global fails; ok=val>=thr
    J.setdefault(CUR,[]).append({'label':label,'value':round(val,2),'thr':thr,'pass':bool(ok),'hard':hard})
    if not ok and hard: fails+=1
    out.append(f"  {'PASS' if ok else ('FAIL' if hard else 'note')}  {label}: {val:.2f} (≥{thr})")
for key,th in T.items():
  for mode in ('light','dark'):
    p=th[mode]; CUR=key+'/'+mode; globals()['CUR']=CUR; out.append(f"== {th['name']} / {mode}")
    for bgk in ('surface','bg','surface-2'):
      chk(f"text on {bgk}",cr(p['text'],p[bgk]),7); chk(f"text-2 on {bgk}",cr(p['text-2'],p[bgk]),4.5)
    chk("text-3 on surface",cr(p["text-3"],p["surface"]),4.5); chk("text-3 on surface-2",cr(p["text-3"],p["surface-2"]),4.5); chk("text-3 on bg",cr(p['text-3'],p['bg']),4.5)
    chk("accent text on surface",cr(p['accent'],p['surface']),4.5)
    chk("accent text on accent-soft",cr(p['accent'],p['accent-soft']),4.5)
    for s in ('ok','warn','bad'):
      chk(f"{s} text on surface",cr(p[s],p['surface']),4.5); chk(f"{s} text on {s}-soft",cr(p[s],p[s+'-soft']),4.5)
    for s in ('accent','ok','bad'):
      chk(f"on-accent on {s} (filled button)",cr(p['on-accent'],p[s]),4.5)
    if 'chrome' in p:
      dk=th['dark']
      for s in ('ok','warn','bad','accent'): chk(f"{s} (dark value) text on chrome",cr(dk[s],p['chrome']),4.5)
      chk("on-accent (dark) on accent (dark), chrome step tab",cr(dk['on-accent'],dk['accent']),4.5)
      chk("chrome-text on chrome",cr(p['chrome-text'],p['chrome']),7); chk("chrome-text-2 on chrome",cr(p['chrome-text-2'],p['chrome']),4.5)
      chk("chrome-text-3 on chrome",cr(p['chrome-text-3'],p['chrome']),4.5); chk("chrome-text-3 on chrome-2",cr(p['chrome-text-3'],p['chrome-2']),4.5); chk("chrome-text-2 on chrome-2",cr(p['chrome-text-2'],p['chrome-2']),4.5)
    for s in ('roll','pitch','yaw'): chk(f"{s} line vs surface (WCAG 1.4.11)",cr(p[s],p['surface']),3)
    chk("border-strong vs surface (input outline)",cr(p['border-strong'],p['surface']),1.4,hard=False)
    for k in ('normal','protan','deutan','tritan'):
      thr=25 if k=='normal' else 12
      for a,b in itertools.combinations(('roll','pitch','yaw'),2): chk(f"ΔE00 {a}/{b} [{k}]",de(p[a],p[b],k),thr)
    for s in ('ok','warn','bad'): chk(f"ΔE00 accent/{s}",de(p['accent'],p[s]),15)
    for a,b in itertools.combinations(('ok','warn','bad'),2):
      chk(f"ΔE00 {a}/{b} [normal]",de(p[a],p[b]),20)
      for k in ('protan','deutan','tritan'): chk(f"ΔE00 {a}/{b} [{k}] (labels carry status)",de(p[a],p[b],k),10,hard=False)
v=[l for l in out]
print("\n".join(v if '-v' in sys.argv else [l for l in v if l.startswith('==') or 'FAIL' in l or 'note' in l]))
print("HARD FAILS:",fails)

if '--json' in sys.argv: json.dump(J, open(sys.argv[sys.argv.index('--json') + 1], 'w'), indent=1)
sys.exit(1 if fails else 0)
