#!/usr/bin/env python3
"""ADRC step-response model (docs/control_chain_report.md, section 4.5): actuator rate
proportional to u, no motion below |u| = 0.5 (~12 V), 2 deg step, no hold zone."""
import math
def run(b0,b_true,dead=0.5,step=2.0,T=10,Ts=0.01,wc=8,wo=40):
    l1,l2=2*wo,wo*wo; x1=x2=y=0.0; r=math.radians(step); t=0; tm=None; tin=None; peak=0
    while t<T:
        u=max(-1,min(1,((r-x1)*wc-x2)/b0)); e=y-x1
        x1+=(b0*u+x2+l1*e)*Ts; x2+=Ts*l2*e
        ua=0 if abs(u)<dead else u
        if ua and tm is None: tm=t
        y+=b_true*ua*Ts; d=math.degrees(y); peak=max(peak,d)
        if tin is None and abs(d-step)<0.3: tin=t
        t+=Ts
    return tm,tin,peak
for bt,name in ((0.1745,"10 deg/s (sim)"),(0.05,"10 mm/s @200mm")):
  for b0 in (20,2,bt):
    tm,tin,p=run(b0,bt)
    print(f"{name:16} b0={b0:<7.4g} first move {tm:.2f}s  within 0.3deg {tin if tin is None else round(tin,2)}s  peak {p:.2f} deg (step 2)")
