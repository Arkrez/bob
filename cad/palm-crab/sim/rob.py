from walk import run
import itertools
from concurrent.futures import ProcessPoolExecutor as P
C=dict(fwd=(0,-80,0),back=(0,80,0),right=(80,0,0),spin=(0,0,1.2))
J=[]
for n,c in C.items():
    for lab,k in dict(slick=dict(mu=.4),grippy=dict(mu=1.1),weak=dict(torque=.02),veryweak=dict(torque=.015),heavy=dict(mass=1.35),slope6=dict(slope=6),fast=dict(T=.3),long=dict(T=.8,lift=28)).items(): J.append((n,lab,c,k))
def f(j): return j[0],j[1],run(j[2],**j[3])
if __name__=='__main__':
    with P(4) as p:
        for a,b,r in p.map(f,J): print(a,b,{k:float(v) for k,v in r.items()})
