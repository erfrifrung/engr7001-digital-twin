"""Ray-traced depth images of a test table (board, two blocks on it, a hand) from three cameras, for test_integration.py."""
import sys, math, numpy as np
sys.path.insert(0, __import__('os').path.dirname(__import__('os').path.abspath(__file__)))
import depth_objects as do
rng=np.random.default_rng(3)
def Rz(a): c,s=math.cos(a),math.sin(a); return np.array([[c,-s,0],[s,c,0],[0,0,1]])
TRUTH=[('board',np.array([0.45,0.0,0.006]),10,np.array([0.30,0.20,0.012])),
       ('block A',np.array([0.42,0.04,0.0195]),30,np.array([0.075,0.025,0.015])),
       ('block B',np.array([0.52,-0.05,0.0195]),-20,np.array([0.075,0.025,0.015]))]
boxes=[(n,c,Rz(math.radians(a)),s) for n,c,a,s in TRUTH]
spheres=[(np.array([0.27,0.27,0.02]),0.035),(np.array([0.30,0.25,0.03]),0.03),(np.array([0.24,0.29,0.015]),0.025),(np.array([0.32,0.30,0.012]),0.02)]
def look_at(eye,target,up=(0,0,1)):
    z=np.array(target,float)-eye; z/=np.linalg.norm(z); x=np.cross(z,up)
    if np.linalg.norm(x)<1e-6: x=np.cross(z,(1,0,0))
    x/=np.linalg.norm(x); y=np.cross(z,x); return np.column_stack([x,y,z])
W,H,F=848,480,600.0; K=[F,0,W/2,0,F,H/2,0,0,1]
def render(eye,target,up=(0,0,1)):
    R=look_at(np.array(eye,float),target,up); v,u=np.mgrid[0:H,0:W]
    d=np.stack([(u-W/2)/F,(v-H/2)/F,np.ones_like(u,float)],-1).reshape(-1,3); D=d@R.T; O=np.array(eye,float)
    t=np.full(len(D),np.inf); tp=-O[2]/D[:,2]; t=np.where(tp>0,tp,t)
    for _,c,Rb,s in boxes:
        o=(O-c)@Rb; dd=D@Rb; h=s/2
        with np.errstate(divide='ignore',invalid='ignore'): t1=(-h-o)/dd; t2=(h-o)/dd
        tn=np.nanmax(np.minimum(t1,t2),1); tf=np.nanmin(np.maximum(t1,t2),1); hit=(tn<=tf)&(tf>0); t=np.where(hit&(tn<t),tn,t)
    for c,r in spheres:
        oc=O-c; b=D@oc; cc=oc@oc-r*r; a=np.einsum('ij,ij->i',D,D); disc=b*b-a*cc
        th=(-b-np.sqrt(np.maximum(disc,0)))/a; hit=(disc>0)&(th>0); t=np.where(hit&(th<t),th,t)
    return t.reshape(H,W)+rng.normal(0,0.0008,(H,W)),R,np.array(eye,float)
CAMS={'tripod':((0.98,-0.62,0.58),(0.40,0,0),(0,0,1)),'third':((0.40,0.70,0.60),(0.40,0,0),(0,0,1)),
      'wrist':((0.40,0.03,0.42),(0.40,0.03,0),(-1,0,0))}
def run(names):
    P=[]
    for n in names:
        eye,tgt,up=CAMS[n]; dep,R,t=render(eye,tgt,up); P.append(do.depth_to_points(dep,K)@R.T+t)
    P=np.concatenate(P); z0=do.table_height(P[:,2],0.003); region=(0.05,0.85,-0.45,0.45)
    hm=do.height_map(P,region)-z0; return do.find_objects(hm,region),hm
if __name__=='__main__':
    for names in (['tripod'],['tripod','third','wrist']):
        objs,hm=run(names)
        print(f'--- cameras: {", ".join(names)}: {len(objs)} objects')
        for o in objs:
            print(f"  {o['kind']:6s} {o['lx']*1000:4.0f} x {o['ly']*1000:4.0f} mm, {o['bottom']*1000:4.1f} -> {o['top']*1000:5.1f} mm, at ({o['cx']:.3f}, {o['cy']:.3f}), yaw {math.degrees(o['yaw'])%180:5.1f}")
    print('truth: board 300 x 200 x 12 at (0.450, 0.000) yaw 10 | blocks 75 x 25, top 27 mm, at (0.420, 0.040) yaw 30 and (0.520, -0.050) yaw 160 | hand around (0.28, 0.27)')
