import sys,numpy as np
def load(p):
    a=np.genfromtxt(p,delimiter=',',skip_header=1,invalid_raise=False); return a[:,0],a[:,1],a[:,2:].reshape(len(a),6,6)
def nearest(t0,t,): return np.argmin(abs(t-t0))
def analyse(d,kind,verbose=True):
    t,s,q=load(d+'/poses.csv'); P=q[:,:,:3]; E=q[:,:,3:]; out={}
    ch=[(t[i],int(s[i])) for i in range(len(s)) if i==0 or s[i]!=s[i-1]]
    fin=16 if kind=='full' else 9
    ends=[x for x,y in ch if y==fin]; td=ends[0] if ends else None
    out['S1']=td is not None and td<600
    # moving phases
    ph=[('1',[0],3,8 if kind=='full' else 0),('4',[3],10,15)] if kind=='full' else [('1+4',[0,3],3,8)]
    ok2=True; txt=[]
    for name,mv,a,b in ph:
        m=(s>=a)&(s<b if kind=='full' else s<8)
        if not m.any(): ok2=False; continue
        st=[i for i in range(6) if i not in mv]
        dmin=np.min([np.linalg.norm(P[m][:,i]-P[m][:,j],axis=1) for i in mv for j in st],axis=0).max()
        D=np.array([np.linalg.norm(P[m][:,i]-P[m][:,j],axis=1) for x,i in enumerate(st) for j in st[x+1:]])
        var=abs(D-D[:,:1]).max(); ok2&=dmin>.45 and var<.05; txt.append(f'unit {name}: clear by {dmin:.2f} m, others change {var*100:.1f} cm')
    out['S2']=ok2
    err=np.nan
    if td is not None and t[-1]>=td+10:
        k=nearest(td+10,t); y=np.deg2rad(E[k,2,0]); R=np.array([[np.cos(y),np.sin(y)],[-np.sin(y),np.cos(y)]])
        rel=(P[k,:,:2]-P[k,2,:2])@R.T
        w=.35; want=np.array([[w,0],[-w,0],[0,0],[w,-w],[-w,-w],[0,-w]])
        # unit 5 left of 6, 2 left of 3 (as at the start), 1 right of 3, 4 below 1
        e=np.linalg.norm(rel-want,axis=1); err=e.max(); out['rel']=np.round(rel,3).tolist(); out['yaw']=np.round(E[k,:,0],1).tolist()
        out['S3']=bool(err<.05)
    else: out['S3']=False
    m=t>=2; h=abs(P[m][:,:,2]-5).max(); tilt=abs(E[m][:,:,1:]).max()
    out['S4']=bool(h<.5 and tilt<20 and np.isfinite(q).all())
    print(f"{d}: dock end t={td}, last t={t[-1]:.1f} | S1 {out['S1']} | S2 {out['S2']} ({'; '.join(txt)}) | S3 {out['S3']} (max {err*100:.1f} cm) | S4 {out['S4']} (height dev {h*100:.1f} cm, tilt {tilt:.1f} deg)")
    if verbose:
        print('  states',ch); print('  rel to unit 3',out.get('rel')); print('  yaw',out.get('yaw'))
        y3=np.rad2deg(np.unwrap(np.deg2rad(E[:,2,0])))
        for st in ((8,9),(15,16)) if kind=='full' else ((8,9),):
            z=[x for x,y in ch if y>=st[1]][:1]
            if z: k=nearest(z[0],t); w=(t>z[0]-3)&(t<z[0]+10); print(f'  yaw unit 3 at dock {z[0]:.1f}s: {y3[k]:.2f}, after 10 s {y3[nearest(z[0]+10,t)]:.2f}, range in [-3,+10]s {y3[w].min():.2f}..{y3[w].max():.2f}')
        print(f'  yaw unit 3 whole run {y3.min():.2f}..{y3.max():.2f}; drift of unit 3 in the plane {np.linalg.norm(P[:,2,:2]-P[0,2,:2],axis=1).max():.3f} m')
    return out
if __name__=='__main__':
    for a in sys.argv[2:]: analyse(a,sys.argv[1])
