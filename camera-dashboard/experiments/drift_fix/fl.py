import sys,pickle,cv2,numpy as np,time
sys.path.insert(0,r'C:\Users\Krish\Downloads\mine-rover (2)\rover_core')
K,S=pickle.load(open(sys.argv[1],'rb'));S=S if isinstance(S[0],list) else [S]
cv2.setNumThreads(4);Ki=np.linalg.inv(K);t0=time.time()
def hp(g):
    g=g.astype(np.float32);return g-cv2.GaussianBlur(g,(0,0),6)
def pre(k):
    return cv2.resize(hp(k.gray),None,fx=.5,fy=.5,interpolation=cv2.INTER_AREA)
D=np.diag([.5,.5,1.]);Kh=D@K;Khi=np.linalg.inv(Kh)
gx,gy=np.meshgrid(np.arange(60,260,2.),np.arange(115,178,2.));P=np.stack([gx.ravel(),gy.ravel(),np.ones(gx.size)]);ray=Khi@P
hs=np.exp(np.linspace(np.log(.03),np.log(4),90))     # step / height
def ncc(a,b,m):
    n=m.sum(1);n1=np.maximum(n,1);am=(a*m).sum(1)/n1;bm=(b*m).sum(1)/n1
    A=(a-am[:,None])*m;B=(b-bm[:,None])*m
    s=(A*B).sum(1)/np.sqrt((A*A).sum(1)*(B*B).sum(1)+1e-6);s[n<.35*m.shape[1]]=0;return s
def curve(ki,kj,gi,gj,up):
    R=kj.R@ki.R.T;t=kj.t_wc-R@ki.t_wc;L=np.linalg.norm(t);n=-(ki.R@up)  # down in cam i
    dn=n@ray;ok=dn>.08
    # X=ray*h/dn ; in units h=1, t=u*r
    q0=Kh@(R@ray);qt=Kh@(t/L)
    z=q0[2][None]+hs[:,None]*dn[None]*qt[2];x=(q0[0][None]+hs[:,None]*dn[None]*qt[0])/np.maximum(z,1e-3);y=(q0[1][None]+hs[:,None]*dn[None]*qt[1])/np.maximum(z,1e-3)
    m=ok[None]&(z>.05)&(x>1)&(y>1)&(x<gj.shape[1]-2)&(y<gj.shape[0]-2)
    b=cv2.remap(gj,x.astype(np.float32),y.astype(np.float32),1);a=np.broadcast_to(gi[P[1].astype(int),P[0].astype(int)],b.shape)
    return ncc(a,b,m.astype(np.float32)),L
for s in S:
    if len(s)<20: continue
    g=[pre(k) for k in s];u0=np.mean([-k.R[1] for k in s],0);u0/=np.linalg.norm(u0)
    f=s[0].R[2]-(s[0].R[2]@u0)*u0;f/=np.linalg.norm(f);l=np.cross(u0,f)
    for (a,b) in ((s[0].t,36),(39,57),(60,90)):
        idx=[i for i in range(len(s)-1) if a<=s[i].t<b]
        if len(idx)<8: continue
        u1=np.mean([-s[i].R[1] for i in idx],0);u1/=np.linalg.norm(u1);f=s[idx[0]].R[2];f=f-(f@u1)*u1;f/=np.linalg.norm(f);l=np.cross(u1,f)
        sub=idx[::max(1,len(idx)//14)];best=(-1,)
        for p in range(-24,25,4):
            for r in range(-6,7,3):
                u=u1+np.tan(np.radians(p))*f+np.tan(np.radians(r))*l;u/=np.linalg.norm(u)
                sc=np.mean([curve(s[i],s[i+1],g[i],g[i+1],u)[0].max() for i in sub])
                if sc>best[0]:best=(sc,p,r,u)
        print(f'{s[0].t:.0f}-{s[-1].t:.0f}s part {a:.0f}-{b}: pitch {best[1]} roll {best[2]} ncc {best[0]:.2f}')
        print('  ',[(round(s[i].t,1),round(float(hs[c.argmax()]),2),round(float(c.max()),2),'v/h',round(float(hs[c.argmax()]/(s[i+1].t-s[i].t)),2),'mapH',round(L/hs[c.argmax()],2)) for i in sub for c,L in [curve(s[i],s[i+1],g[i],g[i+1],best[3])]])
print('t',round(time.time()-t0))
