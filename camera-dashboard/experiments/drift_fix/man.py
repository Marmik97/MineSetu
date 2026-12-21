import pickle,cv2,numpy as np,sys,time
sys.path.insert(0,r'C:\Users\Krish\Downloads\mine-rover (2)\rover_core')
K,S=pickle.load(open('s_61.pkl','rb'));ks=[k for s in S for k in s]
cv2.setNumThreads(4);lsd=cv2.createLineSegmentDetector();t0=time.time()
def lines(g):
    L=lsd.detect(g)[0];L=L.reshape(-1,4) if L is not None else np.zeros((0,4));n=np.hypot(L[:,0]-L[:,2],L[:,1]-L[:,3]);return L[n>25],n[n>25]
def normals(L,f,cx=320,cy=180.5):
    a=np.column_stack([(L[:,0]-cx)/f,(L[:,1]-cy)/f,np.ones(len(L))]);b=np.column_stack([(L[:,2]-cx)/f,(L[:,3]-cy)/f,np.ones(len(L))]);n=np.cross(a,b);return n/np.linalg.norm(n,axis=1,keepdims=True)
sig=np.sin(np.radians(.8));rob=lambda e:np.exp(-.5*(e/sig)**2)
P,Q=np.meshgrid(np.radians(np.arange(-40,41,1.)),np.radians(np.arange(-15,16,1.)));U=np.stack([np.sin(Q)*np.cos(P),-np.cos(Q)*np.cos(P),np.sin(P)],-1).reshape(-1,3)
def fit(L,w,f):
    n=normals(L,f);steep=np.abs(L[:,3]-L[:,1])>1.5*np.abs(L[:,2]-L[:,0])
    s=(rob(n[steep]@U.T)*w[steep,None]).sum(0);u=U[s.argmax()]
    for _ in range(3):
        r=rob(n[steep]@u)*w[steep];M=(n[steep]*r[:,None]).T@n[steep];v=np.linalg.eigh(M+1e-9*np.eye(3))[1][:,0];u=v*np.sign(v@u)
    z=np.array([0,0,1.]);f0=z-(z@u)*u;f0/=np.linalg.norm(f0);l=np.cross(u,f0)
    h=np.radians(np.arange(-45,45,.5));A=np.cos(h)[:,None]*f0+np.sin(h)[:,None]*l;B=-np.sin(h)[:,None]*f0+np.cos(h)[:,None]*l
    e=np.minimum(np.abs(n@A.T),np.abs(n@B.T));nv=np.abs(n@u)>.04
    q=(rob(e[nv])*w[nv,None]).sum(0);j=q.argmax()
    tot=w.sum();b1=(rob(n[nv]@A[j])*w[nv]).sum();b2=(rob(n[nv]@B[j])*w[nv]).sum()
    return s.max()/tot,q.max()/tot,u,np.degrees(h[j]),A[j],(b1/tot,b2/tot)
if __name__=='__main__':
    sub=ks[::4];LL=[lines(k.gray) for k in sub]
    for fov in range(50,77,3):
        f=320/np.tan(np.radians(fov/2));R=[fit(L,w,f) for L,w in LL if len(L)>15]
        both=[r for r in R if min(r[5])>.08]
        print(fov,'vert',round(np.mean([r[0] for r in R]),3),'horiz',round(np.mean([r[1] for r in R]),3),'corner-views',len(both),round(np.mean([r[0]+r[1] for r in both]),3) if both else '')
    f=K[0,0]
    for s in S:
        o=[]
        for k in s[::max(1,len(s)//26)]:
            L,w=lines(k.gray)
            if len(L)<15:continue
            r=fit(L,w,f);uw=k.R.T@r[2];d=k.R.T@r[4]
            o.append((round(k.t,1),len(L),round(r[0],2),round(r[1],2),'up',np.round(uw,2).tolist(),'axis',round(np.degrees(np.arctan2(d[0],d[2])),1),'b2',round(r[5][1],2)))
        print(*o,sep='\n');print('--')
    print(time.time()-t0)
