import sys,pickle,cv2,time,numpy as np
sys.path[:0]=[r'C:\Users\Krish\Downloads\mine-rover (2)\rover_core',r'C:\Users\Krish\Downloads\mine-rover (2)\scripts']
from rover_core import visual_mapping as vm
import video_to_mission as v
h=float(sys.argv[2]);K=vm.intrinsics(848,478,h)*(640/848);K[2,2]=1
vo=vm.VisualOdometry(K);t0=time.time()
for i,(t,im) in enumerate(v.read_frames(sys.argv[1])):
    if i%2==0: vo.add(t,cv2.resize(im,(640,361),interpolation=cv2.INTER_AREA))
try: vo.finish()
except Exception as e: print(e)
for s in vo.segments:
    e=np.concatenate([np.linalg.norm(vm._project(K,q.R,q.t_wc,vo.X[q.ids])[0]-q.uv,axis=1) for q in s]);e=e[np.isfinite(e)&(e<3)]
    y=np.unwrap([np.degrees(np.arctan2(q.R[2,0],q.R[2,2])) for q in s],period=360)
    print(h,len(s),round(s[0].t,1),round(s[-1].t,1),'rms',round(float(np.sqrt((e**2).mean())),3),'yaw',[(T,round(float(np.interp(T,[q.t for q in s],y)),1)) for T in (2,20,30,42,50,65,80) if s[0].t<T<s[-1].t])
print('t',round(time.time()-t0));pickle.dump((K,vo.segments),open(f's_{h:g}.pkl','wb'))
