"""Compare odometry yaw change between consecutive RTAB-Map nodes with the
camera-measured rotation (ORB + essential matrix). Usage: yawcheck.py DB [maxpairs]"""
import sqlite3, struct, sys, math, numpy as np, cv2
db=sys.argv[1]; maxp=int(sys.argv[2]) if len(sys.argv)>2 else 400
K=np.array([[603.92,0,324.6],[0,603.84,243.85],[0,0,1]])
c=sqlite3.connect(f'file:{db}?mode=ro',uri=True)
nodes=c.execute('select id,map_id,stamp,pose from Node order by id').fetchall()
def yaw(p):
    f=struct.unpack('12f',p[:48]); return math.atan2(f[4],f[0])
orb=cv2.ORB_create(1500); bf=cv2.BFMatcher(cv2.NORM_HAMMING,crossCheck=True)
def img(i):
    r=c.execute('select image from Data where id=?',(i,)).fetchone()
    if not r or r[0] is None: return None
    return cv2.imdecode(np.frombuffer(r[0],np.uint8),0)
rows=[]; prev=None; feat={}
def kd(i):
    if i not in feat:
        im=img(i); feat.clear()
        feat[i]=orb.detectAndCompute(im,None) if im is not None else (None,None)
    return feat[i]
cand=[]
for a,b in zip(nodes,nodes[1:]):
    if a[1]!=b[1]: continue
    dy=(yaw(b[3])-yaw(a[3])+math.pi)%(2*math.pi)-math.pi
    cand.append((a,b,dy))
# prefer pairs with motion; keep some static ones
mov=[x for x in cand if abs(x[2])>math.radians(2)]
sta=[x for x in cand if abs(x[2])<=math.radians(2)][::max(1,len(cand)//100)]
sel=sorted((mov[:maxp]+sta[:60]),key=lambda x:x[0][0])
for a,b,dy in sel:
    ia,ib=img(a[0]),img(b[0])
    if ia is None or ib is None: continue
    ka,da=orb.detectAndCompute(ia,None); kb,db_=orb.detectAndCompute(ib,None)
    if da is None or db_ is None or len(ka)<30 or len(kb)<30: continue
    m=bf.match(da,db_)
    if len(m)<30: continue
    pa=np.float32([ka[x.queryIdx].pt for x in m]); pb=np.float32([kb[x.trainIdx].pt for x in m])
    E,mask=cv2.findEssentialMat(pa,pb,K,cv2.RANSAC,0.999,1.0)
    if E is None or E.shape!=(3,3): continue
    n,R,t,mk=cv2.recoverPose(E,pa,pb,K,mask=mask)
    if n<25: continue
    # camera optical: y down. base yaw (z up) = -rotation about optical y. R maps a->b coords => motion is R^T
    vy=-math.atan2(-R[2,0],R[0,0])  # rotation about y of R^T... sign fixed by fit below
    rows.append((a[0],b[2]-a[2],dy,vy,n))
A=np.array(rows)
if len(A)==0: print('no pairs'); sys.exit()
s=np.sign(np.sum(A[:,2]*A[:,3])) or 1; A[:,3]*=s
mov=A[np.abs(A[:,3])>math.radians(3)]
print(db.split('/')[-1],'pairs',len(A),'moving',len(mov))
if len(mov):
    k=np.sum(mov[:,2]*mov[:,3])/np.sum(mov[:,3]**2)
    err=np.degrees(mov[:,2]-mov[:,3])
    print('odom/visual yaw scale %.3f ; per-step err deg: mean %.2f median|.| %.2f p90|.| %.2f ; dt median %.2fs'%(k,err.mean(),np.median(abs(err)),np.percentile(abs(err),90),np.median(mov[:,1])))
    print('sum visual yaw %.0f deg, sum odom yaw %.0f deg (signed); abs %.0f vs %.0f'%(np.degrees(mov[:,3].sum()),np.degrees(mov[:,2].sum()),np.degrees(abs(mov[:,3]).sum()),np.degrees(abs(mov[:,2]).sum())))
st=A[np.abs(A[:,3])<=math.radians(1)]
if len(st): print('visually static pairs',len(st),'odom yaw there: median|.| %.2f deg'%np.degrees(np.median(abs(st[:,2]))))
np.savetxt(sys.argv[1].split('/')[-1]+'.yaw.csv',A,delimiter=',',fmt='%.5f')
