"""Independent mathematical regressions; not a ROS/PCL/Eigen build.
Run: python3 tests/test_review_math.py (NumPy and SciPy required for tests only).
"""
import numpy as np
from scipy.spatial.transform import Rotation as Rot

rng = np.random.default_rng(826)
P = rng.normal(size=(10000,3))*2
err, mineig = 0., np.inf
for p in P:
    r = np.linalg.norm(p); u = p/r
    a = np.array([1.,1.,-(u[0]+u[1])/u[2]])
    a /= np.linalg.norm(a)
    b = np.cross(a,u); b /= np.linalg.norm(b)
    N = np.column_stack((a,b))
    H = np.array([[0,-u[2],u[1]],[u[2],0,-u[0]],[-u[1],u[0],0]])
    A = r*H@N
    q = np.sin(np.deg2rad(.05))**2
    old = .02**2*np.outer(u,u)+q*A@A.T
    new = .02**2*np.outer(u,u)+r*r*q*(np.eye(3)-np.outer(u,u))
    err = max(err,np.linalg.norm(old-new)/np.linalg.norm(old))
    mineig = min(mineig,np.linalg.eigvalsh(new)[0])
assert err < 1e-12 and mineig >= 0
print("covariance samples=10000 max_rel_error=%.4g min_eig=%.4g" % (err,mineig))

max_error = 0.
for i in range(1000):
    R = Rot.from_rotvec(rng.normal(size=3)).as_matrix()
    w,a,p,v,g = rng.normal(size=(5,3))
    dt = rng.uniform(.001,.02)
    ac = R@a+g
    Rt = R@Rot.from_rotvec(w*dt).as_matrix()
    vt = v+ac*dt; pt = p+v*dt+ac*dt*dt/2
    Rh = Rt@Rot.from_rotvec(-w*dt).as_matrix()
    ach = Rh@a+g
    vh = vt-ach*dt; ph = pt-vt*dt+ach*dt*dt/2
    max_error = max(max_error,np.max(abs(Rh-R)),np.max(abs(vh-v)),np.max(abs(ph-p)))
assert max_error < 1e-12
print("inverse nominal IMU steps=1000 max_abs_error=%.4g" % max_error)

t = np.array([0.,.005,.01,.015,.02,.025])
begin,end = .002,.023
values = 2*t+3
seg = np.r_[begin,t[(t>begin)&(t<end)],end]
meas = np.interp(seg,t,values)
integral = np.sum(np.diff(seg)*(meas[:-1]+meas[1:])/2)
expected = end**2-begin**2+3*(end-begin)
assert abs(integral-expected)<1e-14
assert abs(np.diff(seg).sum()-(end-begin))<1e-14
print("clipped interval duration=%.6f integral=%.9f expected=%.9f" %
      (np.diff(seg).sum(),integral,expected))

M = rng.normal(size=(15,15)); C = M@M.T
R = Rot.from_rotvec([.7,-.2,1.2]).as_matrix()
A = np.eye(15); A[3:6,3:6]=R; A[6:9,6:9]=R
Cp = A@C@A.T
assert np.max(abs(np.linalg.eigvalsh(Cp)-np.linalg.eigvalsh(C)))<1e-10
print("frame covariance orthogonal congruence: PASS")
assert np.floor([-2.,-1.,-.1,0.,.1,1.]).astype(int).tolist()==[-2,-1,-1,0,0,1]
print("floor boundaries: PASS")
