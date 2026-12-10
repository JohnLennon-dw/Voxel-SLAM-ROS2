"""Evaluate IMU-frame poses with a calibrated lever arm and no interpolation over gaps."""
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


def read_tum(file):
    rows = np.loadtxt(file,ndmin=2)
    if rows.shape[1]!=8 or not len(rows):
        raise ValueError(f"Invalid TUM shape in {file}")
    if not np.isfinite(rows).all() or np.any(np.diff(rows[:,0])<=0):
        raise ValueError(f"Nonfinite or unordered timestamps/values in {file}")
    if np.max(abs(np.linalg.norm(rows[:,4:],axis=1)-1))>1e-3:
        raise ValueError(f"Invalid quaternion in {file}")
    return rows


def convert_body(rows, imu_from_base):
    converted=rows.copy()
    orientation=Rotation.from_quat(rows[:,4:])
    converted[:,1:4]+=orientation.apply(imu_from_base[:3,3])
    converted[:,4:]=(orientation*Rotation.from_matrix(imu_from_base[:3,:3])).as_quat()
    return converted


def associate(est, ref, tolerance=.020, gap=.100):
    time=est[:,0]
    rt=ref[:,0]
    right=np.searchsorted(rt,time,side="left")
    left=np.clip(right-1,0,len(rt)-1)
    right=np.minimum(right,len(rt)-1)
    close=np.where(abs(time-rt[left])<=abs(time-rt[right]),left,right)
    delta=abs(time-rt[close])
    group=np.cumsum(np.r_[0,np.diff(rt)>gap])
    keep=(time>=rt[0]) & (time<=rt[-1]) & (delta<=tolerance)
    keep &= (group[left]==group[right]) | (delta<1e-6)
    pair=np.flatnonzero(keep)
    if len(pair)>1:
        # Retain the closest estimate if two estimates choose the same reference.
        best={}
        for j in pair:
            i=int(close[j])
            if i not in best or delta[j]<delta[best[i]]:
                best[i]=j
        pair=np.asarray(sorted(best.values()))
    return pair,close[pair],group[close[pair]]


def se3(origin, target):
    x,y=origin.mean(axis=0),target.mean(axis=0)
    u,s,v=np.linalg.svd((origin-x).T@(target-y))
    if s[1] <= max(1e-12,1e-10*s[0]):
        raise ValueError("Trajectory motion does not constrain a stable 3D rigid fit")
    sign=np.eye(3)
    sign[2,2]=np.linalg.det(v.T@u.T)
    rotation=v.T@sign@u.T
    return rotation,y-rotation@x


def rmse(x):
    return float(np.sqrt(np.mean(x*x))) if len(x) else None


def relative_pairs(time, reference_segments):
    j=np.clip(np.searchsorted(time,time+1.),1,len(time)-1)
    j=np.where(abs(time[j-1]-time-1)<abs(time[j]-time-1),j-1,j)
    segments=np.cumsum(np.r_[0,np.diff(time)>.25])
    valid=np.flatnonzero((abs(time[j]-time-1)<=.05) & (j>np.arange(len(j))) &
                         (reference_segments[j]==reference_segments) & (segments[j]==segments))
    return valid,j[valid],segments


def evaluate(est, ref, imu_from_base):
    e_idx,r_idx,segments=associate(est,ref)
    if len(e_idx)<3:
        return {"status":"NOT_VERIFIED","reason":"原始时间基准下的有效关联数不足",
                "matches":len(e_idx),"estimate_pose_count":len(est)}
    e=convert_body(est[e_idx],imu_from_base)
    r=ref[r_idx]
    ep,rp=e[:,1:4],r[:,1:4]
    rot,shift=se3(ep,rp)
    errors=np.linalg.norm(ep@rot.T+shift-rp,axis=1)
    rt=e[:,0]
    valid,partners,est_segments=relative_pairs(rt,segments)
    er,rr=Rotation.from_quat(e[:,4:]),Rotation.from_quat(r[:,4:])
    rpe_t=rpe_r=None
    if len(valid):
        te=er[valid].inv().apply(ep[partners]-ep[valid])
        tr=rr[valid].inv().apply(rp[partners]-rp[valid])
        d_rot=(rr[valid].inv()*rr[partners]).inv()*(er[valid].inv()*er[partners])
        rpe_t=rmse(np.linalg.norm(te-tr,axis=1))
        rpe_r=rmse(np.rad2deg(d_rot.magnitude()))
    contiguous=(np.diff(segments)==0)&(np.diff(est_segments)==0)
    transform=np.eye(4)
    transform[:3,:3],transform[:3,3]=rot,shift
    return {"status":"PASS","matches":len(e_idx),"estimate_pose_count":len(est),
        "association_coverage":len(e_idx)/len(est),"evaluation_time_range_s":[float(rt[0]),float(rt[-1])],
        "max_time_association_ms":float(np.max(abs(rt-r[:,0]))*1000),
        "time_association_tolerance_ms":20,"reference_gap_threshold_s":.1,
        "T_reference_world_from_estimate_world":transform.tolist(),
        "ate_rmse_m":rmse(errors),"ate_mean_m":float(errors.mean()),"ate_median_m":float(np.median(errors)),
        "ate_std_m":float(errors.std()),"ate_max_m":float(errors.max()),
        "estimate_length_m_associated":float(np.linalg.norm(np.diff(ep,axis=0),axis=1)[contiguous].sum()),
        "reference_length_m_associated":float(np.linalg.norm(np.diff(rp,axis=0),axis=1)[contiguous].sum()),
        "rpe_pairs":len(valid),"rpe_interval_s":1.,"rpe_interval_tolerance_s":.05,
        "rpe_translation_rmse_m":rpe_t, "rpe_rotation_rmse_deg":rpe_r}


def self_test():
    time=np.arange(121)*.05
    origin=np.column_stack((time,np.cos(time),np.sin(time)))
    rotations=Rotation.from_euler("z",time*.2)
    example=np.column_stack((time,origin,rotations.as_quat()))
    identity=np.eye(4)
    identical=evaluate(example,example,identity)
    moved=example.copy()
    rot=Rotation.from_euler("xyz",[.4,-.3,.7])
    moved[:,1:4]=rot.apply(origin)+np.array([.8,2.4,-7.])
    moved[:,4:]=(rot*rotations).as_quat()
    rigid=evaluate(moved,example,identity)
    moved[:,1:4]*=1.7
    scaled=evaluate(moved,example,identity)
    delayed=example.copy()
    delayed[:,0]+=100
    separate=evaluate(delayed,example,identity)
    # A sample lies within the nearest-neighbor tolerance of a gap edge.
    # The other bracket is in a different reference segment.
    gap_reference=example[(time<2)|(time>=2.10)]
    gap_probe=example[[0,1]].copy()
    gap_probe[:,0]=[1.96,2.09]
    g=evaluate(example,gap_reference,identity)
    assert len(associate(gap_probe,gap_reference)[0])==0
    # Recreate the set of eligible one-second pairs and check gap membership.
    ei,_,segments=associate(example,gap_reference)
    a,b,_=relative_pairs(example[ei,0],segments)
    unsafe_a,unsafe_b,_=relative_pairs(example[ei,0],np.zeros(len(segments),dtype=int))
    cross_gap_pairs=int((segments[unsafe_a]!=segments[unsafe_b]).sum())
    assert cross_gap_pairs>0 and np.all(segments[a]==segments[b])
    assert g["matches"]==len(gap_reference) and len(a)==g["rpe_pairs"] and len(a)>0
    lever=np.eye(4)
    lever[:3,3]=[0,0,-.4612]
    check=example[[0,1]].copy()
    check[:,1:4]=0
    check[:,4:]=Rotation.from_euler("y",[0,90],degrees=True).as_quat()
    points=convert_body(check,lever)[:,1:4]
    assert np.allclose(points,[[0,0,-.4612],[-.4612,0,0]])
    for metric in (identical,rigid):
        assert metric["ate_rmse_m"]<1e-10 and metric["rpe_translation_rmse_m"]<1e-10
        assert metric["rpe_rotation_rmse_deg"]<1e-8
    assert scaled["ate_rmse_m"]>.1 and separate["matches"]==0
    return {"status":"PASS","identical":identical,"rigid":rigid,"scaled":scaled,
            "no_overlap":separate,"reference_gap":dict(g,rejected_cross_gap_rpe_pairs=cross_gap_pairs),
            "rotated_lever_arm_m":points.tolist()}


def evaluate_case(case, info, metrics):
    if not info["reference_path"]:
        return {"status":"N/A","reason":"Driving 无独立参考轨迹"}
    tf=info["T_imu_from_base_link"]
    if tf is None:
        return {"status":"NOT_VERIFIED","reason":"LRAT 融合参考轨迹的物理主体待确认",
                "reference_fingerprint":info["reference_fingerprint"]}
    ref=read_tum(Path(info["reference_path"]))
    scores={}
    for name in ("online","map_online","global"):
        path=case/f"trajectory_{name}.tum"
        if not path.is_file():
            continue
        frames=metrics["pose_frames"].get(name,["map","imu_link"] if name=="global" else [])
        if not frames or frames[-1]!="imu_link":
            scores[name]={"status":"NOT_VERIFIED","reason":f"未知的位姿主体 {frames}"}
            continue
        if metrics["resets"]:
            scores[name]={"status":"NOT_VERIFIED","reason":"重置后需分段评价；最终优化会话不能代表完整序列"}
            continue
        try:
            scores[name]=evaluate(read_tum(path),ref,np.array(tf))
            scores[name]["pose_frames"]=frames
        except ValueError as exc:
            scores[name]={"status":"NOT_VERIFIED","reason":str(exc)}
    required={"online","global"} if metrics["method"]=="M0" else {"online","map_online","global"}
    status="PASS" if required.issubset(scores) and all(scores[n]["status"]=="PASS" and scores[n].get("rpe_pairs",0)>0 for n in required) else "PARTIAL"
    return {"status":status,"reference_type":"OptiTrack","reference_body":"base_link",
            "protocol":"Nearest neighbor at original timestamps, gap rejection, separate rigid SE(3) alignment for each trajectory, one-second RPE",
            "T_imu_from_base_link":tf,"trajectories":scores,
            "reference_fingerprint":info["reference_fingerprint"]}
