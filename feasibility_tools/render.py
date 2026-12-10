"""Reconstruct final scans in small batches, and render with a shared metric camera."""
import json
from pathlib import Path
import shutil
import sys
from time import monotonic

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation

from data import ROOT, RESULTS, TEMP, write_json

COLORS = {"M0":"#e69f00", "M1":"#56b4e9", "M1G":"#0072b2", "D":"#cc79a7",
          "M2":"#009e73", "M3":"#d55e00", "M4":"#f0e442", "M2P":"#007c91", "M4P":"#8b5cf6", "M2L":"#007a55", "M4L":"#985b29"}
DARK = "#101921"
SLATE = "#bad0df"


def read_poses(path):
    return np.loadtxt(path, ndmin=2, usecols=range(8)) if path.is_file() else np.empty((0,8))


def read_scan(path):
    with path.open("rb") as scan:
        header = {}
        for line in scan:
            key, _, value = line.decode("ascii").strip().partition(" ")
            header[key] = value
            if key == "DATA":
                break
        if (header.get("FIELDS"), header.get("SIZE"), header.get("TYPE"), header.get("DATA")) != (
                "x y z intensity", "4 4 4 4", "F F F F", "binary"):
            raise ValueError(f"Unexpected PCD layout: {path}")
        values = np.fromfile(scan, dtype="<f4").reshape(-1,4)[:, :3]
    if len(values) != int(header["POINTS"]) or not np.isfinite(values).all():
        raise ValueError(f"Invalid PCD points: {path}")
    return values


def reconstruct(key, name):
    case = RESULTS / key / name
    root = TEMP / "maps" / key / name
    if (root/"render_points.npz").exists():
        return
    if not (case/"trajectory_global.tum").exists():
        return
    pairs = []
    nonmatching = []
    for pose_file in sorted((root/"maps").glob("*/alidarState.txt")):
        poses = read_poses(pose_file)
        paths = sorted(pose_file.parent.glob("*.pcd"), key=lambda path:int(path.stem))
        if len(poses) != len(paths) or [int(p.stem) for p in paths] != list(range(len(poses))):
            nonmatching.append({"session":pose_file.parent.name,"poses":len(poses),"pcds":len(paths)})
            continue
        if not np.isfinite(poses).all():
            raise ValueError(f"Invalid final poses: {pose_file}")
        rots = Rotation.from_quat(poses[:,4:8]).as_matrix()
        pairs.extend(zip(paths,poses,rots))
    if not pairs or nonmatching:
        write_json(case/"map_statistics.json", {"status":"unavailable","pose_pcd_mismatches":nonmatching})
        return
    approximate_total = sum((p.stat().st_size-200)//16 for p,_,_ in pairs)
    stride = max(1, int(approximate_total / 200_000))
    size = 0
    sample = []
    start = monotonic()
    min_xyz, max_xyz = np.full(3,np.inf), np.full(3,-np.inf)
    for path, pose, rot in pairs:
        src = read_scan(path)
        world = src @ rot.T + pose[1:4]
        if len(world):
            min_xyz = np.minimum(min_xyz,world.min(axis=0))
            max_xyz = np.maximum(max_xyz,world.max(axis=0))
            # Keep the phase across scan boundaries to avoid a scan-dependent stride.
            sample.append(world[(-size) % stride::stride].astype("<f4"))
        size += len(src)
    if not size:
        raise ValueError("No final map points")
    cloud = np.concatenate(sample)
    np.savez_compressed(root/"render_points.npz", xyz=cloud)
    write_json(case/"map_statistics.json", {
        "status":"reconstructed", "source":"Native IMU-local PCD fragments transformed by their indexed final GBA poses",
        "scan_count":len(pairs), "points":size, "valid_points":size, "render_points":len(cloud), "stride":stride,
        "matched_poses":len(pairs),"unmatched_fragments":0,
        "wall_s":monotonic()-start,
        "original_min_xyz_m":min_xyz.tolist(), "original_max_xyz_m":max_xyz.tolist(),
    })



def render_session_archives(case, maps, archives):
    """Diagnostic screenshots in independent local gauges, never a global map."""
    output=case/"session_maps"
    output.mkdir(exist_ok=True)
    evidence=[]
    for entry in archives:
        name=entry["name"]
        record=dict(session=name,pcds=entry["pcds"],status="FAIL",
                    coordinate_frame="independent session gauge; pre-final-GBA")
        evidence.append(record)
        poses=read_poses(maps/name/"session_local_poses.txt")
        paths=sorted((maps/name).glob("*.pcd"),key=lambda p:int(p.stem))
        if (not len(poses) or len(poses)!=len(paths) or
            [int(p.stem) for p in paths]!=list(range(len(poses))) or
            not np.isfinite(poses).all() or np.any(np.diff(poses[:,0])<=0) or
            np.max(np.abs(np.linalg.norm(poses[:,4:8],axis=1)-1))>1e-3):
            record["reason"]="Invalid or incomplete session pose/PCD correspondence"
            continue
        rots=Rotation.from_quat(poses[:,4:8]).as_matrix()
        stride=max(1,sum(max(0,(p.stat().st_size-200)//16) for p in paths)//100000)
        points=[]; size=0
        low=np.full(3,np.inf); high=np.full(3,-np.inf)
        for p,pose,rot in zip(paths,poses,rots):
            world=read_scan(p)@rot.T+pose[1:4]
            if len(world):
                low=np.minimum(low,world.min(axis=0))
                high=np.maximum(high,world.max(axis=0))
                points.append(world[(-size)%stride::stride])
            size+=len(world)
        if not size or not points:
            record["reason"]="No valid map points"
            continue
        cloud=np.concatenate(points)
        if not len(cloud):
            record["reason"]="No render points"
            continue
        corners=np.array([[x,y,z] for x in (low[0],high[0]) for y in (low[1],high[1]) for z in (low[2],high[2])])
        colors=np.percentile(cloud[:,2],[2,98])
        if colors[1]-colors[0]<1e-6:
            colors+=np.array([-1,1])
        camera={}
        for label,view in CAMERAS.items():
            projected=corners@view.T
            bounds=axes_bounds(projected.min(axis=0),projected.max(axis=0))
            fig,ax=plt.subplots(figsize=(10,8),facecolor=DARK)
            try:
                draw(ax,cloud,poses[:,1:4],view,bounds,colors)
                ax.set_title(f"{case.name} / {name} · local session (not GBA)",color=SLATE)
                image=output/f"{name}_{label}.png"
                fig.savefig(image,dpi=100,facecolor=DARK)
                from PIL import Image
                with Image.open(image) as im:
                    im.verify()
                with Image.open(image) as im:
                    if im.width<600 or im.height<400 or im.convert("L").getextrema()[0]==im.convert("L").getextrema()[1]:
                        raise ValueError("Empty diagnostic rendering")
                camera[label]=dict(bounds_m=bounds,world_to_camera_rotation=view.tolist(),
                                   image=str(image.relative_to(case)))
            finally:
                plt.close(fig)
        record.update(status="PASS",points=size,render_points=len(cloud),stride=stride,
                      cameras=camera,min_xyz_m=low.tolist(),max_xyz_m=high.tolist())
    return evidence

def common_transform(pose, baseline):
    if not len(pose) or not len(baseline):
        return np.eye(3), np.zeros(3), None
    for ref in baseline:
        i = np.searchsorted(pose[:,0], ref[0])
        candidates = [n for n in (i-1,i) if 0<=n<len(pose)]
        j = min(candidates,key=lambda a:abs(pose[a,0]-ref[0]))
        if abs(pose[j,0]-ref[0]) < .006:
            rot = (Rotation.from_quat(ref[4:8]) * Rotation.from_quat(pose[j,4:8]).inv()).as_matrix()
            return rot, ref[1:4]-rot@pose[j,1:4], [float(ref[0]),float(pose[j,0])]
    return np.eye(3), np.zeros(3), None


def matrix(azimuth,elevation):
    a,e = np.deg2rad([azimuth,elevation])
    return np.array([[np.cos(a),np.sin(a),0],
                     [-np.sin(a)*np.sin(e),np.cos(a)*np.sin(e),np.cos(e)],
                     [np.sin(a)*np.cos(e),-np.cos(a)*np.cos(e),np.sin(e)]])


CAMERAS = {"overview":matrix(-30,36), "top":np.eye(3)}


def axes_bounds(low, high):
    center = (low+high)/2
    radius = max(float(np.max((high-low)[:2]))/2*1.06, .5)
    return [[float(c-radius),float(c+radius)] for c in center[:2]]


def draw(ax, points, trajectory, view, bounds, colors):
    ax.set_facecolor(DARK)
    if len(points):
        projected = points @ view.T
        idx = np.argsort(projected[:,2],kind="stable")
        ax.scatter(projected[idx,0],projected[idx,1],s=.65,c=points[idx,2],
                   cmap="viridis",vmin=colors[0],vmax=colors[1],
                   rasterized=True,edgecolors="none",alpha=.8)
    if len(trajectory):
        uv = trajectory @ view.T
        ax.plot(uv[:,0],uv[:,1],color="#fbdb6b",linewidth=.65,alpha=.9)
    ax.set_xlim(bounds[0])
    ax.set_ylim(bounds[1])
    ax.set_aspect("equal")
    ax.tick_params(colors=SLATE,labelsize=8)
    ax.xaxis.label.set_color(SLATE)
    ax.yaxis.label.set_color(SLATE)
    for spine in ax.spines.values():
        spine.set_color("#344451")
    ax.set_xlabel("m")
    ax.set_ylabel("m")


def assess_metrics(case, info):
    if info["reference_path"] is None:
        return {"status":"无参考轨迹"}
    if info["T_imu_from_base_link"] is None:
        return {"status":"融合参考轨迹主体待确认"}
    if not info["reference"]["finite"] or info["reference"]["nonmonotonic"]:
        return {"status":"参考轨迹无效"}
    est = read_poses(case/"trajectory_online.tum")
    if len(est)<3 or not np.isfinite(est).all() or np.any(np.diff(est[:,0])<=0):
        return {"status":"可关联的在线轨迹不足"}
    ref = np.loadtxt(info["reference_path"],ndmin=2)
    position = np.searchsorted(ref[:,0],est[:,0])
    left = np.maximum(position-1,0)
    right = np.minimum(position,len(ref)-1)
    choose = np.where(np.abs(ref[right,0]-est[:,0]) < np.abs(ref[left,0]-est[:,0]),right,left)
    dt = np.abs(ref[choose,0]-est[:,0])
    segments = np.cumsum(np.r_[0,np.diff(ref[:,0])>.1])
    match = (dt<=.02) & (est[:,0]>=ref[0,0]) & (est[:,0]<=ref[-1,0])
    # Exclude interior timestamps of reference gaps, including near either edge.
    match &= (segments[left]==segments[right]) | (dt<=1e-6)
    if match.sum()<3:
        return {"status":"20 ms 容差内的关联位姿不足","matched":int(match.sum())}
    e,r = est[match],ref[choose[match]]
    es,rs = Rotation.from_quat(e[:,4:8]),Rotation.from_quat(r[:,4:8])
    lever = np.array(info["T_imu_from_base_link"])
    xyz = e[:,1:4]+es.apply(lever[:3,3])
    es = es * Rotation.from_matrix(lever[:3,:3])
    reference = r[:,1:4]
    xc,yc = xyz.mean(axis=0),reference.mean(axis=0)
    u,s,vh = np.linalg.svd((xyz-xc).T@(reference-yc))
    if s[1]<=1e-9:
        return {"status":"轨迹几何不足以稳定估计 SE(3)","matched":len(e)}
    reflect = np.eye(3)
    reflect[2,2] = np.linalg.det(vh.T@u.T)
    rot = vh.T@reflect@u.T
    shift = yc-rot@xc
    errors = np.linalg.norm(xyz@rot.T+shift-reference,axis=1)
    esg = Rotation.from_matrix(rot)*es
    idx = np.searchsorted(e[:,0],e[:,0]+1)
    j = np.minimum(idx,len(e)-1)
    k = np.maximum(j-1,0)
    delta = lambda ind: abs(e[ind,0]-e[:,0]-1)
    j = np.where(delta(k)<delta(j),k,j)
    group = segments[choose[match]]
    valid_pairs = (delta(j)<=.05) & (j>np.arange(len(j))) & (group[j]==group)
    # Require continuous estimate coverage as well as continuous reference coverage.
    est_sections = np.cumsum(np.r_[0,np.diff(e[:,0])>.25])
    valid_pairs &= est_sections[j]==est_sections
    n = j[valid_pairs]
    m = np.flatnonzero(valid_pairs)
    te = esg[m].inv().apply((xyz[n]-xyz[m])@rot.T)
    tr = rs[m].inv().apply(reference[n]-reference[m])
    re = esg[m].inv()*esg[n]
    rr = rs[m].inv()*rs[n]
    def rmse(x):
        return float(np.sqrt(np.mean(x*x))) if len(x) else None
    return {
        "status":"已评价", "protocol":"在线 IMU 位姿右乘 T_imu_from_base_link；20 ms 最近邻；每组单一 SE(3)；RPE 1 ± 0.05 s；无跨缺口插值",
        "matched":len(e), "coverage_of_estimate":float(len(e)/len(est)), "coverage_of_input_scans":float(len(e)/info["lidar_frames"]),
        "ate_rmse_m":rmse(errors),"ate_mean_m":float(errors.mean()),"ate_median_m":float(np.median(errors)),
        "ate_max_m":float(errors.max()), "rpe_pairs":len(m), "rpe_trans_rmse_m":rmse(np.linalg.norm(te-tr,axis=1)),
        "rpe_rot_rmse_deg":rmse(np.rad2deg((rr.inv()*re).magnitude())),
        "T_reference_world_from_estimate_world": np.block([[rot,shift[:,None]],[np.array([[0,0,0,1]])]]).tolist(),
        "segments":[{"index":int(segment),"matched":int((group==segment).sum()),
                     "ate_rmse_m":rmse(errors[group==segment])} for segment in np.unique(group)],
    }


def split_positions(case, filename, xyz):
    boundaries = case/"trajectory_segments.json"
    if not boundaries.exists():
        return xyz
    segments = json.loads(boundaries.read_text()).get(filename,{}).get("pieces",[])
    indices = [p["start_index"] for p in segments[1:]]
    return np.insert(xyz,indices,np.nan,axis=0) if indices else xyz


def plot_trajectories(folder, trajectories):
    if not trajectories:
        return
    base = next((r for r in trajectories if r[1]=="M0"),trajectories[0])[2]
    comparison=folder/"comparison"
    results = []
    for case,mode,poses in trajectories:
        rot,t,stamp = common_transform(poses,base)
        aligned=poses[:,1:4]@rot.T+t
        transforms=[]
        if (case/"trajectory_segments.json").exists():
            segments=json.loads((case/"trajectory_segments.json").read_text())
            pieces=segments.get("trajectory_online.tum",{}).get("pieces",[])
            for piece in pieces:
                a,b=piece["start_index"],piece["end_index"]+1
                pose=poses[a:b]
                sr,st,paired=common_transform(pose,base)
                transforms.append(dict(start_index=a,end_index=b-1,matched_times_s=paired,
                                       rotation=sr.tolist() if paired else None,
                                       translation_m=st.tolist() if paired else None))
                if paired is None:
                    aligned[a:b]=np.nan
                else:
                    aligned[a:b]=pose[:,1:4]@sr.T+st
        results.append((mode,split_positions(case,"trajectory_online.tum",aligned)))
        write_json(case/"online_trajectory_alignment.json",{"matched_times_s":stamp,
            "rotation":rot.tolist(),"translation_m":t.tolist(),
            "display_segment_transforms":transforms})
        fig,ax = plt.subplots(figsize=(7,5))
        ax.plot(*split_positions(case,"trajectory_online.tum",poses[:,1:4])[:,:2].T,
                label="Online odometry",color="#0072b2")
        for filename,label in (("trajectory_map_online.tum","Online map pose"),
                               ("trajectory_global.tum","Final GBA pose")):
            other = read_poses(case/filename)
            if len(other) and np.isfinite(other).all():
                ax.plot(*split_positions(case,filename,other[:,1:4])[:,:2].T,label=label,linewidth=.8)
        ax.set(xlabel="x (m)",ylabel="y (m)",aspect="equal",title=f"{folder.name} / {mode}")
        ax.legend()
        fig.savefig(case/"trajectory.png",dpi=125)
        plt.close(fig)
    for dim in (2,3):
        fig = plt.figure(figsize=(8,6))
        ax = fig.add_subplot(projection="3d" if dim==3 else None)
        for mode,xyz in results:
            ax.plot(*xyz[:,:dim].T,color=COLORS[mode],label=mode,linewidth=1)
        ax.set(xlabel="x (m)",ylabel="y (m)",title=f"{folder.name} / online odometry")
        if dim == 3:
            ax.set_zlabel("z (m)")
            coords=np.vstack([xyz[np.isfinite(xyz).all(axis=1)] for _,xyz in results])
            if len(coords):
                ax.set_box_aspect(np.maximum(np.ptp(coords,axis=0),.1))
        else:
            ax.set_aspect("equal")
        ax.legend()
        fig.savefig(comparison/("trajectory_comparison.png" if dim==2 else "trajectory_comparison_3d.png"),dpi=130)
        plt.close(fig)


def render(key, *, selected=None, evaluate=True, update_acceptance=True):
    folder = RESULTS/key
    info = json.loads((folder/"dataset_info.json").read_text())
    cases = sorted(p.parent for p in folder.glob("*/metrics.json") if selected is None or p.parent.name in selected)
    overview = []
    trajectories = []
    for case in cases:
        statpath = case/"metrics.json"
        metrics = json.loads(statpath.read_text())
        mode = metrics["method"]
        if evaluate:
            metrics["reference_evaluation"] = assess_metrics(case,info)
            write_json(statpath,metrics)
        final = read_poses(case/"trajectory_global.tum")
        online = read_poses(case/"trajectory_online.tum")
        if np.isfinite(online).all() and len(online):
            trajectories.append((case,mode,online))
        if not len(final) or not np.isfinite(final).all():
            continue
        root = TEMP/"maps"/key/case.name
        if (root/"render_points.npz").is_file():
            with np.load(root/"render_points.npz") as arr:
                cloud = arr["xyz"]
            overview.append((case,mode,final,cloud))
    comparison = folder/"comparison"
    comparison.mkdir(exist_ok=True)

    if overview:
        anchor = next((entry for entry in overview if entry[1]=="M0"),overview[0])
        views = []
        for case,mode,final,cloud in overview:
            rot,shift,stamp = common_transform(final,anchor[2])
            transform = {"anchor_case":anchor[0].name,"matched_times_s":stamp,
                         "rotation":rot.tolist(),"translation_m":shift.tolist(),
                         "original_coordinate_frame":"alidarState.txt 的 map"}
            write_json(case/"map_alignment.json",transform)
            bound = json.loads((case/"map_statistics.json").read_text())
            lo,hi = bound["original_min_xyz_m"],bound["original_max_xyz_m"]
            # Include the full map's extrema, even if rendering uses a stride.
            corners = np.array([[x,y,z] for x in (lo[0],hi[0]) for y in (lo[1],hi[1]) for z in (lo[2],hi[2])])
            views.append((case,mode,cloud@rot.T+shift,final[:,1:4]@rot.T+shift,corners@rot.T+shift))
        z = np.concatenate([view[2][:,2] for view in views])
        colors = np.percentile(z,[2,98])
        if colors[1]-colors[0]<1e-6:
            colors += np.array([-1,1])
        for label,view in CAMERAS.items():
            corners = np.concatenate([r[4] for r in views])@view.T
            bounds = axes_bounds(corners.min(axis=0),corners.max(axis=0))
            write_json(folder/f"camera_{label}.json", {
                "world_to_camera_rotation":view.tolist(),"camera_projection":"orthographic",
                "bounds_m":bounds,"resolution_px":[1000,800],"points_area_pt2":.65,
                "background":DARK,"color_map":"viridis (aligned height)","height_color_limits_m":colors.tolist(),
                "anchor_case":anchor[0].name,"rendered_cases":[r[0].name for r in views]})
            for case,mode,cloud,path,_ in views:
                fig,ax = plt.subplots(figsize=(10,8),facecolor=DARK)
                draw(ax,cloud,path,view,bounds,colors)
                stats=json.loads((case/"map_statistics.json").read_text())
                metrics=json.loads((case/"metrics.json").read_text())
                partial = metrics.get("resets",0) or stats.get("scan_count",0)<metrics.get("map_fragment_count",0)
                title="partial optimized component" if partial else "final optimized map"
                ax.set_title(f"{key} / {mode}  ·  {title}",color=SLATE)
                fig.savefig(case/f"map_{label}.png",dpi=100,facecolor=DARK)
                plt.close(fig)
        columns = min(3,len(views))
        rows = (len(views)+columns-1)//columns
        fig,axs = plt.subplots(rows,columns,figsize=(4.5*columns,3.6*rows),squeeze=False,facecolor=DARK)
        for ax in axs.flat:
            ax.axis("off")
        for ax,(case,mode,*_) in zip(axs.flat,views):
            ax.imshow(plt.imread(case/"map_overview.png"))
            ax.set_title(mode,color=SLATE)
        fig.subplots_adjust(wspace=.02,hspace=.12)
        fig.savefig(comparison/"map_comparison.png",dpi=130,facecolor=DARK)
        plt.close(fig)
        for case,*_ in (views if update_acceptance else []):
            status_file = case/"acceptance.json"
            status = json.loads(status_file.read_text())
            status.update(status=status["runtime_status"],map_visualization="complete")
            write_json(status_file,status)
    plot_trajectories(folder,trajectories)


if __name__ == "__main__":
    case_key = sys.argv[1]
    for name in sys.argv[2:]:
        reconstruct(case_key,name)
    render(case_key)
