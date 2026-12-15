"""Local reproduction for the licensed d5389 excerpt; no media or camera data shipped here."""
import argparse
import csv
from functools import lru_cache
import json
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace

os.environ.setdefault("OMP_NUM_THREADS", "4")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
import numpy as np
import open3d as o3d

ROOT = Path(__file__).resolve().parents[1]
CASE = ROOT / "data/v4/case-d5389"
BASE = ROOT / "outputs/reconstruction/origin-d5389-0000-0719"
sys.path.insert(0, str(ROOT))
from src.reconstruction.dynamics import temporal_filter
from src.reconstruction.fusion import voxel_map, finish_cloud
from src.reconstruction.geometry import unproject, transform_points
from src.reconstruction.quality import sha256
from src.reconstruction.publish import publish_new
from src.reconstruction.settings import ReconstructionSettings


def inputs():
    # The case adapter binds the licensed depth encoding, frame keys and intrinsics.
    sys.path.insert(0, str(CASE))
    from inspect_case import H, W, K, frame_meta, poses, prepare, relative
    meta = json.loads((BASE/'fusion.json').read_text())
    aq = json.loads((CASE/'acquisition.json').read_text())
    for item in aq['sources']:
        if sha256(CASE/item['path']) != item['sha256']:
            raise ValueError('Licensed media prefix hash mismatch')
    n = 720
    if meta['frame_range'] != [0,n] or not np.allclose(K,meta['K_index_centres']):
        raise ValueError('Calibration or excerpt mismatch')
    cache = CASE/'cache-720'
    prepare(n,cache)
    codes = np.load(cache/'codes.npy',mmap_mode='r')
    ids = frame_meta(n)
    matrices, valid = poses(n)
    ts = matrices[ids]
    if sha256(BASE/'trajectory.csv') != meta['sha256']['trajectory.csv']:
        raise ValueError('Reference trajectory hash mismatch')
    with (BASE/'trajectory.csv').open() as f:
        rows = list(csv.DictReader(f))
    reference = np.array([[[float(r[f't{i}{j}']) for j in range(4)] for i in range(4)] for r in rows])
    if (codes.shape != (n,H,W) or not valid[ids].all() or not np.allclose(ts,reference)
            or not np.array_equal(ids,[int(r['camera_frame']) for r in rows])):
        raise ValueError('Source frames and reference camera keys differ')

    @lru_cache(maxsize=22)
    def depth(i):
        q = codes[i]
        z = relative(q)*meta['scale_m_per_relative']
        return np.where((q>0)&(q<=1020)&(z>=.4)&(z<=40), z, np.nan)
    return meta, ids, ts, K, H, W, depth


def fuse(dest):
    if dest.exists():
        raise FileExistsError(dest)
    meta, ids, ts, K, h, w, depth = inputs()
    opt = ReconstructionSettings(voxel_m=.12,sdf_trunc_m=.48,max_depth=40,min_depth=.4,
                                 offsets=(2,6),abs_m=.18,rel=.025,min_views=2)
    seq = SimpleNamespace(intr=SimpleNamespace(K=K,width=w,height=h),center=0.,color=False,
                          poses=dict(enumerate(ts)))
    vox = voxel_map(seq,opt)
    admitted = []
    for i,t in enumerate(ts):
        z = depth(i)
        proj = unproject(z,np.isfinite(z),K,center=0,z_min=.4,z_max=40,allow_empty=True)
        world = transform_points(proj.points,t)
        refs, used = [], {ids[i]}
        for d in opt.offsets:
            for j in (i-d,i+d):
                if 0<=j<len(ts) and ids[j] not in used:
                    used.add(ids[j])
                    refs.append((ts[j],depth(j)))
        keep,_ = temporal_filter(world,refs,K,0,opt.abs_m,opt.rel,opt.min_views)
        vox.add(world[keep],None)
        admitted.append(int(keep.sum()))
        if (i+1)%120==0:
            print(f'Fused {i+1}/{len(ts)} depth frames',flush=True)
    with (BASE/'frames.csv').open() as f:
        if admitted != [int(row['admitted']) for row in csv.DictReader(f)]:
            raise ValueError('Static observation selection differs from the reference')
    cloud, stats = finish_cloud(vox,opt)
    dest.parent.mkdir(parents=True,exist_ok=True)
    with TemporaryDirectory(dir=dest.parent) as tmp:
        stage = Path(tmp)/'cloud'; stage.mkdir()
        path = stage/'points.ply'
        if not o3d.io.write_point_cloud(str(path),cloud):
            raise OSError(path)
        check = o3d.io.read_point_cloud(str(path))
        if not np.array_equal(check.points,cloud.points):
            raise ValueError('XYZ point cloud failed PLY readback')
        report = dict(source_session=meta['source_session'],frame_range=meta['frame_range'],
                      input='calibrated depth observations; no TSDF or triangle mesh',
                      trajectory_sha256=meta['sha256']['trajectory.csv'],depth_sha256=sha256(CASE/'depth-prefix.hevc'),
                      calibration_scale=meta['scale_m_per_relative'],terms=meta['terms'],
                      voxel_m=opt.voxel_m,sor_std=opt.sor_std,**stats,admitted=sum(admitted),
                      points=len(cloud.points),ply_sha256=sha256(path))
        (stage/'cloud.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
        publish_new(stage,dest)
    print(report,flush=True)


def depth_report(scene, ids, poses, K, h, w, depth):
    from collections import Counter
    from src.visualization.proxy_depth import camera_rays, count_depth
    counts = Counter()
    for i in ids:
        rays = camera_rays(K,poses[i],w,h,5)
        counts.update(count_depth(scene.depth(rays),depth(i)[::5,::5]))
    counts['misses'] = counts['observed']-counts['hits']
    return dict(counts)


def make_stage(fit,out,*,front_penalty=2.,footprint_pad=.48):
    from src.reconstruction.point_primitives import build
    from src.visualization.proxy_depth import ProxyScene
    _, ids, poses, K, h, w, depth = inputs()
    _, unique = np.unique(ids,return_index=True)
    unique = np.sort(unique)
    select, check = unique[::15], unique[7::15]
    with TemporaryDirectory() as tmp:
        packet = Path(tmp)/'views.npz'
        k = K.copy(); k[:2] /= 5
        np.savez(packet,K=k,T_world_camera=poses[select],frame_ids=select,
                 depth_m=np.stack([depth(i)[::5,::5] for i in select]))
        report = build(fit,out,packet,front_penalty=front_penalty,footprint_pad=footprint_pad)
    scene = ProxyScene(out/'primitives.glb')
    counts = depth_report(scene, check, poses, K, h, w, depth)
    (out/'depth-check.json').write_text(json.dumps(dict(selection=select.tolist(),check=check.tolist(),
        metrics=counts,scope='Disjoint screening/check camera keys; both are input views of the fused point cloud.'),
        indent=2),encoding='utf-8')
    print(report['counts'],counts,flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('step',choices=['cloud','stage'])
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--fit',type=Path)
    parser.add_argument('--front-penalty',type=float,default=2.,help='Penalty for erroneous foreground hits (stage only)')
    parser.add_argument('--footprint-pad',type=float,default=.48,help='Plane boundary padding as a fraction of the cell width (stage only)')
    args = parser.parse_args()
    if args.step=='cloud':
        fuse(args.out)
    else:
        if args.fit is None:
            parser.error('stage needs --fit')
        make_stage(args.fit,args.out,front_penalty=args.front_penalty,footprint_pad=args.footprint_pad)


if __name__=='__main__':
    main()
