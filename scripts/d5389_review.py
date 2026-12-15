"""Render the local RGB/rough/white or RGB/white/point-RANSAC review; verify every encoded frame."""
import argparse
import csv
from fractions import Fraction
import json
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

os.environ.setdefault('OMP_NUM_THREADS','4')
os.environ.setdefault('OPENBLAS_NUM_THREADS','1')
import av
import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
CASE = ROOT/'data/v4/case-d5389'
BASE = ROOT/'outputs/reconstruction/origin-d5389-0000-0719'
sys.path[:0] = [str(ROOT),str(CASE)]
from src.reconstruction.quality import sha256
from src.reconstruction.publish import publish_new
from src.visualization.proxy_depth import ProxyScene,camera_rays
from src.visualization.studio_primitives import StudioPrimitives
from src.visualization.white_review import TOP,GAP,BOTTOM,RoughRGB,triptych,white_copy


def thumbs(canvas,w,h):
    return np.stack([cv2.resize(canvas[TOP:TOP+h,x:x+w],(64,36),interpolation=cv2.INTER_AREA)
                     for x in (0,w+GAP,2*(w+GAP))]).astype('f')


def render(dest, geom, ref):
    from inspect_case import visual_stream
    meta = json.loads((BASE/'fusion.json').read_text())
    w,h = meta['working_wh']; fps = meta['fps']; begin,end = meta['frame_range']
    K = np.array(meta['K_index_centres'])
    if begin!=0 or sha256(BASE/'trajectory.csv')!=meta['sha256']['trajectory.csv']:
        raise ValueError('Invalid review interval or trajectory')
    with (BASE/'trajectory.csv').open() as f:
        rows = list(csv.DictReader(f))
    if [int(r['frame']) for r in rows]!=list(range(end)):
        raise ValueError('Missing camera frames')
    poses = np.array([[[float(r[f't{i}{j}']) for j in range(4)] for i in range(4)] for r in rows])
    rgb_report = json.loads((CASE/'acquisition.json').read_text())
    rgb = CASE/'rgb-prefix.mp4'
    if sha256(rgb)!=next(v['sha256'] for v in rgb_report['sources'] if v['path']==rgb.name):
        raise ValueError('Original RGB hash mismatch')
    report = dict(pose_sha256=sha256(BASE/'trajectory.csv'),rgb_sha256=sha256(rgb))
    if geom:
        info = json.loads((geom/'parameters.json').read_text())
        if info.get('engine')!='pyRANSAC-3D' or sha256(geom/'primitives.glb')!=info['glb_sha256']:
            raise ValueError('Point primitive GLB hash mismatch')
        white_path = ref/'rough-white.glb'
        base_review = json.loads((ref/'review.json').read_text())
        if sha256(white_path)!=base_review['white_sha256']:
            raise ValueError('White reference hash mismatch')
        name = 'original-white-pyransac'
        labels = ('ORIGINAL / RGB','WHITE / SAME MESH','PYRANSAC-3D / PRIMITIVES')
        models = [s for s in info['candidates'] if s['accepted']]
        target = np.median(poses[:,:3,3]+9*poses[:,:3,2],axis=0)
        scene = StudioPrimitives(geom/'primitives.glb',models,target)
        report.update(engine=info['engine'],version=info['version'],input_cloud_sha256=info['input_cloud_sha256'],fit_sha256=info['fit_sha256'],
                      primitive_glb_sha256=info['glb_sha256'],counts=info['counts'])
        report['primitive_appearance'] = dict(material='uniform matte white',ground_grid=False)
    else:
        name = 'original-rough-white'
        labels = ('ORIGINAL / RGB','ROUGH / VERTEX COLOR','WHITE / SAME MESH')
        white_path = dest/'rough-white.glb'
        if any(sha256(BASE/f)!=meta['sha256'][f] for f in ('mesh.ply','mesh.glb')):
            raise ValueError('Rough model hash mismatch')
        report['white_geometry'] = white_copy(BASE/'mesh.glb',white_path)
        rough = RoughRGB(BASE/'mesh.ply')
    path = dest/(name+'.mp4')
    white = ProxyScene(white_path)
    cache, refs = {}, []
    with av.open(str(rgb)) as vid,av.open(str(path),'w',options={'movflags':'+faststart'}) as output:
        stream = output.add_stream('libx264',rate=fps)
        stream.width,stream.height,stream.pix_fmt = 3*w+2*GAP,TOP+h+BOTTOM,'yuv420p'
        stream.options = {'crf':'17','preset':'veryfast'}; stream.codec_context.thread_count=4
        for ordinal,(i,frame) in enumerate(visual_stream(vid,vid.streams.video[0],'rgb',end)):
            if i!=ordinal or frame.is_corrupt:
                raise ValueError(f'Bad input frame {i}')
            original = cv2.resize(frame.to_ndarray(format='rgb24'),(w,h),interpolation=cv2.INTER_AREA)
            t = poses[i]; key = t.tobytes()
            if key not in cache:
                if len(cache)>5: cache.clear()
                rays = camera_rays(K,t,w,h)
                clay = white.shade(rays,uniform=240)
                cache[key] = (clay,scene.render(rays,K[0,0])) if geom else (rough.render(rays),clay)
            canvas = triptych((original,*cache[key]),labels,i,fps)
            refs.append(thumbs(canvas,w,h))
            if i==360 and not cv2.imwrite(str(dest/(name+'.jpg')),cv2.cvtColor(canvas,cv2.COLOR_RGB2BGR)):
                raise OSError('Poster write failed')
            vf = av.VideoFrame.from_ndarray(canvas,format='rgb24'); vf.pts=i;vf.time_base=Fraction(1,fps)
            for packet in stream.encode(vf): output.mux(packet)
            if (i+1)%180==0: print(f'Rendered {i+1}/{end}',flush=True)
        for packet in stream.encode(): output.mux(packet)
    peak = np.zeros(3); seen = 0
    with av.open(str(path)) as encoded:
        for i,frame in enumerate(encoded.decode(video=0)):
            if (frame.is_corrupt or frame.pts*frame.time_base!=Fraction(i,fps)
                    or (frame.width,frame.height)!=(3*w+2*GAP,TOP+h+BOTTOM)):
                raise ValueError(f'Bad output frame {i}')
            peak = np.maximum(peak,abs(thumbs(frame.to_ndarray(format='rgb24'),w,h)-refs[i]).mean(axis=(1,2,3)))
            seen += 1
    if seen!=end or len(refs)!=end or peak.max()>=6: raise ValueError('Encoded content mismatch')
    if geom:
        first = ref/'original-rough-white.mp4'
        if sha256(first)!=base_review['videos']['original-rough-white']['sha256']:
            raise ValueError('Shared-panel reference video mismatch')
        shared = np.zeros(2)
        with av.open(str(first)) as a,av.open(str(path)) as b:
            for x,y in zip(a.decode(video=0),b.decode(video=0),strict=True):
                if x.pts*x.time_base!=y.pts*y.time_base: raise ValueError('Reference video not aligned')
                aa = thumbs(x.to_ndarray(format='rgb24'),w,h)[[0,2]]
                bb = thumbs(y.to_ndarray(format='rgb24'),w,h)[:2]
                shared = np.maximum(shared,abs(aa-bb).mean(axis=(1,2,3)))
        if shared.max()>=4: raise ValueError('Shared RGB/white columns differ')
        report['max_shared_thumbnail_mae'] = shared.tolist()
    report.update(white_sha256=sha256(white_path),all_pts_verified=True,
                  videos={name:dict(frames=seen,fps=fps,duration_s=end/fps,dimensions=[3*w+2*GAP,TOP+h+BOTTOM],
                                    panels=labels,sha256=sha256(path),max_panel_thumbnail_mae=peak.tolist())})
    (dest/'review.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    print(f'{seen} frames verified: {name}',flush=True)


if __name__=='__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--out',type=Path,required=True)
    cli.add_argument('--primitives',type=Path,help='Point primitive export; omit to render rough and white only')
    cli.add_argument('--reference',type=Path,default=BASE.parent/'origin-d5389-triptychs')
    args = cli.parse_args()
    if args.out.exists(): raise FileExistsError(args.out)
    args.out.parent.mkdir(parents=True,exist_ok=True)
    with TemporaryDirectory(dir=args.out.parent) as tmp:
        stage = Path(tmp)/'review'; stage.mkdir()
        render(stage,args.primitives,args.reference)
        publish_new(stage,args.out)
