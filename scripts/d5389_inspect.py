"""Compare same-camera visible depth in fixed diagnostic image regions, not object masks."""
import argparse
import json
from pathlib import Path
import sys
import cv2
import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from scripts.d5389_point_primitives import inputs
from src.visualization.proxy_depth import ProxyScene,camera_rays,count_depth
from src.visualization.studio_primitives import StudioPrimitives
from src.reconstruction.quality import sha256


def inspect(geometries,out):
    if out.exists(): raise FileExistsError(out)
    out.mkdir(parents=True)
    _,_,poses,K,h,w,depth=inputs()
    frame=360; rays=camera_rays(K,poses[frame],w,h); obs=depth(frame)
    regions=dict(table_neighbourhood=(131,152,220,216),steps_neighbourhood=(230,26,408,108),
                 passage_neighbourhood=(55,40,143,111))
    result={}
    for name,root in geometries:
        report=json.loads((root/'parameters.json').read_text())
        path=root/'primitives.glb'
        if sha256(path)!=report['glb_sha256']: raise ValueError('Wrong input GLB')
        models=[c for c in report['candidates'] if c['accepted']]
        target=np.median(poses[:,:3,3]+9*poses[:,:3,2],axis=0)
        scene=StudioPrimitives(path,models,target)
        pred=scene.depth(rays)
        rgb=scene.render(rays,K[0,0])
        result[name]=dict(glb_sha256=report['glb_sha256'],regions={})
        for key,(x,y,x2,y2) in regions.items():
            result[name]['regions'][key]=count_depth(pred[y:y2,x:x2],obs[y:y2,x:x2])
            cv2.rectangle(rgb,(x,y),(x2-1,y2-1),(210,142,47),1)
        if not cv2.imwrite(str(out/(name+'.jpg')),cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR)):
            raise OSError('Diagnostic JPEG write failed')
    (out/'regions.json').write_text(json.dumps(dict(frame=frame,rectangles=regions,results=result),indent=2))
    print(result)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--baseline',type=Path)
    parser.add_argument('--candidate',type=Path,required=True)
    parser.add_argument('--out',type=Path,required=True)
    args=parser.parse_args()
    inspect(([('baseline',args.baseline)] if args.baseline else [])+[('candidate',args.candidate)],args.out)
