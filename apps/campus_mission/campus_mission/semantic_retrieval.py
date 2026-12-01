"""Offline image retrieval; similarities are leads, never object/location evidence.

Optional OpenCLIP dependencies live outside the mission service environment.
Source DB and semantic DB are opened read-only. Every indexed image is visited,
including unlocalized frames, with resumable per-image hashes and model identity.
"""
import argparse
import hashlib
import io
import json
from pathlib import Path
import sqlite3
import time

QUERIES = {
    'smoking_area': ['a designated outdoor smoking area with a smoking sign',
                     'an outdoor smoking booth with ashtrays', 'a smoking area sign in Korea'],
    'bicycle_parking': ['a covered bicycle parking rack on a university campus'],
    'vending_machine': ['an outdoor drink vending machine'],
    'bench': ['outdoor benches', 'outdoor cafe seating under umbrellas'],
    'table': ['outdoor picnic tables'],
    'notice_board': ['a campus notice board with posters'],
    'wayfinding_sign': ['a campus map information sign', 'a directional sign with Korean writing'],
    'no_smoking_sign': ['a no smoking sign'],
    'ashtray': ['an outdoor standing ashtray'],
    'ramp': ['an accessible wheelchair ramp beside stairs'],
    'stairs': ['stairs at the entrance of a building'],
    'entrance': ['a building entrance doorway'],
    'parking': ['a car parking lot with marked parking spaces'],
    'crosswalk': ['a pedestrian crosswalk'],
    'barrier': ['a parking entrance barrier gate', 'bollards across a walkway'],
    'bin': ['outdoor recycling bins', 'an outdoor trash bin'],
    'drinking_fountain': ['an outdoor drinking water fountain'],
    'bus_stop': ['a bus stop shelter'],
    'shelter': ['a roofed outdoor seating shelter'],
    'charging_station': ['an electric vehicle charging station'],
    'parcel_locker': ['an outdoor parcel locker'],
    'fire_equipment': ['an outdoor fire hydrant'],
    'toilet': ['a sign marking a public restroom entrance'],
}


def connect_readonly(path):
    return sqlite3.connect(Path(path).resolve().as_uri()+'?mode=ro',uri=True)


def diverse_results(rows, scores, limit=24):
    """Avoid spending review on near-identical views; keep scores non-probabilistic."""
    import math
    selected=[]
    for index in sorted(range(len(rows)),key=lambda i:float(scores[i]),reverse=True):
        node,_,raw=rows[index];pose=json.loads(raw) if raw else None
        if pose and any(r['camera_pose'] and math.hypot(pose['x']-r['camera_pose']['x'],pose['y']-r['camera_pose']['y'])<3
                        and abs(math.atan2(math.sin(pose['yaw']-r['camera_pose']['yaw']),math.cos(pose['yaw']-r['camera_pose']['yaw'])))<.6
                        for r in selected):continue
        selected.append({'node_id':node,'similarity':float(scores[index]),'camera_pose':pose,
                         'state':'retrieval_candidate','object_position':None})
        if len(selected)>=limit:break
    return selected


def run(semantic_db, output, model_name='MobileCLIP2-S0', pretrained='dfndr2b', batch_size=8, limit=None, onnx=None):
    import numpy as np
    import torch
    import open_clip
    from PIL import Image, ImageOps
    from .semantic_ingest import offline_ready
    from .offline_lock import discovery_lock
    output=Path(output);output.mkdir(parents=True,exist_ok=True)
    with connect_readonly(semantic_db) as meta:
        metadata=dict(meta.execute('select key,value from metadata'))
        rows=meta.execute('select node_id,image_sha256,pose from frames order by node_id').fetchall()
    identity={'model':model_name,'pretrained':pretrained,'open_clip':open_clip.__version__,
              'preprocess':'pad-square-gray-v1','source_pose_hash':metadata['source_pose_hash'],
              'map_fingerprint':metadata['map_fingerprint']}
    if onnx:identity['onnx_sha256']=hashlib.sha256(Path(onnx).read_bytes()).hexdigest()
    checkpoint=output/'retrieval.sqlite3'
    with discovery_lock(), sqlite3.connect(checkpoint) as out, connect_readonly(metadata['source_db']) as source:
        offline_ready();torch.set_num_threads(3)
        out.executescript('create table if not exists metadata(key text primary key,value text);'
                         'create table if not exists embeddings(node_id integer primary key,image_sha256 text,vector blob);')
        old=out.execute("select value from metadata where key='identity'").fetchone()
        if old and json.loads(old[0])!=identity:raise ValueError('Retrieval identity changed; use a new output directory')
        out.execute('insert or replace into metadata values (?,?)',('identity',json.dumps(identity)));out.commit()
        done=dict(out.execute('select node_id,image_sha256 from embeddings'))
        if any(n in done and done[n]!=sha for n,sha,_ in rows):raise ValueError('Indexed image changed')
        pending=[r for r in rows if r[0] not in done]
        # One view from each spatial/directional bin first; remaining images still follow.
        bins=set();priority=[];rest=[]
        for row in pending:
            p=json.loads(row[2]) if row[2] else None
            key=(round(p['x']/3),round(p['y']/3),round(p['yaw']/.6)) if p else ('unlocalized',row[0]//10)
            (priority if key not in bins else rest).append(row);bins.add(key)
        pending=(priority+rest)[:limit] if limit else priority+rest
        model,_,preprocess=open_clip.create_model_and_transforms(model_name,pretrained=pretrained,device='cpu',cache_dir=str(Path.home()/'.cache/campus-semantic'))
        model.eval();start=time.monotonic();session=None
        if onnx:
            import onnxruntime as ort
            options=ort.SessionOptions();options.intra_op_num_threads=3;options.inter_op_num_threads=1
            session=ort.InferenceSession(str(onnx),options,providers=['CPUExecutionProvider'])
        with torch.inference_mode():
            for offset in range(0,len(pending),batch_size):
                offline_ready();batch=pending[offset:offset+batch_size];images=[]
                for node,sha,_ in batch:
                    raw=source.execute('select image from Data where id=?',(node,)).fetchone()[0]
                    if hashlib.sha256(raw).hexdigest()!=sha:raise ValueError('Source image hash mismatch')
                    im=Image.open(io.BytesIO(raw)).convert('RGB')
                    images.append(preprocess(ImageOps.pad(im,(max(im.size),)*2,color=(127,127,127))))
                if session:
                    vectors=np.concatenate([session.run(None,{'image':im.unsqueeze(0).numpy()})[0] for im in images])
                    vectors=(vectors/np.linalg.norm(vectors,axis=-1,keepdims=True)).astype('<f4')
                else:vectors=model.encode_image(torch.stack(images),normalize=True).numpy().astype('<f4')
                out.executemany('insert into embeddings values (?,?,?)',[(n,sha,v.tobytes()) for (n,sha,_),v in zip(batch,vectors)]);out.commit()
                if offset==0 or (offset//batch_size)%20==0:
                    print(json.dumps({'embedded':len(done)+offset+len(batch),'total':len(rows),'seconds':round(time.monotonic()-start,1)}),flush=True)
            embedded=dict(out.execute('select node_id,vector from embeddings'))
            available=[r for r in rows if r[0] in embedded]
            vectors=np.stack([np.frombuffer(embedded[r[0]],'<f4') for r in available])
            tokenizer=open_clip.get_tokenizer(model_name);result={}
            for kind,queries in QUERIES.items():
                text=model.encode_text(tokenizer(queries),normalize=True).numpy()
                result[kind]=diverse_results(available,(vectors@text.T).max(axis=1))
        report={**identity,'indexed_frames':len(rows),'embedded_frames':len(available),
                'complete':len(available)==len(rows),'interpretation':'Retrieval ranking only. No absence, semantic identity, boundary, or current status is inferred.',
                'queries':QUERIES,'candidates':result}
        (output/'candidates.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
        print(json.dumps({'complete':report['complete'],'embedded_frames':len(available),'report':str(output/'candidates.json')}),flush=True)
    return report


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--semantic-db',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--limit',type=int);p.add_argument('--batch-size',type=int,default=8)
    p.add_argument('--onnx',type=Path)
    a=p.parse_args()
    if a.limit is not None and a.limit<1 or not 1<=a.batch_size<=32:p.error('Invalid batch/limit')
    run(a.semantic_db,a.output,batch_size=a.batch_size,limit=a.limit,onnx=a.onnx)


if __name__=='__main__':main()
