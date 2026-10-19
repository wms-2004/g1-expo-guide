"""Shared ground-relative ceiling policy for PCD export and global ICP.

Ground patches connect to the low surface near the mapping origin; disconnected
horizontal ceilings cannot become ground. Heights follow observed ramps/stairs
rather than applying one absolute world-Z cutoff. Overlapping storeys need
separate maps, as does the navigation ground-height representation.
"""
from pathlib import Path
import argparse
import hashlib
import json
import os
import tempfile

import numpy as np
from scipy.spatial import cKDTree
import yaml

VERSION = 1


def load_policy(path=None):
    if path is None:
        from ament_index_python.packages import get_package_share_directory
        path = Path(get_package_share_directory('fast_lio_localization'))/'config/map_height.yaml'
    policy = yaml.safe_load(Path(path).read_text())['ceiling_filter']
    if type(policy.get('enabled')) is not bool:
        raise ValueError('ceiling_filter.enabled must be boolean')
    for k in ('height_above_ground','cell_size','seed_radius','max_ground_slope','max_ground_step'):
        if not np.isfinite(policy[k]) or policy[k] <= 0:
            raise ValueError('Invalid ceiling filter parameter: '+k)
    if policy['height_above_ground'] < 1.7 or int(policy['min_cell_points']) < 3:
        raise ValueError('Ceiling filtering must retain humanoid overhead obstacles')
    return policy


class HeightProfile:
    def __init__(self, policy, models):
        self.policy = dict(policy)
        self.models = np.asarray(models,float).reshape(-1,3)
        if not len(self.models) or not np.isfinite(self.models).all():
            raise ValueError('No valid connected ground profile')
        self.tree = cKDTree(self.models[:,:2])

    @classmethod
    def fit(cls, points, policy):
        points = np.asarray(points,float).reshape(-1,3)
        points = points[np.isfinite(points).all(1)]
        cell,minimum = float(policy['cell_size']),int(policy['min_cell_points'])
        keys = np.floor(points[:,:2]/cell).astype(np.int64)
        order = np.lexsort((keys[:,1],keys[:,0]))
        keys,p = keys[order],points[order]
        bounds = np.r_[0,np.flatnonzero(np.any(np.diff(keys,axis=0),axis=1))+1,len(p)]
        models=[]
        for lo,hi in zip(bounds[:-1],bounds[1:]):
            q=p[lo:hi]
            if len(q)<minimum:continue
            n=max(minimum,int(len(q)*.3))
            q=q[np.argsort(q[:,2],kind='stable')[:n]]
            center=q[:,:2].mean(0);xy=q[:,:2]-center
            if np.linalg.eigvalsh(xy.T@xy/len(q))[0]<.0016:continue
            design=np.c_[xy,np.ones(len(q))]
            coef=np.linalg.lstsq(design,q[:,2],rcond=None)[0]
            if (np.linalg.norm(coef[:2])>policy['max_ground_slope']
                    or np.sqrt(np.mean((q[:,2]-design@coef)**2))>.075):continue
            models.append([*center,float(coef[2])])
        models=np.asarray(models,float).reshape(-1,3)
        if not len(models):raise ValueError('No measured ground patches; refusing to crop map')
        distance=np.linalg.norm(models[:,:2],axis=1)
        near=models[distance<=policy['seed_radius'],2]
        if not len(near):raise ValueError('No observed ground near mapping origin')
        floor=float(np.median(near[near<=np.percentile(near,35)]))
        seeds=np.flatnonzero((distance<=policy['seed_radius']) & (np.abs(models[:,2]-floor)<=.2))
        tree=cKDTree(models[:,:2]);accepted=set(map(int,seeds));queue=list(accepted)
        for i in queue:
            for j in tree.query_ball_point(models[i,:2],cell*1.8):
                if j in accepted:continue
                gap=np.linalg.norm(models[i,:2]-models[j,:2])
                limit=policy['max_ground_step']+policy['max_ground_slope']*gap
                if abs(models[i,2]-models[j,2])<=limit:
                    accepted.add(j);queue.append(j)
        return cls(policy,models[sorted(accepted)])

    def mask(self, points, transform=None):
        p=np.asarray(points,float).reshape(-1,3)
        if transform is not None:
            t=np.asarray(transform,float)
            if t.shape!=(4,4) or not np.isfinite(t).all():raise ValueError('Invalid height transform')
            p=p@t[:3,:3].T+t[:3,3]
        valid=np.isfinite(p).all(1);keep=np.zeros(len(p),bool)
        _,indices=self.tree.query(p[valid,:2])
        keep[valid]=p[valid,2]<=self.models[indices,2]+self.policy['height_above_ground']
        return keep

    def document(self):
        return dict(version=VERSION,policy=self.policy,ground_models=self.models.tolist())


def read_pcd(path):
    """Read PCL binary or ASCII while keeping every field and original row bytes."""
    header=[]
    with Path(path).open('rb') as f:
        while True:
            line=f.readline()
            if not line:raise ValueError('Missing PCD DATA header')
            header.append(line)
            if line.startswith(b'DATA '):payload=f.read();break
    cfg={}
    for line in header:
        words=line.decode('ascii').strip().split()
        if words and not words[0].startswith('#'):cfg[words[0]]=words[1:]
    names=cfg.get('FIELDS',cfg.get('FIELD'))
    counts=cfg.get('COUNT',['1']*len(names))
    dtype=np.dtype([(n,'<'+{'F':'f','I':'i','U':'u'}[t]+s,
                     (int(c),) if int(c)>1 else ())
                    for n,s,t,c in zip(names,cfg['SIZE'],cfg['TYPE'],counts)])
    count=int(cfg['POINTS'][0]);mode=cfg['DATA'][0]
    if mode=='binary':
        if len(payload)!=count*dtype.itemsize:raise ValueError('PCD payload size mismatch')
        records=np.frombuffer(payload,dtype=dtype);rows=None
        xyz=np.column_stack([records[k] for k in ('x','y','z')])
    elif mode=='ascii':
        rows=payload.splitlines(keepends=True)
        rows=[r for r in rows if r.strip()]
        values=np.loadtxt(rows,ndmin=2)
        offsets=np.cumsum([0]+list(map(int,counts)))[:-1]
        xyz=values[:,[offsets[names.index(k)] for k in ('x','y','z')]]
        records=None
        if len(rows)!=count:raise ValueError('PCD row count mismatch')
    else:raise ValueError('Ceiling export supports PCL binary/ASCII PCD; got '+mode)
    return header,records,rows,xyz


def sha256(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def cached_profile(path, policy):
    try:
        doc=json.loads(Path(str(path)+'.height_filter.json').read_text())
        if doc['version']==VERSION and doc['policy']==policy and doc['pcd_sha256']==sha256(path):
            return HeightProfile(policy,doc['ground_models']),doc
    except (OSError,ValueError,KeyError,TypeError):pass
    return None,None


def atomic_write(path, data):
    path=Path(path);mode=path.stat().st_mode & 0o777 if path.exists() else 0o664
    fd,tmp=tempfile.mkstemp(prefix=path.name+'.',dir=path.parent)
    try:
        with os.fdopen(fd,'wb') as f:f.write(data);f.flush();os.fsync(f.fileno())
        os.chmod(tmp,mode);os.replace(tmp,path)
    finally:
        if os.path.exists(tmp):os.unlink(tmp)


def prepare_pcd(path, policy):
    path=Path(path)
    if not policy['enabled']:return dict(enabled=False)
    profile,doc=cached_profile(path,policy)
    if doc is not None:return doc
    header,records,rows,xyz=read_pcd(path)
    profile=HeightProfile.fit(xyz,policy);keep=profile.mask(xyz)
    if keep.sum()<max(20,len(xyz)*.5):raise ValueError('Too few map points survive ceiling filtering')
    before=sha256(path);n=int(keep.sum())
    if not keep.all():
        # A content-addressed raw backup survives repeat runs without overwriting.
        backup=path.with_name(path.stem+'.with_roof.'+before[:12]+path.suffix)
        if not backup.exists():atomic_write(backup,path.read_bytes())
        result=[]
        for line in header:
            if line.startswith(b'WIDTH '):line=f'WIDTH {n}\n'.encode()
            elif line.startswith(b'HEIGHT '):line=b'HEIGHT 1\n'
            elif line.startswith(b'POINTS '):line=f'POINTS {n}\n'.encode()
            result.append(line)
        result.append(records[keep].tobytes() if records is not None else b''.join(r for r,k in zip(rows,keep) if k))
        atomic_write(path,b''.join(result))
    doc=dict(**profile.document(),pcd_sha256=sha256(path),source_sha256=before,
             input_points=len(xyz),kept_points=n,removed_points=int((~keep).sum()),
             fields_preserved=True,coordinates_unchanged=True)
    atomic_write(str(path)+'.height_filter.json',(json.dumps(doc,indent=2)+'\n').encode())
    return doc


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--pcd',required=True);parser.add_argument('--config')
    args=parser.parse_args()
    doc=prepare_pcd(args.pcd,load_policy(args.config))
    print(json.dumps({k:v for k,v in doc.items() if k!='ground_models'},ensure_ascii=False,indent=2))


if __name__=='__main__':main()
