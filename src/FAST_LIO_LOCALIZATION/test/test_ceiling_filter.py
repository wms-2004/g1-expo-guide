"""Ceilings excluded at export and ICP; ground, obstacles and rising terrain retained."""
from pathlib import Path
import importlib.util
import json
import os
import signal
import subprocess
import sys
import time

import numpy as np
import pytest

from fast_lio_localization.map_height import HeightProfile,load_policy,prepare_pcd,read_pcd,sha256

ROOT=Path(__file__).resolve().parents[3]
CONFIG=Path(__file__).resolve().parents[1]/'config/map_height.yaml'


def terrain(ramp=False):
    x,y=np.meshgrid(np.arange(-2.7,12.,.12),np.arange(-2.7,2.7,.12))
    z=-1.3+np.maximum(x,0)*(.28 if ramp else 0.)
    floor=np.c_[x.ravel(),y.ravel(),z.ravel()]
    roof=floor+np.array([0,0,2.7])
    return np.r_[floor,roof],floor,roof


def pcd_file(path,points,mode='binary'):
    dtype=np.dtype([(k,'<f4') for k in ('x','y','z','intensity','normal_x','normal_y','normal_z','curvature')])
    records=np.zeros(len(points),dtype)
    for i,k in enumerate(('x','y','z')):records[k]=points[:,i]
    records['intensity']=np.arange(len(points));records['curvature']=.123
    header=f'VERSION .7\nFIELDS {" ".join(dtype.names)}\nSIZE 4 4 4 4 4 4 4 4\nTYPE F F F F F F F F\nCOUNT 1 1 1 1 1 1 1 1\nWIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(points)}\nDATA {mode}\n'.encode()
    payload=records.tobytes() if mode=='binary' else b''.join((' '.join(str(float(r[k])) for k in dtype.names)+'\n').encode() for r in records)
    path.write_bytes(header+payload)
    return records


@pytest.mark.parametrize('ramp',[False,True])
def test_ground_relative_profile_keeps_high_ramp_and_low_clearance_obstacles(ramp):
    points,floor,roof=terrain(ramp)
    profile=HeightProfile.fit(points,load_policy(CONFIG))
    assert profile.mask(floor).all() and not profile.mask(roof).any()
    assert profile.mask(floor+np.array([0,0,1.2])).all()  # low beam remains collision evidence
    if ramp:assert floor[:,2].max()>1.1 and profile.mask(floor[floor[:,2]>1.1]).all()


def test_full_transform_is_used_for_live_scan_and_does_not_assume_sensor_z_up():
    points,floor,roof=terrain()
    profile=HeightProfile.fit(points,load_policy(CONFIG))
    t=np.diag([1.,-1.,-1.,1.]);t[:3,3]=[.2,-.1,.15]
    scan=(points-t[:3,3])@t[:3,:3]
    np.testing.assert_array_equal(profile.mask(scan,t),np.r_[np.ones(len(floor),bool),np.zeros(len(roof),bool)])


def test_connected_staircase_can_rise_above_a_global_height_cutoff():
    points,floor,_=terrain()
    floor[:,2]+=.2*np.floor(np.maximum(floor[:,0],0)/.6)
    roof=floor+np.array([0.,0.,2.7])
    profile=HeightProfile.fit(np.r_[floor,roof],load_policy(CONFIG))
    assert floor[:,2].max()>1.1 and profile.mask(floor).all()
    assert not profile.mask(roof).any()


@pytest.mark.parametrize('mode',['binary','ascii'])
def test_pcd_export_preserves_fields_bytes_and_is_idempotent(tmp_path,mode):
    points,_,_=terrain();path=tmp_path/'map.pcd'
    records=pcd_file(path,points,mode);policy=load_policy(CONFIG)
    before=sha256(path);doc=prepare_pcd(path,policy)
    header,after,rows,xyz=read_pcd(path)
    assert doc['removed_points']==len(points)//2 and len(xyz)==len(points)//2
    if mode=='binary':assert after.tobytes()==records[:len(xyz)].tobytes()
    else:np.testing.assert_allclose(xyz,points[:len(xyz)],atol=1e-6)
    output=path.read_bytes();stamp=path.stat().st_mtime_ns
    assert prepare_pcd(path,policy)==doc
    assert path.read_bytes()==output and path.stat().st_mtime_ns==stamp
    backups=list(tmp_path.glob('*.with_roof.*.pcd'))
    assert len(backups)==1 and sha256(backups[0])==before
    # Replacing a PCD at the same path invalidates the cached profile.
    pcd_file(path,points+np.array([0,0,-.2]),mode)
    assert prepare_pcd(path,policy)['source_sha256']!=before


def test_failed_ground_detection_never_overwrites_pcd(tmp_path):
    path=tmp_path/'map.pcd';pcd_file(path,np.c_[np.zeros(100),np.zeros(100),np.arange(100)])
    before=path.read_bytes()
    with pytest.raises(ValueError):prepare_pcd(path,load_policy(CONFIG))
    assert path.read_bytes()==before and not Path(str(path)+'.height_filter.json').exists()


def test_mapping_wrapper_waits_for_ctrl_c_final_save_then_filters(tmp_path):
    # A fake mapper writes only after SIGINT, reproducing FAST-LIO shutdown.
    points,_,_=terrain();source=tmp_path/'source.pcd';pcd_file(source,points)
    path=tmp_path/'saved.pcd';ready=tmp_path/'ready'
    mapper=tmp_path/'mapper.py'
    mapper.write_text('import signal,time,sys,shutil\nfrom pathlib import Path\n'
        'def done(*args):\n shutil.copyfile(sys.argv[1],sys.argv[2]);sys.exit(0)\n'
        'signal.signal(signal.SIGINT,done)\nPath(sys.argv[3]).touch()\n'
        'while True:time.sleep(.1)\n')
    wrapper=ROOT/'src/g1_nav3d/tools/mapping_session.py'
    process=subprocess.Popen([sys.executable,str(wrapper),'--pcd',str(path),'--config',str(CONFIG),
        '--',sys.executable,str(mapper),str(source),str(path),str(ready)],
        stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True,start_new_session=True)
    try:
        deadline=time.monotonic()+5.
        while not ready.exists() and time.monotonic()<deadline:time.sleep(.02)
        assert ready.exists()
        process.send_signal(signal.SIGINT)
        out,err=process.communicate(timeout=10.)
        assert process.returncode==0,(out,err)
        doc=json.loads(Path(str(path)+'.height_filter.json').read_text())
        assert doc['removed_points']==len(points)//2
        assert read_pcd(path)[3][:,2].max()<0.
    finally:
        if process.poll() is None:os.killpg(process.pid,signal.SIGKILL);process.wait()


def test_failed_mapping_does_not_process_an_existing_map(tmp_path):
    spec=importlib.util.spec_from_file_location('mapping_session',ROOT/'src/g1_nav3d/tools/mapping_session.py')
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    path=tmp_path/'map.pcd';points,_,_=terrain();pcd_file(path,points);before=sha256(path)
    assert module.run([sys.executable,'-c','raise SystemExit(2)'],path,CONFIG)==2
    assert sha256(path)==before and not Path(str(path)+'.height_filter.json').exists()
