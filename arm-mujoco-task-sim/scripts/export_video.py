"""Encode actual recorded poses as an MP4, without stepping or changing physics."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

VERSION = '1.1'


def digest(path):
    h=hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda:stream.read(1024*1024),b''):h.update(chunk)
    return h.hexdigest()


def sources(run):
    contract=json.loads((run/'input/task_contract.json').read_text())
    scene=(run/'input'/contract['scene']).resolve()
    if not scene.is_relative_to((run/'input').resolve()):raise ValueError('Scene escapes input snapshot')
    replay=run/'data/replay.jsonl'
    result=run/'reports/result.json'
    fingerprint={str(p.relative_to(run)):digest(p) for p in [scene,replay,result,run/'input/task_contract.json']}
    return contract,scene,replay,result,fingerprint


def ensure_video(run):
    """A failed optional media export must not discard measured CSVs or task results."""
    run=Path(run).resolve();report=run/'reports/video.json'
    # Small legacy/CSV-only runs may not have any measured replay.
    if not (run/'data/replay.jsonl').is_file():
        value={'status':'unavailable','reason':'No measured replay.jsonl; video was not fabricated.'}
        report.write_text(json.dumps(value,indent=2));return value
    try:
        _,_,_,_,fingerprint=sources(run)
        old=json.loads(report.read_text()) if report.is_file() else {}
        target=run/'media/simulation.mp4'
        if old.get('status')=='exported' and old.get('version')==VERSION and old.get('source_sha256')==fingerprint and target.is_file() and old.get('video_sha256')==digest(target):return old
        env={**os.environ,'PYTHONDONTWRITEBYTECODE':'1'}
        if sys.platform.startswith('linux'):env.setdefault('MUJOCO_GL','egl')
        completed=subprocess.run([sys.executable,str(Path(__file__).resolve()),str(run)],env=env,
                                 stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True,timeout=150)
        if completed.returncode:raise RuntimeError(completed.stderr[-3000:] or completed.stdout[-3000:])
        value=json.loads(report.read_text())
        if value.get('status')!='exported':raise RuntimeError('Video encoder returned no completed export')
        return value
    except Exception as exc:
        value={'status':'failed','reason':str(exc),'remedy':'Install PyOpenGL and imageio-ffmpeg (or ffmpeg on PATH); provide a working EGL/OSMesa/OpenGL render backend. Retry exports; no physics rerun is needed.'}
        report.write_text(json.dumps(value,ensure_ascii=False,indent=2))
        return value


def encode(run,fps=24,width=960,height=540):
    if not 1<=fps<=60 or width%2 or height%2:raise ValueError('Use 1..60 fps and even image dimensions')
    import mujoco as mj
    import numpy as np
    from PIL import Image,ImageDraw
    from default_gripper import DefaultGripper
    contract,scene,replay,result_file,fingerprint=sources(run)
    result=json.loads(result_file.read_text())
    if result.get('scene_sha256') and result['scene_sha256']!=digest(scene):raise ValueError('Recorded scene hash mismatch')
    ffmpeg=shutil.which('ffmpeg')
    if not ffmpeg:
        import imageio_ffmpeg
        ffmpeg=imageio_ffmpeg.get_ffmpeg_exe()
    records=[json.loads(s) for s in replay.read_text().splitlines() if s.strip()]
    if not records:raise ValueError('Measured replay is empty')
    times=np.array([r['time_s'] for r in records],dtype=float)
    if not np.isfinite(times).all() or np.any(np.diff(times)<=0):raise ValueError('Replay must have strictly increasing finite timestamps')
    visual_spec=mj.MjSpec.from_file(str(scene))
    # Presentation-only lighting/background, with the input snapshot left untouched.
    if not any(t.type==mj.mjtTexture.mjTEXTURE_SKYBOX for t in visual_spec.textures):
        visual_spec.add_texture(name='recorded_video_background',type=mj.mjtTexture.mjTEXTURE_SKYBOX,
                                builtin=mj.mjtBuiltin.mjBUILTIN_FLAT,rgb1=[.95,.97,.98],
                                rgb2=[.95,.97,.98],width=128,height=128)
    model=visual_spec.compile();data=mj.MjData(model)
    model.vis.headlight.ambient[:]=[.65,.65,.65]
    model.vis.headlight.diffuse[:]=[.8,.8,.8]
    model.vis.global_.offwidth=max(width,model.vis.global_.offwidth);model.vis.global_.offheight=max(height,model.vis.global_.offheight)
    data.qpos[:]=records[0]['qpos'];mj.mj_forward(model,data)
    gripper=DefaultGripper(model,contract,result)
    geoms=gripper.initialize(data) if gripper.enabled else []
    # Fit one fixed camera to the whole measured motion, not just the initial pose.
    lo=np.full(3,np.inf);hi=-lo
    visible=[i for i in range(model.ngeom) if model.geom_type[i]!=mj.mjtGeom.mjGEOM_PLANE and model.geom_group[i]<3 and model.geom_rgba[i,3]>0]
    for row in records[::max(1,len(records)//60)]+[records[-1]]:
        data.qpos[:]=row['qpos'];mj.mj_forward(model,data)
        for i in visible:
            radius=float(model.geom_rbound[i]);lo=np.minimum(lo,data.geom_xpos[i]-radius);hi=np.maximum(hi,data.geom_xpos[i]+radius)
    if not np.isfinite(lo).all():raise ValueError('No visible geometry for camera framing')
    camera=mj.MjvCamera();camera.lookat[:]=(lo+hi)/2;camera.distance=max(.5,float(np.linalg.norm(hi-lo))*.95);camera.azimuth=135;camera.elevation=-25
    option=mj.MjvOption();option.geomgroup[3:]=0
    renderer=mj.Renderer(model,height=height,width=width)
    media=run/'media';media.mkdir(exist_ok=True)
    partial=media/'simulation.partial.mp4';target=media/'simulation.mp4'
    log=(run/'reports/video-encoder.log').open('wb')
    process=None
    count=0
    try:
        process=subprocess.Popen([ffmpeg,'-hide_banner','-loglevel','error','-y','-f','rawvideo','-pixel_format','rgb24','-video_size',f'{width}x{height}','-framerate',str(fps),'-i','pipe:0','-an','-c:v','libx264','-preset','veryfast','-crf','23','-pix_fmt','yuv420p','-movflags','+faststart',str(partial)],stdin=subprocess.PIPE,stdout=subprocess.DEVNULL,stderr=log)
        output_times=np.arange(times[0],times[-1],1/fps)
        output_times=np.r_[output_times,times[-1]]
        for t in output_times:
            ix=max(0,int(np.searchsorted(times,t,side='right')-1));row=records[ix]
            data.qpos[:]=row['qpos'];mj.mj_forward(model,data)
            renderer.update_scene(data,camera=camera,scene_option=option)
            positions=gripper.frame(data,row['time_s'],row['cycle'])['positions'] if geoms else []
            for g,position in zip(geoms,positions):
                body=g['body'];rotation=np.empty(9);mj.mju_quat2Mat(rotation,np.array(g['quat']))
                world_rotation=data.xmat[body].reshape(3,3)@rotation.reshape(3,3)
                world_position=data.xpos[body]+data.xmat[body].reshape(3,3)@np.array(position)
                slot=renderer.scene.geoms[renderer.scene.ngeom]
                mj.mjv_initGeom(slot,mj.mjtGeom.mjGEOM_BOX,np.array(g['size']),world_position,world_rotation.ravel(),np.array(g['rgba'],dtype=np.float32));renderer.scene.ngeom+=1
            image=Image.fromarray(renderer.render());draw=ImageDraw.Draw(image)
            draw.rectangle((0,0,width,24),fill=(245,249,249));draw.text((8,6),f'Recorded simulation | t={row["time_s"]:.2f}s | {row.get("phase","")} | ideal grasp',fill=(30,60,65))
            frame=np.asarray(image,dtype=np.uint8)
            if count==0:image.save(media/'initial.png')
            if count==len(output_times)//2:image.save(media/'transfer.png')
            process.stdin.write(frame.tobytes());count+=1
        image.save(media/'final.png')
        process.stdin.close()
        if process.wait(timeout=30)!=0:raise RuntimeError('ffmpeg failed; see reports/video-encoder.log')
        if not partial.is_file() or partial.stat().st_size<100:raise RuntimeError('No encoded MP4')
        partial.replace(target)
        value={'version':VERSION,'status':'exported','path':'media/simulation.mp4','fps':fps,'width':width,'height':height,'frames':count,'video_duration_s':count/fps,'recorded_start_s':float(times[0]),'recorded_end_s':float(times[-1]),'playback_speed':1,'sampling':'nearest preceding measured pose, final measured pose included; no physics integration','default_gripper':bool(geoms),'source_sha256':fingerprint,'video_sha256':digest(target),'visual_changes':'light background, headlight intensity and fitted camera only; source snapshot unchanged','scope':'Measured pose replay with ideal grasp; not a new simulation or friction/clamping-force calculation.'}
        (run/'reports/video.json').write_text(json.dumps(value,ensure_ascii=False,indent=2))
        return value
    finally:
        renderer.close()
        if process and process.poll() is None:process.kill();process.wait()
        log.close()
        if partial.exists():partial.unlink()


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('run',type=Path);args=parser.parse_args()
    print(json.dumps(encode(args.run.resolve())))
