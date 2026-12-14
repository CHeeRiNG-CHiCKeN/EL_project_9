"""Run the exact fifteen-condition session comparison serially in isolated containers."""
import argparse
import os
import csv
import fcntl
import gzip
import hashlib
import json
import shutil
import statistics
import subprocess
import time
from pathlib import Path

D = shutil.which('docker') or '/snap/bin/docker'
parser = argparse.ArgumentParser()
parser.add_argument('--output', required=True)
parser.add_argument('--image', required=True)
parser.add_argument('--seeds', nargs='+', type=int, required=True)
parser.add_argument('--counts', nargs='+', type=int, default=[1,3,5])
parser.add_argument('--gui', action='store_true')
parser.add_argument('--rviz-config')
parser.add_argument('--runtime')
parser.add_argument('--gpu-render',action='store_true')
parser.add_argument('--native-overlay',required=True)
args = parser.parse_args()
ROOT = Path(args.output)
ROOT.mkdir(parents=True,exist_ok=True)
TAG = args.image
FIELDS = ['seed','obstacles','first_session_completed_laps','selected_session_id',
          'selected_session_completed_laps','selected_session_best_lap_s',
          'selected_session_mean_lap_s','first_failure_cause','status',
          'collisions','resets','official_finished','image_id']
lock = open('/tmp/forza_berlin_benchmark.lock','w')
fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
for _ in range(45):
    if subprocess.run([D,'info'],capture_output=True).returncode==0:
        break
    time.sleep(1)
else:
    raise RuntimeError('Docker daemon did not become ready after WSL startup')
image = subprocess.check_output([D,'image','inspect',TAG,'--format','{{.Id}}'],text=True).strip()
runtime_digest=None
if args.runtime:
    runtime=Path(args.runtime).resolve()
    frozen=json.loads((runtime/'frozen_manifest.json').read_text())
    for name,digest in frozen.items():
        if hashlib.sha256((runtime/name).read_bytes()).hexdigest()!=digest:
            raise RuntimeError('Runtime source differs from frozen manifest: '+name)
    runtime_digest=hashlib.sha256(json.dumps(frozen,sort_keys=True).encode()).hexdigest()
requested_renderer='wsl-d3d12' if args.gpu_render else ('software' if args.gui else 'headless')
rviz_digest=hashlib.sha256(Path(args.rviz_config).read_bytes()).hexdigest() if args.rviz_config else None
overlay=Path(args.native_overlay).resolve()
overlay_manifest=json.loads((overlay.parent/'native_overlay_manifest.json').read_text())
for name,digest in overlay_manifest.items():
    assert hashlib.sha256((overlay/name).read_bytes()).hexdigest()==digest
overlay_digest=hashlib.sha256(json.dumps(overlay_manifest,sort_keys=True).encode()).hexdigest()
records = []


def save():
    (ROOT/'results.json').write_text(json.dumps(records,indent=2))
    with (ROOT/'results.csv').open('w',newline='',encoding='utf-8-sig') as out:
        writer = csv.DictWriter(out,fieldnames=FIELDS)
        writer.writeheader()
        for record in records:
            writer.writerow({key:record.get(key) for key in FIELDS})


def copy_file(cid, source, target):
    result = subprocess.run([D,'cp',cid+':'+source,str(target)],capture_output=True,text=True)
    return result.returncode == 0


for seed in args.seeds:
    for obstacles in args.counts:
        directory = ROOT/f'seed{seed}_obs{obstacles}'
        directory.mkdir(exist_ok=True)
        if (directory/'record.json').exists():
            record = json.loads((directory/'record.json').read_bytes())
            if record.get('native_overlay_digest') != overlay_digest or record['image_id'] != image or record.get('runtime_digest')!=runtime_digest or record.get('requested_renderer',requested_renderer)!=requested_renderer:
                raise RuntimeError('Cannot mix images in one evaluation series')
            record['runtime_digest']=runtime_digest
            records.append(record)
            save()
            continue
        display_args = []
        if args.gui:
            if not Path('/mnt/wslg/.X11-unix/X0').exists():
                raise RuntimeError('WSLg display socket is missing')
            display_args = ['-e','DISPLAY=:0','-e','QT_X11_NO_MITSHM=1',
                            '-e','LIBGL_ALWAYS_SOFTWARE=1',
                            '-v','/mnt/wslg/.X11-unix:/tmp/.X11-unix:ro',
                            '-v','/mnt/wslg:/mnt/wslg:ro']
        if args.gpu_render:
            if not args.gui or not Path('/dev/dxg').exists():raise RuntimeError('WSL GPU requires GUI and /dev/dxg')
            at=display_args.index('LIBGL_ALWAYS_SOFTWARE=1')
            del display_args[at-1:at+1]
            display_args += ['--device','/dev/dxg','-v','/usr/lib/wsl:/usr/lib/wsl:ro',
                             '-e','GALLIUM_DRIVER=d3d12',
                             '-e','LD_LIBRARY_PATH=/usr/lib/wsl/lib:/usr/local/nvidia/lib:/usr/local/nvidia/lib64']
        if args.rviz_config:
            if not args.gui: raise RuntimeError('RViz config requires GUI')
            display_args += ['-v',str(Path(args.rviz_config).resolve())+':/home/misys/forza_ws/race_stack/forza_rviz.rviz:ro']
        command = [D,'create','--init','--network','none','-e','ROS_DOMAIN_ID=87',
                   *display_args,
                   '--label','el_project.task=berlin-optimization',image,
                   'bash','/home/misys/final_eval/run_final_demo.sh',
                   str(obstacles),str(seed),'[6.082,-10.535,-1.7291]',
                   'true' if args.gui else 'false']
        cid = subprocess.check_output(command,text=True).strip()
        subprocess.run([D,'cp',str(overlay)+'/.',cid+':/home/misys/forza_ws/race_stack/'],check=True)
        if args.runtime:
            subprocess.run([D,'cp',str(runtime)+'/.',cid+':/home/misys/final_eval/'],check=True)
        print('START',seed,obstacles,cid[:12],flush=True)
        forced_timeout = False
        with (directory/'console.log').open('wb') as log:
            proc = subprocess.Popen([D,'start','-a',cid],stdout=log,stderr=log)
            try:
                proc.wait(timeout=330)
            except subprocess.TimeoutExpired:
                forced_timeout = True
                subprocess.run([D,'stop',cid],check=True,stdout=subprocess.DEVNULL)
                proc.wait()
        copy_file(cid,'/home/misys/final_eval/evidence/.',directory/'evidence')
        for name in ['frozen_manifest.json','protected_packages.json','official_setting_sha256.json']:
            if not copy_file(cid,'/home/misys/final_eval/'+name,directory/name):
                raise RuntimeError('Missing installed manifest '+name)
        scores = list(directory.rglob('race_result.json'))
        statuses = list(directory.rglob('status.json'))
        score = json.loads(scores[-1].read_bytes()) if scores else {}
        status = json.loads(statuses[-1].read_bytes()) if statuses else {}
        sessions = score.get('sessions',[])
        selected = max(sessions,key=lambda s:(
            s['lap_count'],-(s['best_lap'] if s['best_lap'] is not None else float('inf')),
            -s['id'])) if sessions else None
        selected_laps = [lap['time'] for lap in score.get('laps',[])
                         if selected and lap.get('session')==selected['id']
                         and not lap['partial'] and lap.get('total',0)==0]
        if selected:
            assert len(selected_laps)==selected['lap_count']
            assert (min(selected_laps) if selected_laps else None)==selected['best_lap']
        if score:
            assert score['seed']==seed and score['map']=='berlin'
            assert score['time_limit_s']==180 and score['session_max_laps']==10
            assert not score['teleports']
        first_failure = status.get('first_failure') or {}
        if forced_timeout:
            first_failure = first_failure or {'cause':'harness_timeout'}
        record = dict(native_overlay_digest=overlay_digest,seed=seed,obstacles=obstacles,
            first_session_completed_laps=sessions[0]['lap_count'] if sessions else 0,
            selected_session_id=selected['id'] if selected else None,
            selected_session_completed_laps=selected['lap_count'] if selected else 0,
            selected_session_best_lap_s=selected['best_lap'] if selected else None,
            selected_session_mean_lap_s=round(statistics.mean(selected_laps),3) if selected_laps else None,
            first_failure_cause=first_failure.get('cause','none' if selected and selected['lap_count']==10 else 'missing_evidence'),
            status=status.get('reason','missing_monitor_result'),
            collisions=score.get('collisions',{}).get('total'),
            resets=len(score.get('teleports',[])),official_finished=score.get('finished'),
            image_id=image,container=cid,session_count=len(sessions),gui=args.gui,
            profile_sha256=status.get('profile_sha256'),network='none')
        record['runtime_digest']=runtime_digest
        record['requested_renderer']=requested_renderer
        record['rviz_config_sha256']=rviz_digest
        (directory/'record.json').write_text(json.dumps(record,indent=2))
        records.append(record)
        save()
        with (directory/'console.log').open('rb') as source, gzip.open(directory/'console.log.gz','wb') as target:
            shutil.copyfileobj(source,target)
        with gzip.open(directory/'console.log.gz','rb') as compressed:
            assert hashlib.sha256(compressed.read()).digest()==hashlib.sha256((directory/'console.log').read_bytes()).digest()
        (directory/'console.log').unlink()
        print('RESULT',json.dumps(record),flush=True)
        if len(records)==1:
            # Treat broken startup as a harness problem before multiplying it.
            if not score or not score.get('timing_started_epoch'):
                raise RuntimeError('First condition did not reach official timing; inspect startup')
print('FINISHED_CONDITIONS',len(records),flush=True)
