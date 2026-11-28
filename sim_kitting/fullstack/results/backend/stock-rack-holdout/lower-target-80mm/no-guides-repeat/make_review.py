"""Create a visibly labeled two-camera study film and independently verify the source set."""
from hashlib import sha256
import json,subprocess
from pathlib import Path
ROOT=Path(__file__).resolve().parent
shots=ROOT/'media';data=ROOT/'physical-record'
score=json.loads((ROOT/'repeat-score.json').read_text())
summary=json.loads((data/'summary.json').read_text());head=json.loads((data/'policy-head.json').read_text())
films=json.loads((shots/'diagnostic-views.json').read_text())
def digest(path):return sha256(path.read_bytes()).hexdigest()
def probe(path):
    meta=subprocess.check_output(['ffprobe','-v','error','-select_streams','v:0','-show_entries','stream=width,height,avg_frame_rate,nb_frames,duration','-of','json',str(path)])
    return json.loads(meta)['streams'][0]
assert films['trajectory_sha256']==head['trajectory_sha256']==digest(data/'trajectory.npz')
expected={'wide','robot','source','destination','eye','head','grip'}
assert set(films['views'])==expected
for key,entry in films['views'].items():
    movie=shots/entry['file'];stats=probe(movie)
    assert digest(movie)==entry['sha256'] and int(stats['nb_frames'])==head['frames']
    assert abs(float(stats['duration'])-summary['t'])<.041
assert digest(data/'policy-head.mp4')==head['sha256']
font='/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf';bold=font.replace('.ttf','-Bold.ttf')
def caption(text,x,y,size,boldface=False,color='white'):
    return f"drawtext=fontfile={bold if boldface else font}:text='{text}':x={x}:y={y}:fontsize={size}:fontcolor={color}"
end=score['last']
if score['floor_contact']:
    result='Hatch dropped during release'
elif score['status']=='complete' and end['in_contact_with_slot']:
    result='Released and verified'
else:
    result='Stopped before verified placement'
filters=('[0:v][1:v]hstack,pad=iw:ih+116:0:116:color=0x11171c,'+
         caption('D03  /  Receiving shelf study',22,11,29,True)+','+
         caption('Restored simulation begins with the hatch already in the hand.   Two inner guides removed.   Shelf height 1.181 m.',23,52,20,False,'0xcbd4db')+','+
         caption('Workcell',23,88,17,True)+','+caption('Right hand and receiver',789,88,17,True)+','+
         caption(result+f"  |  {end['distance_mm']:.1f} mm  |  {end['angle_deg']:.1f} deg", 'w-tw-22',15,19,True,'0xf9bc87' if score['floor_contact'] else '0xb2d9c1'))
out=shots/'D03-no-guides-repeat.mp4'
subprocess.run(['ffmpeg','-v','error','-y','-i',str(shots/films['views']['wide']['file']),'-i',str(shots/films['views']['grip']['file']),
    '-filter_complex',filters,'-c:v','libx264','-preset','fast','-crf','17','-threads','3','-pix_fmt','yuv420p','-movflags','+faststart',str(out)],check=True)
proof=probe(out);assert int(proof['nb_frames'])==head['frames']
receipt={'scope':'Independent restored diagnostic outside the station work-order and KPI archive.',
    'source_script_sha256':digest(ROOT.parent/'receiver_checkpoint.py'),'checkpoint_state_sha256':score['state_sha256'],
    'prefix_identical_ticks':score['identical_sensor_history_ticks'],'prefix_max_motor_difference':score['max_command_delta'],
    'duration_sim_s':summary['t'],'duration_video_s':float(proof['duration']),'frames_per_camera':int(proof['nb_frames']),
    'original_head_exposures':head['new_exposures'],'physics_trajectory_sha256':digest(data/'trajectory.npz'),
    'motor_bus_sha256':digest(data/'observed-bus.npz'),'scene_sha256':digest(data/'scene.xml'),
    'policy_head_sha256':head['sha256'],'blender_views_sha256':{k:v['sha256'] for k,v in films['views'].items()},
    'two_view_recording_sha256':digest(out),'outcome':result,'terminal_pose':end,'floor_contact':score['floor_contact']}
(ROOT/'recording-receipt.json').write_text(json.dumps(receipt,indent=2)+'\n');print(json.dumps(receipt),flush=True)
