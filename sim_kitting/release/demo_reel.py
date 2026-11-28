"""Cut a brief engineering review from the original, synchronized physics recordings."""
import argparse
import hashlib
import json
from pathlib import Path
from subprocess import run
from tempfile import TemporaryDirectory

from PIL import Image, ImageDraw, ImageFont

SIM = Path(__file__).resolve().parents[1]
R = SIM/'fullstack/results/compact-ui'
FPS = 25
MIXED = 'mixed-warp-web-guide'
DOOR = 's07-to-d07-thumb-cover'
# Each edit stays on the source simulation's clock at normal speed.
CHAPTERS = [
    (MIXED, 'Continuous order', 'B-pillar trim', 'S08  →  D08',
     ['Placed', '3 mm from target'], [('wide',1,4),('grip',9,6),('robot',15.6,2),('grip',19,6),('grip',30,5)]),
    (MIXED, 'Same order', 'Upper hatch trim', 'S09  →  D09',
     ['Placed', '42 mm from target'], [('grip',55,5),('robot',63,2),('grip',67,6),('grip',80,5)]),
    (MIXED, 'Same order', 'Back-door trim', 'S07  →  D07',
     ['Dropped at pickup', '2 of 3 parts placed'], [('grip',107,6.48)]),
    (DOOR, 'Separate prototype trial', 'Back-door trim', 'S07  →  D07',
     ['Placed with rack contact', '9 mm from target'], [('grip',9,6),('grip',19,4),('robot',34,2),('grip',40,3),('grip',50,5.52)])]


def checksum(file):
    return hashlib.sha256(file.read_bytes()).hexdigest()


def panel(path, chapter, title, route, findings):
    card=Image.new('RGB',(1280,720),'#101916')
    d=ImageDraw.Draw(card)
    def text(x,y,t,size,color='#f1f4ec',bold=False):
        font=ImageFont.truetype('DejaVuSans-Bold.ttf' if bold else 'DejaVuSans.ttf',size)
        d.text((x,y),t,font=font,fill=color,stroke_width=0)
    text(28,15,'Reel to Real',23,bold=True)
    text(220,17,'Factory kitting simulation',21,'#c1d1c7')
    text(984,15,'ENGINEERING REVIEW',15,'#a6c9b6',True)
    d.rectangle((984,114,1044,117),fill='#9fcaa5')
    text(984,144,chapter,20,'#b6d9bf')
    text(984,194,title,28,bold=True)
    text(984,249,route,25)
    d.line([(984,321),(1250,321)],fill='#41554a',width=1)
    for i,detail in enumerate(findings):
        text(984,350+i*39,detail,19 if i==0 else 17,'#f0f4ed' if i==0 else '#c1d1c7',i==0)
    if chapter=='Separate prototype trial':
        text(984,462,'3 mm thumb cover',18,'#c1d1c7')
        text(984,491,'Wider carry path',18,'#c1d1c7')
    text(28,668,'MuJoCo Warp  /  RTX 5090',19,'#c1d1c7')
    text(984,669,'Proxy parts and racks',18,'#c1d1c7')
    card.save(path)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    output=args.output.resolve()
    output.parent.mkdir(parents=True,exist_ok=True)
    proof=[]
    with TemporaryDirectory(dir=output.parent) as temp:
        temp=Path(temp)
        for j,(folder,chapter,name,route,findings,clips) in enumerate(CHAPTERS):
            sheet=temp/f'panel-{j}.png'
            panel(sheet,chapter,name,route,findings)
            manifest=json.loads((R/folder/'film-views.json').read_text())
            for view,start,seconds in clips:
                src=R/folder/manifest['views'][view]['file']
                if checksum(src)!=manifest['views'][view]['sha256']:
                    raise ValueError(f'Camera file does not match its source trajectory: {src}')
                if start+seconds > manifest['encoded_seconds']+.001:
                    raise ValueError(f'Interval extends beyond the measured run: {src}')
                dst=temp/f'cut-{len(proof):02}.mp4'
                run(['ffmpeg','-y','-loglevel','error','-threads','2','-loop','1','-framerate','25','-i',str(sheet),
                     '-ss',str(start),'-i',str(src),'-filter_complex_threads','2','-filter_complex',
                     '[1:v]scale=960:602[v];[0:v][v]overlay=0:48:shortest=1[out]','-map','[out]',
                     '-frames:v',str(round(seconds*FPS)),'-c:v','libx264','-threads','2','-preset','veryfast','-crf','17',
                     '-pix_fmt','yuv420p','-an',str(dst)],check=True)
                proof.append(dict(chapter=chapter,part=name,run=folder,view=view,source_start_s=start,
                                  frames=round(seconds*FPS),trajectory_sha256=manifest['trajectory_sha256'],
                                  source_file_sha256=manifest['views'][view]['sha256']))
        listing=temp/'list.txt'
        listing.write_text(''.join(f"file '{p.name}'\n" for p in sorted(temp.glob('cut-*.mp4'))))
        final=temp/'review.mp4'
        run(['ffmpeg','-y','-loglevel','error','-f','concat','-safe','1','-i',str(listing),
             '-c','copy','-movflags','+faststart',str(final)],check=True)
        final.replace(output)
    output.with_suffix('.json').write_text(json.dumps(dict(fps=FPS,playback_speed=1,clips=proof,
        duration_s=sum(p['frames'] for p in proof)/FPS,sha256=checksum(output)),indent=2)+'\n')


if __name__=='__main__':
    main()
