"""Export the complete, scored S03 to D03 run from two synchronized recordings."""
import hashlib
import json
from pathlib import Path
import sys

import imageio_ffmpeg
from PIL import Image, ImageDraw, ImageFont

source, dest = map(Path, sys.argv[1:])
dest.mkdir(parents=True, exist_ok=True)
proof = json.loads((source/'film-verified.json').read_text())
score = json.loads((source/'onboard-score.json').read_text())
assert score['by_order'][0]['accepted'] and score['accepted'] == 1 and proof['frames'] == 1018
fonts = Path('/System/Library/Fonts/Supplemental')
def font(n, bold=False):
    return ImageFont.truetype(str(fonts / ('Arial Bold.ttf' if bold else 'Arial.ttf')), n)
title, small, main, sub = font(28, True), font(17), font(25,True), font(19)
names = ('wide', 'grip')
streams = []
for name in names:
    f = source/f'film-{name}.mp4'
    assert hashlib.sha256(f.read_bytes()).hexdigest() == proof['sha256'][name]
    s = imageio_ffmpeg.read_frames(str(f), pix_fmt='rgb24')
    assert next(s)['size'] == (768,486)
    streams.append(s)
timeline = [(0.,'Locate the source rack'),(10.14,'Close the right hand on the hatch trim'),
            (11.4,'Lift from S03'),(12.42,'Pull the trim clear of the rack'),
            (15.66,'Check the grasp with the head camera'),(16.18,'Carry to the assembly rack'),
            (25.279,'Turn the trim for D03'),(29.899,'Insert into D03'),
            (33.559,'Lower onto the supports'),(34.559,'Release the trim'),
            (35.52,'Withdraw the hand'),(38.621,'Check that the trim is seated')]
fps = proof['fps']
out = dest/'G1-S03-to-D03.mp4'
enc = imageio_ffmpeg.write_frames(str(out),(1536,588),fps=fps,codec='libx264',
    pix_fmt_in='rgb24',pix_fmt_out='yuv420p',macro_block_size=1,
    output_params=['-threads','2','-preset','veryfast','-crf','18','-movflags','+faststart'])
enc.send(None)
for i, pair in enumerate(zip(*streams)):
    t=40.72 if i==proof['frames']-1 else i/fps
    page=Image.new('RGB',(1536,588),'#152226')
    dr=ImageDraw.Draw(page)
    dr.text((20,8),'S03 → D03   /   Upper hatch finisher',font=title,fill='#f3f6f2')
    dr.text((1516,17),'G1 simulation   ·   One head RGB-D camera for control',font=small,fill='#d1dcda',anchor='ra')
    for j,(buf,label) in enumerate(zip(pair,('Workcell','Right-hand close-up'))):
        pic=Image.frombytes('RGB',(768,486),buf)
        page.paste(pic.crop((0,0,768,432)),(768*j,79))
        dr.text((20+j*768,48),label,font=sub,fill='#e6ecec')
    dr.rectangle((767,48,768,511),fill='#9caeac')
    phase=next(s for tm,s in reversed(timeline) if t>=tm)
    if i==proof['frames']-1:phase='Placement confirmed'
    dr.text((20,519),phase,font=main,fill='#f4f8f5')
    dr.text((1516,525),f'{min(t,40.72):05.2f} / 40.72 s',font=sub,fill='#d3e9e0',anchor='ra')
    dr.text((20,557),'Simulated top receiver with shortened guides and a thumb recess',font=small,fill='#c1cdce')
    dr.text((1516,557),'Full trial at 1× speed',font=small,fill='#c1cdce',anchor='ra')
    enc.send(page.tobytes())
    if i in (389,650,1003):
        page.save(dest/f'frame-{i}.jpg',quality=90)
enc.close()
for stream in streams: stream.close()
assert i+1==proof['frames']
n,d=imageio_ffmpeg.count_frames_and_secs(str(out))
assert n==proof['frames'] and abs(d-40.72)<.02
manifest={'run_id':score['run_id'],'frames':n,'duration_s':d,'views':list(names),
          'video_sha256':hashlib.sha256(out.read_bytes()).hexdigest(),'source':proof,'result':score['by_order'][0]}
(dest/'G1-S03-to-D03.json').write_text(json.dumps(manifest,indent=2)+'\n')
print(n,d,out.stat().st_size)
