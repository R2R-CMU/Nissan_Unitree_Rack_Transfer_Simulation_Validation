"""Join the original and independently verified placement-stage physics recordings at simulation time."""
import hashlib
import json
from pathlib import Path

import imageio_ffmpeg
from PIL import Image, ImageDraw, ImageFont

folder = Path('sim_kitting/fullstack/results/backend/onboard-top-pockets/receiver-comparison')
font_root = Path('/System/Library/Fonts/Supplemental')
def font(size, strong=False):
    return ImageFont.truetype(str(font_root / ('Arial Bold.ttf' if strong else 'Arial.ttf')), size)

names = ('original', 'confirmed')
proofs = [json.loads((folder / (name + '.json')).read_text()) for name in names]
streams = [imageio_ffmpeg.read_frames(str(folder / (name + '.mp4')), pix_fmt='rgb24') for name in names]
for stream in streams:
    next(stream)
fps = proofs[1]['fps']
frame_count = proofs[1]['frames']
final_still_frames = fps
output = folder / 'confirmed-placement.mp4'
writer = imageio_ffmpeg.write_frames(str(output), (1440,560), fps=fps, codec='libx264',
    pix_fmt_in='rgb24', pix_fmt_out='yuv420p', macro_block_size=1,
    output_params=['-threads', '1', '-preset', 'veryfast', '-crf', '17', '-movflags', '+faststart'])
writer.send(None)
for i in range(frame_count):
    frames = [next(stream) for stream in streams]
    last = i == frame_count - 1
    stamp = proofs[1]['end'] if last else proofs[1]['start'] + i / fps
    page = Image.new('RGB', (1440,560), '#131b20')
    draw = ImageDraw.Draw(page)
    draw.text((22,12), 'D03  /  Upper hatch finisher', font=font(24,True),fill='#eef2f0')
    draw.text((1418,18), 'Placement-stage physics replay  •  1× speed',font=font(17),fill='#c6ccca',anchor='ra')
    for col,(buf,title) in enumerate(zip(frames,('Original shelf','Shortened guides and thumb recess'))):
        img = Image.frombytes('RGB',(720,432),buf)
        page.paste(img.crop((0,52,720,432)),(720*col,100))
        draw.text((22+720*col,58),title,font=font(24,True),fill='#ffffff')
    draw.rectangle((719,52,720,544),fill='#808e90')
    if stamp < 32.8:
        action = 'Approaching the pocket'
    elif stamp < 33.8:
        action = 'Lowering the part'
    elif stamp < 35.0:
        action = 'Opening the fingers'
    else:
        action = 'Withdrawing the hand'
    if stamp < 37.0:
        for x in (22,742):
            draw.text((x,498),action,font=font(22),fill='#d9e2e0')
    else:
        draw.text((22,498),'The part fell to the floor.',font=font(22),fill='#fcc3b0')
        right = 'The G1 checks the pocket with its head camera.'
        if last:
            right = 'Confirmed in D03. Position error 17 mm, angle error 13°.'
        draw.text((742,498),right,font=font(21,last),fill='#cae6d7')
    timing = f'Final frame  •  {stamp:.2f} s' if last else f'{stamp:.2f} s'
    draw.text((1418,541),timing,font=font(14),fill='#c3c8c9',anchor='ra')
    writer.send(page.tobytes())
    if last:
        page.save(folder/'confirmed-placement.jpg',quality=93)
        for _ in range(final_still_frames):
            writer.send(page.tobytes())
writer.close()
for stream in streams:
    stream.close()
proof=dict(fps=fps,physics_frames=frame_count,final_still_frames=final_still_frames,
    playback_duration_s=(frame_count+final_still_frames)/fps,segments=proofs,
    scope='Original full run versus modified workcell resumed from the same pre-insertion state. Both images show rendered physical poses at matching simulation times; no fresh source pickup is claimed.',
    independent_score='../checkpoints/integrated-placement-1.json',
    sha256=hashlib.sha256(output.read_bytes()).hexdigest())
(folder/'confirmed-placement.json').write_text(json.dumps(proof,indent=2)+'\n')
print(proof['sha256'], output.stat().st_size)
