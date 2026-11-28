from pathlib import Path
import json,hashlib
import numpy as np,imageio_ffmpeg
from PIL import ImageFont,ImageDraw,Image
folder=Path('sim_kitting/fullstack/results/backend/onboard-top-pockets/receiver-comparison')
reg='/System/Library/Fonts/Supplemental/Arial.ttf';bd='/System/Library/Fonts/Supplemental/Arial Bold.ttf'
def textfont(size,bold=False):return ImageFont.truetype(bd if bold else reg,size)
streams=[imageio_ffmpeg.read_frames(str(folder/(name+'.mp4')),pix_fmt='rgb24') for name in ('original','recess')];meta=[next(s) for s in streams]
fps=25;out=folder/'top-shelf-comparison.mp4';sink=imageio_ffmpeg.write_frames(str(out),(1440,560),fps=fps,codec='libx264',pix_fmt_in='rgb24',pix_fmt_out='yuv420p',macro_block_size=1,output_params=['-threads','1','-preset','veryfast','-crf','17','-movflags','+faststart']);sink.send(None)
for j,(raw1,raw2) in enumerate(zip(*streams)):
    stamp=30+j/fps
    pic=Image.new('RGB',(1440,560),(19,27,32));draw=ImageDraw.Draw(pic)
    draw.text((22,12),'D03  /  Upper hatch finisher',font=textfont(24,True),fill=(238,242,240));draw.text((1418,18),'Simulated placement  •  1× speed',font=textfont(17),fill=(198,204,202),anchor='ra')
    for k,(raw,label) in enumerate(zip((raw1,raw2),('Original shelf','Shortened guides and thumb recess'))):
        image=Image.frombytes('RGB',(720,432),raw)
        # The scene stamp sits in the top 49px of the two individual proofs.
        pic.paste(image.crop((0,52,720,432)),(720*k,100))
        draw.text((22+720*k,58),label,font=textfont(24,True),fill=(255,255,255))
    draw.rectangle((719,52,720,544),fill=(128,142,144))
    if stamp<33.8:phase='Lowering the part' if stamp>=32.8 else 'Approaching the pocket'
    elif stamp<35:phase='Opening the fingers'
    elif stamp<37.8:phase='Withdrawing the hand'
    else:phase='Checking placement'
    if stamp>37:
        draw.text((22,498),'The part fell to the floor.',font=textfont(22),fill=(252,195,176))
        draw.text((742,498),'The shelf supports the part. The robot asked for confirmation.',font=textfont(20),fill=(202,230,215))
    else:
        for x in (22,742):draw.text((x,498),phase,font=textfont(22),fill=(217,226,224))
    draw.text((1418,541),f'{stamp:.1f} s',font=textfont(13),fill=(195,200,201),anchor='ra')
    sink.send(pic.tobytes())
    if j==215:pic.save(folder/'seated-comparison.jpg',quality=92)
sink.close()
for s in streams:s.close()
print(j+1,out.stat().st_size)
proof=dict(fps=fps,frames=j+1,duration_s=(j+1)/fps,segments=[json.load(open(folder/(n+'.json'))) for n in ('original','recess')],scope='Original full physical run and a matched alternate-fixture placement branch; the clip starts at 30 simulated seconds and ends at 40.84 seconds.',sha256=hashlib.sha256(out.read_bytes()).hexdigest());(folder/'comparison.json').write_text(json.dumps(proof,indent=2)+'\n')
