"""Make a two-frame review from the actual D06 observer recording."""
import io
import json
from pathlib import Path
import subprocess
from PIL import Image, ImageDraw,ImageFont

study=Path(__file__).parent
plan=json.loads((study/'protocol.json').read_text());r=next(x for x in plan['orders'] if x['destination']==6)
root=Path('sim_kitting/fullstack/results/onboard').resolve()/f"stock-pilot-am-{r['seed']}-head-rgbd-s{r['source']:02d}"
data=json.loads((study/'D06-seating.json').read_text())
image=Image.new('RGB',(1280,421),'#fcfcfa')
draw=ImageDraw.Draw(image)
bold=ImageFont.truetype('DejaVuSans-Bold.ttf',19);regular=ImageFont.truetype('DejaVuSans.ttf',16)
for i,(k,title) in enumerate([('open_command','Hand starts opening'),('final','Part at rest')]):
    sample=data[k];t=min(sample['time_s'],data['final']['time_s']-.08)
    raw=subprocess.check_output(['ffmpeg','-nostdin','-v','error','-threads','1','-ss',str(t),'-i',str(root/'recordings-final/film-grip.mp4'),'-frames:v','1','-f','image2pipe','-vcodec','png','pipe:1'])
    with Image.open(io.BytesIO(raw)) as frame:
        img=frame.convert('RGB')
        # The UI inserts its own data bar below the 432-pixel camera image.
        img=img.crop((0,0,img.width,min(432,img.height))).resize((640,360))
        image.paste(img,(i*640,0))
    draw.text((i*640+13,365),title,font=bold,fill='#18222c')
    draw.text((i*640+13,393),f"{sample['time_s']:.2f} s     Position error {sample['position_error_mm']:.1f} mm     Angle error {sample['angular_error_deg']:.1f}°",font=regular,fill='#303d48')
image.save(study/'D06-release.jpg',quality=90)
