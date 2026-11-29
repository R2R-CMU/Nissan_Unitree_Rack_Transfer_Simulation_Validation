"""Four original camera exposures from the independently scored D07 continuation."""
import json
from pathlib import Path
from PIL import Image,ImageDraw,ImageFont
p=Path(__file__).resolve().parent
result=json.loads((p/'checkpoint-scored-door-triangle-depth-bi.json').read_text())
score=result['independent_score'][0]
assert score['accepted'] and score['in_assigned_pocket'] and score['physically_released']
def font(size,bold=False):
    locations=['/System/Library/Fonts/Supplemental/Arial Bold.ttf' if bold else '/System/Library/Fonts/Supplemental/Arial.ttf',
               '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf' if bold else '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf']
    return next((ImageFont.truetype(s,size) for s in locations if Path(s).exists()),ImageFont.load_default(size=size))
frames=[(25.04,'At the rack'),(29.66,'Insert'),(34.32,'Release'),(39.48,'After withdrawal')]
out=Image.new('RGB',(1160,839),'#f6f5f1');d=ImageDraw.Draw(out)
d.text((18,14),'D07 back-door trim transfer',font=font(31,True),fill='#162322')
d.text((19,56),'Actual G1 head exposures from the restored destination approach',font=font(18),fill='#314340')
for i,(t,title) in enumerate(frames):
    source=min(result['head_images'],key=lambda r:abs(r['t']-t))
    x,y=18+(i%2)*570,94+(i//2)*369
    img=Image.open(p/source['file']).convert('RGB').resize((554,312),Image.Resampling.LANCZOS)
    out.paste(img,(x,y));d.text((x,y+324),f"{title}   ·   {source['t']:.2f} s",font=font(20,True),fill='#162322')
out.save(p/'scored-checkpoint.jpg',quality=92)
