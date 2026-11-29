"""Show four unaltered G1 head exposures from a grasp that physics confirmed as placed."""
import json
from pathlib import Path
from PIL import Image,ImageDraw,ImageFont
study=Path(__file__).resolve().parent
def font(size,bold=False):
    names=['/System/Library/Fonts/Supplemental/Arial '+('Bold' if bold else '')+'.ttf','/System/Library/Fonts/Supplemental/Arial.ttf',
           '/usr/share/fonts/truetype/dejavu/DejaVuSans'+('-Bold' if bold else '')+'.ttf']
    return next((ImageFont.truetype(n,size) for n in names if Path(n).is_file()),ImageFont.load_default())
for label in ('control','candidate'):
    target=study/f'restore-s07-{label}.json'
    if not target.exists():continue
    data=json.loads(target.read_text())
    if not data['independent_score'][0]['accepted']:continue
    out=Image.new('RGB',(1148,817),'#f8f7f4');d=ImageDraw.Draw(out)
    d.text((16,12),'S07 to D07  |  Back-door trim',font=font(30,True),fill='#18282b')
    d.text((16,52),'G1 head camera during a continuation from a saved source grasp',font=font(19),fill='#344a50')
    for i,(phase,name) in enumerate((('carry','Clear of source'),('insert','Insert'),('open','Release'),('finished','Verify placement'))):
        frame=next(r for r in data['head_frames'] if r['stage']==phase)
        p=Image.open(study/frame['file']).convert('RGB');p.thumbnail((552,320),Image.Resampling.LANCZOS)
        x=16+(i%2)*565;y=89+(i//2)*359
        out.paste(p,(x,y));d.text((x,y+p.height+7),f"{name}    {frame['t']:.2f} s",font=font(20,True),fill='#203c42')
    out.save(study/f's07-{label}-placed.jpg',quality=92)
