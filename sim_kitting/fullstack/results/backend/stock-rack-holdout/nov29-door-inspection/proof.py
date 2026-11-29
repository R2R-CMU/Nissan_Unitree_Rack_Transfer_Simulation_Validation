"""Draw paired head images from the archives. Source pixels remain unchanged."""
from pathlib import Path
import argparse
import json
from PIL import Image,ImageDraw,ImageFont

def draw(first,second,output):
    font_roots=('/System/Library/Fonts/Supplemental','/usr/share/fonts/truetype/dejavu')
    def font(size,bold=False):
        for root in font_roots:
            for name in (('Arial Bold.ttf','DejaVuSans-Bold.ttf') if bold else ('Arial.ttf','DejaVuSans.ttf')):
                src=Path(root)/name
                if src.exists():return ImageFont.truetype(str(src),size)
        return ImageFont.load_default(size=size)
    im=Image.new('RGB',(1336,536),'#f4f3ef');d=ImageDraw.Draw(im)
    d.text((20,15),'What the head camera saw at the assembly rack',font=font(33,True),fill='#152322')
    for idx,(image,title,text) in enumerate(((first,'S07 → D07   ·   25.799 s','Three painted points are visible on the part in the right hand.'),
                                             (second,'S04 → D05   ·   50.086 s','The hand is outside the image. The requested trim stayed at the source.'))):
        x=20+idx*656;im.paste(Image.open(image).convert('RGB'),(x,74))
        d.text((x,451),title,font=font(22,True),fill='#152322')
        d.text((x,490),text,font=font(17),fill='#233331')
    im.save(output,quality=91,optimize=True)
if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('first',type=Path);parser.add_argument('second',type=Path)
    parser.add_argument('out',type=Path);args=parser.parse_args();draw(args.first,args.second,args.out)
