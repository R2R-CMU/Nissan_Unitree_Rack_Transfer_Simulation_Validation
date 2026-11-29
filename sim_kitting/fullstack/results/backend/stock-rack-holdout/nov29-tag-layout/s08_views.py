"""Extract ordinary frames from the successful 94-tag run's verified station recordings."""
from io import BytesIO
from pathlib import Path
import subprocess
import sys

from PIL import Image, ImageDraw, ImageFont


def frame(path, seconds):
    encoded = subprocess.check_output([
        'ffmpeg', '-v', 'error', '-ss', str(seconds), '-i', str(path), '-frames:v', '1',
        '-f', 'image2pipe', '-c:v', 'png', 'pipe:1',
    ])
    return Image.open(BytesIO(encoded)).convert('RGB')


def export(folder, out):
    moments = [
        ('wide', 14.92, 'Leaving the source rack'),
        ('grip', 20.0, 'Carrying the part'),
        ('grip', 37.6, 'Part seated in D08'),
    ]
    images = [frame(folder / 'recordings-final' / f'film-{camera}.mp4', t)
              for camera, t, label in moments]
    width, height = images[0].size
    assert all(im.size == (width, height) for im in images)
    board = Image.new('RGB', (3*width + 8, height + 85), 'white')
    draw = ImageDraw.Draw(board)
    title = ImageFont.truetype('DejaVuSans-Bold.ttf', 28)
    small = ImageFont.truetype('DejaVuSans.ttf', 19)
    for i, (im, (camera, t, label)) in enumerate(zip(images, moments)):
        x = i*(width + 4)
        board.paste(im, (x, 0))
        draw.text((x+12, height+6), label, font=title, fill='#182835')
        draw.text((x+12, height+46), f'{t:.2f} s  |  {camera} camera', font=small, fill='#455b70')
    board.save(out, optimize=True)


if __name__ == '__main__':
    export(Path(sys.argv[1]), Path(sys.argv[2]))
