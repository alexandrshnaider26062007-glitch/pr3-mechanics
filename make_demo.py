from pathlib import Path
import argparse
import csv
from collections import defaultdict
from PIL import Image, ImageDraw, ImageFont

MODES = ('Discrete', 'CCD', 'Multi-rate')
COLORS = {'rock': '#879db1', 'slow': '#4dc9ca', 'fast': '#ffab53', 'wall': '#53788b'}
SCALE = .75
SIZE = (960, 540)
ROOT = Path(__file__).resolve().parent
OUT = ROOT / 'demo'


def font(size):
    for path in (ROOT / 'assets' / 'demo.ttf', Path('C:/Windows/Fonts/segoeui.ttf'),
                 Path('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf')):
        if path.is_file():
            return ImageFont.truetype(str(path), size)
    return ImageFont.load_default(size=size)


def frame_image(mode, step, scene, bodies, trail):
    im = Image.new('RGB', SIZE, '#0f1926')
    draw = ImageDraw.Draw(im)

    def xy(x, y):
        return x * SCALE, y * SCALE

    def rectangle(x1, y1, x2, y2, color):
        draw.rectangle((*xy(x1, y1), *xy(x2, y2)), fill=color)

    def circle(x, y, radius, color, outline=None):
        draw.ellipse((*xy(x-radius, y-radius), *xy(x+radius, y+radius)),
                     fill=color, outline=outline)

    def label(x, y, text, size, color='#e7f0f8'):
        draw.text(xy(x, y), text, font=font(size), fill=color)

    for y in range(90, 650, 40):
        for x in range(40, 1260, 40):
            draw.point(xy(x, y), fill='#2f4151')
    for x, y in trail:
        circle(x, y, 2.5, '#a97140')
    for body, x, y, a, b, vx in bodies:
        if body == 'wall':
            rectangle(x, y, a, b, COLORS[body])
        elif body == 'fast':
            circle(x, y, a+1, COLORS[body], '#ffdaad')
        else:
            circle(x, y, a, COLORS[body])
    rectangle(0, 0, 1280, 83, '#172434')
    frequency = '60/240 Hz' if mode == 'Multi-rate' else '60 Hz'
    label(37, 10, f'{mode}   {frequency}', 25)
    info = f'2000 px/s   |   e = 0.80   |   step {step}'
    if mode == 'Multi-rate':
        info += '   |   4 fast substeps'
    label(38, 48, info, 15, '#acc5d5')
    if scene == 'shot':
        x, _, _, _, vx = next(b[1:] for b in bodies if b[0] == 'fast')
        label(568, 210, 'Control shot / 10 px wall', 24)
        label(573, 252, 'Orange dots show saved positions', 16, '#879db1')
        label(573, 287, f'x = {x:.2f} px     vx = {vx:.0f} px/s', 19, '#ffab53')
        if step >= 12:
            status = 'Collision detected' if vx < 0 else 'Projectile passed through the wall'
            label(573, 325, status, 19)
    else:
        label(570, 108, '24 dynamic disks / 5 static disks / up to 8 projectiles', 17)
    label(38, 684, 'Fixed-step simulation | replay from positions exported by the C++ engine', 14, '#879db1')
    return im


def replay():
    frames = defaultdict(list)
    with (ROOT / 'replay.csv').open(newline='', encoding='ascii') as source:
        for row in csv.DictReader(source):
            key = row['mode'], int(row['frame']), row['scene'], int(row['step'])
            body = tuple(float(row[k]) for k in ('x', 'y', 'a', 'b', 'vx'))
            frames[key].append((row['type'], *body))
    assert len(frames) == 216
    trail = []
    previous_mode = None
    for (mode, index, scene, step), bodies in frames.items():
        if mode != previous_mode:
            previous_mode = mode
            trail = []
        if scene == 'shot':
            ball = next(body for body in bodies if body[0] == 'fast')
            position = (ball[1], ball[2])
            if not trail or position != trail[-1]:
                trail.append(position)
        im = frame_image(mode, step, scene, bodies, trail if scene == 'shot' else [])
        if index == 24:
            im.save(OUT / f'{mode}.png')
        if mode == 'Multi-rate' and index == 55:
            im.save(OUT / 'Arena.png')
        yield im


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--csv', action='store_true', help='Render actual C++ replay.csv positions with Pillow')
    args = parser.parse_args()
    OUT.mkdir(exist_ok=True)
    if args.csv:
        source = replay()
    else:
        paths = sorted((OUT / 'frames').glob('*.ppm'))
        if len(paths) != 216:
            parser.error('Run pr3_sim.exe --capture first, or use --csv after pr3_verify.')
        for name in (*MODES, 'Arena'):
            with Image.open(OUT / f'{name}.ppm') as screenshot:
                screenshot.save(OUT / f'{name}.png')
        def read_frames():
            for path in paths:
                with Image.open(path) as im:
                    yield im.convert('RGB').resize(SIZE, Image.Resampling.LANCZOS)
        source = read_frames()
    result = [im.quantize(colors=80) for im in source]
    duration = [80, 80, 90] * 72
    result[0].save(OUT / 'PR3_demo.gif', save_all=True, append_images=result[1:],
                   duration=duration, loop=0, optimize=True, disposal=1)
    with Image.open(OUT / 'PR3_demo.gif') as clip:
        length = 0
        for index in range(clip.n_frames):
            clip.seek(index)
            length += clip.info['duration']
        assert length == 18000, length
        print(f'{clip.n_frames} stored GIF frames, {length/1000:.1f} seconds')


if __name__ == '__main__':
    main()
