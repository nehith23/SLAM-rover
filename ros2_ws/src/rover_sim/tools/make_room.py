#!/usr/bin/env python3
"""
Generates worlds/room.sdf and its textures: a 5 x 4 m furnished room with enough
visual detail for feature based SLAM. Also worlds/open.sdf, a bare 10 x 10 m floor for
the odometry test.

Only needed if you want to change the room. Needs numpy and Pillow:
    python3 tools/make_room.py
"""
import math
import os

import numpy as np
from PIL import Image, ImageDraw

HERE = os.path.dirname(os.path.abspath(__file__))
WORLDS = os.path.join(HERE, '..', 'worlds')
TEX = os.path.join(WORLDS, 'textures')
rng = np.random.default_rng(7)


def noise(w, h, scale, amp):
    """Smooth random variation, roughly +-amp."""
    small = rng.normal(size=(max(2, h // scale), max(2, w // scale))).astype(np.float32)
    im = Image.fromarray(small).resize((w, h), Image.BICUBIC)
    return np.asarray(im)[..., None] * amp


def save(arr, name):
    Image.fromarray(np.clip(arr, 0, 255).astype(np.uint8)).save(os.path.join(TEX, name), quality=88)


def wood_floor(w=2048, h=1640):
    im = np.zeros((h, w, 3), np.float32)
    plank = 82                                   # 20 cm planks at 410 px/m
    for r in range(0, h, plank):
        x = -int(rng.integers(0, 500))
        while x < w:
            ln = int(rng.integers(350, 640))
            a, b = max(x, 0), min(x + ln, w)
            if b > a:
                rows = im[r:r + plank, a:b]
                base = np.array([168, 122, 78]) * rng.uniform(0.72, 1.12)
                yy = np.arange(rows.shape[0])[:, None]
                xx = np.arange(rows.shape[1])[None, :]
                grain = np.sin(yy * rng.uniform(.35, .7) + 2.5 * np.sin(xx * rng.uniform(.006, .02) + rng.uniform(0, 6)))
                rows[:] = base + (grain * 11)[..., None]
                rows[:2] = 45
                rows[:, :2] = 45
                for _ in range(int(rng.integers(0, 3))):       # knots
                    cx, cy = rng.integers(0, rows.shape[1]), rng.integers(10, 70)
                    d = np.hypot((xx - cx) / 1.8, yy - cy)
                    rows[d < rng.integers(4, 9)] *= 0.45
            x += ln
    save(im + noise(w, h, 3, 5), 'floor.jpg')


def poster(w, h):
    """An abstract print: every one is different, which is what loop closure needs."""
    pal = rng.integers(20, 245, size=(6, 3))
    im = Image.new('RGB', (w, h), tuple(int(c) for c in pal[0]))
    d = ImageDraw.Draw(im)
    for _ in range(int(rng.integers(14, 26))):
        c = tuple(int(v) for v in pal[rng.integers(1, 6)])
        x, y = rng.integers(0, w), rng.integers(0, h)
        s = int(rng.integers(w // 12, w // 3))
        k = rng.integers(0, 4)
        if k == 0:
            d.ellipse([x - s, y - s, x + s, y + s], fill=c)
        elif k == 1:
            d.rectangle([x, y, x + s, y + int(s * rng.uniform(.2, 1.4))], fill=c)
        elif k == 2:
            d.polygon([(int(x + rng.integers(-s, s)), int(y + rng.integers(-s, s))) for _ in range(3)], fill=c)
        else:
            d.line([(int(x), int(y)), (int(x + s), int(y + rng.integers(-s, s)))], fill=c, width=max(4, w // 40))
    d.rectangle([0, 0, w - 1, h - 1], outline=(25, 22, 20), width=max(6, w // 28))
    return im


def wall(name, length, color, height=2.4, ppm=400, brick=False):
    w, h = int(length * ppm), int(height * ppm)
    im = np.ones((h, w, 3), np.float32) * np.array(color, np.float32)
    if brick:
        bh, bw = int(.075 * ppm), int(.22 * ppm)
        im[:] = 175
        for r, y in enumerate(range(0, h, bh)):
            for x in range(-(r % 2) * bw // 2, w, bw):
                im[y + 2:y + bh - 2, max(x + 2, 0):max(x + bw - 2, 0)] = np.array(color) * rng.uniform(.68, 1.2)
    im += noise(w, h, 40, 5) + noise(w, h, 5, 6)
    # wear marks and scuffs, low down where a 7 cm high camera looks
    img = Image.fromarray(np.clip(im, 0, 255).astype(np.uint8))
    d = ImageDraw.Draw(img)
    for _ in range(int(60 * length)):
        x, y = int(rng.integers(0, w)), int(h - rng.uniform(.1, 1.3) * ppm)
        s = int(rng.integers(2, 9))
        t = int(rng.integers(40, 235))
        d.ellipse([x, y, x + s, y + int(s * rng.uniform(.5, 2))], fill=(t, t, t))
    # skirting board
    d.rectangle([0, h - int(.09 * ppm), w, h], fill=(222, 218, 208))
    d.line([(0, h - int(.09 * ppm)), (w, h - int(.09 * ppm))], fill=(95, 90, 84), width=4)
    # pictures
    x = .25
    while x < length - .7:
        pw, ph = rng.uniform(.35, .75), rng.uniform(.4, .8)
        if x + pw > length - .15:
            break
        z = rng.uniform(.45, .9)
        img.paste(poster(int(pw * ppm), int(ph * ppm)), (int(x * ppm), int(h - (z + ph) * ppm)))
        x += pw + rng.uniform(.2, .55)
    # sockets
    for x in rng.uniform(.3, length - .3, 3):
        px, py = int(x * ppm), int(h - .32 * ppm)
        d.rectangle([px, py, px + 58, py + 36], fill=(245, 245, 240), outline=(80, 80, 80), width=2)
        for k in (12, 40):
            d.rectangle([px + k, py + 10, px + k + 6, py + 24], fill=(40, 40, 40))
    img.save(os.path.join(TEX, name), quality=88)


def books(w=900, h=1200, shelves=5):
    im = Image.new('RGB', (w, h), (70, 48, 32))
    d = ImageDraw.Draw(im)
    sh = h // shelves
    for s in range(shelves):
        x, floor = 24, (s + 1) * sh - 16
        d.rectangle([14, s * sh + 10, w - 14, floor], fill=(32, 23, 17))
        while x < w - 60:
            bw = int(rng.integers(16, 52))
            bh = int(rng.uniform(.55, .9) * (sh - 26))
            if rng.random() < .08:
                x += bw
                continue
            c = tuple(int(v) for v in rng.integers(30, 230, 3))
            d.rectangle([x, floor - bh, x + bw, floor], fill=c, outline=(20, 20, 20))
            t = tuple(255 - v for v in c)
            d.rectangle([x + 4, floor - int(bh * .8), x + bw - 4, floor - int(bh * rng.uniform(.5, .75))], fill=t)
            x += bw + 1
    im.save(os.path.join(TEX, 'books.jpg'), quality=88)


def fabric(name, color, s=768):
    yy, xx = np.mgrid[0:s, 0:s]
    weave = 9 * np.sin(xx * .55) * np.sin(yy * .55)
    stripe = 26 * (np.sin(xx * .05) > .55) - 24 * (np.sin(yy * .041 + 1) > .7)
    save(np.array(color, np.float32) + (weave + stripe)[..., None] + noise(s, s, 24, 9) + noise(s, s, 3, 7), name)


def rug(w=1024, h=720):
    im = Image.new('RGB', (w, h), (120, 34, 40))
    d = ImageDraw.Draw(im)
    for i, c in enumerate([(226, 198, 150), (32, 46, 82), (196, 120, 50)]):
        m = 24 + 34 * i
        d.rectangle([m, m, w - m, h - m], outline=c, width=12)
    for gx in range(170, w - 140, 110):
        for gy in range(170, h - 140, 100):
            r = int(rng.integers(18, 42))
            c = [(226, 198, 150), (32, 46, 82), (196, 120, 50), (70, 120, 96)][rng.integers(0, 4)]
            d.polygon([(gx, gy - r), (gx + r, gy), (gx, gy + r), (gx - r, gy)], fill=c)
            d.ellipse([gx - 7, gy - 7, gx + 7, gy + 7], fill=(240, 230, 210))
    save(np.asarray(im, np.float32) + noise(w, h, 2, 8), 'rug.jpg')


def cardboard(s=512):
    im = Image.fromarray(np.clip(np.array([182, 140, 92], np.float32) + noise(s, s, 30, 7) + noise(s, s, 3, 5)
                                 + np.zeros((s, s, 3), np.float32), 0, 255).astype(np.uint8))
    d = ImageDraw.Draw(im)
    d.rectangle([0, 225, s, 285], fill=(206, 184, 140))
    d.rectangle([50, 320, 250, 460], fill=(240, 240, 235), outline=(60, 60, 60), width=3)
    for i in range(24):
        x = 64 + i * 7
        d.rectangle([x, 390, x + int(rng.integers(1, 6)), 445], fill=(20, 20, 20))
    for i in range(3):
        d.rectangle([64, 335 + i * 16, 64 + int(rng.integers(70, 170)), 342 + i * 16], fill=(70, 70, 70))
    d.polygon([(380, 340), (430, 400), (330, 400)], fill=(170, 40, 30))
    d.rectangle([365, 400, 395, 455], fill=(170, 40, 30))
    im.save(os.path.join(TEX, 'cardboard.jpg'), quality=88)


def wood(name, color, w=768, h=512):
    yy, xx = np.mgrid[0:h, 0:w]
    g = 13 * np.sin(yy * .16 + 3 * np.sin(xx * .008)) + 7 * np.sin(yy * .47 + xx * .01)
    save(np.array(color, np.float32) + g[..., None] + noise(w, h, 4, 6), name)


# ---------------------------------------------------------------- world file
def material(tex=None, color=None):
    if tex:
        return (f'<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><specular>0.05 0.05 0.05 1</specular>'
                f'<pbr><metal><albedo_map>textures/{tex}</albedo_map><roughness>0.9</roughness>'
                f'<metalness>0.0</metalness></metal></pbr></material>')
    c = ' '.join(str(v) for v in color)
    return f'<material><ambient>{c} 1</ambient><diffuse>{c} 1</diffuse><specular>0.05 0.05 0.05 1</specular></material>'


def shape(name, geom, pose, mat, collide=True):
    p = ' '.join(f'{v:.4f}' for v in pose)
    s = f'      <visual name="{name}_v"><pose>{p}</pose><geometry>{geom}</geometry>{mat}</visual>\n'
    if collide:
        s += f'      <collision name="{name}_c"><pose>{p}</pose><geometry>{geom}</geometry></collision>\n'
    return s


def box(name, size, pose, mat, collide=True):
    pose = tuple(pose) + (0,) * (6 - len(pose))
    return shape(name, '<box><size>{} {} {}</size></box>'.format(*size), pose, mat, collide)


def cyl(name, r, length, pose, mat, collide=True):
    pose = tuple(pose) + (0,) * (6 - len(pose))
    return shape(name, f'<cylinder><radius>{r}</radius><length>{length}</length></cylinder>', pose, mat, collide)


def model(name, pose, body):
    p = ' '.join(f'{v:.4f}' for v in pose)
    return f'    <model name="{name}"><static>true</static><pose>{p}</pose>\n     <link name="link">\n{body}     </link>\n    </model>\n'


def build_world():
    L, W, H, T = 5.0, 4.0, 2.4, 0.1             # room inside size, wall height and thickness
    m = []
    m.append(model('floor', (0, 0, 0, 0, 0, 0), box('floor', (L, W, .1), (0, 0, -.05), material('floor.jpg'))))
    m.append(model('rug', (-.1, -.15, 0, 0, 0, 0), box('rug', (1.7, 1.2, .002), (0, 0, .001), material('rug.jpg'), False)))
    m.append(model('wall_north', (0, W / 2 + T / 2, H / 2, 0, 0, 0), box('w', (L + 2 * T, T, H), (0, 0, 0), material('wall_n.jpg'))))
    m.append(model('wall_south', (0, -W / 2 - T / 2, H / 2, 0, 0, 0), box('w', (L + 2 * T, T, H), (0, 0, 0), material('wall_s.jpg'))))
    m.append(model('wall_east', (L / 2 + T / 2, 0, H / 2, 0, 0, 0), box('w', (T, W, H), (0, 0, 0), material('wall_e.jpg'))))
    m.append(model('wall_west', (-L / 2 - T / 2, 0, H / 2, 0, 0, 0), box('w', (T, W, H), (0, 0, 0), material('wall_w.jpg'))))

    sofa, dark, oak = material('sofa.jpg'), material('wood_dark.jpg'), material('wood_oak.jpg')
    b = box('base', (1.7, .75, .38), (0, 0, .23), sofa)
    b += box('back', (1.7, .2, .42), (0, .275, .63), sofa)
    b += box('arm_l', (.18, .75, .2), (-.76, 0, .52), sofa) + box('arm_r', (.18, .75, .2), (.76, 0, .52), sofa)
    for i, (x, y) in enumerate([(-.78, -.3), (.78, -.3), (-.78, .3), (.78, .3)]):
        b += box(f'foot{i}', (.05, .05, .04), (x, y, .02), dark)
    m.append(model('sofa', (-.6, 1.58, 0, 0, 0, 0), b))

    b = box('top', (1.0, .6, .035), (0, 0, .42), oak)
    for i, (x, y) in enumerate([(-.45, -.25), (.45, -.25), (-.45, .25), (.45, .25)]):
        b += box(f'leg{i}', (.05, .05, .4025), (x, y, .20125), dark)
    m.append(model('coffee_table', (-.55, .45, 0, 0, 0, .12), b))

    m.append(model('bookshelf', (2.32, -.6, 0, 0, 0, 0), box('body', (.32, 1.0, 1.7), (0, 0, .85), material('books.jpg'))))

    b = box('top', (1.3, .65, .03), (0, 0, .73), oak) + box('drawers', (.4, .58, .7), (.42, 0, .365), dark)
    b += box('leg0', (.05, .05, .715), (-.6, -.28, .3575), dark) + box('leg1', (.05, .05, .715), (-.6, .28, .3575), dark)
    b += box('screen', (.6, .03, .36), (-.1, .2, 1.0), material('poster_a.jpg'), False)
    m.append(model('desk', (1.05, -1.64, 0, 0, 0, math.pi), b))

    b = cyl('seat', .21, .05, (0, 0, .46), material('cushion.jpg')) + cyl('stem', .03, .38, (0, 0, .245), material(color=(.2, .2, .22)))
    b += cyl('foot', .2, .05, (0, 0, .03), material(color=(.15, .15, .17)))
    m.append(model('stool', (1.15, -.85, 0, 0, 0, 0), b))

    m.append(model('box_1', (-2.1, -1.55, 0, 0, 0, .25), box('b', (.45, .38, .34), (0, 0, .17), material('cardboard.jpg'))))
    m.append(model('box_2', (-2.12, -1.52, .34, 0, 0, -.2), box('b', (.32, .3, .26), (0, 0, .13), material('cardboard.jpg'))))
    m.append(model('box_3', (-1.45, -1.7, 0, 0, 0, -.35), box('b', (.36, .3, .28), (0, 0, .14), material('cardboard.jpg'))))

    m.append(model('cabinet', (1.75, 1.76, 0, 0, 0, 0), box('b', (1.1, .42, .8), (0, 0, .4), material('cabinet.jpg'))))
    b = cyl('pot', .15, .28, (0, 0, .14), material('pot.jpg'))
    for i in range(9):
        a = i * 2.4
        b += box(f'leaf{i}', (.32, .07, .012), (.13 * math.cos(a), .13 * math.sin(a), .42 + .05 * i, 0, -.75, a),
                 material(color=(.1 + .02 * (i % 3), .33 + .05 * (i % 4), .12)), False)
    m.append(model('plant', (2.2, .95, 0, 0, 0, 0), b))
    b = cyl('foot', .15, .03, (0, 0, .015), dark) + cyl('stem', .015, 1.4, (0, 0, .73), material(color=(.2, .2, .2)))
    b += cyl('shade', .17, .26, (0, 0, 1.5), material('cushion.jpg'), False)
    m.append(model('lamp', (-1.85, 1.6, 0, 0, 0, 0), b))
    m.append(model('side_table', (-2.2, .1, 0, 0, 0, 0), box('b', (.42, .5, .5), (0, 0, .25), material('drawers.jpg'))))

    write_world('room', m)
    write_world('open', [model('floor', (0, 0, 0, 0, 0, 0), box('floor', (10, 10, .1), (0, 0, -.05), material('floor.jpg')))])


def write_world(name, m):
    world = f'''<?xml version="1.0"?>
<!-- Generated by tools/make_room.py. Edit that file, not this one. -->
<sdf version="1.9">
  <world name="{name}">
    <physics name="step" type="ignored">
      <max_step_size>0.0025</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="ignition-gazebo-physics-system" name="ignition::gazebo::systems::Physics"/>
    <plugin filename="ignition-gazebo-user-commands-system" name="ignition::gazebo::systems::UserCommands"/>
    <plugin filename="ignition-gazebo-scene-broadcaster-system" name="ignition::gazebo::systems::SceneBroadcaster"/>
    <plugin filename="ignition-gazebo-imu-system" name="ignition::gazebo::systems::Imu"/>
    <plugin filename="ignition-gazebo-sensors-system" name="ignition::gazebo::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>

    <scene><ambient>0.55 0.55 0.55 1</ambient><background>0.75 0.80 0.86 1</background><shadows>true</shadows><grid>false</grid></scene>
    <light name="sun" type="directional">
      <pose>0 0 6 0 0 0</pose><cast_shadows>true</cast_shadows>
      <diffuse>0.75 0.73 0.68 1</diffuse><specular>0.1 0.1 0.1 1</specular>
      <direction>-0.35 0.25 -0.9</direction>
    </light>
    <light name="fill" type="directional">
      <pose>0 0 6 0 0 0</pose><cast_shadows>false</cast_shadows>
      <diffuse>0.40 0.42 0.46 1</diffuse><specular>0 0 0 1</specular>
      <direction>0.6 -0.5 -0.35</direction>
    </light>

{''.join(m)}  </world>
</sdf>
'''
    with open(os.path.join(WORLDS, f'{name}.sdf'), 'w') as f:
        f.write(world)


def main():
    os.makedirs(TEX, exist_ok=True)
    wood_floor()
    wall('wall_n.jpg', 5.2, (196, 205, 190))
    wall('wall_s.jpg', 5.2, (214, 200, 176))
    wall('wall_e.jpg', 4.0, (158, 82, 62), brick=True)
    wall('wall_w.jpg', 4.0, (150, 172, 190))
    books()
    rug()
    cardboard()
    fabric('sofa.jpg', (70, 92, 118))
    fabric('cushion.jpg', (198, 142, 62))
    fabric('pot.jpg', (176, 92, 62))
    wood('wood_dark.jpg', (92, 62, 42))
    wood('wood_oak.jpg', (186, 146, 98))
    poster(640, 384).save(os.path.join(TEX, 'poster_a.jpg'), quality=88)
    for name, w, h, cols, rows, col in [('cabinet.jpg', 1100, 800, 3, 2, (206, 200, 186)), ('drawers.jpg', 500, 500, 1, 3, (128, 84, 54))]:
        wood(name, col, w, h)
        im = Image.open(os.path.join(TEX, name))
        d = ImageDraw.Draw(im)
        for i in range(cols):
            for j in range(rows):
                x0, y0, x1, y1 = i * w // cols + 10, j * h // rows + 10, (i + 1) * w // cols - 10, (j + 1) * h // rows - 10
                d.rectangle([x0, y0, x1, y1], outline=(40, 32, 26), width=5)
                d.ellipse([(x0 + x1) // 2 - 13, y0 + 24, (x0 + x1) // 2 + 13, y0 + 50], fill=(35, 35, 38))
        im.save(os.path.join(TEX, name), quality=88)
    build_world()


if __name__ == '__main__':
    main()
