"""Render two D05 releases using the same initial pose and a view from the aisle."""
import sys
from pathlib import Path

import mujoco as mj
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from settling import place, pocket_scene, settle


def view(scene, support):
    order = {"source":4, "destination":5, "family":"back_door_finisher"}
    md = pocket_scene(scene, order, "absent", saddle_from=7 if support else None)
    m,d,body,goal,rotation,prefix = md
    place(md,goal + [0,0,.015],rotation)
    outcome = settle(md)
    # Display the simulated collision shapes as a cutaway after settling.
    for i in range(m.ngeom):
        n = m.geom(i).name
        if m.geom_bodyid[i] == body:
            m.geom_group[i] = 0
            m.geom_rgba[i] = [.24,.52,.73,1]
        elif n.startswith(prefix+"saddle"):
            m.geom_group[i] = 0
            m.geom_rgba[i] = [.99,.59,.09,1]
        elif n == prefix+"shelf":
            m.geom_group[i] = 0
            m.geom_rgba[i] = [.60,.65,.67,1]
        else:
            m.geom_group[i] = 5
    options = mj.MjvOption()
    options.geomgroup[5] = 0
    options.flags[mj.mjtVisFlag.mjVIS_TRANSPARENT] = 0
    opts = mj.MjvCamera()
    opts.lookat[:] = goal + [0,.042,-.020]
    opts.distance, opts.azimuth, opts.elevation = .40, 66., -16.
    m.vis.headlight.ambient[:] = [.59,.59,.59]
    m.vis.headlight.diffuse[:] = [.53,.53,.53]
    m.vis.rgba.haze[:] = [.96,.97,.97,1]
    with mj.Renderer(m,height=400,width=610) as renderer:
        renderer.update_scene(d,camera=opts,scene_option=options)
        pixels = renderer.render().copy()
        renderer.enable_segmentation_rendering()
        renderer.update_scene(d,camera=opts,scene_option=options)
        mask = renderer.render()[:,:,0] == -1
    pixels[mask] = [242,245,244]
    return Image.fromarray(pixels), outcome


if __name__ == "__main__":
    scene, path = map(Path,sys.argv[1:])
    background = "#f2f5f4"
    canvas = Image.new("RGB",(1280,622),background)
    draw = ImageDraw.Draw(canvas)
    fonts = Path("/usr/share/fonts/truetype/dejavu")
    def font(size,bold=False):
        return ImageFont.truetype(str(fonts/("DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf")),size)
    draw.text((34,21),"What holds the back-door trim upright?",font=font(35,True),fill="#182e35")
    draw.text((36,75),"Same D05 slot and release pose in simulation. The front of the rack faces the camera.",font=font(22),fill="#3f535a")
    for x, padded in ((25,False),(645,True)):
        panel,result = view(scene,padded)
        canvas.paste(panel,(x,154))
        draw.text((x+14,124),"With two support blocks" if padded else "Bare shelf",font=font(27,True),fill="#182e35")
        draw.text((x+14,544),f"{result['angle_deg']:.1f}° from the intended orientation",font=font(23,True),fill="#213f48")
    draw.line((640,125,640,573),fill="#c8d1d2",width=2)
    draw.text((38,592),"Blue = trim    •    Orange = removable supports    •    Sidewalls hidden to show the contact surfaces",font=font(17),fill="#43585d")
    canvas.save(path)
