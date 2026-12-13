# -*- coding: utf-8 -*-
# 붓는 장면을 사진으로 남김 (화면 없이 EGL 로 그림)
#   MUJOCO_GL=egl python3 render.py 500 0.8 0.001      # 병 포함 무게(g), 마찰, 구르는 저항
# 결과: results/frames_<무게>.png (각도별 4장을 가로로 붙임)
import os
import sys

os.environ.setdefault("MUJOCO_GL", "egl")
os.environ.setdefault("PYOPENGL_PLATFORM", "egl")
import mujoco
import numpy as np

import pour_sim as P

HERE = os.path.dirname(os.path.abspath(__file__))


def shot(r, s, cam):
    r.update_scene(s.data, camera=cam)
    return r.render().copy()


def main():
    total = float(sys.argv[1]) if len(sys.argv) > 1 else 500
    fr = float(sys.argv[2]) if len(sys.argv) > 2 else 0.8
    roll = float(sys.argv[3]) if len(sys.argv) > 3 else 0.001
    s = P.PourSim(total - P.BOTTLE_EMPTY_G, friction=fr, roll=roll)
    r = mujoco.Renderer(s.model, 360, 360)
    cam = mujoco.MjvCamera()
    cam.lookat[:] = [0.05, 0, 0.27]
    cam.distance, cam.azimuth, cam.elevation = 0.55, 90, -15   # 옆에서 (기울이는 면이 보이게)
    frames = [shot(r, s, cam)]
    for a in (100, 123.88):
        s.rotate_to(a, 7.0)
        frames.append(shot(r, s, cam))
    s.hold(2.0)
    frames.append(shot(r, s, cam))
    img = np.concatenate(frames, axis=1)
    out = os.path.join(HERE, "results", f"frames_{int(total)}.png")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    try:
        from PIL import Image
        Image.fromarray(img).save(out)
    except ImportError:
        import matplotlib.pyplot as plt
        plt.imsave(out, img)
    print(out, "poured %.0f g" % s.poured_g())


if __name__ == "__main__":
    main()
