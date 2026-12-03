"""Checks that this machine can run the test: versions, physics, off-screen colour and depth images."""
import os
import platform
import sys
import time

os.environ.setdefault("MUJOCO_GL", "egl")
XML = """<mujoco><visual><global offwidth="848" offheight="480"/></visual><worldbody><light pos="0 0 3"/>
<camera name="c" pos="0 -1 .6" xyaxes="1 0 0 0 .5 .86"/><geom type="plane" size="2 2 .1" rgba=".6 .6 .6 1"/>
<body pos="0 0 .5"><freejoint/><geom type="box" size=".1 .1 .1" rgba=".8 .2 .2 1"/></body></worldbody></mujoco>"""


def main():
    print(f"system     {platform.system()} {platform.machine()}, Python {platform.python_version()}, {os.cpu_count()} CPUs")
    assert platform.system() == "Linux", "Linux is needed (a virtual machine is fine)"
    assert sys.version_info >= (3, 12), "Python 3.12 or later is needed"
    import mujoco
    import numpy as np
    import PIL
    import scipy
    print(f"libraries  mujoco {mujoco.__version__}, numpy {np.__version__}, scipy {scipy.__version__}, pillow {PIL.__version__}")
    model = mujoco.MjModel.from_xml_string(XML)
    data = mujoco.MjData(model)
    while data.time < 2:
        mujoco.mj_step(model, data)
    assert abs(data.qpos[2] - 0.1) < 0.005, f"physics: the box rests at {data.qpos[2]:.3f} m instead of 0.100"
    print("physics    ok")
    renderer = mujoco.Renderer(model, 480, 848)
    renderer.update_scene(data, "c")
    color = renderer.render()
    red = (color[..., 0] > 2 * color[..., 1].astype(int)).sum()
    renderer.enable_depth_rendering()
    renderer.update_scene(data, "c")
    renderer.render()
    start = time.perf_counter()
    for _ in range(10):
        renderer.update_scene(data, "c")
        depth = renderer.render()
    ms = (time.perf_counter() - start) * 100
    assert red > 1000, "colour image: the red box is not in it"
    assert 0.5 < depth[240, 424] < 1.5, f"depth image: {depth[240, 424]:.2f} m at the centre"
    renderer.close()
    print(f"rendering  ok ({os.environ['MUJOCO_GL']}), {ms:.0f} ms per 848x480 depth image")
    print("ALL OK")


if __name__ == "__main__":
    main()
