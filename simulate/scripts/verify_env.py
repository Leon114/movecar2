"""Step the verification scene and save a single offscreen render."""

from pathlib import Path

import cv2
import mujoco


WIDTH, HEIGHT = 640, 480
CAMERA_NAME = "overview"
OUTPUT_PATH = Path(__file__).resolve().parents[1] / "outputs" / "verify_render.png"

SCENE_XML = """
<mujoco model="logistics environment check">
  <option timestep="0.004"/>
  <visual>
    <global offwidth="640" offheight="480"/>
  </visual>
  <asset>
    <texture name="floor" type="2d" builtin="checker" width="128" height="128"
             rgb1="0.22 0.24 0.27" rgb2="0.31 0.33 0.36"/>
    <material name="floor" texture="floor" texrepeat="8 8"/>
  </asset>
  <worldbody>
    <light name="key" pos="-1 -1.5 3" dir="0.25 0.35 -1" diffuse="1 1 1"/>
    <geom name="floor" type="plane" size="2 2 0.1" material="floor"/>
    <camera name="overview" pos="1.55 -2.35 2.0"
            xyaxes="0.835 0.551 0 -0.314 0.476 0.822" fovy="39"/>
    <body name="red" pos="-0.62 0 0.32">
      <freejoint/>
      <geom type="cylinder" size="0.19 0.16" rgba="0.94 0.12 0.14 1"/>
    </body>
    <body name="green" pos="0 0 0.38">
      <freejoint/>
      <geom type="cylinder" size="0.19 0.22" rgba="0.16 0.85 0.28 1"/>
    </body>
    <body name="blue" pos="0.62 0 0.44">
      <freejoint/>
      <geom type="cylinder" size="0.19 0.28" rgba="0.16 0.40 0.98 1"/>
    </body>
  </worldbody>
</mujoco>
"""


def create_scene() -> mujoco.MjModel:
    return mujoco.MjModel.from_xml_string(SCENE_XML)


def main() -> None:
    model = create_scene()
    data = mujoco.MjData(model)
    for _ in range(50):
        mujoco.mj_step(model, data)
    mujoco.mj_forward(model, data)

    with mujoco.Renderer(model, width=WIDTH, height=HEIGHT) as renderer:
        renderer.update_scene(data, camera=CAMERA_NAME)
        frame = cv2.cvtColor(renderer.render(), cv2.COLOR_RGB2BGR)

    label = "MuJoCo + OpenCV OK"
    font, origin = cv2.FONT_HERSHEY_SIMPLEX, (18, 35)
    cv2.putText(frame, label, origin, font, 0.8, (0, 0, 0), 4, cv2.LINE_AA)
    cv2.putText(frame, label, origin, font, 0.8, (255, 255, 255), 2, cv2.LINE_AA)

    # Encode in memory so the Windows filesystem path can contain Unicode.
    encoded, png = cv2.imencode(".png", frame)
    if not encoded:
        raise RuntimeError("OpenCV could not encode the render as PNG")
    OUTPUT_PATH.parent.mkdir(parents=True, exist_ok=True)
    size = OUTPUT_PATH.write_bytes(png.tobytes())
    if size == 0 or frame.shape != (HEIGHT, WIDTH, 3):
        raise RuntimeError(f"Unexpected render shape or file size: {frame.shape}, {size} bytes")
    print(f"Saved {WIDTH}x{HEIGHT} PNG ({size} bytes) after 50 steps (t={data.time:.3f}s).")


if __name__ == "__main__":
    main()
