"""Device-only check: display stays open while camera sessions restart."""
import gc
from maix import camera, display, image

disp = display.Display()
canvas = image.Image(disp.width(), disp.height())
canvas.draw_string(20, 30, 'Camera application check', image.COLOR_WHITE, scale=2)
disp.show(canvas)
try:
    for cycle in range(3):
        cam = camera.Camera(320, 240, image.Format.FMT_RGB888, fps=30, buff_num=3)
        try:
            for _ in range(20):
                frame = cam.read()
                jpeg = frame.to_jpeg(quality=80).to_bytes()
        finally:
            cam.close()
            del cam
            gc.collect()
        print('DISPLAY_CAMERA_CYCLE_OK %d' % (cycle + 1), flush=True)
finally:
    disp.close()
