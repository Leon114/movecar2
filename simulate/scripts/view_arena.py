"""Manually launch the interactive viewer with the competition turntable controller."""

from time import perf_counter, sleep

import mujoco
from mujoco import viewer

from arena_runtime import load_arena, reset_arena_round


def main():
    model = load_arena()
    data = mujoco.MjData(model)
    controller = reset_arena_round(model, data)
    steps_per_frame = max(1, round(1 / (60 * model.opt.timestep)))
    last_time = data.time
    with viewer.launch_passive(model, data) as window:
        while window.is_running():
            frame_start = perf_counter()
            with window.lock():
                if data.time < last_time:
                    controller.reset()
                for _ in range(steps_per_frame):
                    controller.update()
                    mujoco.mj_step(model, data)
                controller.refresh_second_batch()
                last_time = data.time
            window.sync()
            sleep(max(0, steps_per_frame*model.opt.timestep - (perf_counter()-frame_start)))


if __name__ == "__main__":
    main()
