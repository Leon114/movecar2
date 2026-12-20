"""Open the verification scene in the interactive viewer on demand."""

from mujoco import viewer

from verify_env import create_scene


if __name__ == "__main__":
    viewer.launch(create_scene())
