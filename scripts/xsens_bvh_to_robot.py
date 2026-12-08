import argparse
import pickle
from pathlib import Path

import numpy as np
from rich import print
from tqdm import tqdm

from general_motion_retargeting import IK_CONFIG_DICT, RobotMotionViewer
from general_motion_retargeting import GeneralMotionRetargeting as GMR
from general_motion_retargeting.utils.xsens import load_xsens_file

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--bvh_file",
        help="BVH motion file to load.",
        # default="./xsens_bvh/xsens_walk.bvh",
        required=True,
        type=str,
    )

    parser.add_argument(
        "--robot",
        choices=sorted(IK_CONFIG_DICT["bvh_xsens"]),
        default="unitree_h1_2",
    )

    parser.add_argument(
        "--record_video",
        action="store_true",
        default=False,
    )

    parser.add_argument(
        "--no-viewer",
        action="store_true",
        help="Run retargeting without opening the MuJoCo viewer.",
    )

    parser.add_argument(
        "--video_path",
        type=str,
        default="videos/example.mp4",
    )

    parser.add_argument(
        "--rate_limit",
        action="store_true",
        default=True,
    )

    parser.add_argument(
        "--save_path",
        # default="./retargeting_data/unitree_h1_2_xsens_walk.pkl",
        default=None,
        help="Path to save the robot motion.",
    )

    parser.add_argument(
        "--scale",
        default=0.01,
        type=float,
        help="The scaling size is determined based on the units used for displacement",
    )

    parser.add_argument(
        "--reset_to_zero",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Align horizontal displacement and yaw to the first selected frame.",
    )

    parser.add_argument(
        "--start",
        default=None,
        type=int,
        help="The sequence number of the first frame that you want to process",
    )

    parser.add_argument(
        "--end",
        default=None,
        type=int,
        help="Exclusive end frame index.",
    )

    parser.add_argument(
        "--bvh_format",
        default="3DSM",
        type=str,
        choices=[
            "3DSM",
        ],
        help="The format of bvh files,3ds Max,MotionBuilder,and P6?",
    )

    args = parser.parse_args()
    if args.no_viewer and args.record_video:
        parser.error("--record_video requires the MuJoCo viewer")

    frames, actual_human_height, frame_time = load_xsens_file(args)

    # Initialize the retargeting system
    retargeter = GMR(
        src_human="bvh_xsens",
        tgt_robot=args.robot,
        actual_human_height=actual_human_height,
    )

    motion_fps = round(1 / frame_time)
    print(f"mocap_frame_rate: {motion_fps}")

    viewer = None
    if not args.no_viewer:
        viewer = RobotMotionViewer(
            robot_type=args.robot,
            motion_fps=motion_fps,
            transparent_robot=0,
            record_video=args.record_video,
            video_path=args.video_path,
        )

    qpos_list = []
    try:
        for frame in tqdm(frames, desc="Retargeting"):
            qpos = retargeter.retarget(frame)
            if viewer is not None:
                viewer.step(
                    root_pos=qpos[:3],
                    root_rot=qpos[3:7],
                    dof_pos=qpos[7:],
                    human_motion_data=retargeter.scaled_human_data,
                    rate_limit=args.rate_limit,
                )
            if args.save_path is not None:
                qpos_list.append(qpos)
    finally:
        if viewer is not None:
            viewer.close()

    if args.save_path is not None:
        qpos = np.stack(qpos_list)
        motion_data = {
            "fps": motion_fps,
            "root_pos": qpos[:, :3],
            "root_rot": qpos[:, 3:7],
            "root_rot_order": "wxyz",
            "dof_pos": qpos[:, 7:],
            "local_body_pos": None,
            "link_body_list": None,
        }
        save_path = Path(args.save_path)
        save_path.parent.mkdir(parents=True, exist_ok=True)
        with save_path.open("wb") as f:
            pickle.dump(motion_data, f)
        print(f"Saved to {save_path}")
