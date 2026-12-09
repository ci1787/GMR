import json
import warnings
from pathlib import Path

import numpy as np

import general_motion_retargeting.utils.lafan_vendor.utils as utils
from general_motion_retargeting.utils.xsens_vendor.BVHParser import Anim, BVHParser


def bvh_parse(args):
    parser = BVHParser(axis_order="zxy", scale=args.scale)
    with open(args.bvh_file, "r") as f:
        bvh_text = f.read()
    rotations, positions = parser.parse(bvh_text, start=args.start, end=args.end)
    offsets_path = Path("offsets.json")
    try:
        with offsets_path.open() as f:
            offsets = json.load(f)
    except FileNotFoundError:
        offsets = {}
    except (OSError, json.JSONDecodeError) as exc:
        warnings.warn(f"Could not read {offsets_path}: {exc}", stacklevel=2)
        offsets = {}
    joint_offsets = np.array(
        [
            [offsets.get(bone, {}).get(axis, 0.0) for axis in "XYZ"]
            for bone in parser.names
        ]
    )
    _quats, _positions, _offsets, _parents = parser._MOTION_data_post_processing(
        rotations + joint_offsets, positions, reset_to_zero=args.reset_to_zero
    )
    anim = Anim(_quats, _positions, _offsets, _parents, parser.names)
    global_data = utils.quat_fk(anim.quats, anim.pos, anim.parents)
    return anim, global_data, parser.frame_time


def load_xsens_file(args):
    """
    Must return a dictionary with the following structure:
    {
        "Hips": (position, orientation),
        "Spine": (position, orientation),
        ...
    }
    """
    anim, global_data, frame_time = bvh_parse(args)
    frames = []
    for frame in range(anim.pos.shape[0]):
        result = {}
        for i, bone in enumerate(anim.bones):
            orientation = global_data[0][frame, i]
            position = global_data[1][frame, i]
            result[bone] = (position, orientation)

        # Add modified foot pose
        # To make the config file more universal,
        # here the descriptions of the key points of the bvh file
        # that xsens may obtain are aligned with Lafan1
        if args.bvh_format == "3DSM":
            result["LeftFootMod"] = result["LeftAnkle"]
            result["RightFootMod"] = result["RightAnkle"]

        frames.append(result)

    # The rest skeleton gives the same height for every clip of this BVH.
    rest_rotation = np.tile([1.0, 0.0, 0.0, 0.0], (len(anim.bones), 1))
    _, rest_positions = utils.quat_fk(rest_rotation, anim.offsets, anim.parents)
    heights = dict(zip(anim.bones, rest_positions[:, 2]))
    human_height = heights["Head_end_site"] - min(
        heights["LeftToe_end_site"], heights["RightToe_end_site"]
    )
    return frames, human_height, frame_time
