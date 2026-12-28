"""Synthetic data only. Never creates a ROS node or opens a device."""
import json
import sys
from pathlib import Path

JOINTS = "shoulder_pitch shoulder_roll shoulder_yaw elbow wrist_roll wrist_pitch wrist_yaw".split()
START = {"left": 15, "right": 22}
FPS = 30

def names(side):
    return [f"{side}_{j}_joint" for j in JOINTS]

def ros_check():
    from rclpy.serialization import serialize_message, deserialize_message
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    ordered = names("left") + names("right")
    rows = []
    for t in range(30):
        # Distinct values make side swaps and channel swaps observable.
        q = [i / 100 + t / 1000 for i in range(29)]
        msg = JointTrajectory(joint_names=ordered[::-1],
                              points=[JointTrajectoryPoint(positions=q[15:29][::-1])])
        restored = deserialize_message(serialize_message(msg), JointTrajectory)
        by_name = dict(zip(restored.joint_names, restored.points[0].positions, strict=True))
        row = {}
        for side, start in START.items():
            arm = [by_name[n] for n in names(side)]
            assert arm == q[start:start+7]
            # Synthetic O6 channels, not calibrated driver units or poses.
            progress = min(t / 14, (29 - t) / 15)
            hand = [progress * (i+1) / 6 * (1 if side == "right" else .5) for i in range(6)]
            row[side] = arm + hand
        rows.append(row)
    return rows

def dataset_check(rows, root):
    import numpy as np
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    for sides in (["right"], ["left"], ["left","right"]):
        channels = [n for s in sides for n in names(s)+[f"{s}_mock_o6_{i}" for i in range(6)]]
        feat = {k:dict(dtype="float32", shape=(len(channels),), names=channels)
                for k in ("observation.state","action")}
        path = root / "_".join(sides)
        repo = "local/" + path.name
        ds = LeRobotDataset.create(repo, FPS, feat, root=path, use_videos=False, robot_type="synthetic_h2_o6")
        actions = np.array([[v for s in sides for v in row[s]] for row in rows], dtype=np.float32)
        states = actions[[0]+list(range(len(rows)-1))]
        for obs, act in zip(states, actions, strict=True):
            ds.add_frame({"observation.state":obs, "action":act, "task":"synthetic only"})
        ds.save_episode()
        ds.finalize()
        read = LeRobotDataset(repo, root=path)
        assert len(read) == len(rows) and read.num_episodes == 1
        for k, values in (("observation.state",states), ("action",actions)):
            assert read.features[k]["names"] == channels
            np.testing.assert_array_equal(np.stack([read[i][k].numpy() for i in range(len(rows))]), values)
        np.testing.assert_allclose([read[i]["timestamp"].item() for i in range(len(rows))],
                                   np.arange(len(rows))/FPS, atol=1e-6)
        print(path.name, actions.shape, "roundtrip OK")

if __name__ == "__main__":
    root = Path(sys.argv[2])
    file = root / "mock.json"
    if sys.argv[1] == "ros":
        file.write_text(json.dumps(ros_check()))
        print("ROS 2 JointTrajectory serialization + reordered joints OK")
    elif sys.argv[1] == "dataset":
        dataset_check(json.loads(file.read_text()), root)
