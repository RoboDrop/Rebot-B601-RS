#!/usr/bin/env python3
"""Export production FK reference only. Never connects hardware."""
import json
from pathlib import Path
import sys
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rebot_planner.model import RobotModel, LOWER, UPPER, NAMES, PROFILE

if __name__ == "__main__":
    rng = np.random.default_rng(601)
    poses = LOWER + (.1+.8*rng.random((24, 7)))*(UPPER-LOWER)
    model = RobotModel()
    rows=[]
    for q in poses:
        state = model.state(q)
        rows.append({"q":q.tolist(), "links":{name:{"position":frame.translation().tolist(),
            "rotation":frame.rotation().tolist()} for name,frame in state.link_transforms.items()
            if name in ["base_link", *[f"link{i}" for i in range(1,7)], "gripper_end", "gripper_left", "gripper_right"]}})
    Path(sys.argv[1]).write_text(json.dumps({"profile":PROFILE,"poses":rows},indent=2)+'\n')
    print(f"Exported {len(rows)} production poses, all robot links")
