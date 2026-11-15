"""Vendor the official RS description at a recorded revision (no robot access)."""

import concurrent.futures
import json
from pathlib import Path
import urllib.request
import xml.etree.ElementTree as ET

root = Path(__file__).resolve().parents[1] / "public" / "robot"
commit = "51694a3718585f33d3880cdfb6f19cea2501acc8"
base = f"https://raw.githubusercontent.com/Seeed-Projects/reBot-DevArm/{commit}/"
source = "Rebot_Arm_description/RS/"
urdf = urllib.request.urlopen(base + source + "urdf/ReBot_Arm_RS.urdf").read()
(root / "urdf").mkdir(parents=True, exist_ok=True)
(root / "urdf/ReBot_Arm_RS.urdf").write_bytes(urdf)
paths = {
    m.attrib["filename"].replace("../", "") for m in ET.fromstring(urdf).iter("mesh")
}


def fetch(path):
    target = root / path
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_bytes(urllib.request.urlopen(base + source + path).read())


with concurrent.futures.ThreadPoolExecutor(max_workers=8) as pool:
    list(pool.map(fetch, paths))
(root / "SOURCE.json").write_text(
    json.dumps(
        {
            "repository": "https://github.com/Seeed-Projects/reBot-DevArm",
            "commit": commit,
            "path": source,
        },
        indent=2,
    )
    + "\n"
)
print(f"Vendored {len(paths)} meshes at {commit}")

(root / "LICENSE").write_bytes(urllib.request.urlopen(base + "LICENSE").read())
