# B601-RS upstream hardware references

The complete [Seeed hardware folder](https://github.com/Seeed-Projects/reBot-DevArm/tree/8494bdfa91f4e3712bb7e7743e7bbcc63b01b9af/hardware/reBot_B601_RS)
is downloaded into `source/`, preserving names and nested directories. This local
copy is ignored by Git. The download script, this guide, and `SOURCE.json` are
kept in this repository so another checkout can reproduce it without a submodule
or cloning the entire upstream repository.

## Download and verify

From the project root, using the shared CAD environment on this machine:

```sh
/Users/fio/.venvs/cad/bin/python scripts/fetch_hardware_cad.py
/Users/fio/.venvs/cad/bin/python scripts/fetch_hardware_cad.py --verify-only
```

On another machine, Python 3.11+ is sufficient; the downloader uses only the
standard library. No CAD packages are needed to download or verify files.

The manifest pins commit `8494bdfa91f4e3712bb7e7743e7bbcc63b01b9af` and records
every upstream path, size, and Git blob SHA-1. There are 128 hardware files plus
the repository-root license (about 122 MB total). All 49 STEP/STP files are
included. Downloads are checked before placement; valid existing files are
reused. An existing file with a different size/hash causes an error rather than
being overwritten. Interrupted downloads can be resumed by rerunning the command.
`--verify-only` checks the complete copy without network access.

## Useful contents

| Local path under `source/` | Contents and use |
| --- | --- |
| [reBot_B601_RS_v1.0_20260625.step](source/reBot_B601_RS_v1.0_20260625.step) | Full-arm STEP assembly, about 38 MB; the starting point for mechanical inspection and assembly context. |
| [Metal_Parts/](source/Metal_Parts/) | 29 individual STEP/STP files and 29 identification images: link plates, motor mounts, spacers, limits, wrist and gripper components. `2-M6-ROTOR.step` is particularly relevant to the retained J6 output and Wingman adapter work. |
| [3D_Printed_Parts/](source/3D_Printed_Parts/) | 19 STEP/STP files including the nested soft-gripper kit, plus part images and its READMEs. Includes base, covers, fillers, handle, gripper components, power enclosure, and the J1 wiring-harness clip. |
| [3D_Printed_Parts/Soft_Gripper/](source/3D_Printed_Parts/Soft_Gripper/) | Finger and finger-mount CAD, with English/Chinese notes; upstream describes this kit as shared by RS and DM arms. |
| [README.md](source/README.md) | English hardware specification: BOM, quantities, materials, print settings, machining guidance, purchased components, mounting notes, and power-supply assembly instructions. Spanish, French, and Chinese versions are also included. |
| [Assembly_Steps/powerstep_images/](source/Assembly_Steps/powerstep_images/) | 20 power-supply assembly/wiring reference images used by the hardware README. This folder is specifically power-supply assembly imagery, not a complete arm assembly manual. |
| [Purchased_Parts/](source/Purchased_Parts/) | Eight reference images for power-supply components, connectors, grounding wire, and cables; specifications and BOM context are in the README. |
| [LICENSE](source/LICENSE) | Unmodified upstream CERN-OHL-W v2 license. |

Upstream explicitly describes this as an open-source v1.0 design whose materials,
clearances, machining tolerances, and wiring details may differ from the shipped
Seeed product. Treat it as a design reference, not as measured evidence for this
specific robot. Links in the upstream documents that leave this hardware folder
may require viewing the upstream repository.

These are offline references. Downloading them does not replace Motion Studio's
runtime URDF/meshes, commissioned profile, home reference, or tool assets.
