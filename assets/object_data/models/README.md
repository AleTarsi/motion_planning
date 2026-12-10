# Object models

Each object has a folder `<name>/` in `$OBJ_DATA_DIR/models/` (`env.sh`; by default this folder). `<name>` is the
object label used everywhere: pose estimation, planning scene (`<name>_collision.obj`) and grasp archives
(`assets/qd_archives/<end_effector_id>/<name>.jsonl`).

```
<name>/
├── <name>.ply / .obj / .stl     the mesh in millimeters, centered on its center of mass
├── <name>_backup.<ext>          the original mesh, before alignment and centering
├── <name>_info.yaml             size, mass and symmetries, in meters and kilograms
├── <name>_collision.obj         all convex parts in one file, colored (for viewing)
├── collision_parts/part_<i>.obj convex parts used as collision meshes
└── <name>.urdf                  visual mesh, collision parts and inertia
```

## Add a new object

1. Put the mesh in a new folder as `$OBJ_DATA_DIR/models/<name>/<name>.<ext>`, with `<ext>` = `stl`, `ply` or `obj`.
   Meshes in meters are scaled to millimeters automatically.
2. Run:

   ```bash
   pixi run add_object <name>
   ```

   This script ([utils.py](utils.py)):
   1. aligns the mesh with its principal axes of inertia and moves its center of mass to the origin, so the poses
      are given in this frame. Add `--no-preprocess` to keep the mesh's own frame.
   2. scales it to millimeters if it is in meters,
   3. writes the two other formats,
   4. writes `<name>_info.yaml`. It checks rotations every 30° about x, y and z for symmetries.
   5. splits the mesh into at most 16 convex parts with CoACD and writes `<name>.urdf`.

   You can list several objects: `add_object mug earmuffs`. Run it from either workspace: `motion_planning` or
   `grasping_pipeline` (same task). To use another models folder, set `OBJ_DATA_DIR`:
   `OBJ_DATA_DIR=~/data/object_data pixi run add_object <name>`.

3. Check the result: open `<name>.ply` and `<name>_collision.obj` in a mesh viewer (e.g. MeshLab), and
   check the symmetries in `<name>_info.yaml`.
4. Add its QD grasp archive for each end effector you want to use:
   `assets/qd_archives/<end_effector_id>/<name>.jsonl` (the poses of the archive are in the frame of step 2.1, so
   generate the grasps from the processed mesh). Without it, the grasp planner finds no grasps for the object.
5. In the grasping pipeline, add `<name>` to `target_objects` and, with the fake pose estimation, its pose to
   `fake_object_poses` in `config/<SETUP_NAME>/pipeline.yaml`: the pose of the mesh origin (its center of mass),
   so a standing object is at z = table top + the distance from its bottom to its center of mass.

### Notes

- **Running again:** after the first run, the folder has all three formats. Use `--ext` to choose which one is the
  source, e.g. `add_object <name> --ext ply`. The other two formats are overwritten from it.
- **Colors:** a `.stl` has no colors, so the `.ply` and `.obj` made from it have none either. If your mesh has
  colors, start from the `.ply` or `.obj`.
- **Mass and inertia** use a uniform density of 5000 kg/m³. Edit `DENSITY` in [utils.py](utils.py) to change it.
