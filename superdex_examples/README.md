# Superdex examples

A Godot project that shows what the `superdex_physics` and `superdex_robotics` modules can do, in surroundings that look
like SuperDex Studio.

## Setup

The robots and most objects come from Project SuperDex and aren't part of this repository. This copies the ones that the
examples need (about 150 MB) to the `assets` folder:

```
python3 fetch_assets.py [path to project_superdex]
```

Then open the project with an editor that was built from this repository. The first import takes about half a minute.

## Examples

| Scene | What it shows |
| --- | --- |
| `rigid_bodies` | Godot's own bodies, shapes, joints, motors and springs, without anything specific to Superdex |
| `sdf_shapes` | `SuperdexSDFShape3D`: moving bodies with holes and hollows, such as a chain without joints |
| `threads_and_gears` | Contacts between exact shapes: a nut on its thread, and gears that turn each other |
| `deformables` | `SuperdexShell3D`, `SuperdexRod3D`, soft objects, pins, and deformable prefabs |
| `attachments` | `SuperdexAttachment3D`: a towel on a line, a rope that tears, and a cable with plugs |
| `kitchen` | `SuperdexPrefab3D`: a large prefab with articulations, and how to read and move joints |
| `speed_cube` | A mechanism with 72 degrees of freedom, driven by joint forces and by forces on links |
| `async_stepping` | How the frame rate stays the same when the simulation is too slow |
| `robot_hands` | `SuperdexBot3D`: joint targets, skins and soft pads |
| `inverse_kinematics` | `SuperdexBotIK3D` and `SuperdexIKGoal3D` |
| `pick_and_place` | Grasping with friction, and a sequence of movements |
| `controllers` | Drives with different stiffness, and a `SuperdexBotController` that holds the hand instead of joints |
| `sensors` | `SuperdexBotSensor`: contact forces on the fingers |
| `contacts` | `contact_monitor`: signals and forces when parts of robots, prefabs and deformable objects touch something |
| `studio_scene` | A `.superdex_scene` file, and the objects that it can spawn |

The left mouse button pulls on almost everything, including doors, robots, cloth and soft objects. `common/drag_tool.gd`
shows how. `examples/models/make_models.gd` shows how to make SDF models with a script.

## The look of SuperDex Studio

Add `studio/studio_environment.tscn` to any scene to get the light, sky, colors, grid and shadows of SuperDex Studio. It
has a ground to collide with as well. `studio/make_color_correction.gd` creates the texture for the color grading, and
explains how it works.

## Simulation settings

Every example can choose these with the properties of its `Example` node. In other projects, they are in **Project
Settings > Physics > Superdex Physics 3D**.

- **Substeps:** Small and hard parts need short steps. The thread and the gears were made for steps of 2 ms, which are 8
  substeps at 60 ticks per second.
- **Max Solver Iterations:** Chains of joints lose speed if there are too few. Large piles are faster with fewer.

## Looking inside the simulation

Every example has two panels at the top right:

- The upper one shows how fast the simulation runs, like the overlay in SuperDex Studio. SPS are simulation steps per second of real time. The number is orange if the simulation is slower than real time.
- **Debug view** chooses what Superdex draws: collision shapes, contacts, forces, targets of robots and more. The same choice is used in the next example. V turns it on and off, P pauses the simulation, and the period key simulates a single tick.

`common/debug_menu.gd` and `common/statistics.gd` show how they work. In other projects:

- **Debug > Visible Collision Shapes** in the editor also shows the shapes of prefabs, robots and deformable objects.
- Add a `SuperdexDebugger3D` node to a scene to draw contacts, forces, joints and more. It can also pause, step and record the simulation. While the game runs, select the node in the Remote scene tree to change what it shows.
- **Debugger > Monitors** shows how long Superdex takes for each physics tick.
- Turn on `physics/superdex_physics_3d/debugger/enabled` in the project settings to connect SuperDex's own debugger app, which starts with `uvx superdex-physics-debugger`.

## Licenses

- `studio/studio_small_08_1k.hdr` is from [Poly Haven](https://polyhaven.com/a/studio_small_08) (CC0).
- The files that `fetch_assets.py` copies keep their own licenses, which are copied with them. Most are CC BY 4.0.
