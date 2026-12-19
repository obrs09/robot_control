# Lab 7 maze model

The field photographs and annotated sketch define the brick maze, the wall colours, six tag faces and the three workstations. Operator drive measurements now locate the main centre lines and loading stops. The original ruler and brick estimates still set the common road width.

## Open the model

| File | Use |
| --- | --- |
| `lab7_maze_plan.png` | Read the dimensioned floor plan, equipment symbols and tag directions. |
| `lab7_maze_3d.png` | See the brick walls, tag panels, workstations and three chutes in perspective. |
| `lab7_maze.xml` | Open the standalone MuJoCo scene. Its meshes and tag patterns are embedded. |
| `maze.yaml` | Edit the common lane width, scale, wall turns, landmarks and station equipment. |
| `map_geometry.yaml` | Read the generated coordinates in metres. The `map` section uses the wall-box and start-pose convention of `Lab7_Vacuum/my_course.yaml`. |
| `build_model.py` | Regenerate the XML, metric YAML and drawings after an edit. |

From this directory, open the supplied scene with a Python environment that has MuJoCo installed.

```shell
python -m mujoco.viewer --mjcf=lab7_maze.xml
```

To regenerate the plan and exports, run `python build_model.py` with NumPy, PyYAML and Matplotlib installed. Add `--render` to also regenerate the 3D preview with MuJoCo and Pillow.

## Geometry and scale

The origin is the vehicle centre at the sketched X in the blue bay. Right on the sketch is +x. Up is +y. The initial heading is +90° from +x, pointing out of the bay. The line across the bay represents the floor tape marked “Finish Zone” in the entry photograph. The white floor inside the perimeter is drivable. A square with a circle marks an arm base, an empty square marks a station camera, and an open circle on a dark line marks a chute outlet projected onto the floor.

| Dimension | Working estimate | Basis |
| --- | --- | --- |
| Stud pitch | 4.2 cm, roughly 3.8–4.6 cm | Compared the blue end wall’s repeated studs with the 20 cm intervals on the ruler across it. Perspective and differences in height limit this estimate. |
| Clear road width | About 50 cm | The near crosspiece of the yellow bay spans about 12 stud pitches between the inner side faces. The same 12-pitch gap sets the start lane, cross-aisle, west lane, B approach and short sides of the three loading pockets. |
| Brick wall thickness | About 8 cm | Two studs across the wall tops in the photographs. |
| Overall wall footprint | About 4.1 m by 4.2 m | The model fits the 2.77 m cross-aisle, 1.80 m west leg and 1.76 m B approach. It retains the independently estimated width and wall thickness. |

Junctions open into the loading pockets. The fixed X to rear-wall gap is approximately 0.27 m. The 1.25 m outbound leg fixes the cross-aisle centre. The B and C approach lengths fix their pocket centre lines. The equipment heights, tag centres and tube profiles are approximate.

To change every straight road width together, edit `scale.nominal_lane_width_studs`. A measurement across a known number of studs sets `scale.stud_pitch_m`. The metric anchors under `axes_studs` preserve the measured longitudinal distances when width changes. Each derived axis uses a fixed centre line and a multiple of the common road width.

## Landmarks and stations

| Tag ID | Mounting face | Faces toward |
| --- | --- | --- |
| 1 | West wall at the left end of the cross-aisle | +x |
| 2 | Red wall to the right of the outbound start lane, immediately before the C recess | −x |
| 3 | Far end wall of the B branch | −y |
| 4 | North wall of the cross-aisle near the west bend | −y |
| 5 | Blue rear wall behind the starting vehicle | +y |
| 6 | South wall of the yellow A bay | +y |

| Station | Loading location | Address from sketch (reference only) |
| --- | --- | --- |
| A | Lower-left yellow bay, beyond the west bend | `198.51.100.23` |
| B | Upper branch, beside the green workstation wall | `198.51.100.21` |
| C | Red recess on the right near the start | `198.51.100.22` |

Each station has two camera symbols and one arm base symbol. `stations.*.inlet_m` and `outlet_m` give floor projections in metres. The real arm uses a separately taught upper release point in its own base frame. The simulated collection bin is centred on the mobile base.

## Simulation checks

MuJoCo loads the standalone scene. The competition simulation imports the same wall geometry and the two ends of each fixed chute. The default route visits A, B and C and returns across the tape using the 0.235 m planning clearance. The course exports nominal 36h11 wall poses for all six IDs. Heights and quaternions are marked as unsurveyed in the landmark table. Override individual poses with field measurements in `my_course.yaml`. The project README describes the measured-field simulation and its recorded events.
