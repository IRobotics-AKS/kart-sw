# worlds

`track_world.xml` contains the Purdue track from the June 1, 2021 RTK edge survey.
Coordinates are metres, X east/Y north, with a recorded geographic origin and
`start_pose`. White `line0_*` and `line1_*` geoms mark the outer and inner edges.

The supplied world references `line_robot.xml`, which is not in this repository.
Use `tools/sim-docker up`: `sim.track_world` composes this environment with the
Dreamer kart in memory, converts degree angles to the kart's radian convention,
and derives a centerline by projecting outer-edge samples onto the inner-edge
polyline and taking midpoints. The yellow line in the viewer is this demo route,
not an independently surveyed racing line. Both source MJCF files stay unchanged.

The source world's edge geoms are visual only. Crossing an edge does not cause a
collision. See [deployment instructions](../../deploy/README.md) for the explicit
ideal-feedback pure-pursuit demo and its simulation-only speed controller.
