# astro_navigation

Nav2 navigation launch for Astro.

## Launch

```bash
ros2 launch astro_navigation2 navigation2.launch.py
```

## What it does

Launches the full Nav2 stack with a pre-built map (`map/astro_map_2.yaml`) and
model-specific navigation parameters. Opens RViz with the Nav2 default view for
goal setting. Set `ASTRO_ROBOT_MODEL=burger` on the machine running this launch
to select `burger.yaml`; the default is `waffle`. Pass `params_file:=/path/to/file.yaml`
to override the selected file.

The burger configuration starts from the waffle settings, with a provisional
0.15 m costmap radius. Assuming the center of the
[published 138 mm by 178 mm dimensions](https://docs.robotis.com/docs/systems/turtlebot3/features/)
matches the URDF's 32 mm base offset, the estimated maximum radius is about
0.135 m. Before autonomous motion, measure the assembled robot from `base_link`,
including all attachments, and adjust both costmap radii and other parameters
as needed.

The Waffle costmap radius is provisionally 0.25 m. Its URDF base collision box
extends approximately 0.238 m from `base_link` at its furthest corner; the old
0.22 m radius did not cover it. Neither this radius nor the Burger radius covers
unmodeled attachments or replaces measuring the assembled robot.

The XL430-W250-T's [published specifications](https://emanual.robotis.com/docs/en/dxl/x/xl430-w250/#specifications)
give 57 rpm no-load at 11.1 V. With the modeled 0.033 m wheel radius this is
approximately 0.197 m/s, not a loaded speed or a safe operating limit. The
[ROBOTIS Jazzy Waffle configuration](https://github.com/ROBOTIS-GIT/turtlebot3/blob/jazzy/turtlebot3_navigation2/param/waffle.yaml)
uses a 0.15 m costmap radius and 0.3 m/s controller maximum; these values do not
establish suitable limits for the assembled Astro. Linear and angular speeds,
acceleration, braking, and combined wheel commands must be validated on the
actual hardware. Begin tests with the wheels lifted and an independent stop.

## Configuration

- Map files in `map/`
- Nav2 params in `param/`
