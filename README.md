# girona500_description

ROS 2 description of the Girona500 vehicle and its Reach Bravo 7 arms for Stonefish.

| Profile | Bringup configuration | Xacro | Arms |
| --- | --- | --- | --- |
| `dual_bravo` | `config/bringup_description.yaml` | `urdf/girona500_dual_bravo.urdf.xacro` | `bravo_left/` and `bravo_right/` |
| `single_bravo` | `config/bringup_description_single_bravo.yaml` | `urdf/girona500_uji_bravo.urdf.xacro` | `bravo/` on the UJI mount |

Both profiles use the namespace `girona500` and the arm controller manager at
`/girona500/bravo/controller/controller_manager`. Stonefish publishes servo
states to `/girona500/stonefish/bravo/joint_states` and receives setpoints on
`/girona500/bravo/desired_joint_states`. The description launcher reads
`/girona500/bravo/joint_states` for the moving arm transforms.

The standalone launcher defaults to the vehicle-only `urdf/girona500.urdf.xacro`.
Pass either profile's Xacro to publish its description, for example:

```bash
ros2 launch girona500_description robot_description.launch.py \
  xacro_file:=urdf/girona500_uji_bravo.urdf.xacro
```

The Bravo Xacros accept `arms:=dual|single|auv`. Set `use_sim:=false` to
include the selected arm geometry without the Stonefish arm hardware systems.

The vehicle geometry comes from [srv/girona500_description](https://github.com/srv/girona500_description) at revision `6ec4cdc1bf30b692fb47785d105e7f50b741a8ee`.
The arm assets come from [slopezba/blueprintlab_reachbravo7_manipulator_description](https://github.com/slopezba/blueprintlab_reachbravo7_manipulator_description) at revision `84b1b0852192ba777ff81e0cc63c700ad7f72b60`.
