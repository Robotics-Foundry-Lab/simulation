# Turning of the skid-steer robot

`motor_control` computes the yaw rate from the wheel speeds as `(right - left) / 2 / (a + b)`, with half the
wheelbase a = 0.1077 m and half the track b = 0.0855 m, and multiplies it by `yaw_slip_factor = 0.8`. The body really
turns slower than the uncorrected value. The recordings show ratios of 0.65-0.82 (section 3.3 of the plan).

## What decides the ratio

When turning in place, every wheel slides sideways with `w a` and lengthwise with `w_wheel (a + b) - w b`. Coulomb friction acts
against this sliding direction. With k = sideways grip / lengthwise grip, the torques of all wheels cancel at

    ratio = (a + b) b / (b² + k² a²)

- **The friction coefficient cancels out.** Lowering it, as the plan suggested first, changes nothing.
- The same grip in both directions (k = 1) gives 0.873, more than was ever measured.
- k = 1.095 gives 0.778 (floor `default`) and k = 1.225 gives 0.668 (floor `carpet`).
- In curves the ratio is the same as in place. The recordings agree with that.

That uneven grip is the real cause on the robot is an assumption: it fits the measurements with a single plausible number.
The center of mass and the load on each wheel also have an influence.

## Why PhysX does not compute the friction

Three settings of PhysX were not usable (Isaac Sim 6.2.0, measured with `tools/calibrate_drive.py`):

| Problem | Seen | Solution |
|---|---|---|
| Turning wheels sank into the floor (box collider, exact cylinders) | robot tipped over | the floor is a plane collider |
| PhysX keeps the full sideways grip of a wheel that slides lengthwise | ratio in curves 0.04-0.25 instead of 0.78 | [sim/tyres.py](../sim/tyres.py) |
| `torsionalPatchRadius` has no effect on these contacts | same result to three decimals | not used |

So the wheel contacts have no friction in PhysX, and `robot.Drive` applies the tyre forces at the contact points in
every physics step. The robot is **not** moved kinematically: motors, torque limits, slip, slopes and collisions still come from
the physics engine. The load of the wheels comes from the contact forces of PhysX. While all four wheels touch the floor, the
load is distributed evenly, because PhysX chose any of the many possible distributions (6 N and 15 N at the same time).

Limits: the wheels have no grip on obstacles beyond what their contact force allows in the plane of the robot, and the
grip does not depend on speed.

## Results

Isaac Sim, 180 Hz, commands of 0.5, 1 and 2 rad/s in place, and 0.1-0.4 m/s with 1 and 2 rad/s:

| Floor | In place | Curves | Formula | Speed error at 0.5 m/s |
|---|---|---|---|---|
| `default` | 0.778 | 0.777-0.778 | 0.778 | < 0.01 % |
| `carpet` | 0.668 | 0.663-0.668 | 0.668 | < 0.01 % |

## Adjusting it to the real robot

Turn the robot 10 times in place, count by eye, and divide by the turns from the wheels *without* the factor 0.8.
Solve the formula for k and write it to `lateral_grip` in [config/physics.yaml](../config/physics.yaml):

    k = sqrt((a + b) b / ratio - b²) / a

Check with `python tools/calibrate_drive.py floor=default` (Python of Isaac Sim).
