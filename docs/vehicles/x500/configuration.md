# Configuration

The X500 needs no configuration: every slot the parts declare fills
itself with its default. The loadout config
(`x500_description/config/x500.yaml`, or any file passed as
`config_file:=`) states differences only.

## Payload

Sensors and actuators are fitted into slots, one config entry each. The
fitted options and their topics live in [Sensors](sensors.md) and
[Actuators](actuators.md). For example, the companion computer and the gimbal camera, which are not fitted by default:

```yaml
parts:
  - {slot: companion, type: companion_computer}
  - {slot: gimbal, type: gimbal_camera}
```

The airframe has slots for the propellers (`rotor_0` to `rotor_3`), the battery (`battery`), the GPS mast (`gps`), the companion computer (`companion`) and the gimbal camera (`gimbal`). The types each slot accepts and its default are documented in the source, in [`x500_airframe.urdf.xacro`](https://github.com/HonuRobotics/holybro_models/blob/lyrical/holybro_parts/urdf/x500_airframe.urdf.xacro).

Keep the rotor instances named `rotor_0` .. `rotor_3`: the motor command
bus indexes actuators by that number, and the expansion fails loudly on a
rotor whose name does not end in its actuator number. Slot entries, free
placements, ad hoc slots and topic overrides follow the schema in
[Reference](../../reference/index.md); the instance key is `of:`, not
`on:`. Mistakes fail the build or the launch with a message naming the
problem.
