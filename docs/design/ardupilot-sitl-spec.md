# ArduPilot SITL spec

The plan for flying the X500 under ArduCopter in simulation, beside PX4,
stated so each part can be verified. It follows the form of the
[PX4 SITL spec](px4-sitl-spec.md): the spec and the source are both
editable, a pull request may change either or both, and the unit of work
and review is a phase.

## Decisions

- **Both autopilots, in one repository.** What belongs to one carries its
  name (`px4`, `ardupilot`), never `sitl` alone; what is the vehicle is
  shared and stays as it is.
- **A switch for each, and one at a time.** `ardupilot:=true` beside
  `px4:=true` on `x500_gazebo/model.sdf.xacro`. Both would command the
  same four motors, so asking for both is an error.
- **The same plant.** ArduCopter flies the model's own motors, with their
  constants, as ROS 2 and PX4 do. Upstream's way, velocity controls on the
  joints and lift and drag on the blades, would be another vehicle.
- **A bridge of ours for the motors**, a small gz-sim system in
  `x500_gazebo`: the only compiled code here.
- **ArduPilot 4.7.1 and one commit of `ardupilot_gazebo`**, the versions
  `bluerobotics_models` flies with, so one installation serves the three
  vehicles.
- **Parameters live here**, in `x500_gazebo/params/x500_ardupilot.params`.

## How ArduPilot meets Gazebo

- The model loads `ArduPilotPlugin`, from `ardupilot_gazebo`. ArduPilot's
  SITL sends it the motor outputs over UDP (port 9002) and it answers with
  the model's IMU, pose and velocity. With `lock_step` the simulation waits
  for the autopilot at every step.
- The plugin publishes each output as one `gz.msgs.Double` on a topic of
  its own. The X500's four `MulticopterMotorModel` plugins take one
  `gz.msgs.Actuators` for all of them. The **motor command bridge** joins
  the four numbers: each step it writes the model's `Actuators` component,
  which the motor models read before their topic.
- ArduPilot makes its GPS, barometer and compass itself, from where the
  model is. It reads one sensor of the model, an IMU, on the topic Gazebo
  gives it by default. So the variant has no world name in it.

## Phases

| Phase | Deliverable |
|---|---|
| 0 | Toolchain, a setup page and this spec |
| 1 | The ArduPilot variant of the model, its bridge and a world |
| 2 | Parameters, a starter, first flight |
| 3 | A mission, the same one PX4 flies |
| 4 | The launch, several vehicles, both autopilots at once |

Each phase states an objective and how it is verified: **automated** is
what CI runs unattended, with no autopilot installed; **human** is a page
to follow, with what must happen at each step.

### Prerequisites, assumptions and constraints

- ArduPilot and its plugin are built from source into `thirdparty/`, not
  installed from apt and not resolved by rosdep.
- CI does not install or run an autopilot. The model names
  `ArduPilotPlugin`, which Gazebo looks for when the world starts; without
  it the world loads and the quad sits there.
- The default model and the PX4 variant do not change.
- Out of scope: MAVROS and ArduPilot's DDS link to ROS 2, wind, driving the
  gimbal.

### Phase 0: toolchain, a setup page and this spec

**Objective:** ArduCopter and its Gazebo plugin building against Lyrical's
Gazebo, and the page that says how.

*Verified by (human)* the procedure in
[Set up ArduPilot SITL](https://honurobotics.github.io/gz-maritime/lyrical/how-to/autopilot/ardupilot-setup.html), ending with
upstream's Iris taking off.

### Phase 1: the ArduPilot variant of the model

**Objective:** a model ArduCopter can fly, from the same source as the
default one, without changing the default one or the PX4 one.

`ardupilot:=true` adds:

- **An IMU for the autopilot**, at 1000 Hz and without noise, rolled half a
  turn. `ArduPilotPlugin` takes its readings as they come and expects x
  forward, y right, z down; the model is x forward, y left, z up. With the
  wrong sign on a rate the quad flips on take off.
- **No `<topic>` on that IMU.** The plugin subscribes to the sensor's
  default topic and is deaf to any other.
- **`ArduPilotPlugin`**, with one `COMMAND` control per rotor: channel n is
  rotor n, and 1000 to 2000 maps onto 0 to the propeller's top speed.
- **The motor command bridge**, before the motor plugins in the model, so a
  command is used in the step it is written in.
- **Rotor order.** ArduCopter's quad X has motor 1 front right and 2 rear
  left, counter clockwise, 3 front left and 4 rear right, clockwise. That
  is the order of the airframe's rotor slots, so nothing is remapped.

A third model, `model://x500_with_ardupilot`, is installed, and a world,
`worlds/x500_ardupilot.sdf`, with a 1 ms step: ArduCopter runs its loop at
400 Hz on a 1000 Hz IMU.

*Verified by (automated):* with both switches off the model is what it
was; each variant has nothing of the other; both switches are refused;
channel n reaches rotor n, at the motor's own scale; the bridge is loaded
before the motors; the IMU is the one the plugin names, in the aircraft's
axes; in a running world, a number on channel n's topic turns rotor n and
no other, and the IMU at rest reads gravity on minus z.

### Phase 2: parameters, a starter, first flight

**Objective:** the X500 taking off, holding and landing under ArduCopter,
by a page a reviewer can follow, and a page that tells the two autopilots
apart.

`params/x500_ardupilot.params` holds what differs from ArduPilot's defaults
for a simulated copter. `ardupilot_sitl.py` builds the `sim_vehicle.py`
command: ArduCopter, the JSON interface the plugin speaks, ArduPilot's
`copter.parm`, then our file, which wins.

*Verified by (automated):* the frame, the output band and the thrust curve
of the parameters file agree with the generated model; the starter builds
the command, for the default vehicle and for another. *(human):*
[Fly the X500 with ArduPilot](https://honurobotics.github.io/gz-maritime/lyrical/tutorials/autopilot/x500-ardupilot.html):
takes off to 5 m, holds, turns both ways, lands and disarms.

### Phase 3: a mission

**Objective:** the square PX4 flies, under ArduCopter.

The upload of a mission is plain MAVLink and is shared; what is each
autopilot's (its mode, how it arms, its port) stays in its own script.

`ardupilot_mission.py` sends the plan as ArduPilot takes it: after a place
for its home, and with 0 where the plan leaves a parameter unused.

*Verified by (automated):* the mission tests PX4 has still pass on the
shared code; the plan as sent to ArduPilot. *(human):*
[Fly an X500 mission with ArduPilot](https://honurobotics.github.io/gz-maritime/lyrical/tutorials/autopilot/mission-x500-ardupilot.html): every item
reached, lands and disarms.

### Phase 4: the launch, several vehicles, both at once

**Objective:** `ardupilot:=true` on the launch, two ArduCopter X500 in one
world, and one X500 under each autopilot in one world.

The plugin's port comes from the instance number, 9002 plus 10 for each,
as `sim_vehicle.py -I` expects. The launch's default world steps at 4 ms,
at which ArduCopter refuses to arm (`PreArm: Main loop slow`), so with the
option the launch takes a copy of it at 1 ms, `worlds/x500_ground_1ms.sdf`.

*Verified by (automated):* the launch takes the 1 ms world and spawns the
variant, with the ROS side as without the option; the 1 ms world is the
ground but for its step; an instance number moves the port. *(human):*
[ArduPilot with the launch](https://honurobotics.github.io/gz-maritime/lyrical/how-to/autopilot/ardupilot-launch.html).
