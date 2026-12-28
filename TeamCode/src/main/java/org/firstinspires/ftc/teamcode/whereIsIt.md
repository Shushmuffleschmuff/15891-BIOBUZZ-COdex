# Where is it?

## Robot settings
Everything you normally change is in [config/Config.java](config/Config.java): hardware names, motor
directions, speeds, flywheel RPM and PIDF, turret PID, and the hood, gate and flower bar positions.
All the robot code reads it.

Pedro and Pinpoint tuning results go in [pedro/Constants.java](pedro/Constants.java).

Driver Station hardware names: [config/driver_hub_config.md](config/driver_hub_config.md).

## Panels (change values while the robot is on)
Join the robot's WiFi and open http://192.168.43.1:8001

Panels changes are lost when the robot restarts. Copy the good numbers into Config.java.

## Tuning
All the old tuning numbers were erased, so do every step. Join the robot's WiFi and open the
auto-tune page: http://192.168.43.1:10158/

1. **Mecanum Tuner.** Put the robot on blocks. Type the motor names `fl`, `fr`, `bl`, `br`. If a direction
   it prints is different from `Config.Names`, change it in `Config.Names`. Don't paste this one.
2. **Pinpoint Tuner.** Name `pinpoint`, pod type 4-bar. Push the robot forward, push it left, then
   spin it 180 degrees counter-clockwise, as the page asks. Paste the printed code over `localizerConfig` in
   Constants.java, set `PINPOINT_TUNED = true`, and rebuild.
3. **Tests > Localization Test.** Drive around, spin, and come back to the start. X, Y and heading should come
   back close to 0. If they don't, repeat step 2.
4. **Flywheel Auto Tune** (Driver Station, TeleOp list). Robot on blocks, no pollen, charged battery.
   Press Play; B stops it. Copy the lines it shows into `Config.Flywheel`. Then tune the turret PID in Panels.
5. **Foresight Tuner.** Only needed for autonomous. The robot drives itself, so clear at least 6 feet
   in every direction and keep a hand on Stop. Paste the printed code over the `foresightConfig` line in
   Constants.java and rebuild.
6. **Tests > Hold, Line, Curve.** These need step 5. Before that they stop with "Foresight is not tuned".

Redo step 2 if a pod moves. Redo step 5 if the robot's weight changes a lot.

## Starting a match
1. Put the robot in your alliance's **right** corner: back and right side against the walls, facing the field.
2. The first time after turning the robot on, point the turret straight ahead before INIT. The screen
   shows its angle: straight is 0, and turning it left by hand makes the number go up.
3. During INIT press D-pad left for RED or right for BLUE.
4. Press Play. The turret turns left to the goal by itself. Hold X in the same corner to reset later.

**If the Pinpoint is lost mid-match,** the hub's IMU takes over by itself: the turret keeps pointing the same
way on the field while the robot turns, but it can't tell when the robot drives somewhere else. To aim again,
turn the whole robot to face the hive and hold X. To go back to the Pinpoint, hold X for 2 seconds in the corner.
Set how the hub is mounted in `Config.Names` (`HUB_LOGO`, `HUB_USB`): on the INIT screen, turning the robot
left must raise the Backup IMU heading.

The full button list is at the top of `teleop/Teleop.java`.

## Aiming
- [aim/](aim): the aiming maths, target positions and the reset corner.
- `subsystems/Turret.java`: turns the turret motor to the angle the maths asks for.
- Turret PID, travel limits and aim offset: `Config.Turret`.
- Robot size used by the reset corner: `Config.Field`. Measure your robot.

## Autonomous
There is none right now. The old code is in git history, before this rebuild. New paths need all the
tuning above, then `Constants.createFollower(hardwareMap)`.

Path visualizer: https://visualizer.pedropathing.com/

## Connecting to the robot
1. Gradle sync and build.
2. Join the robot's WiFi. Ask a team member for the password; don't write it in this repo.
3. Run `adb connect 192.168.43.1`. The robot appears in Android Studio's device list.
4. When finished, run `adb disconnect`.

## If the robot shows "Fatal ... error occurred while running Sloth"
Sloth comes with Pedro's tuning library. Version 0.3.2 crashes if the Control Hub has old OnBotJava code on it, so
`build.dependencies.gradle` keeps it on 0.3.0. Don't remove that line when updating Pedro. New classes marked
`@Configurable` also need `@Pinned`, or changing them in Panels does nothing.
