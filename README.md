# AndyMark Tank Drive Robot (WPILib 2026)

Buildable Java command-based FRC project for a two-motor AndyMark differential-drive chassis.

## Included

- One brushless NEO and SPARK MAX per side (CAN IDs 1 and 2)
- Xbox arcade drive: left Y is forward, right X is turn
- REV integrated relative encoders converted to meters and meters/second
- WPILib differential-drive pose estimator
- ADIS16470 IMU on the roboRIO MXP SPI connector
- PhotonVision AprilTag pose estimates fused continuously into drivetrain pose
- Choreo differential trajectories through `AutoFactory`, including automatic red-alliance flipping
- Assisted drive to a field pose (A button) or AprilTag 1's field pose (B button)
- Blue/red/unknown handling; unknown safely uses the blue-origin target
- Gradle wrapper, vendor dependencies, VS Code metadata, and Git ignore rules

This project was compiled successfully with WPILib 2026.2.1, REVLib 2026.0.5,
PhotonLib v2026.3.4, and ChoreoLib 2026.0.3. It has **not** been deployed to or
tested on your robot.

## Before enabling the robot

1. Open `Constants.java` and set the two SPARK MAX CAN IDs.
2. Confirm motor inversion with the robot safely on blocks. Positive command and
   positive encoder distance must both mean forward on each side.
3. Measure wheel diameter and track width.
4. Confirm the gearbox ratio. The default is **10.71 motor rotations per wheel
   rotation**, a reasonable Toughbox Mini starting assumption, not a verified value.
5. Confirm the IMU model. Code assumes an **ADIS16470** on the MXP SPI port. If the
   label says ADIS16448, change the class and heading accessor in `Drivetrain.java`.
6. Measure the camera transform and replace every value in `ROBOT_TO_CAMERA`.
7. Set the PhotonVision camera nickname to `OV9281`, or change `CAMERA_NAME`.
8. Set your team number in `.wpilib/wpilib_preferences.json` (currently 0).

Never test direction, autonomous following, or pose assistance with the robot on
the floor first. Put it on stable blocks, keep an emergency-stop operator ready,
and test at low output.

## Wiring

- NEO left -> left SPARK MAX three-phase outputs
- NEO right -> right SPARK MAX three-phase outputs
- Both SPARK MAX controllers -> roboRIO CAN bus, unique IDs 1 and 2 by default
- ADIS16470 -> roboRIO MXP SPI connector, aligned as its documentation specifies
- Orange Pi -> robot network by Ethernet; configure it for the same FRC team
  network and run the matching PhotonVision 2026.3.4 release
- Camera -> Orange Pi USB/CSI as supported by that installation

Do not power the Orange Pi from a roboRIO signal pin. Use an appropriate regulated
supply sized for the coprocessor.

## Build and deploy

Install the WPILib 2026 release, then open this folder in WPILib VS Code.

```text
./gradlew build
./gradlew deploy
```

Use the WPILib command palette equivalents if preferred. Deployment requires a
configured team number and a reachable roboRIO. The build included here verifies
compilation and dependency resolution only; it does not prove wiring, calibration,
controller direction, camera geometry, networking, or on-field behavior.

## Driver controls

- Left stick Y: forward/back
- Right stick X: turn
- Back: zero heading (works while disabled)
- Hold A: drive to `EXAMPLE_TARGET_BLUE`, mirrored for red alliance
- Hold B: drive to AprilTag 1's field pose

The B-button example drives to the tag's exact field pose and is mainly an API
example. For a real scoring/intake location, define a robot target pose offset from
the tag, including robot bumper clearance, and command that pose instead.

## PhotonVision setup and calibration

The code uses the **2026 Rebuilt welded field layout**. The 2026 game has welded
and AndyMark field layouts; select the layout that matches the actual field in both
robot code and PhotonVision. A mismatch will bias every vision update.

In PhotonVision:

1. Set the team number and camera nickname.
2. Calibrate the camera lens at the exact resolution used for AprilTags.
3. Create an AprilTag pipeline, enable 3D, and enable multi-tag estimation.
4. Upload/select the same 2026 field layout used by the robot.
5. Verify `photonvision` appears as a NetworkTables client in Glass.
6. Measure robot-center-to-camera X/Y/Z and roll/pitch/yaw carefully.

Vision measurements are rejected when a single-tag ambiguity is too high or the
average tag distance is beyond the configured limit. Measurement uncertainty grows
with distance; multi-tag solutions receive more trust.

## Choreo

Create a differential-drive Choreo project and save the `.chor` file plus generated
`.traj` files under `src/main/deploy/choreo`. The included routine expects a split or
trajectory named `ExamplePath`. Replace that name or add the matching path before
selecting the routine. Choreo paths use the blue-origin WPILib field coordinate
system; `AutoFactory` flips them automatically for red.

Accurate autonomous motion requires characterization. Use WPILib SysId to determine
`KS_VOLTS`, `KV_VOLT_SECONDS_PER_METER`, and `KA_VOLTS_SECONDS_SQUARED_PER_METER`,
then tune `WHEEL_VELOCITY_KP`. Verify track width and encoder distance before tuning.

## GitHub initialization

From this folder:

```text
git init
git add .
git commit -m "Initial WPILib tank-drive robot"
git branch -M main
git remote add origin https://github.com/YOUR-ACCOUNT/YOUR-REPOSITORY.git
git push -u origin main
```

Create the empty GitHub repository first. Do not add a second README or `.gitignore`
on GitHub when creating it, which avoids an unnecessary first-merge conflict.

## Main edit points

- `src/main/java/frc/robot/Constants.java`: hardware IDs, dimensions, gearing,
  camera transform, tuning, and target poses
- `src/main/java/frc/robot/subsystems/Drivetrain.java`: motors, IMU, estimator,
  wheel control, and Choreo sample following
- `src/main/java/frc/robot/subsystems/Vision.java`: PhotonVision and fusion filters
- `src/main/java/frc/robot/RobotContainer.java`: controls and autonomous routines
