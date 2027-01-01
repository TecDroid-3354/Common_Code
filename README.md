# TecDroid 3354 Common Code

The starting point for every robot project of FRC Team 3354, TecDroid. It is a complete robot program that already drives,
sees AprilTags, runs autos, logs everything and simulates, plus a set of **subsystem templates** to copy for each new
mechanism.

| | |
|---|---|
| **Language**         | Kotlin, with Java where AdvantageKit needs it (IO interfaces, drive, vision)                |
| **Framework**        | WPILib 2026 (command-based v2), [AdvantageKit](https://docs.advantagekit.org)               |
| **Motors**           | TalonFX (Kraken) through Phoenix 6, always behind our own wrappers                          |
| **Autos**            | PathPlanner, following Choreo trajectories                                                  |
| **Vision**           | Limelight on the robot, PhotonVision in simulation                                          |
| **Simulation**       | WPILib physics for mechanisms, maple-sim for the chassis and field                          |

**Contents:** [Quick start](#quick-start) · [How it works](#how-it-works) · [Subsystem templates](#subsystem-templates) ·
[Motor wrappers](#motor-wrappers) · [Telemetry and tuning](#telemetry-and-tuning) · [Drive, vision and autos](#drive-vision-and-autos) ·
[Simulation](#simulation) · [Starting a new robot](#starting-a-new-robot) · [Known limitations](#known-limitations)

## Quick start

You need the [WPILib 2026 installer](https://docs.wpilib.org/en/stable/docs/zero-to-robot/step-2/wpilib-setup.html), which
includes Java 17, AdvantageScope and Elastic. Open the project in IntelliJ IDEA (run configurations are included) or
WPILib's VS Code.

From a PowerShell terminal in the project folder:

```powershell
$env:JAVA_HOME = "C:\Users\Public\wpilib\2026\jdk"   # Only if Java 17 is not your default

.\gradlew.bat compileJava    # Compile. Also generates the AutoLogged classes
.\gradlew.bat simulateJava   # Run in simulation
.\gradlew.bat deploy         # Build and send to the robot
```

> [!NOTE]
> Right after cloning, or after creating a subsystem, classes ending in `AutoLogged` and `BuildConstants` show as
> unresolved. They are generated: compile once and the errors go away.

## How it works

```mermaid
flowchart TD
    Robot["Robot.kt<br/>starts the logger, runs the scheduler"] --> RC
    RC["RobotContainer.kt<br/>creates everything, binds the controller, chooses the auto"] --> SS
    SS["Superstructure.kt<br/>every robot action, combines subsystems"] --> SUB
    SUB["Subsystems<br/>one mechanism each, never know each other"] --> IO
    IO{{"IO interface"}} --> REAL["IOTalonFX<br/>real motors"]
    IO --> SIM["IOSim<br/>physics simulation"]
    IO --> REPLAY["empty IO<br/>log replay"]
```

Three rules hold the project together:

1. **Subsystems never reference each other.** If an action needs two of them, it belongs in `Superstructure`.
2. **Subsystems never touch hardware.** They only know their IO interface, so the same code runs on the robot and in
   simulation.
3. **Every control goes through `Superstructure`.** Button bindings call it, never a subsystem.

### Folders

Everything is under [`src/main/java/frc/tecdroid3354/`](src/main/java/frc/tecdroid3354/):

| Folder                | Contents                                                                                       |
|-----------------------|------------------------------------------------------------------------------------------------|
| `core/`               | `Robot`, `RobotContainer`, `Main`                                                              |
| `systems/`            | `Superstructure`, and systems kept for other types of robots ([see below](#code-that-is-not-connected)) |
| `subsystems/`         | `drive/`, `vision/`, `templates/`, and one folder for each mechanism you add                   |
| `commands/`           | `DriveCommands`: joystick driving, aiming and drive characterization                           |
| `constants/`          | `RobotConstants` (robot-wide), `ControlConstants` (what we tune), `FieldConstants`             |
| `generated/`          | Swerve constants from Tuner X                                                                  |
| `utils/`              | Motor wrappers, units, tunables, safety, simulation helpers                                    |
| `RobotVisualizer.kt`  | Draws the mechanisms in 2D and 3D for AdvantageScope                                           |

Also: `src/main/deploy/` has the autos and trajectories, `ascope_assets/` the 3D robot models for AdvantageScope, `docs/`
longer documents, and `.claude/` the guides that AI assistants follow in this project.

### Code that is not connected

This project is a shared base for different types of robots, so **not everything in it is used by the example robot**. You may find
constants, calculations or complete systems for mechanisms that have no template and no subsystem here, for example the
[inverse kinematics of an arm with 3 joints](docs/INVERSE_KINEMATICS_3DOF.md). They are kept so that a future robot with that
mechanism can use them.

- **It is not an error or forgotten code.** Do not delete it, or create a subsystem for it, only because nothing uses it.
- **It must be independent:** it should not need a subsystem that does not exist here, or change how the rest of the project works.
- **Its comments must explain** what it solves, which mechanism it is for, and what has been tested.

When you create a season's robot, connect what you need and remove the rest from **that** repository, not from this one.

### Startup: `RobotContainer`

[`RobotContainer`](src/main/java/frc/tecdroid3354/core/RobotContainer.kt) builds the robot in a fixed order: subsystems,
`Superstructure`, PathPlanner's Named Commands, autos, and finally button bindings.

Each subsystem receives a different IO layer depending on `RobotConstants.ROBOT_MODE`. This is the only place that decides
between real and simulated hardware:

| Mode     | When                                   | Example                                 |
|----------|----------------------------------------|-----------------------------------------|
| `REAL`   | Running on the roboRIO                 | `JointSubsystem(JointIOTalonFX())`      |
| `SIM`    | Running on a computer                  | `JointSubsystem(JointIOSim())`          |
| `REPLAY` | Never selected automatically ([see limitations](#known-limitations)) | `JointSubsystem(object : JointIO {})`   |

`robotEnabledConfig()`, `robotDisabledConfig()`, `robotTeleopInitConfig()` and `robotAutonomousInitConfig()` are the places
to add anything that must happen when the robot changes mode.

### Where the robot comes together: `Superstructure`

[`Superstructure`](src/main/java/frc/tecdroid3354/systems/Superstructure.kt) receives every subsystem and exposes robot
actions as commands. For example, "home the arm" involves two subsystems, so neither owns it:

```kotlin
// Superstructure.kt
fun homeArm(): Command {
    return SequentialCommandGroup(
        homeElevator(),
        homeJoint(),
    )
}

// RobotContainer.kt
driverController.square()
    .whileTrue(superstructure.setArmManualControl())
    .onFalse(superstructure.homeArm())
```

> [!IMPORTANT]
> Position commands such as `homeElevator()` send the target and finish immediately; they do **not** wait for the mechanism
> to arrive. In a sequence, both mechanisms start moving practically at the same time. If they can collide, add a condition
> between the steps, for example with `InstantCommandAfterCondition`.

Only a few connections skip `Superstructure`, because they are not driver controls: PathPlanner drives `Drive` directly,
`Vision` sends its poses to `Drive`, and `RobotVisualizer` reads positions.

### Default controls

A PS5 controller on port 0:

| Input              | Action                                                                                    |
|--------------------|-------------------------------------------------------------------------------------------|
| Left stick         | Move, relative to the field                                                               |
| Right stick        | Point the robot in that direction (absolute heading, not rotation speed)                  |
| Options            | Reset the heading to 0°                                                                   |
| Hold L2            | Keep aiming at our alliance's HUB while driving                                           |
| Hold Square        | Move the example arm to its manual target, then home it on release                        |
| D-pad left         | Clear the stall state of every mechanism, so stalled motors can move again                |
| D-pad up           | Start homing the elevator and joint: they move until they touch their lower hard stops    |
| D-pad down         | Stop homing and give control back. Disabling the robot does the same                      |

## Subsystem templates

[`subsystems/templates/`](src/main/java/frc/tecdroid3354/subsystems/templates/) has one complete, simulated subsystem per
type of movement:

| Movement                           | Template             | Example           | Commanded in      |
|------------------------------------|----------------------|-------------------|-------------------|
| Rotates to an angle: arm, wrist    | `angularPosition`    | `Joint`           | `Angle`           |
| Spins at a speed: rollers, flywheel| `angularVelocity`    | `IntakeRollers`   | `AngularVelocity` |
| Moves in a line: elevator          | `linearDisplacement` | `Elevator`        | `Distance`        |

They all have the same five files, where `X` is the name of the mechanism (`JointIO.java`, `ElevatorIO.java`...):

| File              | Responsibility                                                                                         |
|-------------------|--------------------------------------------------------------------------------------------------------|
| `XConstants.kt`   | What Design and Electrical decide: IDs, gear ratio, inertia, inversion, current limits, stall and homing |
| `XIO.java`        | The contract: which values are logged (`@AutoLog`) and which actions exist                             |
| `XIOTalonFX.kt`   | The contract on real motors                                                                            |
| `XIOSim.kt`       | The same control code, with the motors connected to a physics simulation                               |
| `XSubsystem.kt`   | Logs the inputs, applies live tuning, raises alerts and offers commands                                |

Values the Software Team changes often are **not** in the subsystem folder. They are together in
[`ControlConstants.kt`](src/main/java/frc/tecdroid3354/constants/ControlConstants.kt): gains, limits, presets, motion targets,
control types and manual targets.

### Creating a subsystem

**Copy the template, never edit it.** In short:

1. Copy the folder to `subsystems/<mechanism>/`, then rename the files, classes, fields and constants.
2. Match the number of motors. Templates have two: a lead and a follower.
3. Add its values to `ControlConstants.kt`.
4. In `RobotContainer`, declare it and create it for the three modes, then pass it to `Superstructure`.
5. In `Superstructure`, add its actions, including the "clear stall" and homing commands. Then bind the buttons.
6. Test it in simulation before enabling the real mechanism.

[`.claude/CLAUDE.md`](.claude/CLAUDE.md) explains every step in detail, for people too. Claude Code reads it automatically,
so you can also ask for it directly:

> Create a `Climber` subsystem that moves in a line, with 3 motors: lead 40, followers 41 and 42, on the CANivore.

The numbers in the templates belong to example mechanisms. **Always replace the IDs, limits, inversions, current limits and
gains** before enabling a real one.

## Motor wrappers

No subsystem creates a `TalonFX` directly. (The swerve modules do, since they come from AdvantageKit's template.)

**[`KrakenMotors`](src/main/java/frc/tecdroid3354/utils/devices/KrakenMotors.kt) builds the configuration.** Anything you leave
out gets the project's default: brake mode, counterclockwise positive, 40 A supply and 120 A stator limits.

**[`OpTalonFX`](src/main/java/frc/tecdroid3354/utils/devices/OptimizedTalonFX.kt) is the motor.** You ask for what the
*mechanism* should do, and it handles the rest:

```kotlin
leadMotorController.linearSubsystemPositionDynamicRequest(
    controlType = SubsystemsControlRequests.ELEVATOR_CONTROL_TYPE,
    subsystemDisplacement = 20.0.inches, // Of the elevator, not the motor
    limits = SubsystemsMovementLimits.ELEVATOR_DISPLACEMENT_LIMITS,
    sprocket = ElevatorConstants.Mechanical.SPROCKET,
    reduction = ElevatorConstants.Mechanical.REDUCTION,
    newSubsystemMotionTargets = SubsystemsMotionTargets.ELEVATOR_PRIMARY_MOTION_TARGETS
)
```

- **Limits and units:** it clamps the target to the limits, then converts it to motor rotations. Do not convert beforehand.
- **Stall protection:** if enabled, a motor with high current and almost no speed is stopped, and **ignores every movement
  request until its stall state is cleared** (D-pad left).
- **Homing:** pushes the mechanism slowly against its hard stop, then sets the known position. Stopping the motor or
  disabling the robot cancels it.
- **Loop time:** it reads all its signals once per loop, and slows down the ones we do not use to free the CAN bus.
- **Followers:** after `follow(...)`, commanding that motor throws an exception. Only command the lead.

| Control type                                                        | Request method                   | Phoenix Pro |
|---------------------------------------------------------------------|----------------------------------|-------------|
| `POSITION_VOLTAGE`                                                  | `...SubsystemPositionRequest`        | No      |
| `POSITION_TORQUE`, `POSITION_EXPO_TORQUE`                           | `...SubsystemPositionRequest`        | **Yes** |
| `POSITION_DYNAMIC_TORQUE`, `POSITION_DYNAMIC_EXPO_TORQUE`           | `...SubsystemPositionDynamicRequest` | **Yes** |
| `VELOCITY_VOLTAGE`                                                  | `...SubsystemVelocityRequest`        | No      |
| `VELOCITY_TORQUE`                                                   | `...SubsystemVelocityRequest`        | **Yes** |

The templates use torque, so they need Phoenix Pro. Without a license, switch to a voltage type **and tune the gains again**:
voltage and torque gains are not interchangeable. Using a control type with the wrong method stops the program with an
exception.

### Other utilities

- **Units:** `5.0.meters`, `90.0.degrees`, `distance.inches`, instead of `Meters.of(5.0)`. Never pass plain numbers around.
- **Commands:** turn a `Runnable` from the IO layer into a command with `.InstantCommand(this)`, `.RunCommand(this)`,
  `.InstantCommandIgnoreDisabled(this)` and others.
- **`Boundary`:** a box on the field, to trigger actions by robot position. It is drawn in AdvantageScope.

[`.claude/AGENTS.md`](.claude/AGENTS.md) is the cheat sheet for all of them.

## Telemetry and tuning

AdvantageKit separates what the robot **reads** (inputs) from what the code **calculates** (outputs). On every loop, each
subsystem updates its inputs first, logs them, and only then uses them.

| What                             | Where to find it                                             |
|----------------------------------|--------------------------------------------------------------|
| Subsystem inputs                 | `/AdvantageKit/Elevator/...`, in mechanism units             |
| Inputs of each motor             | `/AdvantageKit/Elevator/Lead Motor/...`, in motor units      |
| Calculated values                | `/AdvantageKit/RealOutputs/...`                              |
| Values you can change live       | `/Tuning/...`                                                |
| Disconnected motors and cameras  | `Alerts` widget                                              |

On the real robot, data goes to a `.wpilog` file on a **USB drive connected to the roboRIO** and live to the dashboard. In
simulation it is only published live, without saving a file.

**Tuning:** with `RobotConstants.TUNING_MODE = true`, change gains and manual targets from Elastic or AdvantageScope and they
apply immediately. Live values are **lost when the code restarts**: copy the good ones into `ControlConstants.kt`.

1. Tune with the **motor** signals: `closedLoopReference`, `closedLoopError`, `currentVelocityRps` and `torqueCurrent`.
2. Then check the real behavior with the **subsystem** signals. The velocity of rollers and flywheels is lightly filtered
   there, so it is easier to read but slightly delayed.

## Drive, vision and autos

**Drive** is AdvantageKit's Phoenix 6 swerve template. Its constants are in
[`SwerveTunerConstants`](src/main/java/frc/tecdroid3354/generated/SwerveTunerConstants.java). We modified that file, so
**do not overwrite it** with a new one from Tuner X: generate it separately and copy the values.

**Vision** corrects the robot's position with every camera marked as `APRILTAGS` in
[`VisionConstants`](src/main/java/frc/tecdroid3354/subsystems/vision/VisionConstants.java), and discards unrealistic poses. It
also offers `getLocalTagObservation(ids)`, to align with a specific tag without depending on the field map, and
`getObjectObservation()`, for cameras marked as `OBJECT_DETECTION`.

**Autos:** draw the trajectory in Choreo (`src/main/deploy/choreo/`), create an auto that uses it in PathPlanner
(`src/main/deploy/pathplanner/autos/`), and add it in `RobotContainer.configureAutonomousCommands()`. Choose it on the dashboard
under "Auto Choices".

To run a robot action in the middle of an auto, register it in `RobotContainer.registerNamedCommandsInit()` with the same name
used in PathPlanner. This must happen before any auto is built, since names registered later are ignored.

### Gyro conventions

The axes are the same as WPILib's: **X points to the front of the robot, Y to its left and Z up**.

| Angle     | Around | Positive when            |
|-----------|--------|--------------------------|
| **Yaw**   | Z      | The robot turns left     |
| **Pitch** | Y      | The nose goes down       |
| **Roll**  | X      | The left side goes up    |

[`GyroIOPigeon2`](src/main/java/frc/tecdroid3354/subsystems/drive/GyroIOPigeon2.java) expects the Pigeon 2 to be mounted flat,
with its X axis pointing to the front of the robot. If it is mounted in any other way, set its mount pose in the
`Pigeon2Configuration` of that file, instead of swapping axes in the code. To check it, tilt the robot by hand and compare the
signs with this table. In simulation, only yaw is available.

## Simulation

Run `simulateJava`, choose a mode in the Sim GUI and connect AdvantageScope to the simulator.

- **Controller:** drag it to `Joystick[0]`. A PS5 controller is recommended, since the included keyboard layout follows an
  Xbox controller and does not fully match.
- **Field view:** use `FieldSimulation/RobotPosition3d` for the real position of the simulated robot, and `Odometry/Robot` for
  where the code *thinks* it is.
- **Mechanisms:** `Subsystems Mechanism2d` shows the arm in 2D. For the 3D models, select `ascope_assets/` as the custom assets
  folder in AdvantageScope.
- **Velocity vectors:** drag `Vector_Speeds/Field_Speed` (total velocity), `Vector_Velocities/Radial/HUB` or
  `Vector_Velocities/Tangential/HUB` to a 2D or 3D field, and set their type to **Trajectory** to see them as arrows.
  AdvantageScope may choose another type at first. 1 meter in the field is 1 m/s.
- **Arm example:** the number keys move the drawing of an arm in front of the 2025 reef, without moving any subsystem.
  [How to see it](docs/INVERSE_KINEMATICS_3DOF.md#4-example-the-2025-reef).
- **Reset:** every time you disable, the robot returns to (3, 3) and the field resets.

Simulation is good for finding logic, unit and direction mistakes. It does **not** replace tuning on the real robot.

## Starting a new robot

1. **Create the repository** from a copy of this one. Do not build a season's robot inside this repository.
2. **Chassis:** update `SwerveTunerConstants` with the IDs, encoder offsets, gear ratios and dimensions.
3. **Robot:** in `RobotConstants.kt`, update mass, inertia, dimensions and CAN bus names. Repeat the mass, inertia and
   dimensions in PathPlanner's settings and in the Choreo project.
4. **Cameras:** update their names, roles and positions in `VisionConstants`. The code sends the positions to each Limelight on
   startup, replacing those of its web page. Use the page only to confirm them.
5. **Season:** update `FieldConstants`, the AprilTag layout in `VisionConstants` and the maple-sim arena in `RobotContainer`.
   They are currently for 2026 REBUILT, as are the bumps in `RobotBumpSim`, the HUB aiming and the simulated FUEL.
6. **Mechanisms:** create them [from the templates](#creating-a-subsystem) and adapt `RobotVisualizer`.
7. **Remove the examples** (`Joint`, `Elevator`, `IntakeRollers`) from `RobotContainer`, `Superstructure` and `RobotVisualizer`,
   so the robot does not look for motors that do not exist. To keep the template files for later, keep their entries in
   `ControlConstants.kt` too, or they will not compile.
8. **Before the first enable:** check IDs, inversions, follower directions, limits, current limits and homing direction, one mechanism at a time.
9. **Before competing:** set `TUNING_MODE = false`, check that every mechanism is in `clearAllStallStates()`, and connect the USB drive for logs.

If an improvement is useful for every robot, bring it back to this repository.

## Known limitations

- **Log replay has not been tested with a real log.** The code starts in `REPLAY` mode, but `ROBOT_MODE` never selects it: change
  it by hand in `RobotConstants.kt`.
- **Camera positions mix two conventions:** in `VisionConstants`, Y is positive to the *right* (Limelight), but the simulation
  and WPILib's geometry classes use Y positive to the *left*. Check the signs before using these transforms in calculations.
- **The intake rollers have no button:** their actions exist in `Superstructure`, but nothing calls them.
- **2027:** this project targets the roboRIO and WPILib 2026. The plan for the next version is in
  [`docs/COMMANDS_V3_MIGRATION.md`](docs/COMMANDS_V3_MIGRATION.md) and [`docs/OPMODES_STRUCTURE.md`](docs/OPMODES_STRUCTURE.md).

## Credits

The drive and vision code are based on [AdvantageKit's templates](https://docs.advantagekit.org) by FRC Team 6328, whose
license notices are kept in each file. WPILib's license is in [`WPILib-License.md`](WPILib-License.md).
The rest of the code and structure is originally built by Melvin Matamoros in 2026, and will keep getting
updated by him and future Captains / Area Leads.
