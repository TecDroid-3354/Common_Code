@AGENTS.md

# Commits

When asked to generate a commit, **only write the commit message** and show it to the user for review. Do not run
`git add`, `git commit` or any other command that changes git. You may ask whether it is ready to commit, and commit only
after the user says yes. Never push unless explicitly asked.

# Code Style

All new code must look like the rest of the project. **Before writing, read the existing code closest to what you need and copy its
structure**, names, comments and section headers:

| You are writing                     | Follow                                                                      |
|-------------------------------------|-----------------------------------------------------------------------------|
| A mechanism with motors             | The templates (next section)                                                |
| Logic between several subsystems    | `systems/Superstructure.kt`                                                 |
| A system that only calculates       | `systems/ArmSystem.kt`: `Supplier`s in, `Command`s and getters out          |
| A visualization                     | `RobotVisualizer.kt`                                                        |
| A constant                          | The existing `object`s in `constants/`, with aligned types                   |

If nothing in the project applies, **Keep It Stupid and Simple (KISS)**:

- **One feature, one file.** The 5-file structure is only for subsystems with an IO layer. Do not imitate it for anything else.
- **The control path must be easy to follow**: from the button to the setpoint, without jumping between classes that call each other.
- **Do not create a class, enum, interface or parameter for a single use.** First use a WPILib type (`Transform2d`, `Translation2d`), a
  `Supplier`, a constant or a private method.
- **Only write what was asked.** No options, layers or cases for the future.
- **Calculate once what does not change**, and save it. Do not depend on a noisy sensor giving the same answer on every loop.
- **Short comments**, that explain why and not what. Long explanations go in `docs/`.

Before finishing, read your change again and remove everything that can be removed. If it is much longer than similar code in the
project, simplify it.

# Generating Subsystems from Templates

`AGENTS.md` (imported above) covers the architecture and the utility API. This file covers how to turn a template into a
new subsystem. Where they disagree, this file wins. In particular, there are no `Dummy<Mechanism>IO` classes anymore: IO
interface methods have `default` bodies that do nothing, and Replay uses `object : <Mechanism>IO {}`. Methods that return a
`Runnable` must default to `return () -> {};`, never `null`: Replay also builds the commands, and `null` crashes it at startup.

Paths below are relative to `src/main/java/frc/tecdroid3354/`.

## 1. Ground rules

1. **Never edit, rename, move or delete anything in `subsystems/templates/`.** Copy from it. If you find a template bug,
   fix it in your copy and report it. Only change a template when the user explicitly asks for that.
2. **Read the 5 template files before generating.** They are the source of truth; this file only explains what to change.
3. **Only use the team wrappers**, `OpTalonFX` and `KrakenMotors` (section 5). Never instantiate a `TalonFX`.
4. **Never pass off template numbers as real ones** (section 7).

## 2. Pick the template

| Movement                                   | Template folder                 | Example name    | Commanded in      | Sim class             |
|--------------------------------------------|---------------------------------|-----------------|-------------------|-----------------------|
| Rotates to an angle (arm, wrist, hood)     | `templates/angularPosition/`    | `Joint`         | `Angle`           | `SingleJointedArmSim` |
| Spins at a speed (rollers, flywheel)       | `templates/angularVelocity/`    | `IntakeRollers` | `AngularVelocity` | `FlywheelSim`         |
| Moves in a line (elevator, extension)      | `templates/linearDisplacement/` | `Elevator`      | `Distance`        | `ElevatorSim`         |

Before generating, you need: **name, movement type and motor count**. Ask if one is missing and cannot be inferred. Also
use, if given: CAN IDs and bus, inversion, follower alignment, reduction, sprocket, limits, presets, current limits.
Do not block on those; use flagged placeholders.

## 3. Copy and rename

Create `subsystems/<mechanism>/` (lowerCamelCase, next to `drive/` and `vision/`, **not** inside `templates/`) with
`<Mechanism>Constants.kt`, `<Mechanism>IO.java`, `<Mechanism>IOTalonFX.kt`, `<Mechanism>IOSim.kt` and
`<Mechanism>Subsystem.kt`. Set the package to `frc.tecdroid3354.subsystems.<mechanism>`.

Rename every casing of the template name, for example `IntakeRollers` -> `ShooterWheels`:

| Casing             | Where                                            | Example                                                 |
|--------------------|--------------------------------------------------|---------------------------------------------------------|
| `PascalCase`       | Files, classes, method names                     | `ShooterWheelsIO`, `stopShooterWheels()`                |
| `camelCase`        | Input fields, variables, parameters              | `shooterWheelsActualVelocityRpm`                        |
| `UPPER_SNAKE_CASE` | Constants, here and in `ControlConstants.kt`     | `SHOOTER_WHEELS_CANBUS`, `SHOOTER_WHEELS_CONTROL_TYPE`  |
| Plain text         | `Telemetry.SUBSYSTEM_TAB`, comments, KDoc links  | `"Shooter Wheels"`                                      |

`SUBSYSTEM_TAB` must be unique, since telemetry, tunables and alerts are all keyed by it.

**Do not blindly find-and-replace.** These contain a template name but are not the template's:

- Joint: `SingleJointedArmSim`, `createSingleJointedArmSystem`.
- Elevator: `ElevatorSim`, `createElevatorSystem`.
- `RobotDimensions.ELEVATOR_MINIMUM_LENGTH` in `JointIOSim` is the *arm length* of that example. Add the new mechanism's
  own `<MECHANISM>_LENGTH` to `RobotDimensions` in `constants/RobotConstants.kt` and use that.

And these belong to the rollers example but do **not** match its full name: `enableOuttakeRollersPresetVelocity()` and
`INTAKE_ACTIVE_THRESHOLD`. Rename them, or delete them if they don't apply.

Keep generic names as they are: `REDUCTION`, `SPROCKET`, `LEAD_MOTOR_ID`, `leadMotorController`, `leadMotorReal`,
`leadMotorInputs`, `initialMotorConfiguration()`. Keep the KDoc, updated to the new mechanism.

## 4. Match the motor count

Templates have **2 motors: 1 lead + 1 follower**. All motors of a subsystem must be mechanically linked and on the same
CAN bus. If they must move independently, they are separate subsystems, not followers.

### Naming

| Motors | Names                                                                                                     |
|--------|-----------------------------------------------------------------------------------------------------------|
| 1      | `lead...` only. Remove everything about followers.                                                        |
| 2      | `lead...` + `follower...`, same as the templates.                                                         |
| 3+     | `lead...` + numbered followers: `FOLLOWER_1_MOTOR_ID`, `follower1MotorController`, `follower1MotorInputs`... |

### Every place to add or remove a follower

| File            | What changes, per follower                                                                                       |
|-----------------|------------------------------------------------------------------------------------------------------------------|
| `Constants`     | `FOLLOWER_MOTOR_ID`, `followerMotorAlignment`, `FOLLOWER_MOTOR_INPUTS_TAB`, `FOLLOWER_MOTOR_CONNECTION_ALERT_TAB`  |
| `Constants`     | `NUMBER_OF_MOTORS` = **total** motors, lead included (feeds the simulation and the moment of inertia)            |
| `IO`            | The `MotorIO.MotorIOInputs` parameter of `update<Mechanism>Inputs(...)`                                          |
| `IOTalonFX`     | `OpTalonFX` instance; `updateInputs`; `coast()`; `brake()`; full config; `follow(...)`                           |
| `IOSim`         | All of the above, plus its `TalonFXSimState`, its `Orientation`, its `inverseMotorReading`, and its rotor sim-state updates         |
| `Subsystem`     | `MotorIOInputsAutoLogged`; `update<Mechanism>Inputs` argument; `Logger.processInputs`; `Alert` and its `.set(...)`  |

With 1 motor, also remove the unused `MotorAlignmentValue` imports. With 3+, give each follower its own alignment
(`follower1MotorAlignment`...) and its own `inverseMotor1Reading`, as they may face different ways.

### `update<Mechanism>Inputs`

Every motor gets its own inputs object, refreshed **before** anything else in the method. Keep the parameter order (lead,
then followers) identical in `IO`, `IOTalonFX`, `IOSim` and `Subsystem`: all the parameters have the same type, so the
compiler will not catch a swap.

```kotlin
override fun updateClimberInputs(inputs: ClimberIO.ClimberIOInputs, leadMotorInputs: MotorIO.MotorIOInputs,
                                 follower1MotorInputs: MotorIO.MotorIOInputs, follower2MotorInputs: MotorIO.MotorIOInputs) {
    leadMotorController.updateInputs(leadMotorInputs)
    follower1MotorController.updateInputs(follower1MotorInputs)
    follower2MotorController.updateInputs(follower2MotorInputs)
    // ...then the subsystem-wise inputs, always read from the lead motor
}
```

`updateInputs` also runs stall detection and homing, so a motor missing here is unprotected as well as unlogged.

### Follower requests

In `initialMotorConfiguration()`: configure **every** motor first, then make each follower follow **the lead** (never
another follower):

```kotlin
leadMotorController.applyFullConfigAndClearFaults(ClimberConstants.PhoenixMotorConfiguration.initialMotorsConfiguration)
follower1MotorController.applyFullConfigAndClearFaults(ClimberConstants.PhoenixMotorConfiguration.initialMotorsConfiguration)
follower2MotorController.applyFullConfigAndClearFaults(ClimberConstants.PhoenixMotorConfiguration.initialMotorsConfiguration)

follower1MotorController.follow(leadMotorController.getMotorInstance(), ClimberConstants.PhoenixMotorConfiguration.follower1MotorAlignment)
follower2MotorController.follow(leadMotorController.getMotorInstance(), ClimberConstants.PhoenixMotorConfiguration.follower2MotorAlignment)
```

A follower's direction comes from its `MotorAlignmentValue` (`Aligned` / `Opposed` to the lead), not from `InvertedValue`.

After `follow(...)`, these **throw** on a follower, so call them on the lead only: every motion request, `stopMotor()`,
`startHoming()`, `stopHoming()`, `applySlot0/1/2Configs()` and `applyCurrentLimitConfigs()`. `coast()`, `brake()` and
`updateInputs()` must be called on **all** motors.

### Simulation

`IOSim` commands the same `OpTalonFX` methods as `IOTalonFX`; keep both control sections identical. Only the lead's
`motorVoltage` drives the physics. The result is written back to **every** motor's sim state, negated for `Opposed`
followers.

Simulated motors ignore `InvertedValue`, so `IOSim` sets the `Orientation` of **every** motor's sim state to `simOrientation`,
which comes from `motorDirection`. Both directions work with it: do not negate voltages or readings for the lead's direction.
Followers use the same orientation as the lead, even if `Opposed`.

## 5. Use the wrappers, not generic Phoenix 6

**`KrakenMotors`** builds the configuration, always through `createTalonFXConfiguration(...)` with named arguments:
`configureMotorOutputs`, `configureCurrentLimits`, `configureSlot0/1/2` (normally through
`TunableControlGains.updatePhoenixSlotNConfigs()`), and `configureAngularMotionMagic` or `configureLinearMotionMagic`.

**`OpTalonFX`** is the motor. Pass it targets in **subsystem units**; it clamps to the limits and applies the reduction and
sprocket. Do not convert or clamp beforehand. Always use named arguments:

| Movement           | `controlType`                                                       | Method                                   |
|--------------------|---------------------------------------------------------------------|------------------------------------------|
| Angular position   | `POSITION_DYNAMIC_TORQUE`, `POSITION_DYNAMIC_EXPO_TORQUE`            | `angularSubsystemPositionDynamicRequest` |
| Angular position   | `POSITION_VOLTAGE`, `POSITION_TORQUE`, `POSITION_EXPO_TORQUE`        | `angularSubsystemPositionRequest`        |
| Linear position    | Dynamic / non-dynamic, same as above                                | `linearSubsystemPositionDynamicRequest` / `linearSubsystemPositionRequest` |
| Angular velocity   | `VELOCITY_VOLTAGE`, `VELOCITY_TORQUE`                                | `angularSubsystemVelocityRequest`        |
| Linear velocity    | `VELOCITY_VOLTAGE`, `VELOCITY_TORQUE`                                | `linearSubsystemVelocityRequest`         |

- A control type sent through the wrong method **throws at runtime**. Changing `<MECHANISM>_CONTROL_TYPE` between dynamic
  and non-dynamic means changing the method in both `IOTalonFX` and `IOSim`.
- `POSITION_DYNAMIC_TORQUE` needs `newSubsystemMotionTargets`. `POSITION_DYNAMIC_EXPO_TORQUE` needs `expoVelocity`,
  `expoKV` and `expoKA` instead.
- Only `POSITION_VOLTAGE` and `VELOCITY_VOLTAGE` work without a Phoenix Pro license. Voltage and torque gains are not
  interchangeable.
- `getMotorInstance()` is only for `follow(...)` and `.simState`. Never use it to call `setControl`, `configurator`, etc.
- Phoenix *types* are fine where the templates use them: `CANBus`, `TalonFXConfiguration`, `InvertedValue`,
  `NeutralModeValue`, `MotorAlignmentValue`, `TalonFXSimState`.
- If the wrappers lack something you need, tell the user and propose extending them. Do not work around them.

## 6. Add the constants to `constants/ControlConstants.kt`

Values the Software Team tunes go here; values set by Design / Electrical (IDs, reduction, inertia, current limits,
stall and homing) stay in `<Mechanism>Constants.kt`. Add to each object below under a header, leaving other subsystems'
entries untouched:

```kotlin
//
// SHOOTER WHEELS ONLY
//
```

| Object                      | Angular position                        | Angular velocity                | Linear displacement                 |
|-----------------------------|-----------------------------------------|---------------------------------|-------------------------------------|
| `SubsystemsControlRequests` | `X_CONTROL_TYPE`                        | `X_CONTROL_TYPE`                | `X_CONTROL_TYPE`                    |
| `SubsystemsMovementLimits`  | `X_POSITION_LIMITS`                     | `X_VELOCITY_LIMITS`             | `X_DISPLACEMENT_LIMITS`             |
| `SubsystemsPresetTargets`   | `X_IDLE_ANGLE`, `X_HOME_ANGLE`          | `X_PRESET_RPM`                  | `X_IDLE_DISPLACEMENT`, `X_HOME_DISPLACEMENT` |
| `SubsystemsTunableValues`   | `X_MANUAL_TARGET_DEGREES`               | `X_MANUAL_RPM`                  | `X_MANUAL_TARGET_INCHES`            |
| `SubsystemsControlGains`    | `X_MOTOR_PRIMARY_GAINS`                 | `X_MOTOR_PRIMARY_GAINS`         | `X_MOTOR_PRIMARY_GAINS`             |
| `SubsystemsMotionTargets`   | `X_PRIMARY_...`, `X_SECONDARY_MOTION_TARGETS` | `X_MOTION_TARGETS`        | `X_PRIMARY_...`, `X_SECONDARY_MOTION_TARGETS` |
| `SubsystemsThresholds`      | Only if needed                          | `X_ACTIVE_THRESHOLD` (for `getIsActive()`) | Only if needed           |

- `SubsystemsControlRequests` has no headers; add one line per subsystem.
- Limits, presets, manual targets and motion targets are in **subsystem units**, never motor units.
- Presets and manual defaults must be inside the limits; anything outside is silently clamped.
- If a velocity mechanism must reverse, its lower limit must be negative. Otherwise, remove the reverse method.
- `Supplier` setters must call `.get()` inside the `Runnable`, as the templates do, so the target updates on every loop.
- Gains use named arguments (`kP = ...`) and take their tab from `<Mechanism>Constants.Telemetry.SUBSYSTEM_PRIMARY_GAINS`.
- `KrakenMotors` does not set a `GravityType`, so `kG` is a constant output (`Elevator_Static`), even for arms. It does not
  scale with the angle.
- Angular motion uses `AngularMotionTargets`, linear uses `LinearMotionTargets`: cruise velocity, time to reach it, and
  time to reach that acceleration.
- Secondary / tertiary gains are optional. If you add them, put them in slot 1 / 2 of `initialMotorsConfiguration`, use
  them in `update<Mechanism>MotorsControlGains`, check them in `periodic()`, and pass `slot = 1` / `2` in the requests.
- `DriveMultipliers` and the drive entries are not for these subsystems.

## 7. Values you were not given

Copy the template's value and mark it `// PLACEHOLDER: <what is needed>`, then list every one in your final message.
Never invent a value that looks measured, and drop comments that describe the example's origin ("From OnShape as of...").
Pay special attention to what can break hardware:

- **CAN IDs**: must be unique within their bus. Check the other `Identification` objects and `SwerveTunerConstants`.
- **Limits, inversion and follower alignment**: a wrong `Opposed` / `Aligned` makes motors fight each other.
- **Gains, current limits and stall configuration**: the template's are tuned for a different mechanism.
- **Homing**: `homingDirection` must point to the hard stop, and `homedMotorPosition` is the position *at that stop* in
  **motor** units, e.g. `Mechanical.REDUCTION.unapply(20.0.degrees)`.

## 8. If you find a template issue

There are no known issues in the templates. If you find one while generating, fix it in the generated copy only, and report
it in your final message: file, line, what goes wrong and the suggested fix. Do not touch the template until the user asks
for it, and do not list the issue here.

## 9. Wiring

By default, deliver the 5 files plus the constants. Wire the subsystem into the robot only if asked to; otherwise, offer it.
When wiring:

- `core/RobotContainer.kt`: declare the `lateinit var`, then initialize it in **all three** modes: `REAL`
  (`<Mechanism>IOTalonFX()`), `SIM` (`<Mechanism>IOSim()`) and `REPLAY` (`object : <Mechanism>IO {}`). Pass it to
  `Superstructure`.
- `systems/Superstructure.kt`: add the constructor parameter and a commands section. Add it to `clearAllStallStates()`
  and, for position subsystems, to `startAllHomingSequences()` / `stopAllHomingSequences()`. The robot calls the latter when it
  is disabled, so `stop<Mechanism>HomingSequence()` must keep using `InstantCommandIgnoreDisabled`.
- Button bindings go through `Superstructure`, never directly to the subsystem.

## 10. Before you finish

1. Compile. This also generates `<Mechanism>IOInputsAutoLogged`, which shows as unresolved until the first build:
   ```powershell
   $env:JAVA_HOME = "C:\Users\Public\wpilib\2026\jdk"; .\gradlew.bat compileJava
   ```
2. Search the new folder for leftovers of the template name (section 3 lists the valid ones), of `templates` in packages
   or imports, and, for 1 motor, of `follower`.
3. Count: the number of motors must equal `NUMBER_OF_MOTORS`, the `updateInputs` calls and the `processInputs` motor
   calls. `follow(...)` calls must be one less.
4. For angular velocity subsystems, check the velocity filter (`AGENTS.md`, section 3E): `Filtering.VELOCITY_TIME_CONSTANT`
   exists, and both `IOTalonFX` and `IOSim` create one `velocityFilter` and call `calculate(...)` exactly once, in
   `update<Mechanism>Inputs`, to set `<mechanism>ActualVelocityRpm`. Motor inputs must stay unfiltered.
5. Run `git status` and confirm you changed nothing in `subsystems/templates/`.
6. Report the files created, the constants added, all placeholders, and any template bug found. A successful build does not
   mean the mechanism is tuned or safe to enable; do not claim so.
