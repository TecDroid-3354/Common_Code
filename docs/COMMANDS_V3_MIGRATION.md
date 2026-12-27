# Commands v3 Migration (DRAFT)

**Plan:** start with WPILib `2027.0.0-alpha-8` in simulation, to adapt to Commands v3 and OpModes, then move to the beta.
Based on alpha 8 (October 30, 2026), `2027.1-1.0-beta` (December 19, 2026) and their documentation, as of December 26, 2026.
APIs may still change before kickoff.

The Kotlin helpers, subsystem and Superstructure patterns below were compiled against hand-written stubs of the beta's
method signatures. They have **not** been compiled against the real library, simulated, or run on a robot.

## 1. Before starting

**2027 code does not run on a roboRIO**, only on Systemcore. Without one you can still compile and simulate. Keep `main`
on 2026 and migrate in a separate branch.

**Commands v2 and v3 cannot be installed together**, so commands must be migrated all at once. Any library that depends on
v2 blocks the switch.

### 1.1 Which libraries work

| Library        | Alpha 8                     | Beta 1                | With Commands v3                                                         | Used here for                    |
|----------------|-----------------------------|-----------------------|--------------------------------------------------------------------------|----------------------------------|
| Phoenix 6      | Yes (`26.70.0-alpha-2`)     | Yes (`27.0.0-beta-1`) | Yes, it does not use commands                                            | Everything                       |
| AdvantageKit   | Yes (`27.0.0-alpha-7`)      | Yes (`27.0.0-beta-1`) | Yes, it does not use commands                                            | Logging, IO layers               |
| ChoreoLib      | Yes (`2027.0.0-alpha-3`)    | **No**                | Only reading trajectories. Its v3 commands are finished, but not published | Only the trajectory files        |
| PathPlannerLib | Yes (`2027.0.0-alpha-4.1`)  | **No**                | **No.** Open pull request                                                | Autos, `Drive`, warmup commands  |
| PhotonLib      | Development version only    | **No**                | Not checked                                                              | `VisionIOPhotonVision`, simulation |
| maple-sim      | **No.** Open pull request   | **No**                | Not checked                                                              | Drive simulation                 |

### 1.2 Alpha 8 first, then the beta

The alpha is a good place to learn: Commands v3 is almost the same as in the beta, OpModes already exist, and more libraries work.
But it has limits:

- **It does not solve PathPlanner.** Its alpha version needs Commands v2, so it cannot be used together with v3.
- **It does not solve maple-sim.** The drive needs another simulation, such as the `ModuleIOSim` of AdvantageKit's template.
- **Only for simulation.** CTRE no longer supports its alpha versions, and each WPILib version needs its own Systemcore image
  and Driver Station.
- **It is temporary.** Libraries for the alpha do not work in the beta: the project must be imported again, and all of them
  replaced.

If we only want to test OpModes and the subsystem templates, the beta already has everything needed (Phoenix 6 and AdvantageKit).
**What the alpha adds is following Choreo trajectories and, with its development version, PhotonVision.**

**Move to the beta when** ChoreoLib is available for it, or when the kickoff version is released, whichever happens first. Do not
start the season's robot on the alpha.

### 1.3 Differences between alpha 8 and the beta

This document and [`OPMODES_STRUCTURE.md`](OPMODES_STRUCTURE.md) use the names of the beta. In the alpha:

| Beta                                                           | Alpha 8                                                                    |
|----------------------------------------------------------------|----------------------------------------------------------------------------|
| `disabledStart()`, `disabledEnd()`, `simulationStart()`        | `disabledInit()`, `disabledExit()`, `simulationInit()`                     |
| `autonomousStart()`, `teleopStart()`... (without OpModes)      | `autonomousInit()`, `teleopInit()`...                                      |
| `enabledPeriodic()` and OpMode listeners in `Robot`            | Do not exist                                                               |
| `mechanism.idleUntil(condition)`                               | `mechanism.idle().until(condition).withAutomaticName()`                    |
| Field origin at the center, +X toward the blue alliance        | Different. **Do not copy field positions to the beta without checking them** |
| `Logger.getTimestampNanos()`                                   | `Logger.getTimestamp()`                                                    |
| `LoggedNetworkNumber` removed. Use WPILib's `TunableDouble`    | Still available, so `LoggedTunableNumber` can wait                         |
| `LoggedDashboardChooser` removed. Use WPILib's `Selectable`    | Already renamed to `LoggedNetworkChooser`                                  |

The rest of the Commands v3 and OpMode methods used in both documents have the same names. The OpMode methods (`start()`,
`end()`, `close()`) do not change either.

### 1.4 Decision needed: PathPlanner or Choreo

Our autos already follow Choreo trajectories, so ChoreoLib is the most direct
replacement if PathPlanner has no v3 version by kickoff. Until its v3 commands are published, we can load a trajectory with
`Choreo.loadTrajectory(...)` and follow it with our own command. The alternative is migrating to 2027 while staying on
Commands v2, which is still supported, and moving to v3 later.

## 2. What changes

| Today (v2)                                            | Commands v3                                                              |
|-------------------------------------------------------|--------------------------------------------------------------------------|
| `edu.wpi.first.wpilibj2.command`                      | `org.wpilib.command3`                                                    |
| `class X : SubsystemBase()`                           | `class X : Mechanism` (an interface)                                     |
| `override fun periodic()`                             | Does not exist. Register it with `Scheduler.getDefault().addPeriodic()`  |
| `CommandScheduler.getInstance()`                      | `Scheduler.getDefault()`                                                 |
| `InstantCommand`                                      | `run { ... }` that never yields                                          |
| `RunCommand`                                          | `runRepeatedly { ... }`                                                  |
| `SequentialCommandGroup(a, b)`                        | `coroutine.await(a)`, `coroutine.await(b)`, or `Command.sequence(a, b)`  |
| `ParallelCommandGroup(a, b)`                          | `coroutine.awaitAll(a, b)`, or `Command.parallel(a, b)`                  |
| `WaitUntilCommand(condition)` / `WaitUntilCommand(t)` | `coroutine.waitUntil(condition)` / `coroutine.wait(time)`                |
| `.withName("X")`, optional                            | `.named("X")`, **required**: without it there is no `Command`            |
| `.finallyDo { }`                                      | `.whenExited { }` (always) or `.whenCanceled { }`                        |
| `.ignoringDisable(true)`                              | Does not exist. See 4.1                                                  |
| `removeDefaultCommand()`                              | Not needed. See 4.2                                                      |
| `CommandPS5Controller`                                | `CommandDualSenseController`. Same names, except `povUp()` -> `dpadUp()`... |

**What does not change:** the IO layers do not use commands. `<Mechanism>IO.java`, `IOTalonFX` and `IOSim` can keep
returning `Runnable`, so only `<Mechanism>Subsystem.kt` and the files above it need a commands migration.

## 3. How our code would look

### 3.1 `CommandFactoryExtensions.kt`

Keeping our helper names means most call sites only gain a name. All of them now return `Command`.

```kotlin
private fun buildCommand(requirements: Array<out Mechanism>, body: (Coroutine) -> Unit) =
    if (requirements.isEmpty()) Command.noRequirements(body)
    else Command.requiring(requirements.toSet()).executing(body)

/** Runs once and finishes. */
fun Runnable.InstantCommand(name: String, vararg requirements: Mechanism): Command =
    buildCommand(requirements) { this.run() }.named(name)

/** Runs once and finishes, even if disabled. It has no requirements, so it does not interrupt other commands. */
fun Runnable.InstantCommandIgnoreDisabled(name: String): Command =
    Command.noRequirements { this.run() }.named(name)

/** Runs on every loop until interrupted. */
fun Runnable.RunCommand(name: String, vararg requirements: Mechanism): Command =
    buildCommand(requirements) { coroutine ->
        while (true) {
            this.run()
            coroutine.yield() // NEVER omit this inside a loop. See 4.3
        }
    }.named(name)

fun Runnable.InstantCommandAfterCondition(name: String, condition: () -> Boolean, vararg requirements: Mechanism): Command =
    buildCommand(requirements) { coroutine ->
        coroutine.waitUntil(condition)
        this.run()
    }.named(name)

fun Runnable.InstantCommandAfterTime(name: String, time: Time, vararg requirements: Mechanism): Command =
    buildCommand(requirements) { coroutine ->
        coroutine.wait(time)
        this.run()
    }.named(name)
```

### 3.2 Subsystems

```kotlin
class JointSubsystem(private val io: JointIO) : Mechanism {
    init {
        io.initialMotorConfiguration()
        Scheduler.getDefault().addPeriodic(::periodic)
    }

    private fun periodic() { /* Same content as today */ }

    // Same behavior as today: sends the target once and finishes immediately
    fun setJointHomePosition(): Command =
        io.setJointPosition(SubsystemsPresetTargets.JOINT_HOME_ANGLE).InstantCommand("Joint Home", this)

    fun setJointTargetPosition(jointPosition: Supplier<Angle>): Command =
        Runnable { io.setJointPosition(jointPosition.get()).run() }.RunCommand("Joint Follow Target", this)

    // New: finishes when the joint arrives, so that sequences can wait for it
    fun moveJointTo(target: Angle): Command = run { coroutine ->
        io.setJointPosition(target).run()
        coroutine.waitUntil { isAt(target) }
    }.named("Joint Move To ${target.degrees} deg")
}
```

- The order inside the loop stays the same as in v2: `periodic()`, then triggers, then commands. AdvantageKit's v3
  templates also use `addPeriodic`. WPILib's guide suggests calling the method from `robotPeriodic()`, which also works.
- `isAt(target)` needs a tolerance, which would go in `SubsystemsThresholds`.
- The default command is initially `idle()`, which does nothing, so motors keep their last target as they do today.

### 3.3 Superstructure

`homeArm()`, `idleArm()` and `setArmManualControl()` are sequences of `InstantCommand`s. Those finish immediately, so today
the elevator and the joint receive their targets practically **at the same time** (the KDoc already warns about the missing
safety delay). In v3 the wait is one line:

```kotlin
fun homeArm(): Command = Command.requiring(elevator, joint).executing { coroutine ->
    coroutine.await(elevator.moveElevatorTo(SubsystemsPresetTargets.ELEVATOR_HOME_DISPLACEMENT))
    coroutine.await(joint.moveJointTo(SubsystemsPresetTargets.JOINT_HOME_ANGLE))
}.named("Home Arm")

fun clearAllStallStates(): Command = Command.parallel(
    intakeRollers.clearIntakeRollersStallState(),
    elevator.clearElevatorStallState(),
    joint.clearJointStallState(),
).named("Clear All Stall States")
```

- `Command.requiring(...)` reserves both subsystems for the whole sequence, as v2 groups do. `Command.noRequirements`
  reserves each one only while its own command runs. **Prefer `requiring` when the order is a matter of safety.**
- If the mechanism never arrives, `waitUntil` waits forever. `waitUntil(condition, timeout)` continues after the timeout,
  so check whether it arrived before starting the next movement.
- If a child command cannot start because a higher priority command owns its subsystem, the whole sequence is canceled.

### 3.4 `Drive` and `DriveCommands.java`

`joystickDriveAtAngle` becomes one function. What was in `beforeStarting` goes before the loop:

```java
return drive.run(coroutine -> {
    headingController.reset();
    while (true) {
        // ...same calculations as today...
        drive.runVelocity(speeds);
        coroutine.yield();
    }
}).withPriority(priority).named("Joystick Drive At Angle");
```

The default command needs `Command.LOWEST_PRIORITY`; the targeting command keeps the default priority. The timed steps in
`feedforwardCharacterization` and `wheelRadiusCharacterization` become `coroutine.wait(...)`. SysId has a v3 `SysIdRoutine`.

### 3.5 `Robot.kt` and `RobotContainer.kt`

This is the minimum change, keeping one teleop. To use the new OpModes instead, see [`OPMODES_STRUCTURE.md`](OPMODES_STRUCTURE.md).

- `Scheduler.getDefault().run()` stays in `robotPeriodic()`.
- `autonomousInit()` becomes `autonomousStart()`, `teleopInit()` becomes `teleopStart()`, and so on.
- `robotInit()` was removed: its content goes in the constructor (`init`).
- The autonomous command no longer has to be canceled in teleop: v3 cancels it when autonomous ends.
- AdvantageKit beta 1 removes `LoggedDashboardChooser` and `LoggedNetworkNumber` (used by `LoggedTunableNumber`), replaced by
  WPILib's Tunables API: `Selectable` and `TunableDouble`.
- `Test` mode is now `Utility`.

## 4. Behavior differences that will not show up as compile errors

### 4.1 Running while disabled

It is now decided **per subsystem** (`controllableDuringDisabled()`, `false` by default), not per command. While disabled,
any command that requires a subsystem is rejected or canceled.

| Commands                       | Proposal                                                                                                 |
|--------------------------------|----------------------------------------------------------------------------------------------------------|
| `coast`, `brake`, `clearStall` | No requirements (`InstantCommandIgnoreDisabled`). They work disabled                                     |
| `stop`                         | Require the subsystem, so it interrupts the active command. To also clear the target while disabled, call the IO's stop `Runnable` from `disabledStart()` |
| `resetOdometryHeading`, `resetOdometryPose` | They have no requirements, so they **will start working while disabled**, unlike today      |

### 4.2 Scopes, and Kotlin's lazy `object`s

Triggers, default commands and `addPeriodic` callbacks last as long as the scope where they were created. The scope is
global only while the `Robot` constructor runs. Created later, they may silently disappear when the mode changes.

`RobotContainer` is a Kotlin `object`, so it is not created until first used, which today happens in `robotInit()`. **It
must be referenced inside `Robot`'s `init` block**, or button bindings and `periodic()` could stop working after a mode change.

Scopes also help: a default command set in `teleopStart()` is removed when teleop ends, so `removeDriveDefaultCommand()`
is no longer needed.

### 4.3 Loops without `yield()`

A loop without `coroutine.yield()` (or `wait`, `waitUntil`, `await`, `park`) freezes the whole robot program. WPILib detects
this with a **Java** compiler plugin, so do not expect it to protect our Kotlin code. Prefer `runRepeatedly` / `RunCommand`,
and check every `while` in code review.

### 4.4 Other 2027 changes

- **Beta only:** the field origin is now at the **center of the field, with +X toward the blue alliance**. This affects `FieldConstants`,
  boundaries, vision, trajectories and any alliance flipping.
- `Rotation2d` getters return a wrapped angle.
- `RobotController.getFPGATime()` is now `getMonotonicTime()` and returns nanoseconds instead of microseconds.
  Check every use: `VisionIOLimelight` (connection check and pose timestamps) and `PhoenixOdometryThread` (odometry
  timestamps). A leftover microsecond conversion would compile but give wrong times.
- Mutable units were removed. The logged inputs already use `double`, but the IO implementations still have `MutAngle` and
  `MutDistance` fields, as do `DriveCommands` and `SysIdRoutines`.
- Java 25 is required, which needs Kotlin 2.3.0 or newer (the project uses 2.1.0), and Gradle moves to version 9.
  Whether `kapt` still generates AdvantageKit's `AutoLogged` classes with that setup must be tested first.

## 5. Suggested order

### Stage 1: alpha 8, in simulation

1. **Test the build.** In a new project, import WPILib alpha 8 with Kotlin 2.3+, AdvantageKit and Phoenix 6, plus one
   `@AutoLog` class. If this fails, nothing else matters yet.
2. **Migrate one template**, `IntakeRollers`, with the new `CommandFactoryExtensions.kt`.
3. **Add the OpModes** "Match", "Testing" and "Do Nothing", and do the tests in section 8 of
   [`OPMODES_STRUCTURE.md`](OPMODES_STRUCTURE.md), especially the duplicated bindings.
4. **Import this project** in a `2027` branch with WPILib's importer, which updates most package names. Remove PathPlanner and
   maple-sim, and use a simple drive simulation.
5. **Migrate the rest:** Elevator and Joint, `Drive` and `DriveCommands`, `Vision`, `Superstructure`, `Robot` and
   `RobotContainer`, then the SysId utilities.
6. **Follow one Choreo trajectory** in simulation, and decide about PathPlanner (section 1.4).
7. **Review section 4**: disable and enable, change modes, and confirm that bindings, `periodic()` and default commands still
   work.

### Stage 2: beta

8. **Import the project again** with the beta, and replace every library with its beta version.
9. **Apply the differences** in section 1.3. Check every field position, and replace `LoggedNetworkNumber`.
10. **Repeat the tests** of stage 1, and only then try it on a Systemcore.
11. **Update `.claude/CLAUDE.md` and `.claude/AGENTS.md`**, so new subsystems are generated for v3.

## Sources

- WPILib: [Migrating from Commands v2](https://docs.wpilib.org/en/latest/docs/software/commandbased/commands-v3/migration-guide.html),
  [Scopes](https://docs.wpilib.org/en/latest/docs/software/commandbased/commands-v3/scopes.html),
  [Mechanisms](https://docs.wpilib.org/en/latest/docs/software/commandbased/commands-v3/mechanisms.html),
  [Troubleshooting](https://docs.wpilib.org/en/latest/docs/software/commandbased/commands-v3/troubleshooting.html),
  [New for 2027](https://docs.wpilib.org/en/latest/docs/yearly-overview/yearly-changelog.html)
- [WPILib 2027 alpha 8 release notes](https://github.com/wpilibsuite/allwpilib/releases/tag/v2027.0.0-alpha-8)
- [WPILib 2027 beta 1 release notes](https://github.com/wpilibsuite/allwpilib/releases/tag/v2027.1-1.0-beta) and its
  [Commands v3 source](https://github.com/wpilibsuite/allwpilib/tree/v2027.1-1.0-beta/commandsv3)
- [Vendor library compatibility](https://github.com/wpilibsuite/SystemcoreTesting)
- [AdvantageKit: What's new in 2027](https://docs.advantagekit.org/whats-new)
- [PathPlanner Commands v3 pull request](https://github.com/mjansen4857/pathplanner/pull/1183),
  [Choreo Commands v3 pull request](https://github.com/SleipnirGroup/Choreo/pull/1548),
  [maple-sim 2027 pull request](https://github.com/Shenzhen-Robotics-Alliance/maple-sim/pull/163)
- [Kotlin 2.3.0: support for Java 25](https://kotlinlang.org/docs/whatsnew23.html)
