# OpModes Structure (DRAFT)

How to organize our OpModes in 2027. It complements [`COMMANDS_V3_MIGRATION.md`](COMMANDS_V3_MIGRATION.md), and uses the
names of WPILib `2027.1-1.0-beta` and AdvantageKit `27.0.0-beta-1`, as of December 26, 2026.

**We will try it first in alpha 8**, where OpModes work the same way, but `disabledStart()` and `disabledEnd()` in `Robot` are called
`disabledInit()` and `disabledExit()`. See section 1.3 of the migration document.

The behavior described here was read from the source code of both. Our example code was compiled against hand-written stubs of
their method signatures, but **not** against the real libraries, simulated, or run on a robot.

## 1. What an OpMode is

A class that the Driver Station shows in a list. It replaces `autonomousInit()`, `teleopInit()` and the auto chooser: instead of
one teleop with everything inside, we can have several and choose one. In a match, the drivers choose one autonomous and one
teleop beforehand, and the Driver Station changes between them.

| When                              | What runs                                                    |
|-----------------------------------|--------------------------------------------------------------|
| It is selected                    | The constructor, normally with the robot disabled            |
| While disabled                    | `disabledPeriodic()`                                         |
| The robot is enabled              | `start()` once, then `periodic()` on every loop              |
| The robot is disabled             | `end()`, then `close()`. **The object is discarded**         |
| Next loop, still selected         | **The constructor again**, with a new object                 |

The last two rows decide this whole structure: **an OpMode is created many times, but the robot only once.**

## 2. Proposed structure

```text
core/
  Robot.kt                    Logger, scheduler, what happens on every disable
  RobotContainer.kt           Creates the subsystems and Superstructure, ONCE
  opmodes/
    teleop/
      BaseTeleop.kt           Drive default command and safety buttons. Not selectable
      MatchTeleop.kt          "Match": preset positions
      TestingTeleop.kt        "Testing": everything to manual control (@Utility)
    autonomous/
      BaseAutonomous.kt       Schedules and cancels the routine. Not selectable
      DoNothingAuto.kt        "Do Nothing"
      ...                     One file for each auto
systems/
  Superstructure.kt           Robot actions, same as today
```

**Why inside `core/`:** the OpModes are found automatically only in the package of `Robot` and the ones below it. To have them
in `frc.tecdroid3354.opmodes` instead, `Robot` must also call `addAnnotatedOpModeClasses(...)` and `publishOpModes()`.

### One change to the original idea: subsystems are not created in the common OpMode

If `BaseTeleop` created the subsystems, each disable would create all of them again: duplicated `TalonFX` objects with the same
IDs, motors configured again, and homing, stall states and odometry lost. Autonomous would not have them either.

They stay in `RobotContainer`, which is created once, and every OpMode uses them through `Superstructure`. **`BaseTeleop`
prepares the subsystems for teleop, but does not create them.**

## 3. Teleop

### 3.1 `BaseTeleop`

```kotlin
/** Everything that all teleops share. It has no annotation, so it does not appear in the Driver Station. */
abstract class BaseTeleop : PeriodicOpMode() {
    protected val superstructure: Superstructure = RobotContainer.superstructure
    protected val controller: CommandDualSenseController = RobotContainer.driverController

    private var isOpen: Boolean = true

    init {
        // Only lasts while this OpMode is selected, so autonomous never has it
        superstructure.setDriveDefaultCommand()

        bind(controller.options()).onTrue(superstructure.resetOdometryHeading(Optional.empty()))

        // Motor safety must be available in every teleop
        bind(controller.dpadLeft()).onTrue(superstructure.clearAllStallStates())
        bind(controller.dpadUp()).onTrue(superstructure.startAllHomingSequences())
        bind(controller.dpadDown()).onTrue(superstructure.stopAllHomingSequences())
    }

    /** ALWAYS use it to bind buttons in an OpMode. Without it, old bindings stay active after a disable. See 5.1 */
    protected fun bind(trigger: Trigger): Trigger = trigger.and { isOpen }

    override fun start() {
        // Prevents the chassis from rotating to 0deg after the autonomous period
        superstructure.prepareDriveForTeleop()
    }

    override fun close() {
        isOpen = false
    }
}
```

`prepareDriveForTeleop()` is new. It contains the `DriveCommands.overrideLastJoystickAngle(drive.rotation)` that is in
`robotTeleopInitConfig()` today, so OpModes do not need access to `Drive`.

### 3.2 `MatchTeleop`

```kotlin
@Teleop(name = "Match", group = "Competition", description = "Preset positions")
class MatchTeleop : BaseTeleop() {
    init {
        // When released, the default command takes control back by itself
        bind(controller.L2()).whileTrue(superstructure.setDriveTargetingCommand {
            if (IS_RED_ALLIANCE.asBoolean) TargetTranslations.RED_HUB else TargetTranslations.BLUE_HUB
        })

        bind(controller.square()).onTrue(superstructure.idleArm())
        bind(controller.cross()).onTrue(superstructure.homeArm())

        bind(controller.R1())
            .onTrue(superstructure.enableIntakeRollersPreset())
            .onFalse(superstructure.stopIntakeRollers())
        bind(controller.L1())
            .onTrue(superstructure.enableOuttakeRollersPreset())
            .onFalse(superstructure.stopIntakeRollers())
    }
}
```

### 3.3 `TestingTeleop`

```kotlin
@Utility(name = "Testing", description = "Everything to manual control")
class TestingTeleop : BaseTeleop() {
    init {
        // One button for each mechanism, to test them separately
        bind(controller.triangle()).onTrue(superstructure.setElevatorManualControl())
        bind(controller.square()).onTrue(superstructure.setJointManualControl())
        bind(controller.cross()).onTrue(superstructure.homeArm())

        bind(controller.R1())
            .onTrue(superstructure.enableIntakeRollersManualControl())
            .onFalse(superstructure.stopIntakeRollers())
    }
}
```

It is `@Utility` instead of `@Teleop` so that it does not appear in the same list as "Match", where it could be selected by mistake
in a real match. Only the annotation is different: it extends `BaseTeleop` and works with the controller like any other teleop.

The manual targets come from the dashboard, so this OpMode needs `TUNING_MODE = true`. With `false`, it uses the default values
of `ControlConstants.kt`.

All these actions already exist in `Superstructure`. The buttons are only a proposal.

### Rules for a new teleop

1. Extend `BaseTeleop` and add `@Teleop` with a unique `name`, or `@Utility` if it must not be used in matches. The class must be public, not abstract, and its constructor must
   have no parameters. (It can also receive the `Robot`, but we do not need it.)
2. Write the bindings in `init`, always with `bind(...)`.
3. Call only `Superstructure`, never a subsystem.
4. Do not repeat a button that is already in `BaseTeleop`: both commands would run.

## 4. Autonomous

```kotlin
/** Schedules the routine when enabled, and makes sure it does not continue afterwards. */
abstract class BaseAutonomous(private val routine: Command) : PeriodicOpMode() {
    override fun start() {
        Scheduler.getDefault().schedule(routine)
    }

    // Otherwise, a routine waiting between two movements could continue when the robot is enabled again
    override fun end() {
        Scheduler.getDefault().cancel(routine)
    }
}

@Autonomous(name = "Do Nothing", group = "Safe")
class DoNothingAuto : BaseAutonomous(Command.noRequirements { }.named("Do Nothing"))
```

A real auto passes a `Superstructure` command, or one built by the trajectory library, to `BaseAutonomous`. **That part cannot be
written until we choose between PathPlanner and Choreo** (section 1.4 of the migration document).

- This replaces the "Auto Choices" chooser, since the list is now in the Driver Station.
- Load the trajectories once, in `RobotContainer`, not in the constructor of the OpMode. After autonomous ends, the robot is
  disabled for a moment and the OpMode may be created again, in the middle of the match.
- If one file for each auto becomes too many, they can be registered in a loop with `Robot.addOpMode(...)` and
  `publishOpModes()`.

## 5. Problems to know before writing code

### 5.1 Bindings are duplicated after each disable

Commands v3 promises to delete the bindings of an OpMode when it ends, but it only checks **which** OpMode is selected. After
disabling and enabling "Match", it is still "Match", so the bindings of the old object remain and the new object adds its own.
After five disables, each button would have six. This is a [known WPILib problem](https://github.com/wpilibsuite/allwpilib/issues/9558),
still open in both alpha 8 and beta 1.

`bind(...)` solves it for us: when the OpMode closes, its old bindings stop responding. They still use a little memory until
another OpMode is selected. The default command is also added again, but the scheduler only uses the last one.

If WPILib fixes it, `bind(...)` can simply return the same trigger, without changing any OpMode.

For the same reason, never call `Scheduler.getDefault().addPeriodic(...)` inside an OpMode: that cannot be fixed with `bind`.

### 5.2 `onFalse` also runs at the beginning

A trigger that starts as `false` counts as "just released", so `onFalse` runs once when the OpMode is created. While disabled,
commands that require a subsystem are rejected, but if the OpMode is created with the robot already enabled, they do run.

**Use `onFalse` only to stop things**, never to move them. That is why `homeArm()` has its own button here, instead of running
when Square is released as it does today.

### 5.3 A lost connection restarts the OpMode

If the Driver Station disconnects, even briefly, the OpMode closes and is created again when it returns. In autonomous, **the
routine starts again from the beginning**, with the robot already in another position. With today's code, `autonomousInit()` also
runs again after a disable, so it is not a completely new problem, but each auto must be tested this way.

### 5.4 AdvantageKit

- `Robot` must extend `LoggedOpModeRobot`, instead of WPILib's `OpModeRobot`.
- `PeriodicOpMode.addPeriodic(...)` is ignored, with a warning.
- Replay recognizes an OpMode by its mode and `name`. **Renaming it prevents old logs from being replayed.**

## 6. Changes to the current files

| Today                                                   | With OpModes                                                          |
|---------------------------------------------------------|-----------------------------------------------------------------------|
| `object Robot : LoggedRobot()`                          | `object Robot : LoggedOpModeRobot()`                                  |
| `RobotContainer` referenced in `robotInit()`            | In `Robot`'s `init`, after starting the logger                        |
| `autonomousInit()`                                      | `BaseAutonomous.start()`                                              |
| `teleopInit()`, `robotTeleopInitConfig()`               | `BaseTeleop`                                                          |
| `robotAutonomousInitConfig()`                           | Deleted: autonomous never has the drive default command               |
| `testInit()`                                            | Deleted: the `@Utility` OpModes replace test mode                     |
| `robotEnabledConfig()`                                  | Called from `Robot.disabledEnd()`                                     |
| `disabledInit()`: cancel homing, reset the simulation   | `Robot.disabledStart()`. It applies to every OpMode, so it stays there |
| `configureBindings()`                                   | The teleop OpModes. The simulation trigger of the towers stays        |
| `autoChooser`, `configureAutonomousCommands()`          | `opmodes/autonomous/`                                                 |
| `private` `superstructure` and `driverController`       | Public, so the OpModes can use them                                   |

```kotlin
object Robot : LoggedOpModeRobot() {
    init {
        initLogging()
        RobotContainer // Must be created here, so its triggers and periodic() last for the whole program
    }

    override fun robotPeriodic() {
        Scheduler.getDefault().run()
        RobotContainer.robotVisualizer.updateRobotVisualization()
    }

    override fun disabledStart() {
        RobotContainer.robotDisabledConfig()
        RobotContainer.resetSimulation()
    }

    override fun disabledEnd() {
        RobotContainer.robotEnabledConfig()
    }
}
```

## 7. Decisions needed

1. **What does each button do** in "Match" and "Testing"?
2. **PathPlanner or Choreo**, for the autos.

## 8. How to test it

In simulation, before migrating the rest of the bindings:

1. The Driver Station shows "Match" as teleop, "Testing" as utility and "Do Nothing" as autonomous, but neither base class.
2. Bind a button to a command that prints a message. Disable and enable three times: it must print **once** for each press.
3. Change from "Match" to "Testing": the buttons of "Match" must stop working.
4. Run an autonomous and then a teleop: the joysticks must do nothing in the first and drive in the second.
5. Hold a button while disabling, then enable again: nothing should move by itself.
6. Disconnect the Driver Station for a moment during an autonomous, and check what the robot does.

## Sources

- WPILib: [OpMode Framework](https://docs.wpilib.org/en/latest/docs/software/basic-programming/opmodes.html),
  [Scopes](https://docs.wpilib.org/en/latest/docs/software/commandbased/commands-v3/scopes.html),
  [OpModes design](https://github.com/wpilibsuite/allwpilib/blob/v2027.1-1.0-beta/design-docs/opmodes.md)
- WPILib source: [`OpModeRobot`](https://github.com/wpilibsuite/allwpilib/blob/v2027.1-1.0-beta/wpilibj/src/main/java/org/wpilib/framework/OpModeRobot.java),
  [`BindingScope`, `Scheduler` and `Trigger`](https://github.com/wpilibsuite/allwpilib/tree/v2027.1-1.0-beta/commandsv3/src/main/java/org/wpilib/command3)
- WPILib problems: [bindings after a disable](https://github.com/wpilibsuite/allwpilib/issues/9558),
  [lost connection](https://github.com/wpilibsuite/allwpilib/issues/9907)
- AdvantageKit: [Robot base classes](https://github.com/Mechanical-Advantage/AdvantageKit/blob/v27.0.0-beta-1/docs/docs/features/robot-base-classes.md),
  [`LoggedOpModeRobot`](https://github.com/Mechanical-Advantage/AdvantageKit/blob/v27.0.0-beta-1/akit/src/main/java/org/littletonrobotics/junction/LoggedOpModeRobot.java)
