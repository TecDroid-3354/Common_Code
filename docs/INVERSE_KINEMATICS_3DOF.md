# Inverse Kinematics of a 3DOF Arm

How to calculate what a **pivot**, an **elevator** and a **wrist** must do to take a game piece to a point near an AprilTag. The pivot is
fixed to the robot, the elevator is attached to the pivot, and the wrist is at the end of the elevator.

| File                                                                                       | What it does                                         |
|--------------------------------------------------------------------------------------------|------------------------------------------------------|
| [`ArmSystem.kt`](../src/main/java/frc/tecdroid3354/systems/ArmSystem.kt)                    | Everything: targets, math, safety and order          |
| [`ArmVisualizer.kt`](../src/main/java/frc/tecdroid3354/visualization/ArmVisualizer.kt)      | Only the example in simulation. The arm does not need it |

The constants are in `ArmSystemConstants`, inside `RobotConstants.kt`. **The system is not connected to the example robot**, which has no
wrist, and was never tested with a real mechanism or camera.

## 1. How it works

1. **At startup**, it saves the position of each `ArmTarget`. Those on the field are calculated twice: for a robot at the `IDEAL_DISTANCE` from
   the tag, and at the `FAR_DISTANCE`.
2. **When the driver presses a button**, the arm goes to the ideal position, always the same one.
3. **If the robot is farther**, for example because a game piece is in the way, vision corrects the position continuously, but never outside
   the two saved ones.

### The targets

| Target          | Type     | What it is                                                                                     |
|-----------------|----------|------------------------------------------------------------------------------------------------|
| `HOME`          | Fixed    | The known position of the hard stops                                                           |
| `STOW`          | Fixed    | Waiting to go anywhere, with the elevator at 10 in so that the pivot can move          |
| `INTAKE`        | Fixed    | To take a game piece                                                                           |
| `L1` to `L4`    | On the field | Depends on where the robot is, so it uses all the math below                               |

**Idle is not a target**: `setIdle()` stops the arm wherever it is. The fixed targets do not need the chassis or vision, so they work anywhere.

### Targets on the field

```mermaid
flowchart TD
    A{"Lateral and heading<br/>errors in tolerance?"} -- No --> HOLD["Hold the position"]
    A -- Yes --> B{"Distance error<br/>in tolerance?"}
    B -- Yes --> SAVED["Use the ideal position"]
    B -- No --> C{"Robot slower<br/>than 0.3 m/s?"}
    C -- Yes --> D{"Is the position from vision<br/>between the two saved ones?"}
    D -- Yes --> VISION["Move towards it,<br/>at 0.3 m/s or less"]
    D -- No --> LAST["Ignore the reading: keep the<br/>last correction, or hold"]
    C -- No --> E{"Did the arm already start<br/>to move, or is it extended?"}
    E -- Yes --> SAVED
    E -- No --> HOLD
```

- **Two safeguards against bad readings of vision**:
  1. `isBetweenSavedPositions()` ignores a reading if any mechanism would leave the range between the ideal and the far position. This also
     happens when there is no tag.
  2. `moveCorrectedDistance()` does not let the correction change faster than `MAXIMUM_VISION_SPEED`, because the robot cannot move faster
     than that while vision is used. A bad reading *inside* the range changes the distance 6 mm at most, instead of up to 20 cm.
- **To return to the ideal position**, the error must be less than half of the tolerance. Otherwise, with an error close to the limit, the arm
  would change back and forth.
- **If the robot speeds up after a correction**, the arm goes to the ideal position, since that is where the robot is going. If it held, the robot
  would push it against the field.
- **The arm cannot correct lateral and heading errors**, since it only moves in one plane. The chassis must do it.
- If a saved position is outside the limits, an alert appears at startup and the arm does not go there.

## 2. The math

Everything is a vector in a vertical plane. **X** points out of the tag, towards the robot, and **Y** points up.

<img src="images/arm_inverse_kinematics_math.webp" alt="Original drawing with every vector of the arm" width="600">

The origin is the **center of the tag**, the same as in Limelight's target space. The heights of the field drawings are from the floor, so
`ArmTarget` subtracts `TAG_HEIGHT`.

One thing is different from the drawing: it calls **w** (T4) the vector from the wrist to the target. The code calls it **g** (game piece),
and **w** is where the wrist points.

| Vector | From → to                          | How we get it                                         |
|--------|------------------------------------|-------------------------------------------------------|
| **T1** | Tag → center of the robot          | X: `IDEAL_DISTANCE`, or vision. Y: `-TAG_HEIGHT`      |
| **T2** | Center of the robot → pivot        | CAD. X is negated, because the robot faces the tag    |
| **t**  | Tag → endpoint                     | Field drawings (`ArmTarget`)                          |
| **F**  | Center of the robot → endpoint     | `t - T1`. Only drawn                                  |
| **r**  | Pivot → endpoint                   | `t - (T1 + T2)`                                       |
| **g**  | Wrist → game piece                 | `-\|g\| (cos θ, sin θ)`                               |
| **e**  | Pivot → wrist                      | `r - g`. This is the elevator                         |
| **w**  | Wrist → where the wrist points     | `g` rotated by `WRIST_OFFSET`                         |

`θ` is the **entrance angle**: how much the game piece points below the horizontal. Because it is fixed, there is only one solution.

| Mechanism | Formula                                          | Measured from                             |
|-----------|--------------------------------------------------|-------------------------------------------|
| Pivot     | `atan2(e.y, -e.x)`                               | Horizontal: 0° front, 90° up              |
| Elevator  | `\|e\| - ELEVATOR_MINIMUM_LENGTH`                | Retracted position                        |
| Wrist     | `-θ + WRIST_OFFSET - pivot - WRIST_ZERO`         | Elevator, like a motor mounted on it      |

### The wrist

<img src="images/arm_wrist_offset_2025.png" alt="2025 robot with the vectors e and g. The wrist is on the opposite side of g" width="350">

- `WRIST_OFFSET`: from the direction of the game piece to the direction of the wrist. In 2025, the CORAL came out from the opposite side
  (180°). If it comes out in the direction of the wrist, it is 0°.
- `WRIST_ZERO`: where the wrist points when its sensor reads 0°, relative to the elevator. In 2025, perpendicular to it, towards the back (90°).

Check both when one changes.

> [!IMPORTANT]
> The setpoint of the wrist is relative to the **elevator**, because a motor mounted on it rotates with the pivot. If something keeps the
> wrist level, or its sensor measures from the horizontal, use `getHorizontalWristSetpoint()` instead. **Never use both.**

## 3. Order of the movements

On every loop, `updateSetpoint()` compares the measured position with the goal and decides which mechanisms can move. There are no timers.

| Movement                          | What happens                                                                              |
|-----------------------------------|-------------------------------------------------------------------------------------------|
| To a **shorter** extension        | The elevator retracts first, to its goal or below 10 in. Then the pivot moves             |
| To a **longer** extension         | The pivot moves first. The elevator extends when 5° are left                              |
| Both below 10 in                  | Everything moves at the same time                                                         |
| With a pivot below 35°            | The wrist stays above -30°, and the pivot waits for it                                    |
| Lateral or heading error          | Everything holds, also in the middle of a movement. Only for targets on the field         |
| The driver releases the button    | The robot must command `ArmTarget.STOW`, which retracts the elevator first                |

Retracting first matters: if the pivot went down with the elevator extended, the game piece would hit the branches below.

> [!WARNING]
> **After a correction, approach at 0.5 m/s or less.** The arm needs time to return to the ideal position. This is the smallest distance to the
> reef when the robot goes from 100 to 80 cm, with an ideal arm at constant speed. A real one is slower:
>
> | Speed of the robot | Same level     | Changing the level at the same time |
> |--------------------|---------------:|------------------------------------:|
> | 0.25 m/s           | 14 cm          | 12 cm                               |
> | 0.5 m/s            | 13 cm          | 4 cm (L4 to L3)                     |
> | 1 m/s              | 8 cm           | 0 cm, it hits the reef              |
> | 2 m/s              | 0.4 cm         | 0 cm, it hits the reef              |

## 4. Example: the 2025 reef

`ArmVisualizer` draws the vectors in AdvantageScope, with an ideal arm that follows the setpoints. No subsystem moves.

| Going to L4 | At L4, robot at 80 cm (ideal) | At L4, robot at 100 cm (far) |
|---|---|---|
| <img src="images/arm_l4_moving.jpg" alt="Vectors of L4 in AdvantageScope, while the pivot moves" width="270"> | <img src="images/arm_l4_ideal_distance.jpg" alt="Arm at L4 with the robot at the ideal distance" width="270"> | <img src="images/arm_l4_far_distance.jpg" alt="Arm at L4, corrected with vision for a robot farther away" width="270"> |
| The pivot moves first, so the elevator (green) does not reach the target yet. The measured arm (yellow) follows | The saved position | Vision corrected the arm: the game piece stays at the same point |

T1 and t start at the center of the AprilTag (white). F starts at the center of the robot, at floor level.

1. Run `.\gradlew.bat simulateJava`, and select **Teleoperated** in the simulation window. While disabled, the arm ignores the keys.
2. In AdvantageScope, connect to the simulator and open the **Arm Vectors** tab of `AdvantageScope_Sim_Layout.json`. To create it, drag
   `/AdvantageKit/RealOutputs/Arm Visualization` to a "Mechanism" tab.
3. Click on the simulation window and press a key. Hold it a little if it does nothing.

| Key     | Action                                             |
|---------|----------------------------------------------------|
| 1 to 4  | Go to L1 to L4                                     |
| 5       | Go to stow                                         |
| 6 and 7 | Move the robot to 100 cm, and back to 80 cm        |
| 8 and 9 | Go to intake and home. Press 6 first, because they are not meant to be used in front of the reef |
| 0       | Idle: stop the arm wherever it is                  |

| Color                    | Vectors                                                     |
|--------------------------|-------------------------------------------------------------|
| Orange                   | T1, T2, t, and the chassis                                  |
| Cyan (thin), purple      | F, r                                                        |
| Green, cyan, pink (thick) | Setpoint: e, g, w                                          |
| Yellow                   | Measured: e, g, w. At the setpoint, e is hidden behind the green one |
| White                    | AprilTag. Its center is the origin                          |
| Red                      | Reef. Only the tips of the branches are exact               |

The saved positions, 15 cm before each branch so that the end effector does not get stuck:

| Level | θ   | Pivot | Elevator | Wrist  |
|-------|----:|------:|---------:|-------:|
| L1    | 15° | 41.4° | 0.082 m  | 33.6°  |
| L2    | 35° | 55.2° | 0.373 m  | -0.2°  |
| L3    | 35° | 63.8° | 0.719 m  | -8.8°  |
| L4    | 30° | 71.9° | 1.250 m  | -11.9° |

`ArmSystemTest` and `ArmVisualizerTest` check these values, bad readings of vision, the order of the movements and the distance to the reef.

## 5. Connecting it to a real robot

1. Create the pivot, elevator and wrist from the templates.
2. Replace the `ArmTarget`s, `TAG_HEIGHT`, every `PLACEHOLDER` in `ArmSystemConstants`, and `WRIST_TO_GAME_PIECE_LENGTH`.
3. Create the command that aligns the chassis, and report its error. This project does not have one yet.
4. Create `ArmSystem` in `RobotContainer`, and pass it to `Superstructure`:

```kotlin
ArmSystem(
    currentPosition = { ArmPosition(joint.getJointPosition(), elevator.getElevatorDisplacement(), wrist.getWristPosition()) },
    alignmentError = { getAlignmentError() }, // Transform2d: X distance, Y lateral, and heading
    robotSpeed = { hypot(drive.fieldRelativeChassisSpeeds.vxMetersPerSecond, drive.fieldRelativeChassisSpeeds.vyMetersPerSecond).metersPerSecond },
    // Z points out of the tag in Limelight's target space. Check that it is positive with a real camera
    tagDistance = { vision.getLocalTagObservation(*REEF_TAG_IDS).map { it.botPoseTargetSpace().z.meters }.orElse(null) },
)
```

5. In `Superstructure`, make the three subsystems follow the setpoint:

```kotlin
fun scoreArm(target: ArmTarget): Command = armSystem.setTarget(target).andThen(followArmSetpoint())

fun stowArm(): Command = armSystem.setTarget(ArmTarget.STOW).andThen(followArmSetpoint())

private fun followArmSetpoint(): Command {
    return ParallelCommandGroup(
        joint.setJointTargetPosition { armSystem.getCurrentSetpoint().pivotAngle },
        elevator.setElevatorTargetDisplacement { armSystem.getCurrentSetpoint().elevatorDisplacement },
        wrist.setWristTargetPosition { armSystem.getCurrentSetpoint().wristAngle },
    )
}

// In RobotContainer. Without onFalse, the arm would stay extended while the robot drives
driverController.triangle()
    .whileTrue(superstructure.scoreArm(ArmTarget.L4))
    .onFalse(superstructure.stowArm())
```

To make the pivot slower with the elevator extended, use `getPivotMotionTargets()` as the `newSubsystemMotionTargets` of its request. To know when
to score, use `isAtTarget()`.

## 6. Limitations

- **The arm does not correct a robot that is too close** (beyond the tolerance), because the ideal position is one end of the range. It holds its position instead.
- **If the tag is lost during a correction**, the arm keeps the last one, even if the robot moves. `isAtTarget()` is false in that case.
- **The arm follows small noise of vision**, since it corrects continuously. If a real robot shakes, filter `tagDistance` before passing it, for
  example with WPILib's `LinearFilter`.
- **The order does not know about the field.** It avoids the 2025 reef, but check it again for a new game.
- The robot must face the tag, and the tag must be vertical.
- The wrist's axis must be in line with the elevator and the pivot. If CAD shows a distance between them, the math needs a correction.

## Sources

- FIRST: [2025 game manual](https://firstfrc.blob.core.windows.net/frc2025/Manual/HTML/2025GameManual.htm), section 5.3 (reef)
- Limelight: [Coordinate systems](https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltag-coordinate-systems)
