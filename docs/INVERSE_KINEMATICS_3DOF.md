# Inverse Kinematics of a 3DOF Arm

How to calculate what a **pivot**, an **elevator** and a **wrist** must do to take a game piece to a point near an AprilTag. The pivot is fixed to
the robot, the elevator is attached to the pivot, and the wrist is at the end of the elevator.

| File                                                                                        | What it does                                      |
|---------------------------------------------------------------------------------------------|---------------------------------------------------|
| [`ArmSystem.kt`](../src/main/java/frc/tecdroid3354/systems/ArmSystem.kt)                     | Calculates the position and decides if it is safe |
| [`ArmMotionPlanner.kt`](../src/main/java/frc/tecdroid3354/systems/ArmMotionPlanner.kt)       | Decides in which order the mechanisms move there  |
| [`visualization/`](../src/main/java/frc/tecdroid3354/visualization/)                         | Draws the vectors, with the 2025 reef as an example |

**They are not connected to the example robot**, which has no wrist. They only calculate: they do not move anything.

Both have [unit tests](#9-unit-tests) and can be [seen in AdvantageScope](#8-see-the-vectors-in-advantagescope), but have **not** been
tested with a real Limelight or a real mechanism.

### What happens on every loop

```mermaid
flowchart LR
    VIS["Vision<br/>or odometry as fallback"] -- "Position of the robot<br/>from the tag" --> SOLVE
    TARGET["ArmTarget<br/>point and entrance angle"] --> SOLVE
    ALIGN["Chassis<br/>alignment errors"] --> SOLVE
    SOLVE["ArmSystem.solve()<br/>vectors, then angles"] -- "ArmSolution" --> PLAN["ArmMotionPlanner.update()<br/>safe order"]
    MEAS["Measured position<br/>of the mechanisms"] --> PLAN
    PLAN -- "ArmSetpoints" --> MOTORS["Pivot, elevator<br/>and wrist"]
```

1. **Where is the robot?** `ArmSystem` reads its position relative to the tag, from vision or odometry ([section 4](#4-vision-first-odometry-as-fallback)).
2. **Where must the arm be?** It draws the vectors from the tag to the target, and converts them to a pivot angle, an elevator displacement
   and a wrist angle ([section 1](#1-the-idea)).
3. **Is it safe?** It checks the alignment of the chassis, the limits of each mechanism and the collisions between them
   ([section 5](#5-when-is-it-safe-to-move)).
4. **What moves first?** `ArmMotionPlanner` compares the solution with the measured position, and returns what to command *now*
   ([section 6](#6-in-which-order-do-the-mechanisms-move)).

Everything is calculated again on the next loop. Therefore, nothing depends on a fixed distance or on how the arm got there.

## 1. The idea

Everything is a vector in a vertical plane. The origin is the center of the AprilTag, **x** points away from the tag, towards the
robot, and **y** points up.

This is the original drawing:

<img src="images/arm_inverse_kinematics_math.webp" alt="Original drawing with every vector of the arm" width="600">

> [!IMPORTANT]
> The drawing calls **w** (T4) the vector from the wrist to the target. That is really the direction of the **game piece**, so this
> document and the code call it **g**. Now, **w** is the direction of the wrist. The rest of the names are the same.

| Vector | In the drawing | From → to                          | How we get it                                                    |
|--------|----------------|------------------------------------|------------------------------------------------------------------|
| **T1** | T1, orange     | Tag → center of the robot, at the floor | **Vision** (`botpose_targetspace`), or odometry if not available |
| **T2** | T2, orange     | Center of the robot → pivot        | Constant, from CAD                                               |
| **t**  | TT, orange     | Tag → endpoint `(x, y)`            | Constant, from the field drawings                                |
| **F**  | FTT, cyan      | Center of the robot → endpoint     | `t - T1`                                                         |
| **r**  | RT, purple     | Pivot → endpoint                   | `F - T2`                                                         |
| **g**  | T4 (w), cyan   | Wrist → game piece, at the endpoint | Its length is constant and its angle is `θ`                     |
| **e**  | T3, green      | Pivot → wrist                      | `r - g`. This is the elevator                                    |
| **w**  | Not in it      | Wrist → where the wrist points     | `g` rotated by the offset. Only its direction is used            |

`θ` is the **entrance angle**: how much the game piece must point below the horizontal to arrive in line with the branch.

```text
r = t - (T1 + T2)
g = (x, y) - (x + |g| cos θ, y + |g| sin θ) = -|g| (cos θ, sin θ)
e = r - g
```

Because `θ` is fixed, there is only **one solution**. We do not have to choose between "elbow up" and "elbow down".

### The wrist offset

The game piece does not always come out in the direction of the wrist. In the 2025 robot, the CORAL came out from the **opposite side**, so
the offset is 180°:

<img src="images/arm_wrist_offset_2025.png" alt="2025 robot with the vectors e and g. The wrist is on the opposite side of g" width="350">

*The long arrow is e and the short one is g. The wrist (w) points to the other side.*

```text
angle of the wrist = angle of the game piece + offset
```

It is the last parameter of `solve(...)`. It is optional: `null`, the default, is 0°, so the wrist points in the same direction as the game
piece. It only rotates the wrist. The game piece, the pivot and the elevator are the same with any offset.

### From vectors to mechanisms

All the angles are measured from the **horizontal**: 0° to the front of the robot, 90° up (vertical), and 180° to the back. Below the
horizontal, the front is negative.

| Mechanism    | Comes from | Formula                                                        |
|--------------|------------|----------------------------------------------------------------|
| **Pivot**    | `e`        | `atan2(e.y, -e.x)`                                             |
| **Elevator** | `e`        | `\|e\| - ELEVATOR_MINIMUM_LENGTH`                              |
| **Wrist**    | `w`        | `atan2(w.y, -w.x)`, which is always `-θ + offset`              |

## 2. Review of the original math

**The vectors are correct.** Going from the pivot to the wrist (`e`) and then to the endpoint (`g`) is the same as going directly
(`r`), so `e = r - g`. Note that `x` and `y` cancel out in `g`: it only depends on `θ` and its length.

These details are not in the drawing, and the code needs them:

1. **T2 changes sign in x.** T2 is measured with the robot's axes, but T1 with the tag's. The robot faces the tag, so its front
   points to **-x**. With the current constants, forgetting this moves the pivot 39 cm. The angles have a negative x for the
   same reason.
2. **`|e|` is not the elevator's displacement.** It is the total length, so we subtract the length when retracted.
3. **The Limelight uses other axes.** In target space, X points right, Y points **down** and Z points out of the tag. Therefore,
   our `x` is its `Z`, and our `y` is its `-Y`.

### Do the vectors give the wrist's angle directly?

**Yes, measured from the horizontal.** This is `wristAngle`, and it does not depend on the pivot.

**The motor may need another angle.** Starting `w` at the end of the elevator accounts for the *position* of the wrist, but not for
its *rotation*. If the motor and its encoder are mounted on the elevator, they rotate with it: when the pivot goes from 60° to 90°,
the wrist rotates 30° without the encoder noticing. In that case, the motor needs `wristAngleFromElevator`:

```text
wristAngleFromElevator = wristAngle - pivotAngle - WRIST_ZERO
```

`WRIST_ZERO` is where the wrist (w) points when its encoder reads 0°, relative to the elevator. In 2025, that was **perpendicular to the
elevator, on the back side** (90°), as in the picture of the robot. The game piece came out to the front:

| `wristAngleFromElevator` | The game piece (g) points...                         | The wrist (w) points...                     |
|--------------------------|------------------------------------------------------|---------------------------------------------|
| 90°                      | Away from the pivot, aligned with the elevator       | Towards the pivot                           |
| 0°                       | To the front, perpendicular to the elevator          | To the back, perpendicular to the elevator  |
| -75°                     | Down and back, almost against the elevator           | Away from the pivot, almost aligned with it |

It is negative when the wrist rotates **counterclockwise**, looking at the robot facing left.

> [!IMPORTANT]
> `WRIST_OFFSET` and `WRIST_ZERO` describe the same wrist, so **check both when one changes**. For example, if the game piece came out in the
> direction of the wrist (offset of 0°) and the encoder still read 0° in the picture above, `WRIST_ZERO` would be -90°.

| How the wrist is built                                              | Use                      |
|---------------------------------------------------------------------|--------------------------|
| Motor mounted on the elevator (most common)                         | `wristAngleFromElevator` |
| Something keeps it level when the pivot moves, or its sensor measures from the horizontal | `wristAngle` |

The hard stops are also on the elevator, so `WRIST_POSITION_LIMITS` is compared with `wristAngleFromElevator` in both cases.

## 3. Example

The robot faces the tag at 1 m. The tag is 0.5 m above the floor, `t = (0.1, 0.8)`, `θ = 35°`, `|g| = 0.3 m` and
the offset is 180°.

| Step                       | x (m)      | y (m)      |
|----------------------------|-----------:|-----------:|
| T1                         | 1.000      | -0.500     |
| T2, with x negated         | 0.197      | 0.105      |
| r = t - (T1 + T2)          | -1.097     | 1.195      |
| g                          | -0.246     | -0.172     |
| **e = r - g**              | **-0.851** | **1.367**  |
| w, opposite to g           | 0.246      | 0.172      |

- **Pivot:** `atan2(1.367, 0.851)` = **58.1°**
- **Elevator:** `1.611 - 0.8` = **0.811 m**
- **Wrist:** `atan2(0.172, -0.246)` = **145°** from the horizontal, or `145° - 58.1° - 90°` = **-3.1°** from the elevator

## 4. Vision first, odometry as fallback

Only **T1** changes. Everything after it is the same, so both sources use the same formulas.

| Source       | How it calculates T1                                                                              |
|--------------|---------------------------------------------------------------------------------------------------|
| **Vision**   | `Vision.getLocalTagObservation(tagId)`, then `botPoseTargetSpace`. It does not need the field map |
| **Odometry** | Position of the robot in the field, converted to the axes of the tag with the AprilTag layout     |

The original idea was to calculate **F** in field coordinates for the fallback. Converting the robot to the tag's axes is the same
operation in a different order, but it avoids having two versions of the math.

Odometry is used when:

- No connected camera has that tag as its **main target**. Another camera seeing it as a secondary tag is not enough, because
  `botpose_targetspace` only describes the main one.
- The tag is farther than `MAXIMUM_VISION_DISTANCE`.
- The camera sees the tag, but sends an empty position.

## 5. When is it safe to move?

The arm only moves in one plane, so the chassis must be in position first. **The arm does not calculate or correct that.** The
chassis is aligned by vision + drive, or odometry + drive as fallback, and the arm only receives the errors that it reports:

```mermaid
flowchart LR
    ALIGN["Chassis alignment<br/>vision + drive, or odometry + drive"] -- "ChassisAlignment<br/>distance, lateral and heading errors" --> ARM["ArmSystem"]
    T1["T1<br/>vision, or odometry"] --> ARM
    ARM -- "ArmSolution<br/>angles, displacement, isSafeToMove" --> SS["Superstructure<br/>moves the arm"]
```

`isSafeToMove` is true only if:

1. The three errors are inside their tolerances (`isChassisAligned`). Without a report (`null`), it is **not** safe.
   - **Distance:** 40 cm. The arm corrects it by itself, so it can start moving while the robot approaches.
   - **Lateral and heading:** 3 cm and 1°. The arm cannot correct them, so it waits.
2. Each mechanism is inside its own limits (`isReachable`).
3. The mechanisms do not collide because of their combination (`brokenRules` is empty).

> [!IMPORTANT]
> Always check `isSafeToMove`. The values are not clamped, but `OpTalonFX` clamps each motor separately, so an unreachable solution
> would move the game piece to a **different point**, without any warning.

The errors add up at the end of the arm: with 1.1 m of reach, **each degree of heading moves the endpoint 2 cm to the side**, in
addition to the lateral error. Consider both when choosing the tolerances.

### Rules between mechanisms

The limits of each mechanism are not enough. In 2025, the wrist could go down to about -75°, but with the pivot below about 40° it hit
the floor or the robot after -30°. An `ArmRule` describes that: **while the pivot is in this range, the wrist must stay in these
limits.**

```kotlin
ArmRule("Wrist hits the floor or robot with a low pivot",
    pivotRange = MeasureLimits(20.0.degrees .. 35.0.degrees),      // From the horizontal
    wristLimits = MeasureLimits((-30.0).degrees .. 135.0.degrees))    // wristAngleFromElevator
```

Add one to `ArmSystemConstants.COLLISION_RULES` for each collision. To measure it, disable the robot, move the arm by hand and write
down the logged angles just before it touches. Then add a margin of some degrees, since a mechanism can overshoot.

- **Why angles and not a 3D model of the robot?** They are easy to measure and include the real shape of the wrist. The
  disadvantage is that they do not consider the elevator: the rule applies with any extension, so measure it in the worst case.
- **Do not place a target right at the edge of a rule.** The pivot could go in and out of its range, and the wrist would move with it.

> [!NOTE]
> To know which angle the wrist needs for a target, use `wristAngleFromElevator = 90° - θ - pivot` (with the offset and zero of 2025). In the
> [example of the 2025 reef](#8-see-the-vectors-in-advantagescope), it goes from 34° (L1) to -12° (L4), far from the limit of -75°. That
> limit is only needed to fold the wrist.

## 6. In which order do the mechanisms move?

A safe final position is not enough: the arm can collide **on the way**, and moving the pivot or the chassis with the elevator
extended can break it. `ArmMotionPlanner` receives where the arm is and where it should go, and returns what to command on that loop.

### The thresholds

| Constant                       | Placeholder | Meaning                                                                               |
|--------------------------------|------------:|---------------------------------------------------------------------------------------|
| `ELEVATOR_TRAVEL_DISPLACEMENT` | 10 in       | Maximum extension while the chassis may move (`canExtend = false`)                    |
| `SMALL_PIVOT_MOVEMENT`         | 5°          | Pivot movement that is allowed while the elevator moves                               |
| `EXTENDED_PIVOT_MOTION_TARGETS` | 45°/s      | Speed of the pivot with the elevator beyond 10 in, half of the normal one             |
| `COLLISION_RULES`              |             | The same rules of the previous section, but applied to the whole movement of the pivot |

The order comes from comparing them with the measured position:

| Movement                               | What happens                                                                            |
|----------------------------------------|-----------------------------------------------------------------------------------------|
| With both extensions **below 10 in**   | Everything moves at the same time                                                       |
| To a **longer** extension              | **Pivot first.** The elevator waits where it is, or goes to 10 in if it is shorter. When 5° are left, it extends |
| To a **shorter** extension             | **Retraction first**, directly to the target or until it is below 10 in. Then the pivot moves |
| The same, but the chassis may move     | The elevator retracts to 10 in or less first, and then the pivot moves                  |
| Pivot down, with the wrist at -75°     | The wrist goes up to a safe angle first, and then the pivot moves                       |
| Pivot up, to a wrist at -75°           | The wrist waits at -30° until the pivot leaves the range of the rule                    |
| The chassis stops being aligned        | The whole arm holds its position, even if it is extended, and continues when it is aligned again |
| The driver releases the scoring button | The robot must command the idle position with `canExtend = false`. The elevator retracts first |

When the elevator retracts first, **the pivot setpoint stays still on purpose**, although the solution already changed.

The arm does not retract by itself when the alignment is lost, because the chassis barely moves while it aligns with a tag. **Releasing
the button is what makes it safe to drive again**, so never leave a scoring command without going to idle at the end.

#### What if the robot is still approaching?

Nothing depends on a fixed distance. `T1` is read again on every loop, so the angles and the displacement change while the robot moves,
and the game piece stays still in front of the target. The arm can start moving before the robot arrives.

If the target is still too far, the arm holds its position and starts by itself as soon as it can reach it.

The arm can only follow the robot if its mechanisms are fast enough. In the example of the 2025 reef:

| Speed of the robot | Pivot needs | Elevator needs |
|--------------------|------------:|---------------:|
| 0.25 m/s           | 11°/s       | 0.21 m/s       |
| 0.5 m/s            | 21°/s       | 0.41 m/s       |
| 1 m/s              | 43°/s       | 0.83 m/s       |

With the current constants (45°/s with the elevator extended, and 1.2 m/s), the limit is about **1 m/s**. Approach more slowly than that,
since a real arm also needs time to accelerate.

The current phase is logged: `WAITING`, `PREPARING`, `PIVOTING`, `FINISHING` or `AT_TARGET`.

#### Why does it always retract first to go to a shorter extension?

When the pivot goes down with the elevator extended, the game piece does not only go down: it also moves **forward**, against the
field. These are the smallest distances between the arm and the [2025 reef](#8-see-the-vectors-in-advantagescope), calculated with an
arm at constant speed:

| Movement   | Pivot first             | Retraction first | Extra time |
|------------|------------------------:|-----------------:|-----------:|
| L4 → L3    | 0 cm, hits L4           | 14 cm            | 0.04 s     |
| L4 → L2    | 0 cm, hits L4           | 14 cm            | 0.04 s     |
| L4 → L1    | 0 cm, hits L4           | 14 cm            | 0.02 s     |
| L3 → L2    | 1 cm, touches L3        | 15 cm            | 0.02 s     |
| L3 → L1    | 0 cm, hits L2           | 15 cm            | 0.04 s     |
| L2 → L1    | 1 cm, touches L2        | 15 cm            | 0.02 s     |

Going up is the opposite: the pivot moves the game piece **away** from the reef, so pivot first is the safe order.

#### Dynamic Motion Magic

Since the pivot can now move with the elevator extended, `ArmSetpoints.pivotMotionTargets` is slower in that case. In the subsystem of
the pivot, pass it as `newSubsystemMotionTargets` of its request, with a control type of `POSITION_DYNAMIC_TORQUE`.

### Why it uses the measured position and not the previous target

The original idea was to store the previous position of the arm. The measured one is safer, because the arm may not have reached its
last target: the command was interrupted, a motor stalled, or someone moved it manually. It also works if the target changes in the
middle of a movement.

For the same reason, **it does not use timers**. "Wait 0.5 s for the elevator" fails with a low battery or a jam, but "wait until the
elevator is below 10 in" does not.

The planner stores only one thing: where the mechanisms stopped when they must wait. If it held the measured position of every loop, gravity would
slowly lower the arm. Call `reset()` before using it again if something else moved the arm.

> [!IMPORTANT]
> The tolerances (`PIVOT_TOLERANCE`, `ELEVATOR_TOLERANCE`, `WRIST_TOLERANCE`) must be larger than the error with which each mechanism
> stops. Otherwise, the pivot could wait forever for an elevator that stopped slightly too high.

## 7. The code

`ArmSystem` receives `Vision`, the pose of the odometry and the report of the chassis. `solve(target, wristOffset)` returns an
`ArmSolution`, or `null` if the tag is not in the field layout:

| Value                               | Meaning                                                                      |
|-------------------------------------|------------------------------------------------------------------------------|
| `pivotAngle`                        | From the horizontal. Same as the `Joint` template                            |
| `elevatorDisplacement`              | From the retracted position. Same as the `Elevator` template                 |
| `gamePieceAngle`                    | From the horizontal. Always `-θ`                                             |
| `wristAngle`                        | From the horizontal, with the offset                                         |
| `wristAngleFromElevator`            | Relative to the elevator, from `WRIST_ZERO`                                  |
| `vectors`                           | Every vector, before converting them                                         |
| `isSafeToMove`                      | `isChassisAligned`, `isReachable` and no `brokenRules`                       |
| `source`                            | `VISION` or `ODOMETRY`                                                       |

`ArmMotionPlanner` has two ways to be used, and both return `ArmSetpoints` to send to the motors **on every loop**:

- `update(solution, current)`, to reach a target near a tag.
- `update(target, current, canExtend)`, to reach a preset, such as storing the arm. Use `canExtend = false` if the chassis may move.

Everything is logged in `/AdvantageKit/RealOutputs/Arm System`, including T1 from both sources, to compare them. The vectors are also
[drawn](#8-see-the-vectors-in-advantagescope).

### Constants

| Constant in `RobotConstants.kt`                                                | Vector or use             | State           |
|--------------------------------------------------------------------------------|---------------------------|-----------------|
| `RobotTransformations.ROBOT_TO_PIVOT`                                          | T2                        | Uses the existing `JOINT_..._OFFSET`. Confirm that the height is **from the floor** |
| `RobotDimensions.ELEVATOR_MINIMUM_LENGTH`                                      | Retracted length of e     | Already existed. It must be from the pivot's axis to the wrist's axis |
| `RobotDimensions.WRIST_TO_GAME_PIECE_LENGTH`                                   | Length of g               | **Placeholder** |
| `ArmSystemConstants.EXAMPLE_TAG_TO_ENDPOINT`, `EXAMPLE_ENTRANCE_ANGLE`         | t, θ                      | **Placeholder** |
| `ArmSystemConstants.WRIST_OFFSET`, `WRIST_ZERO`                                | w, `wristAngleFromElevator` | The ones of 2025. Confirm them with the new wrist |
| `ArmSystemConstants.WRIST_POSITION_LIMITS`                                     | `isReachable`             | Minimum: **approximate** value of 2025. Maximum: **placeholder** |
| `ArmSystemConstants.DISTANCE_TOLERANCE`, `LATERAL_TOLERANCE`, `HEADING_TOLERANCE` | `isChassisAligned`     | **Placeholder**. The first one is how early the arm can start |
| `ArmSystemConstants.MAXIMUM_VISION_DISTANCE`                                   | Vision or odometry        | **Placeholder** |
| `ArmSystemConstants.COLLISION_RULES`                                           | `brokenRules`, order      | **Approximate** values of 2025 |
| `ArmSystemConstants.ELEVATOR_TRAVEL_DISPLACEMENT`, `SMALL_PIVOT_MOVEMENT`, `EXTENDED_PIVOT_MOTION_TARGETS` | Order and speed | **Placeholder** |
| `ArmSystemConstants.PIVOT_TOLERANCE`, `ELEVATOR_TOLERANCE`, `WRIST_TOLERANCE`  | Order                     | **Placeholder** |
| `ArmVisualization`                                                             | Size and colors of the drawing | Does not affect the arm |

The limits of the pivot and elevator are the ones in `SubsystemsMovementLimits`. The elevator's limit there is 52 in (1.32 m), but
`ELEVATOR_MAXIMUM_LENGTH` allows 1.52 m of displacement. The system uses the first one, since the motors obey it.

## 8. See the vectors in AdvantageScope

The solver and the planner draw their vectors in the same plane as the original drawing, and with the same colors. **The solver only
draws the vectors, before converting them to angles.** Therefore, if its drawing is right but the arm is not, the mistake is in how the
mechanisms are commanded or measured.

| Log key in `/AdvantageKit/RealOutputs` | Color                             | What it shows                                                      |
|----------------------------------------|-----------------------------------|--------------------------------------------------------------------|
| `Arm System/Vectors`                   | One for each vector, see below    | The solution: T1, T2, t, F, r, e, g and w                          |
| `Arm System/Motion/Setpoint Vectors`   | White                             | e, g and w that the planner commands on this loop                  |
| `Arm System/Motion/Measured Vectors`   | Yellow, thinner                   | e, g and w according to the measured position of the mechanisms    |
| `Arm Visualization/Reef`               | Red                               | Only in the example: the reef, the tag (white line) and the robot (orange) |

### Conventions of the drawing

- **It is a side view, with the robot facing left.** The tag is always in the same place, and the robot moves to its right.
- **Everything has the same scale.** The canvas is 3 m wide and 2.7 m high, and the floor is 10 cm above its lower edge.
- **Each arrow starts at its real origin**, so they connect as in the original drawing: g and w start at the tip of e, and r and g end at the
  same point.
- **Angles grow clockwise**: 0° points left (front of the robot), 90° up and 180° right (back). This is the opposite of a math class,
  because the robot faces left.
- **g and w have the same length**, but w is not the size of the real wrist. Only its direction matters.
- **The last solution stays drawn** until there is another one or `ArmSystem.hideVectors()` is called.

| Color of the solution | Vectors   | Starts at                                             |
|-----------------------|-----------|-------------------------------------------------------|
| Orange                | T1, T2, t | Tag (T1, t), and center of the robot at the floor (T2) |
| Cyan                  | F, g      | Center of the robot (F, thinner), and wrist (g)       |
| Purple                | r         | Pivot                                                 |
| Green                 | e         | Pivot                                                 |
| Pink                  | w         | Wrist                                                 |

### What to look for

| What you see when the arm stops                  | Where to look                                                              |
|--------------------------------------------------|----------------------------------------------------------------------------|
| The solution does not touch the target           | T1, the target or the constants (T2, lengths)                              |
| The white arrows are not on top of the solution  | The phase: the planner is waiting, holding or not at the target yet        |
| The yellow arrows are not on top of the white ones | A mechanism did not arrive: gains, stall or limits                       |
| The three are together, but the real arm is not there | The conventions of a sensor: its sign, its zero, or which wrist angle is used |

### Example: the 2025 reef

[`ReefArmVisualization`](../src/main/java/frc/tecdroid3354/visualization/ReefArmVisualization.kt) solves the 4 levels of the REEFSCAPE
reef. It is only math: no subsystem moves. The robot is at 80 cm from the tag, and it can move to 100 cm and back at 0.25 m/s. An ideal
arm that moves at constant speed follows the planner, to see the order of the movements.

The arm stops **15 cm before the branch**, in the direction from which it arrives (θ), and drops the CORAL from there. If the arm went into
the branch, it could get stuck when moving.

<img src="images/arm_vectors_advantagescope.jpg" alt="Vectors of L4 in AdvantageScope, while the pivot moves" width="500">

*Going from idle to L4: the measured arm (yellow) follows the setpoint (white). The pivot moves first, so the setpoint still keeps the
elevator at 10 in instead of the length of the solution (green). The wrist (pink) points to the side opposite to the CORAL (cyan).*

Between levels, the elevator never retracts more than the shortest of the two, and the arm stays at least 11 cm away from the reef, also
if the robot moves at the same time.

1. Run `.\gradlew.bat simulateJava`.
2. In AdvantageScope, connect to the simulator and open the **Arm Vectors** tab. It is in `AdvantageScope_Sim_Layout.json`. To create it,
   add a "Mechanism" tab and drag the 4 keys of the first table to it, in this order from top to bottom: measured, setpoint, solution
   and reef. The first one is drawn on top.
3. In the simulation window, select **Disabled** or **Teleoperated**. With "Disconnected", the robot does not receive the keys.
4. Click on the simulation window and **press 1, 2, 3 or 4** for each level, or **5** for the idle position. The arm stays there until you
   press another key.
5. **Press 6** to move the robot away to 100 cm, and **7** to return to 80 cm, also while the arm moves.

If a key does nothing, press it a little longer: the vision simulation makes some loops slow, and the robot only reads the keys once per
loop.

In a real robot, the driver should hold the button instead, and releasing it should command the idle position
([section 10](#10-connecting-it-to-a-real-robot)).

| Level | θ   | Pivot | Elevator | Wrist from elevator |
|-------|----:|------:|---------:|--------------------:|
| L1    | 15° | 41.4° | 0.082 m  | 33.6°               |
| L2    | 35° | 55.2° | 0.373 m  | -0.2°               |
| L3    | 35° | 63.8° | 0.719 m  | -8.8°               |
| L4    | 30° | 71.9° | 1.250 m  | -11.9°              |

These values are for 80 cm. They change while the robot moves, but `Arm Visualization/Endpoint Error (cm)` must stay close to 0. It is only
large while the arm goes to another level.

With the current constants, all the levels are only possible with the robot between 0.69 and 1.0 m from the tag. At 1.15 m, L4 would need
54.5 in of elevator, but the limit is 52 in.

The keys are buttons 1 to 7 of the controller in port 5, which the simulation already assigns to the keyboard. To use a PS5 controller,
drag it to `Joystick[5]`: they are square, cross, circle, triangle, L1, R1 and L2.

The heights, the 35° of the branches and the position of the tag come from the game manual. **These are placeholders:** the distance of
the robot, the point of L1, and the idle angle and speed of the wrist. The entrance angles of L1 and L4 and the 15 cm are decisions of
the team. The depth of the pipe comes from maple-sim, and the shapes of the trough and of the bend of L4 are simplified. Those only
change the drawing.

## 9. Unit tests

They are in [`src/test/java/frc/tecdroid3354/`](../src/test/java/frc/tecdroid3354/). They do not need a robot:

```powershell
.\gradlew.bat test
```

| File                      | What it checks                                                                                              |
|---------------------------|-------------------------------------------------------------------------------------------------------------|
| `ArmTestPosition.kt`      | **The 5 positions. Replace these placeholders** when we decide the real ones                                |
| `ArmSystemTest.kt`        | The game piece reaches each position, the wrist offset, the angle conventions, every reason to be unsafe, vision and odometry, also with a robot that moves in front of every tag |
| `ArmMotionPlannerTest.kt` | The order of the movements, and that the arm holds its position when it must wait                           |
| `ReefArmVisualizationTest.kt` | One tap of a key takes the arm from any level of the reef to any other, without getting close to it. The game piece stays at the target while the robot moves |
| `VectorArrowTest.kt`      | The arrows are drawn where they should, in the canvas and in the field                                      |

`ArmMotionPlannerTest` also moves a simple simulated arm between all the positions, including changes of target in the middle of the
movement. It fails if the wrist breaks a rule, if the pivot moves before the elevator retracts, if the elevator extends before the pivot is
close, or if the arm does not arrive.

This simulation moves at constant speed, without inertia, gravity or overshoot. It finds mistakes in the logic, but it does **not**
prove that the thresholds are correct for the real arm.

## 10. Connecting it to a real robot

1. Create the pivot, elevator and wrist from the templates. The wrist is an `angularPosition` subsystem.
2. Replace every placeholder, and define one `ArmTarget` for each point to reach.
3. Create the command that aligns the chassis, and make it report a `ChassisAlignment`. This project does not have one yet. It must
   report `null` when it is not running, so that an old report does not allow the arm to move.
4. Create `ArmSystem` in `RobotContainer` and pass it to `Superstructure`.
5. In `Superstructure`, calculate **once per loop** and send the result to the three subsystems:

```kotlin
// Sketch: 'wrist' and 'idlePosition' do not exist in this project
private val armPlanner = ArmMotionPlanner()
private var armTarget: ArmTarget? = null    // Null when it is not scoring
private lateinit var armSetpoints: ArmSetpoints

private fun updateArm() {
    // With a wrist that measures from the horizontal, use ArmPosition.fromHorizontalWrist(...)
    val current = ArmPosition(joint.getJointPosition(), elevator.getElevatorDisplacement(), wrist.getWristPosition())
    val target = armTarget

    armSetpoints = if (target != null) armPlanner.update(armSystem.solve(target, ArmSystemConstants.WRIST_OFFSET), current)
        else armPlanner.update(idlePosition, current, canExtend = false)

    if (target == null) ArmSystem.hideVectors() // Otherwise, AdvantageScope keeps showing the last solution
}

override fun periodic() {
    updateArm()
}

fun scoreArm(target: ArmTarget): Command = followArmSetpoints(target)
fun idleArm(): Command = followArmSetpoints(null)

private fun followArmSetpoints(target: ArmTarget?): Command {
    return ParallelCommandGroup(
        joint.setJointTargetPosition { armSetpoints.pivotAngle },
        elevator.setElevatorTargetDisplacement { armSetpoints.elevatorDisplacement },
        // Motor on the elevator: wristAngleFromElevator. Wrist that stays level, or sensor from the horizontal: wristAngle
        wrist.setWristTargetPosition { armSetpoints.wristAngleFromElevator },
    ).beforeStarting({ armTarget = target; armPlanner.reset(); updateArm() })
}

// In RobotContainer. Without onFalse, the arm would stay extended while the robot drives
driverController.triangle()
    .whileTrue(superstructure.scoreArm(target))
    .onFalse(superstructure.idleArm())
```

The command does not end by itself, so that the arm keeps correcting its position. To score, wait for `ArmMotionPhase.AT_TARGET`.

Test it first in simulation, then with the robot disabled: move the robot by hand in front of a tag and check that the logged values
make sense. For the first real movements, use a low speed in the motion targets.

## 11. Limitations

- **The planner does not know about the field.** Its order avoids the 2025 reef with the robot between 80 and 100 cm, but another field
  element or distance could be different, so repeat that calculation for the new game. If the arm hits something when arriving, a simple
  solution is to go first to a point farther away along the branch, `t + d (cos θ, sin θ)`, and then to `t`.
- **Losing the alignment does not retract the elevator**, it only holds the arm. If something pushes the robot while the arm is extended,
  the driver must release the button.
- **It does not detect a mechanism that never arrives.** It is safe, because the others wait, but the driver must notice. The logged
  phase would never change to `AT_TARGET`.
- **The robot must face the tag.** Scoring with its back to the tag needs changes in the math.
- **The tag must be vertical.** All the tags of 2026 are, but other seasons have had tilted ones.
- **The elevator must be in line with the pivot's axis, and the wrist's axis with the elevator.** If CAD shows a perpendicular
  distance between them, the angle and length need a correction.
- **It does not compensate for camera latency**, because `TargetObservation` has no timestamp. Use it when stopped or moving slowly.
- **The target can jump** when the source changes between vision and odometry. Compare both in the logs before adding a filter.

## Sources

- FIRST: [2025 game manual](https://firstfrc.blob.core.windows.net/frc2025/Manual/HTML/2025GameManual.htm), sections 5.3 (reef), 5.7.1
  (CORAL) and 5.8 (AprilTags)
- Limelight: [Coordinate systems](https://docs.limelightvision.io/docs/docs-limelight/pipeline-apriltag/apriltag-coordinate-systems),
  [NetworkTables API](https://docs.limelightvision.io/docs/docs-limelight/apis/complete-networktables-api)
