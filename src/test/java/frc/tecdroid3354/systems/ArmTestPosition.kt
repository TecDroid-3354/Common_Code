package frc.tecdroid3354.systems

import edu.wpi.first.math.geometry.Translation2d
import frc.tecdroid3354.constants.ArmSystemConstants
import frc.tecdroid3354.utils.degrees
import frc.tecdroid3354.utils.meters

/** A report of a chassis that is exactly in position */
internal val ALIGNED_CHASSIS = ChassisAlignment(0.0.meters, 0.0.meters, 0.0.degrees)

/**
 * The 5 positions that every test of the arm uses. All of them must be safe with the current constants.
 *
 * PLACEHOLDER: replace them with the real positions of the season. Nothing else in the tests depends on these numbers.
 *
 * @param tagToRobot T1: X out of the tag, Y up. Y is the height of the tag, but negative, since the robot is on the floor.
 * @param tagToEndpoint t: X out of the tag, Y up.
 * @param entranceAngleDegrees Theta: how much the game piece points below the horizontal.
 */
internal enum class ArmTestPosition(tagToRobot: Translation2d, tagToEndpoint: Translation2d, entranceAngleDegrees: Double) {
    // Approximate solution:                                                                    Pivot   Elevator    Wrist from elevator
    HIGH(Translation2d(0.8, -0.5), Translation2d(0.0, 1.2), 35.0),                           // 67 deg  1.12 m      -12 deg
    MIDDLE(Translation2d(1.0, -0.5), Translation2d(0.1, 0.8), 35.0),                         // 58 deg  0.81 m      -3 deg
    LOW(Translation2d(0.8, -0.5), Translation2d(0.1, 0.3), 35.0),                            // 53 deg  0.28 m      2 deg
    LOW_PIVOT(Translation2d(1.0, -0.5), Translation2d(0.0, 0.1), -10.0),                     // 26 deg  0.21 m      74 deg
    HORIZONTAL_WRIST(Translation2d(0.6, -0.5), Translation2d(0.2, 1.0), 0.0);                // 78 deg  0.63 m      12 deg

    val tagToRobot: Translation2d = tagToRobot
    val target: ArmTarget = ArmTarget(tagId = 1, tagToEndpoint, entranceAngleDegrees.degrees)

    fun solve(chassisAlignment: ChassisAlignment? = ALIGNED_CHASSIS): ArmSolution =
        ArmSystem.solve(target, tagToRobot, ArmPoseSource.VISION, chassisAlignment, ArmSystemConstants.WRIST_OFFSET)
}
