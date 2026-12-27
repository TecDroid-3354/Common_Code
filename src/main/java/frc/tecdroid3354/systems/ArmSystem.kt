package frc.tecdroid3354.systems

import edu.wpi.first.math.geometry.Pose2d
import edu.wpi.first.math.geometry.Pose3d
import edu.wpi.first.math.geometry.Rotation2d
import edu.wpi.first.math.geometry.Translation2d
import edu.wpi.first.units.measure.Angle
import edu.wpi.first.units.measure.Distance
import frc.tecdroid3354.constants.ArmSystemConstants
import frc.tecdroid3354.constants.ArmVisualization
import frc.tecdroid3354.constants.RobotDimensions
import frc.tecdroid3354.constants.RobotTelemetry
import frc.tecdroid3354.constants.RobotTransformations
import frc.tecdroid3354.subsystems.vision.Vision
import frc.tecdroid3354.subsystems.vision.VisionConstants
import frc.tecdroid3354.utils.degrees
import frc.tecdroid3354.utils.meters
import frc.tecdroid3354.utils.radians
import frc.tecdroid3354.visualization.ArmCanvas
import org.littletonrobotics.junction.Logger
import java.util.function.Supplier
import kotlin.math.absoluteValue
import kotlin.math.atan2

/** Where the position of the robot relative to the tag (T1) came from */
enum class ArmPoseSource {
    VISION,
    ODOMETRY
}

/**
 * How far the chassis is from the position it is trying to reach in front of the tag. Whoever aligns the chassis (with vision,
 * or odometry as fallback) calculates and corrects these errors. The arm only reads them, to know when it is safe to move.
 *
 * The arm corrects the distance by itself, since it calculates its position again on every loop. Therefore, it can start moving while
 * the robot is still approaching. It cannot correct the other two errors.
 *
 * Only the size of each error matters here, not its sign.
 */
data class ChassisAlignment(
    val distanceError: Distance,
    val lateralError: Distance,
    val headingError: Angle,
) {
    /** True if the three errors are inside the tolerances of [ArmSystemConstants] */
    val isAligned: Boolean =
        distanceError.meters.absoluteValue <= ArmSystemConstants.DISTANCE_TOLERANCE.meters &&
                lateralError.meters.absoluteValue <= ArmSystemConstants.LATERAL_TOLERANCE.meters &&
                headingError.degrees.absoluteValue <= ArmSystemConstants.HEADING_TOLERANCE.degrees
}

/**
 * A point to reach, defined relative to an AprilTag. The tag must be vertical, not tilted.
 *
 * @param tagId The tag that is the origin of this target.
 * @param tagToEndpoint t in the document. X out of the tag, Y up. If the point is to one side of the tag, that is corrected by the
 * chassis, not by the arm.
 * @param entranceAngle Theta in the document. How much the game piece must point *below* the horizontal when it arrives.
 */
data class ArmTarget(
    val tagId: Int,
    val tagToEndpoint: Translation2d,
    val entranceAngle: Angle,
)

/**
 * Every vector of docs/INVERSE_KINEMATICS_3DOF.md, before converting them to angles and displacements. X out of the tag, Y up.
 *
 * @param tagToRobot (T1) From the tag to the center of the robot, at floor level.
 * @param robotToPivot (T2) From the center of the robot to the pivot.
 * @param tagToEndpoint (t) From the tag to the point to reach.
 * @param wristToGamePiece (g) From the wrist to the game piece, which must arrive at the point to reach.
 * @param wristOffset From the direction of [wristToGamePiece] to the direction of [wrist].
 */
data class ArmVectors(
    val tagToRobot: Translation2d,
    val robotToPivot: Translation2d,
    val tagToEndpoint: Translation2d,
    val wristToGamePiece: Translation2d,
    val wristOffset: Angle,
) {
    /** (F) From the center of the robot to the point to reach */
    val robotToEndpoint: Translation2d = tagToEndpoint - tagToRobot

    /** (r) From the pivot to the point to reach */
    val pivotToEndpoint: Translation2d = tagToEndpoint - (tagToRobot + robotToPivot)

    /** (e) From the pivot to the wrist. This is the elevator. */
    val pivotToWrist: Translation2d = pivotToEndpoint - wristToGamePiece

    /**
     * (w) Where the wrist points, from its axis. It has the same length as [wristToGamePiece], since only its direction is used. The
     * offset is negated because the angles of the arm grow from the front of the robot upwards, which is clockwise in these axes.
     */
    val wrist: Translation2d = wristToGamePiece.rotateBy(Rotation2d(wristOffset).unaryMinus())
}

/**
 * What each mechanism must do to reach an [ArmTarget]. Check [isSafeToMove] before using it: the values are **not** clamped, and
 * clamping only one mechanism moves the game piece to a different point.
 *
 * This is only the final position. To move there in a safe order, give it to [ArmMotionPlanner].
 *
 * The angles are measured from the horizontal: 0 degrees to the front of the robot, 90 degrees up, and 180 degrees to the back.
 *
 * @param vectors Where the angles and displacement come from. If the arm moves wrong but these are right, look for the mistake in how the
 * mechanisms are commanded.
 * @param pivotAngle Direction of the elevator (e).
 * @param elevatorDisplacement How much the elevator extends from its minimum length.
 * @param gamePieceAngle Direction of the game piece (g). It is always the entrance angle, but negative.
 * @param wristAngle Direction of the wrist (w), which is [gamePieceAngle] plus the offset. It does not depend on the pivot.
 * @param source Where the position of the robot came from.
 * @param isChassisAligned If the errors that the chassis reported allow the arm to move.
 */
data class ArmSolution(
    val vectors: ArmVectors,
    val pivotAngle: Angle,
    val elevatorDisplacement: Distance,
    val gamePieceAngle: Angle,
    val wristAngle: Angle,
    val source: ArmPoseSource,
    val isChassisAligned: Boolean,
) {
    /** The same solution, with the wrist relative to the elevator */
    val position: ArmPosition = ArmPosition.fromHorizontalWrist(pivotAngle, elevatorDisplacement, wristAngle)

    /**
     * The wrist relative to the elevator, measured from [ArmSystemConstants.WRIST_ZERO]. This is what an encoder mounted at the end of
     * the elevator measures, and what the hard stops of the wrist limit.
     *
     * **Use this one if the motor of the wrist is mounted on the elevator**, and [wristAngle] only if something keeps the wrist
     * level when the pivot moves, or if its sensor measures from the horizontal.
     */
    val wristAngleFromElevator: Angle = position.wristAngleFromElevator

    /** True if each mechanism can get there, according to its own limits */
    val isReachable: Boolean = position.isWithinLimits

    /** The limitations between mechanisms that this solution breaks, defined in [ArmSystemConstants.COLLISION_RULES] */
    val brokenRules: List<ArmRule> = position.getBrokenRules()

    /** True if the chassis is close enough to its position, and the arm can reach the target from there without colliding with the robot */
    val isSafeToMove: Boolean = isChassisAligned && isReachable && brokenRules.isEmpty()
}

/**
 * Inverse kinematics for an arm with 3 joints in the same vertical plane: a pivot fixed to the robot, an elevator attached to
 * the pivot, and a wrist at the end of the elevator. The complete explanation is in docs/INVERSE_KINEMATICS_3DOF.md.
 *
 * **This system is not connected to the example robot**, which has no wrist. It only calculates and decides if it is safe to
 * move: it does not move the arm or the chassis. The math was tested numerically, but never with a real mechanism.
 *
 * It uses vision first. If the tag of the target is not available, it uses odometry instead. Both only provide the position of
 * the robot relative to the tag, so everything after that is the same.
 *
 * @param vision To read the position of the robot relative to a tag.
 * @param robotPose The pose of the odometry, only for the fallback.
 * @param chassisAlignment The errors reported by whoever aligns the chassis. Null when it is not aligning: the arm will not move.
 */
class ArmSystem(private val vision: Vision, private val robotPose: Supplier<Pose2d>,
                private val chassisAlignment: Supplier<ChassisAlignment?>) {

    /**
     * Calculates and logs what the arm must do to reach [target] from the current position of the robot. Call it once per loop.
     *
     * @param wristOffset From the direction of the game piece to the direction of the wrist. Null, the default, is 0 degrees: the game
     * piece comes out in the same direction as the wrist. The one of the robot is [ArmSystemConstants.WRIST_OFFSET].
     * @return The solution, or null if the tag does not exist in this field.
     */
    fun solve(target: ArmTarget, wristOffset: Angle? = null): ArmSolution? {
        val fieldToTag = VisionConstants.aprilTagLayout.getTagPose(target.tagId).orElse(null) ?: return null

        val visionTagToRobot = getVisionTagToRobot(target.tagId)
        val odometryTagToRobot = getOdometryTagToRobot(fieldToTag)

        val solution = solve(
            target = target,
            tagToRobot = visionTagToRobot ?: odometryTagToRobot,
            source = if (visionTagToRobot != null) ArmPoseSource.VISION else ArmPoseSource.ODOMETRY,
            chassisAlignment = chassisAlignment.get(),
            wristOffset = wristOffset,
        )

        // If these two are very different, do not trust the solution when the source changes
        visionTagToRobot?.let { Logger.recordOutput("${RobotTelemetry.ARM_SYSTEM_TAB}/Tag To Robot/Vision", it) }
        Logger.recordOutput("${RobotTelemetry.ARM_SYSTEM_TAB}/Tag To Robot/Odometry", odometryTagToRobot)
        log(solution)

        return solution
    }

    /**
     * T1 according to vision: X out of the tag, Y up.
     *
     * @return null if the tag is not the main target of any camera, is too far, or has no 3D position.
     */
    private fun getVisionTagToRobot(tagId: Int): Translation2d? {
        val observation = vision.getLocalTagObservation(tagId).orElse(null) ?: return null
        val botPose = observation.botPoseTargetSpace()

        // The cameras report an empty pose when they see the tag but could not calculate a 3D position
        if (botPose.translation.norm < MINIMUM_VALID_DISTANCE_METERS) return null
        if (observation.distanceMeters() > ArmSystemConstants.MAXIMUM_VISION_DISTANCE.meters) return null

        // Limelight's target space is X right, Y down, Z out of the tag
        return Translation2d(botPose.z, -botPose.y)
    }

    /** T1 according to odometry: X out of the tag, Y up */
    private fun getOdometryTagToRobot(fieldToTag: Pose3d): Translation2d {
        val tagToRobot = Pose3d(robotPose.get()).relativeTo(fieldToTag) // X out of the tag, Z up
        return Translation2d(tagToRobot.x, tagToRobot.z)
    }

    companion object {
        private const val MINIMUM_VALID_DISTANCE_METERS: Double = 1e-6
        private val canvas = ArmCanvas("${RobotTelemetry.ARM_SYSTEM_TAB}/Vectors")

        /**
         * Only the math, without sensors. The names in parentheses are those of the document. It assumes that the robot faces the
         * tag, which [ArmSolution.isSafeToMove] guarantees within the tolerances.
         *
         * @param tagToRobot (T1) From the tag to the center of the robot at floor level. X out of the tag, Y up.
         * @param chassisAlignment The report of the chassis, or null if there is none.
         * @param wristOffset From the direction of the game piece to the direction of the wrist. Null, the default, is 0 degrees.
         */
        fun solve(target: ArmTarget, tagToRobot: Translation2d, source: ArmPoseSource,
                  chassisAlignment: ChassisAlignment?, wristOffset: Angle? = null): ArmSolution {
            val vectors = ArmVectors(
                tagToRobot = tagToRobot,
                robotToPivot = RobotTransformations.ROBOT_TO_PIVOT_IN_TAG_AXES,
                tagToEndpoint = target.tagToEndpoint,
                // (g) = (x, y) - (x + |g|cos, y + |g|sin), where x and y cancel out
                wristToGamePiece = Translation2d(
                    RobotDimensions.WRIST_TO_GAME_PIECE_LENGTH.meters, Rotation2d(target.entranceAngle)
                ).unaryMinus(),
                wristOffset = wristOffset ?: 0.0.degrees,
            )

            return ArmSolution(
                vectors = vectors,
                pivotAngle = angleFromHorizontal(vectors.pivotToWrist),
                elevatorDisplacement = (vectors.pivotToWrist.norm - RobotDimensions.ELEVATOR_MINIMUM_LENGTH.meters).meters,
                gamePieceAngle = angleFromHorizontal(vectors.wristToGamePiece),
                wristAngle = angleFromHorizontal(vectors.wrist),
                source = source,
                isChassisAligned = chassisAlignment?.isAligned ?: false,
            )
        }

        /** Logs the values of [solution] and draws its vectors. The [solve] that uses the sensors already calls it. */
        fun log(solution: ArmSolution) {
            Logger.recordOutput("${RobotTelemetry.ARM_SYSTEM_TAB}/Source", solution.source)
            Logger.recordOutput("${RobotTelemetry.ARM_SYSTEM_TAB}/Pivot Angle (deg)", solution.pivotAngle.degrees)
            Logger.recordOutput("${RobotTelemetry.ARM_SYSTEM_TAB}/Elevator Displacement (m)", solution.elevatorDisplacement.meters)
            Logger.recordOutput("${RobotTelemetry.ARM_SYSTEM_TAB}/Game Piece Angle (deg)", solution.gamePieceAngle.degrees)
            Logger.recordOutput("${RobotTelemetry.ARM_SYSTEM_TAB}/Wrist Angle (deg)", solution.wristAngle.degrees)
            Logger.recordOutput("${RobotTelemetry.ARM_SYSTEM_TAB}/Wrist Angle From Elevator (deg)",
                solution.wristAngleFromElevator.degrees)
            Logger.recordOutput("${RobotTelemetry.ARM_SYSTEM_TAB}/Is Chassis Aligned", solution.isChassisAligned)
            Logger.recordOutput("${RobotTelemetry.ARM_SYSTEM_TAB}/Is Reachable", solution.isReachable)
            Logger.recordOutput("${RobotTelemetry.ARM_SYSTEM_TAB}/Broken Rules", solution.brokenRules.joinToString { it.name })
            Logger.recordOutput("${RobotTelemetry.ARM_SYSTEM_TAB}/Is Safe To Move", solution.isSafeToMove)
            drawVectors(solution.vectors)
        }

        /** Hides the last solution. Call it when there is no target, or AdvantageScope will keep showing an old solution. */
        fun hideVectors() {
            canvas.hide()
            canvas.log()
        }

        /** Only uses the vectors, never the angles, so that a mistake in the conventions of a mechanism does not change the drawing */
        private fun drawVectors(vectors: ArmVectors) {
            ArmCanvas.moveRobot(vectors.tagToRobot)
            val robot = ArmCanvas.robot
            val tag = robot - vectors.tagToRobot
            val pivot = robot + vectors.robotToPivot
            val wrist = pivot + vectors.pivotToWrist

            canvas.drawVector("T1", tag, vectors.tagToRobot, ArmVisualization.KNOWN_VECTORS_COLOR)
            canvas.drawVector("T2", robot, vectors.robotToPivot, ArmVisualization.KNOWN_VECTORS_COLOR)
            canvas.drawVector("t", tag, vectors.tagToEndpoint, ArmVisualization.KNOWN_VECTORS_COLOR)
            canvas.drawVector("F", robot, vectors.robotToEndpoint, ArmVisualization.F_AND_G_COLOR)
            canvas.drawVector("r", pivot, vectors.pivotToEndpoint, ArmVisualization.R_COLOR)
            canvas.drawVector("e", pivot, vectors.pivotToWrist, ArmVisualization.E_COLOR, ArmVisualization.THICK_LINE)
            canvas.drawVector("g", wrist, vectors.wristToGamePiece, ArmVisualization.F_AND_G_COLOR, ArmVisualization.THICK_LINE)
            canvas.drawVector("w", wrist, vectors.wrist, ArmVisualization.W_COLOR, ArmVisualization.THICK_LINE)
            canvas.log()
        }

        /** 0 degrees to the front of the robot (against the X axis) and 90 degrees up */
        private fun angleFromHorizontal(vector: Translation2d): Angle = atan2(vector.y, -vector.x).radians
    }
}
