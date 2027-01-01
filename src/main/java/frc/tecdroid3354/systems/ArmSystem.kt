package frc.tecdroid3354.systems

import edu.wpi.first.math.MathUtil
import edu.wpi.first.math.geometry.Rotation2d
import edu.wpi.first.math.geometry.Transform2d
import edu.wpi.first.math.geometry.Translation2d
import edu.wpi.first.units.AngleUnit
import edu.wpi.first.units.measure.Angle
import edu.wpi.first.units.measure.Distance
import edu.wpi.first.units.measure.LinearVelocity
import edu.wpi.first.wpilibj.Alert
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.SubsystemBase
import frc.tecdroid3354.constants.ArmSystemConstants
import frc.tecdroid3354.constants.RobotConstants
import frc.tecdroid3354.constants.RobotDimensions
import frc.tecdroid3354.constants.RobotTelemetry
import frc.tecdroid3354.constants.RobotTransformations
import frc.tecdroid3354.constants.SubsystemsMotionTargets
import frc.tecdroid3354.constants.SubsystemsMovementLimits
import frc.tecdroid3354.utils.InstantCommand
import frc.tecdroid3354.utils.controlProfiles.AngularMotionTargets
import frc.tecdroid3354.utils.degrees
import frc.tecdroid3354.utils.inches
import frc.tecdroid3354.utils.meters
import frc.tecdroid3354.utils.metersPerSecond
import frc.tecdroid3354.utils.radians
import frc.tecdroid3354.utils.safety.MeasureLimits
import frc.tecdroid3354.utils.seconds
import org.littletonrobotics.junction.Logger
import java.util.function.Supplier
import kotlin.math.abs
import kotlin.math.absoluteValue
import kotlin.math.atan2

/** [pivotAngle] is measured from the horizontal, and [wristAngle] from the elevator (see [ArmSystemConstants.WRIST_ZERO]) */
data class ArmPosition(val pivotAngle: Angle, val elevatorDisplacement: Distance, val wristAngle: Angle)

/**
 * Everywhere the arm can go. There are two types of targets:
 * - Fixed: always the same [fixedPosition] of the mechanisms, wherever the robot is.
 * - On the field: the inset (how far behind the tag the branch is), its height **from the floor**, as in the field drawings
 *   (remember to properly configure [ArmSystemConstants.TAG_HEIGHT]), and the
 *   [entranceAngle] (how much the game piece points below the horizontal). This example is the 2025 reef.
 */
enum class ArmTarget(val fixedPosition: ArmPosition?, branch: Translation2d?, val entranceAngle: Angle) {
    // The hard stops of each mechanism. PLACEHOLDER: the wrist
    HOME(ArmPosition(20.0.degrees, 0.0.inches, 135.0.degrees)),
    // Waiting to go anywhere, with the elevator short enough to move the pivot. PLACEHOLDER
    STOW(ArmPosition(45.0.degrees, ArmSystemConstants.ELEVATOR_TRAVEL_DISPLACEMENT, (-35.0).degrees)),
    INTAKE(ArmPosition(30.0.degrees, 0.0.inches, 0.0.degrees)), // PLACEHOLDER

    L1(0.1.meters, 22.5.inches, 15.0.degrees), // PLACEHOLDER: the manual does not have a point for L1
    L2(1.625.inches, 31.875.inches, 35.0.degrees),
    L3(1.625.inches, 47.625.inches, 35.0.degrees),
    L4(1.125.inches, 72.0.inches, 30.0.degrees);

    constructor(fixedPosition: ArmPosition) : this(fixedPosition, null, 0.0.degrees)
    constructor(inset: Distance, height: Distance, entranceAngle: Angle) :
            this(null, Translation2d(-abs(inset.meters), (height - ArmSystemConstants.TAG_HEIGHT).meters), entranceAngle)

    /** (t) Where the game piece stops, a bit before the branch. From the center of the tag: X out of it, Y up. Null if fixed */
    val endpoint: Translation2d? =
        branch?.plus(Translation2d(ArmSystemConstants.BRANCH_TO_ENDPOINT.meters, Rotation2d(entranceAngle)))
}

/**
 * Inverse kinematics of a pivot + elevator + wrist arm, explained in docs/INVERSE_KINEMATICS_3DOF.md. It does not move any motor: it
 * only calculates the setpoints that the three subsystems must follow. **Not connected to the example robot**, which has no wrist.
 *
 * The position of each [ArmTarget] is saved once, at startup. Those on the field are calculated for a robot at
 * [ArmSystemConstants.IDEAL_DISTANCE] and at [ArmSystemConstants.FAR_DISTANCE]. The arm uses the ideal one, and if the robot is farther,
 * vision corrects it continuously, but never outside those two.
 *
 * @param currentPosition Measured by the three subsystems.
 * @param alignmentError How far the robot is from its ideal pose in front of the tag. X is the distance (positive if it is too far),
 * and Y is lateral. Reported by whoever aligns the chassis.
 * @param robotSpeed To ignore vision while the robot moves.
 * @param tagDistance From the tag to the center of the robot, according to vision. Null if there is no tag.
 */
class ArmSystem(private val currentPosition: Supplier<ArmPosition>, private val alignmentError: Supplier<Transform2d>,
                private val robotSpeed: Supplier<LinearVelocity>, private val tagDistance: Supplier<Distance?>):
    SubsystemBase(RobotTelemetry.ARM_SYSTEM_TAB) {

    private val idealPositions  : Map<ArmTarget, ArmPosition> = calculateAllPositions(ArmSystemConstants.IDEAL_DISTANCE)
    private val farPositions    : Map<ArmTarget, ArmPosition> = calculateAllPositions(ArmSystemConstants.FAR_DISTANCE)

    private var driverRequest   : ArmTarget? = null                     // Null is idle: the arm stays wherever it is
    private var armGoal         : ArmPosition? = null                   // Null if it is not safe to move
    private var currentSetpoint : ArmPosition = currentPosition.get()

    // Where the arm considers that the robot is. Different from the ideal one only while vision corrects it
    private var correctedDistance : Distance = ArmSystemConstants.IDEAL_DISTANCE

    init {
        val unsafeTargets = ArmTarget.entries.filter { !isSafe(idealPositions.getValue(it)) || !isSafe(farPositions.getValue(it)) }
        Alert("The arm cannot reach $unsafeTargets", Alert.AlertType.kError).set(unsafeTargets.isNotEmpty())
    }

    override fun periodic() {
        updateSetpoint()

        Logger.recordOutput("${RobotTelemetry.ARM_SYSTEM_TAB}/Target", driverRequest?.name ?: "Idle")
        Logger.recordOutput("${RobotTelemetry.ARM_SYSTEM_TAB}/Is Holding", armGoal == null)
        Logger.recordOutput("${RobotTelemetry.ARM_SYSTEM_TAB}/Is Corrected With Vision", isCorrected())
        Logger.recordOutput("${RobotTelemetry.ARM_SYSTEM_TAB}/Corrected Distance (m)", correctedDistance.meters)
        Logger.recordOutput("${RobotTelemetry.ARM_SYSTEM_TAB}/Is At Target", isAtTarget())
        Logger.recordOutput("${RobotTelemetry.ARM_SYSTEM_TAB}/Pivot Setpoint (deg)", currentSetpoint.pivotAngle.degrees)
        Logger.recordOutput("${RobotTelemetry.ARM_SYSTEM_TAB}/Elevator Setpoint (in)", currentSetpoint.elevatorDisplacement.inches)
        Logger.recordOutput("${RobotTelemetry.ARM_SYSTEM_TAB}/Wrist Setpoint (deg)", currentSetpoint.wristAngle.degrees)
    }

    // --------------- ---------- --------------- //
    // --------------- KINEMATICS --------------- //
    // --------------- ---------- --------------- //

    /**
     * Converts a target on the field to what each mechanism must do. The names of the vectors are those of the document.
     *
     * @param distance From the tag to the center of the robot.
     */
    fun calculatePosition(target: ArmTarget, distance: Distance): ArmPosition {
        val tagToEndpoint = requireNotNull(target.endpoint) { "$target is a fixed target" }                         // t
        val tagToPivot = getTagToRobot(distance) + RobotTransformations.ROBOT_TO_PIVOT_IN_TAG_AXES                  // T1 + T2
        val wristToGamePiece =
            Translation2d(-RobotDimensions.WRIST_TO_GAME_PIECE_LENGTH.meters, Rotation2d(target.entranceAngle))     // g
        val pivotToWrist = tagToEndpoint - tagToPivot - wristToGamePiece                                            // e = r - g

        val pivotAngle = atan2(pivotToWrist.y, -pivotToWrist.x).radians // X is negated because the robot faces the tag
        val wristAngle = ArmSystemConstants.WRIST_OFFSET - target.entranceAngle - pivotAngle - ArmSystemConstants.WRIST_ZERO

        return ArmPosition(pivotAngle, pivotToWrist.norm.meters - RobotDimensions.ELEVATOR_MINIMUM_LENGTH,
            MathUtil.angleModulus(wristAngle.radians).radians)
    }

    private fun calculateAllPositions(distance: Distance): Map<ArmTarget, ArmPosition> =
        ArmTarget.entries.associateWith { it.fixedPosition ?: calculatePosition(it, distance) }

    /** (T1) The center of the robot is at floor level, below the tag */
    fun getTagToRobot(distance: Distance): Translation2d = Translation2d(distance.meters, -ArmSystemConstants.TAG_HEIGHT.meters)

    private fun isSafe(position: ArmPosition): Boolean =
        position.pivotAngle in SubsystemsMovementLimits.JOINT_POSITION_LIMITS &&
                position.elevatorDisplacement in SubsystemsMovementLimits.ELEVATOR_DISPLACEMENT_LIMITS &&
                position.wristAngle in getWristLimits(position.pivotAngle)

    /** With a low pivot, the wrist could hit the floor or the robot */
    private fun getWristLimits(pivotAngle: Angle): MeasureLimits<AngleUnit> =
        if (pivotAngle <= ArmSystemConstants.LOW_PIVOT_ANGLE) ArmSystemConstants.LOW_PIVOT_WRIST_LIMITS
        else ArmSystemConstants.WRIST_POSITION_LIMITS

    // --------------- -------- --------------- //
    // --------------- MOVEMENT --------------- //
    // --------------- -------- --------------- //

    /** Where the arm should end, or null if it must hold its position */
    private fun getGoal(): ArmPosition? {
        val target = driverRequest ?: return null
        val idealPosition = idealPositions.getValue(target).takeIf { isSafe(it) }
        if (target.fixedPosition != null) return idealPosition

        val error = alignmentError.get()

        // The arm cannot correct these errors, only the chassis can
        if (error.y.absoluteValue > ArmSystemConstants.LATERAL_TOLERANCE.meters ||
            error.rotation.degrees.absoluteValue > ArmSystemConstants.HEADING_TOLERANCE.degrees) return null

        // After a correction, half of the tolerance prevents changing back and forth when the error is close to the limit
        val tolerance = ArmSystemConstants.DISTANCE_TOLERANCE.meters / if (isCorrected()) 2.0 else 1.0

        if (error.x.absoluteValue <= tolerance) {
            moveCorrectedDistance(ArmSystemConstants.IDEAL_DISTANCE)
        } else if (robotSpeed.get() > ArmSystemConstants.MAXIMUM_VISION_SPEED) {
            // If the arm already left its fixed position, holding while the robot approaches would push it against the field
            if (armGoal == null && !isExtended()) return null
            correctedDistance = ArmSystemConstants.IDEAL_DISTANCE
        } else {
            val visionDistance = tagDistance.get()?.takeIf { isBetweenSavedPositions(target, calculatePosition(target, it)) }
            if (visionDistance != null) moveCorrectedDistance(visionDistance)
            else if (!isCorrected()) return null // Otherwise, a bad reading is ignored and the last correction stays
        }
        return if (isCorrected()) calculatePosition(target, correctedDistance).takeIf { isSafe(it) } else idealPosition
    }

    /** Rejects bad readings. From farther away, the pivot is lower, the elevator longer, and the wrist higher. */
    private fun isBetweenSavedPositions(target: ArmTarget, position: ArmPosition): Boolean {
        val ideal = idealPositions.getValue(target)
        val far = farPositions.getValue(target)

        return position.pivotAngle in far.pivotAngle..ideal.pivotAngle &&
                position.elevatorDisplacement in ideal.elevatorDisplacement..far.elevatorDisplacement &&
                position.wristAngle in ideal.wristAngle..far.wristAngle
    }

    /** Never faster than the robot can move while vision is used, so a bad reading between the saved positions does not swing the arm */
    private fun moveCorrectedDistance(newDistance: Distance) {
        val maximumChange = ArmSystemConstants.MAXIMUM_VISION_SPEED.metersPerSecond * RobotConstants.LOOP_TIME.seconds
        val change = newDistance.meters - correctedDistance.meters
        correctedDistance = if (change.absoluteValue <= maximumChange) newDistance
        else (correctedDistance.meters + change.coerceIn(-maximumChange, maximumChange)).meters
    }

    private fun isCorrected(): Boolean = correctedDistance != ArmSystemConstants.IDEAL_DISTANCE

    /** Decides which mechanisms can move on this loop. The others stay at their last setpoint. */
    private fun updateSetpoint() {
        val current = currentPosition.get()
        val newGoal = getGoal()
        if (newGoal == null && armGoal != null) currentSetpoint = current // Everything stops
        armGoal = newGoal
        if (newGoal == null) return

        val travel = ArmSystemConstants.ELEVATOR_TRAVEL_DISPLACEMENT.meters
        val goalDisplacement = newGoal.elevatorDisplacement.meters
        val wristLimits = getWristLimits(minOf(current.pivotAngle.degrees, newGoal.pivotAngle.degrees).degrees)

        val isPivotClose = isNear(newGoal.pivotAngle, current.pivotAngle, ArmSystemConstants.SMALL_PIVOT_MOVEMENT)
        val isRetracted = current.elevatorDisplacement.meters <=
                maxOf(goalDisplacement, travel) + ArmSystemConstants.ELEVATOR_TOLERANCE.meters
        val isWristSafe = current.wristAngle >= wristLimits.minimum - ArmSystemConstants.WRIST_TOLERANCE

        currentSetpoint = ArmPosition(
            // To a shorter extension, the elevator retracts first
            if (isWristSafe && (isRetracted || isPivotClose)) newGoal.pivotAngle else currentSetpoint.pivotAngle,
            // To a longer extension, the pivot moves first
            if (isPivotClose) newGoal.elevatorDisplacement
            else minOf(goalDisplacement, maxOf(currentSetpoint.elevatorDisplacement.meters, travel)).meters,
            wristLimits.coerceIn(newGoal.wristAngle) as Angle,
        )
    }

    private fun isExtended(): Boolean = currentPosition.get().elevatorDisplacement >
            ArmSystemConstants.ELEVATOR_TRAVEL_DISPLACEMENT + ArmSystemConstants.ELEVATOR_TOLERANCE

    private fun isNear(first: Angle, second: Angle, tolerance: Angle): Boolean =
        (first.degrees - second.degrees).absoluteValue <= tolerance.degrees

    // --------------- -------- --------------- //
    // --------------- COMMANDS --------------- //
    // --------------- -------- --------------- //

    /** Goes to [newTarget]. Those on the field wait for the chassis to be aligned. Use [ArmTarget.STOW] before driving away from them. */
    fun setTarget(newTarget: ArmTarget): Command = changeTarget(newTarget)

    /** Does nothing: the arm stops and stays wherever it is */
    fun setIdle(): Command = changeTarget(null)

    private fun changeTarget(newTarget: ArmTarget?): Command {
        return Runnable {
            if (driverRequest?.fixedPosition != null) armGoal = null // It did not start to move towards the field yet
            driverRequest = newTarget
            currentSetpoint = currentPosition.get()
            if (newTarget?.endpoint == null) correctedDistance = ArmSystemConstants.IDEAL_DISTANCE
            updateSetpoint() // So that the subsystems do not receive the previous setpoint
        }.InstantCommand(this)
    }

    fun getTarget(): ArmTarget? = driverRequest

    /** What the subsystems must follow on this loop. The wrist is relative to the elevator, like a motor mounted on it. */
    fun getCurrentSetpoint(): ArmPosition = currentSetpoint

    /** Use it instead of the wrist's setpoint **only** if its sensor measures from the horizontal, or if something keeps it level */
    fun getHorizontalWristSetpoint(): Angle =
        currentSetpoint.wristAngle + currentPosition.get().pivotAngle + ArmSystemConstants.WRIST_ZERO

    /** For a pivot with dynamic Motion Magic. It is slower with the elevator extended. */
    fun getPivotMotionTargets(): AngularMotionTargets =
        if (isExtended()) ArmSystemConstants.EXTENDED_PIVOT_MOTION_TARGETS
        else SubsystemsMotionTargets.JOINT_PRIMARY_MOTION_TARGETS

    fun isAtTarget(): Boolean {
        val goal = armGoal ?: return false
        val current = currentPosition.get()
        val robotDistance = ArmSystemConstants.IDEAL_DISTANCE.meters + alignmentError.get().x
        val isDistanceCorrect = driverRequest?.fixedPosition != null ||
                (correctedDistance.meters - robotDistance).absoluteValue <= ArmSystemConstants.DISTANCE_TOLERANCE.meters

        return isDistanceCorrect && isNear(goal.pivotAngle, current.pivotAngle, ArmSystemConstants.PIVOT_TOLERANCE) &&
                isNear(goal.wristAngle, current.wristAngle, ArmSystemConstants.WRIST_TOLERANCE) &&
                (goal.elevatorDisplacement - current.elevatorDisplacement).meters.absoluteValue <=
                ArmSystemConstants.ELEVATOR_TOLERANCE.meters
    }
}
