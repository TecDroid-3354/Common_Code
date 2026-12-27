package frc.tecdroid3354.systems

import edu.wpi.first.math.MathUtil
import edu.wpi.first.math.geometry.Translation2d
import edu.wpi.first.math.util.Units
import edu.wpi.first.units.AngleUnit
import edu.wpi.first.units.measure.Angle
import edu.wpi.first.units.measure.Distance
import edu.wpi.first.wpilibj.util.Color8Bit
import frc.tecdroid3354.constants.ArmSystemConstants
import frc.tecdroid3354.constants.ArmVisualization
import frc.tecdroid3354.constants.RobotDimensions
import frc.tecdroid3354.constants.RobotTelemetry
import frc.tecdroid3354.constants.RobotTransformations
import frc.tecdroid3354.constants.SubsystemsMotionTargets
import frc.tecdroid3354.constants.SubsystemsMovementLimits
import frc.tecdroid3354.utils.controlProfiles.AngularMotionTargets
import frc.tecdroid3354.utils.degrees
import frc.tecdroid3354.utils.meters
import frc.tecdroid3354.utils.radians
import frc.tecdroid3354.utils.safety.MeasureLimits
import frc.tecdroid3354.visualization.ArmCanvas
import org.littletonrobotics.junction.Logger
import kotlin.math.absoluteValue
import kotlin.math.cos
import kotlin.math.sin

/**
 * A limitation between mechanisms: while the pivot is inside [pivotRange], the wrist must stay inside [wristLimits]. Use it for
 * collisions with the floor or with the robot that the limits of each mechanism cannot prevent.
 *
 * @param name Shown in the logs when a target breaks this rule.
 * @param pivotRange From the horizontal. Include a margin of some degrees, since the pivot can overshoot.
 * @param wristLimits From [ArmSystemConstants.WRIST_ZERO], as the sensor of the wrist measures them.
 */
data class ArmRule(
    val name: String,
    val pivotRange: MeasureLimits<AngleUnit>,
    val wristLimits: MeasureLimits<AngleUnit>,
) {
    fun isBrokenBy(position: ArmPosition): Boolean =
        position.pivotAngle in pivotRange && position.wristAngleFromElevator !in wristLimits

    /** True if the pivot touches [pivotRange] at any moment while moving from [start] to [end], in any direction */
    fun appliesBetween(start: Angle, end: Angle): Boolean =
        minOf(start.degrees, end.degrees) <= Units.radiansToDegrees(pivotRange.maximum.baseUnitMagnitude()) &&
                maxOf(start.degrees, end.degrees) >= Units.radiansToDegrees(pivotRange.minimum.baseUnitMagnitude())
}

/**
 * Where the three mechanisms are, or where they should be.
 *
 * The wrist is always stored relative to the elevator, since collisions depend on that angle. It is measured from
 * [ArmSystemConstants.WRIST_ZERO]. If the sensor of the real wrist measures from the horizontal, create the position with
 * [fromHorizontalWrist].
 */
data class ArmPosition(
    val pivotAngle: Angle,
    val elevatorDisplacement: Distance,
    val wristAngleFromElevator: Angle,
) {
    /** True if each mechanism is inside its own limits */
    val isWithinLimits: Boolean =
        pivotAngle in SubsystemsMovementLimits.JOINT_POSITION_LIMITS &&
                elevatorDisplacement in SubsystemsMovementLimits.ELEVATOR_DISPLACEMENT_LIMITS &&
                wristAngleFromElevator in ArmSystemConstants.WRIST_POSITION_LIMITS

    /**
     * (e) From the pivot to the wrist: X out of the tag, Y up. Unlike [ArmVectors.pivotToWrist], this one is calculated back from the
     * mechanisms. If both are different, a mechanism is not following the conventions of the angles or displacement.
     */
    val pivotToWrist: Translation2d
        get() = vectorFromHorizontal(pivotAngle.radians,
            RobotDimensions.ELEVATOR_MINIMUM_LENGTH.meters + elevatorDisplacement.meters)

    /** (w) Where the wrist points, also calculated back from the mechanisms */
    val wrist: Translation2d
        get() = getWristToGamePiece(wristOffset = null)

    /**
     * (g) From the wrist to the game piece, also calculated back from the mechanisms.
     *
     * @param wristOffset The same one that was given to the solver. Null is 0 degrees.
     */
    fun getWristToGamePiece(wristOffset: Angle?): Translation2d = vectorFromHorizontal(
        toHorizontalWrist(pivotAngle, wristAngleFromElevator).radians - (wristOffset?.radians ?: 0.0),
        RobotDimensions.WRIST_TO_GAME_PIECE_LENGTH.meters)

    /** The [rules] between mechanisms that this position does not respect. Empty if it is safe. */
    fun getBrokenRules(rules: List<ArmRule> = ArmSystemConstants.COLLISION_RULES): List<ArmRule> =
        rules.filter { it.isBrokenBy(this) }

    companion object {
        /** @param wristAngle From the horizontal, not from the elevator. */
        fun fromHorizontalWrist(pivotAngle: Angle, elevatorDisplacement: Distance, wristAngle: Angle): ArmPosition =
            ArmPosition(pivotAngle, elevatorDisplacement,
                MathUtil.angleModulus(wristAngle.radians - pivotAngle.radians - ArmSystemConstants.WRIST_ZERO.radians).radians)

        /** The opposite of [fromHorizontalWrist]: where the wrist points, measured from the horizontal */
        fun toHorizontalWrist(pivotAngle: Angle, wristAngleFromElevator: Angle): Angle =
            (pivotAngle.degrees + ArmSystemConstants.WRIST_ZERO.degrees + wristAngleFromElevator.degrees).degrees

        /** X is negated because 0 degrees is the front of the robot, which points towards the tag */
        private fun vectorFromHorizontal(angleRadians: Double, lengthMeters: Double): Translation2d =
            Translation2d(-lengthMeters * cos(angleRadians), lengthMeters * sin(angleRadians))
    }
}

/** What the arm is doing, mainly for the logs */
enum class ArmMotionPhase {
    /** There is no safe target. Every mechanism holds its position, even if the elevator is extended. */
    WAITING,
    /** The pivot waits for the elevator to retract, or for the wrist to leave a position that would collide */
    PREPARING,
    /** The pivot moves, and the elevator does not extend until it is close */
    PIVOTING,
    /** The pivot is practically there. The elevator and the wrist finish their movement. */
    FINISHING,
    AT_TARGET
}

/**
 * What to command on this loop. The values change while the arm moves, so send them on every loop.
 *
 * There are two values for the wrist. **Use only one**, depending on how it is built:
 * - [wristAngleFromElevator]: the motor or its encoder are mounted on the elevator and rotate with it.
 * - [wristAngle]: something keeps the wrist level when the pivot moves, or its sensor measures from the horizontal.
 *
 * @param pivotMotionTargets For a pivot with dynamic Motion Magic (newSubsystemMotionTargets of its request). Slower when the elevator
 * is extended.
 */
data class ArmSetpoints(
    val pivotAngle: Angle,
    val pivotMotionTargets: AngularMotionTargets,
    val elevatorDisplacement: Distance,
    val wristAngleFromElevator: Angle,
    val wristAngle: Angle,
    val phase: ArmMotionPhase,
)

/**
 * Decides the order in which the mechanisms move. The complete explanation is in docs/INVERSE_KINEMATICS_3DOF.md.
 *
 * It does not use timers or a fixed sequence. On every loop, it compares the *measured* position with the target:
 * - **To a shorter extension, the elevator retracts first**, directly to its target, and then the pivot moves. The pivot going down with
 *   the elevator extended would push the end effector forward, against the field.
 * - **To a longer extension, the pivot moves first**, and the elevator waits where it is.
 * - If the chassis may move, the elevator also retracts to [travelDisplacement] before the pivot moves.
 * - The pivot does not cross the range of a rule until the wrist respects it, and the wrist respects it until the pivot leaves.
 *
 * **Not connected to the example robot.** Tested with a simple simulation (see ArmMotionPlannerTest), never on a real mechanism.
 */
class ArmMotionPlanner(
    private val rules: List<ArmRule> = ArmSystemConstants.COLLISION_RULES,
    private val travelDisplacement: Distance = ArmSystemConstants.ELEVATOR_TRAVEL_DISPLACEMENT,
    private val smallPivotMovement: Angle = ArmSystemConstants.SMALL_PIVOT_MOVEMENT,
) {
    // Where a mechanism stopped. Saved only once per stop: holding the measured position of every loop would let gravity slowly
    // lower the arm.
    private var heldPivotAngle: Angle? = null
    private var heldElevatorDisplacement: Distance? = null
    private var heldWristAngle: Angle? = null

    // Separated, so that each one can be hidden in AdvantageScope
    private val setpointCanvas = ArmCanvas("${RobotTelemetry.ARM_SYSTEM_TAB}/Motion/Setpoint Vectors")
    private val measuredCanvas = ArmCanvas("${RobotTelemetry.ARM_SYSTEM_TAB}/Motion/Measured Vectors")

    /**
     * To reach a target near an AprilTag. Call it with a new solution on every loop, and the arm will follow the target while the robot
     * approaches. The arm holds its position if [solution] is null or not safe, for example if the chassis
     * stops being aligned. While it scores, the chassis barely moves, so it does not retract by itself: when the driver releases the
     * scoring button, use the other [update] to go to the idle position.
     *
     * @param current The measured position of the mechanisms, not their last target.
     */
    fun update(solution: ArmSolution?, current: ArmPosition): ArmSetpoints =
        update(solution?.takeIf { it.isSafeToMove }?.position, current, canExtend = true, solution?.vectors?.wristOffset)

    /**
     * To reach any position, such as a preset to store the arm.
     *
     * @param target Where to go, or null to hold the position. If it is outside the limits or breaks a rule, the arm also holds.
     * @param current The measured position of the mechanisms, not their last target.
     * @param canExtend False if the chassis may move freely: the elevator goes to [travelDisplacement] or less before the pivot moves,
     * and stays there. True only if the chassis is still, or moves slowly in front of its tag.
     * @param wristOffset Only to draw the game piece, it does not change the setpoints. Null is 0 degrees.
     */
    fun update(target: ArmPosition?, current: ArmPosition, canExtend: Boolean, wristOffset: Angle? = null): ArmSetpoints {
        val setpoints = calculateSetpoints(target, current, canExtend)
        log(setpoints, current, wristOffset)
        return setpoints
    }

    private fun calculateSetpoints(target: ArmPosition?, current: ArmPosition, canExtend: Boolean): ArmSetpoints {
        if (target == null || !target.isWithinLimits || target.getBrokenRules(rules).isNotEmpty()) return hold(current)

        // Null if two rules contradict each other, so there is no safe way to go through
        val wristLimits = getWristLimitsBetween(current.pivotAngle, target.pivotAngle) ?: return hold(current)

        heldWristAngle = null

        val pivotError = (target.pivotAngle.degrees - current.pivotAngle.degrees).absoluteValue
        val isPivotClose = pivotError <= smallPivotMovement.degrees
        val elevatorTolerance = ArmSystemConstants.ELEVATOR_TOLERANCE.meters
        val isElevatorShort = current.elevatorDisplacement.meters <= travelDisplacement.meters + elevatorTolerance
        val isElevatorRetracted = current.elevatorDisplacement.meters <= target.elevatorDisplacement.meters + elevatorTolerance

        // Without the tolerance, a wrist resting slightly outside the limit would stop the pivot forever
        val wristTolerance = ArmSystemConstants.WRIST_TOLERANCE.degrees
        val isWristSafe = current.wristAngleFromElevator.degrees in
                (wristLimits.start - wristTolerance)..(wristLimits.endInclusive + wristTolerance)

        val canPivotMove = isWristSafe && (isPivotClose || isElevatorShort || (canExtend && isElevatorRetracted))
        if (canPivotMove) heldPivotAngle = null

        // Retracting is always safe, but extending must wait for the pivot
        val mustWaitExtended = canExtend && !isPivotClose && !isElevatorShort &&
                target.elevatorDisplacement.meters > current.elevatorDisplacement.meters
        val elevatorSetpoint = when {
            mustWaitExtended -> holdElevator(current)
            canExtend && (isPivotClose || !isElevatorShort) -> target.elevatorDisplacement
            else -> minOf(target.elevatorDisplacement.meters, travelDisplacement.meters).meters
        }
        if (!mustWaitExtended) heldElevatorDisplacement = null

        return createSetpoints(
            pivotAngle = if (canPivotMove) target.pivotAngle else holdPivot(current),
            elevatorDisplacement = elevatorSetpoint,
            wristAngleFromElevator = target.wristAngleFromElevator.degrees.coerceIn(wristLimits).degrees,
            current = current,
            phase = when {
                isAtTarget(target, current) -> ArmMotionPhase.AT_TARGET
                !canPivotMove -> ArmMotionPhase.PREPARING
                !isPivotClose -> ArmMotionPhase.PIVOTING
                else -> ArmMotionPhase.FINISHING
            },
        )
    }

    /** Forgets where the arm stopped. Call it when something else moved the arm, such as manual control or homing. */
    fun reset() {
        heldPivotAngle = null
        heldElevatorDisplacement = null
        heldWristAngle = null
    }

    private fun hold(current: ArmPosition): ArmSetpoints {
        val wrist = heldWristAngle ?: current.wristAngleFromElevator.also { heldWristAngle = it }

        return createSetpoints(holdPivot(current), holdElevator(current), wrist, current, ArmMotionPhase.WAITING)
    }

    private fun holdPivot(current: ArmPosition): Angle =
        heldPivotAngle ?: current.pivotAngle.also { heldPivotAngle = it }

    private fun holdElevator(current: ArmPosition): Distance =
        heldElevatorDisplacement ?: current.elevatorDisplacement.also { heldElevatorDisplacement = it }

    /** The limits of the wrist, in degrees, that respect every rule that the pivot touches between [start] and [end] */
    private fun getWristLimitsBetween(start: Angle, end: Angle): ClosedFloatingPointRange<Double>? {
        val limits = rules.filter { it.appliesBetween(start, end) }.map { it.wristLimits } + ArmSystemConstants.WRIST_POSITION_LIMITS
        val minimum = limits.maxOf { Units.radiansToDegrees(it.minimum.baseUnitMagnitude()) }
        val maximum = limits.minOf { Units.radiansToDegrees(it.maximum.baseUnitMagnitude()) }

        return if (minimum <= maximum) minimum..maximum else null
    }

    private fun isAtTarget(target: ArmPosition, current: ArmPosition): Boolean =
        (target.pivotAngle.degrees - current.pivotAngle.degrees).absoluteValue <= ArmSystemConstants.PIVOT_TOLERANCE.degrees &&
                (target.elevatorDisplacement.meters - current.elevatorDisplacement.meters).absoluteValue <=
                ArmSystemConstants.ELEVATOR_TOLERANCE.meters &&
                (target.wristAngleFromElevator.degrees - current.wristAngleFromElevator.degrees).absoluteValue <=
                ArmSystemConstants.WRIST_TOLERANCE.degrees

    private fun createSetpoints(pivotAngle: Angle, elevatorDisplacement: Distance, wristAngleFromElevator: Angle,
                                current: ArmPosition, phase: ArmMotionPhase): ArmSetpoints {
        val isExtended = current.elevatorDisplacement.meters > travelDisplacement.meters + ArmSystemConstants.ELEVATOR_TOLERANCE.meters

        return ArmSetpoints(
            pivotAngle = pivotAngle,
            pivotMotionTargets = if (isExtended) ArmSystemConstants.EXTENDED_PIVOT_MOTION_TARGETS
                else SubsystemsMotionTargets.JOINT_PRIMARY_MOTION_TARGETS,
            elevatorDisplacement = elevatorDisplacement,
            wristAngleFromElevator = wristAngleFromElevator,
            // With the measured pivot, so that the angle from the elevator is also respected while the pivot moves
            wristAngle = ArmPosition.toHorizontalWrist(current.pivotAngle, wristAngleFromElevator),
            phase = phase,
        )
    }

    private fun log(setpoints: ArmSetpoints, current: ArmPosition, wristOffset: Angle?) {
        Logger.recordOutput("${RobotTelemetry.ARM_SYSTEM_TAB}/Motion/Phase", setpoints.phase)
        Logger.recordOutput("${RobotTelemetry.ARM_SYSTEM_TAB}/Motion/Pivot Setpoint (deg)", setpoints.pivotAngle.degrees)
        Logger.recordOutput("${RobotTelemetry.ARM_SYSTEM_TAB}/Motion/Elevator Setpoint (m)", setpoints.elevatorDisplacement.meters)
        Logger.recordOutput("${RobotTelemetry.ARM_SYSTEM_TAB}/Motion/Wrist Setpoint From Elevator (deg)",
            setpoints.wristAngleFromElevator.degrees)

        val setpoint = ArmPosition(setpoints.pivotAngle, setpoints.elevatorDisplacement, setpoints.wristAngleFromElevator)
        drawVectors(setpointCanvas, setpoint, wristOffset, ArmVisualization.SETPOINT_COLOR, ArmVisualization.NORMAL_LINE)
        drawVectors(measuredCanvas, current, wristOffset, ArmVisualization.MEASURED_COLOR, ArmVisualization.THIN_LINE)
    }

    /** Draws e, g and w, calculated back from the mechanisms. Compare them with the ones that [ArmSystem] draws. */
    private fun drawVectors(canvas: ArmCanvas, position: ArmPosition, wristOffset: Angle?, color: Color8Bit, lineWidth: Double) {
        val pivot = ArmCanvas.robot + RobotTransformations.ROBOT_TO_PIVOT_IN_TAG_AXES
        val wrist = pivot + position.pivotToWrist

        canvas.drawVector("e", pivot, position.pivotToWrist, color, lineWidth)
        canvas.drawVector("g", wrist, position.getWristToGamePiece(wristOffset), color, lineWidth)
        canvas.drawVector("w", wrist, position.wrist, color, lineWidth)
        canvas.log()
    }
}
