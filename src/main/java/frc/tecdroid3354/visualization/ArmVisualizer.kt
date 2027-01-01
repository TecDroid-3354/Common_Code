package frc.tecdroid3354.visualization

import edu.wpi.first.math.geometry.Rotation2d
import edu.wpi.first.math.geometry.Transform2d
import edu.wpi.first.math.geometry.Translation2d
import edu.wpi.first.units.measure.Distance
import edu.wpi.first.units.measure.LinearVelocity
import edu.wpi.first.wpilibj.util.Color8Bit
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.SubsystemBase
import edu.wpi.first.wpilibj2.command.button.CommandGenericHID
import frc.tecdroid3354.constants.ArmSystemConstants
import frc.tecdroid3354.constants.ArmVisualization
import frc.tecdroid3354.constants.RobotConstants
import frc.tecdroid3354.constants.RobotDimensions
import frc.tecdroid3354.constants.RobotTelemetry
import frc.tecdroid3354.constants.RobotTransformations
import frc.tecdroid3354.constants.SubsystemsMotionTargets
import frc.tecdroid3354.systems.ArmPosition
import frc.tecdroid3354.systems.ArmSystem
import frc.tecdroid3354.systems.ArmTarget
import frc.tecdroid3354.utils.InstantCommandIgnoreDisabled
import frc.tecdroid3354.utils.degrees
import frc.tecdroid3354.utils.degreesPerSecond
import frc.tecdroid3354.utils.meters
import frc.tecdroid3354.utils.metersPerSecond
import frc.tecdroid3354.utils.seconds
import frc.tecdroid3354.utils.simulation.VectorArrow
import org.littletonrobotics.junction.Logger
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d
import kotlin.math.absoluteValue

/**
 * Example of [ArmSystem] with the 2025 reef, to see its vectors in AdvantageScope. How to open it is in
 * docs/INVERSE_KINEMATICS_3DOF.md. Only for simulation: it does not move any subsystem, only an ideal arm without mass.
 *
 * Every position is measured from the center of the tag: X out of it, Y up.
 */
class ArmVisualizer(private val chassisSpeed: LinearVelocity = ArmVisualization.CHASSIS_SPEED):
    SubsystemBase(RobotTelemetry.ARM_VISUALIZATION_TAB) {
    private val controller = CommandGenericHID(ArmVisualization.CONTROLLER_PORT)
    private val canvas = LoggedMechanism2d(
        ArmVisualization.CANVAS_WIDTH.meters, ArmVisualization.CANVAS_HEIGHT.meters, ArmVisualization.CANVAS_COLOR)
    private val arrows = mutableMapOf<String, VectorArrow>()

    var idealArm: ArmPosition = ArmTarget.STOW.fixedPosition!!
        private set
    var distance: Distance = ArmSystemConstants.IDEAL_DISTANCE // From the tag to the center of the robot
        private set
    private var targetDistance: Distance = distance

    val armSystem: ArmSystem = ArmSystem(
        currentPosition = { idealArm },
        alignmentError = { Transform2d((distance - ArmSystemConstants.IDEAL_DISTANCE).meters, 0.0, Rotation2d.kZero) },
        robotSpeed = { if (distance == targetDistance) 0.0.metersPerSecond else chassisSpeed },
        tagDistance = { distance },
    )

    init {
        drawReef()
    }

    /** The keys are the numbers of the keyboard. Button 10 is the key 0. */
    fun configureBindings() {
        controller.button(1).onTrue(armSystem.setTarget(ArmTarget.L1))
        controller.button(2).onTrue(armSystem.setTarget(ArmTarget.L2))
        controller.button(3).onTrue(armSystem.setTarget(ArmTarget.L3))
        controller.button(4).onTrue(armSystem.setTarget(ArmTarget.L4))
        controller.button(5).onTrue(armSystem.setTarget(ArmTarget.STOW))
        controller.button(6).onTrue(moveRobotTo(ArmSystemConstants.FAR_DISTANCE))
        controller.button(7).onTrue(moveRobotTo(ArmSystemConstants.IDEAL_DISTANCE))

        controller.button(8).onTrue(armSystem.setTarget(ArmTarget.INTAKE))
        controller.button(9).onTrue(armSystem.setTarget(ArmTarget.HOME))
        controller.button(10).onTrue(armSystem.setIdle())
    }

    private fun moveRobotTo(newDistance: Distance): Command =
        Runnable { targetDistance = newDistance }.InstantCommandIgnoreDisabled(this)

    override fun periodic() {
        distance = moveTowards(distance.meters, targetDistance.meters, chassisSpeed.metersPerSecond).meters
        moveIdealArm(armSystem.getCurrentSetpoint())

        drawChassis()
        drawVectors()
        Logger.recordOutput(RobotTelemetry.ARM_VISUALIZATION_TAB, canvas)
    }

    private fun moveIdealArm(setpoint: ArmPosition) {
        val pivotSpeed = armSystem.getPivotMotionTargets().cruiseVelocity.degreesPerSecond
        val wristSpeed = SubsystemsMotionTargets.JOINT_PRIMARY_MOTION_TARGETS.cruiseVelocity.degreesPerSecond // PLACEHOLDER
        val elevatorSpeed = SubsystemsMotionTargets.ELEVATOR_PRIMARY_MOTION_TARGETS.cruiseVelocity.metersPerSecond

        idealArm = ArmPosition(
            moveTowards(idealArm.pivotAngle.degrees, setpoint.pivotAngle.degrees, pivotSpeed).degrees,
            moveTowards(idealArm.elevatorDisplacement.meters, setpoint.elevatorDisplacement.meters, elevatorSpeed).meters,
            moveTowards(idealArm.wristAngle.degrees, setpoint.wristAngle.degrees, wristSpeed).degrees,
        )
    }

    private fun moveTowards(current: Double, target: Double, speed: Double): Double {
        val step = speed * RobotConstants.LOOP_TIME.seconds
        return if ((target - current).absoluteValue <= step) target else current + (target - current).coerceIn(-step, step)
    }

    // --------------- ------- --------------- //
    // --------------- DRAWING --------------- //
    // --------------- ------- --------------- //

    /** The joints of the arm: pivot, wrist, game piece, and where the wrist points. Calculated back from the mechanisms. */
    fun getJoints(position: ArmPosition): List<Translation2d> {
        /** 0 degrees is the front of the robot, which faces the tag */
        fun vector(length: Distance, degrees: Double) = Translation2d(-length.meters, Rotation2d.fromDegrees(-degrees))
        val wristAngle = position.pivotAngle.degrees + position.wristAngle.degrees + ArmSystemConstants.WRIST_ZERO.degrees

        val pivot = armSystem.getTagToRobot(distance) + RobotTransformations.ROBOT_TO_PIVOT_IN_TAG_AXES
        val wrist = pivot + vector(RobotDimensions.ELEVATOR_MINIMUM_LENGTH + position.elevatorDisplacement, position.pivotAngle.degrees)
        val gamePiece = wrist + vector(RobotDimensions.WRIST_TO_GAME_PIECE_LENGTH, wristAngle - ArmSystemConstants.WRIST_OFFSET.degrees)
        return listOf(pivot, wrist, gamePiece, wrist + vector(RobotDimensions.WRIST_TO_GAME_PIECE_LENGTH, wristAngle))
    }

    private fun drawVectors() {
        val tag = Translation2d()
        val robot = armSystem.getTagToRobot(distance)
        val pivot = robot + RobotTransformations.ROBOT_TO_PIVOT_IN_TAG_AXES
        val endpoint = armSystem.getTarget()?.endpoint

        draw("T1", tag, robot, ArmVisualization.KNOWN_VECTORS_COLOR)
        draw("T2", robot, pivot, ArmVisualization.KNOWN_VECTORS_COLOR)
        if (endpoint != null) {
            draw("t", tag, endpoint, ArmVisualization.KNOWN_VECTORS_COLOR)
            draw("F", robot, endpoint, ArmVisualization.F_AND_G_COLOR)
            draw("r", pivot, endpoint, ArmVisualization.R_COLOR)
        } else listOf("t", "F", "r").forEach { arrows[it]?.hide() }

        val (_, wrist, gamePiece, wristTip) = getJoints(armSystem.getCurrentSetpoint())
        draw("e", pivot, wrist, ArmVisualization.E_COLOR, ArmVisualization.THICK_LINE)
        draw("g", wrist, gamePiece, ArmVisualization.F_AND_G_COLOR, ArmVisualization.THICK_LINE)
        draw("w", wrist, wristTip, ArmVisualization.W_COLOR, ArmVisualization.THICK_LINE)

        val (_, measuredWrist, measuredGamePiece, measuredWristTip) = getJoints(idealArm)
        draw("Measured e", pivot, measuredWrist, ArmVisualization.MEASURED_COLOR)
        draw("Measured g", measuredWrist, measuredGamePiece, ArmVisualization.MEASURED_COLOR)
        draw("Measured w", measuredWrist, measuredWristTip, ArmVisualization.MEASURED_COLOR)
    }

    private fun drawChassis() {
        val halfLength = RobotDimensions.ROBOT_LENGTH.meters / 2.0
        val height = RobotDimensions.BUMPERS_HEIGHT.meters
        val corners = listOf(Translation2d(-halfLength, 0.0), Translation2d(-halfLength, height),
            Translation2d(halfLength, height), Translation2d(halfLength, 0.0)).map { armSystem.getTagToRobot(distance) + it }

        corners.forEachIndexed { index, corner ->
            draw("Chassis $index", corner, corners[(index + 1) % corners.size], ArmVisualization.KNOWN_VECTORS_COLOR, hasHead = false)
        }
    }

    private fun drawReef() {
        ArmVisualization.REEF_LINES.forEachIndexed { index, (start, end) ->
            draw("Reef $index", start, end, ArmVisualization.FIELD_COLOR, hasHead = false)
        }
        val halfTag = Translation2d(0.0, ArmVisualization.TAG_SIZE.meters / 2.0)
        draw("Tag", -halfTag, halfTag, ArmVisualization.TAG_COLOR, hasHead = false)
    }

    private fun draw(name: String, start: Translation2d, end: Translation2d, color: Color8Bit,
                     lineWidth: Double = ArmVisualization.THIN_LINE, hasHead: Boolean = true) {
        arrows.getOrPut(name) { VectorArrow(canvas, name, color, lineWidth, hasHead) }
            .update(ArmVisualization.TAG_ON_CANVAS + start, end - start)
    }
}
