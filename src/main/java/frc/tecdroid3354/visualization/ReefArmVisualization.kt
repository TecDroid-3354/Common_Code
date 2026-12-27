package frc.tecdroid3354.visualization

import edu.wpi.first.math.geometry.Rotation2d
import edu.wpi.first.math.geometry.Translation2d
import edu.wpi.first.units.measure.Angle
import edu.wpi.first.units.measure.Distance
import edu.wpi.first.units.measure.LinearVelocity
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
import frc.tecdroid3354.constants.SubsystemsPresetTargets
import frc.tecdroid3354.systems.ArmMotionPlanner
import frc.tecdroid3354.systems.ArmPosition
import frc.tecdroid3354.systems.ArmPoseSource
import frc.tecdroid3354.systems.ArmSetpoints
import frc.tecdroid3354.systems.ArmSolution
import frc.tecdroid3354.systems.ArmSystem
import frc.tecdroid3354.systems.ArmTarget
import frc.tecdroid3354.systems.ChassisAlignment
import frc.tecdroid3354.utils.degrees
import frc.tecdroid3354.utils.degreesPerSecond
import frc.tecdroid3354.utils.inches
import frc.tecdroid3354.utils.meters
import frc.tecdroid3354.utils.metersPerSecond
import frc.tecdroid3354.utils.radians
import frc.tecdroid3354.utils.seconds
import org.littletonrobotics.junction.Logger
import kotlin.math.absoluteValue
import kotlin.math.sign
import kotlin.math.tan

/**
 * One face of the 2025 REEFSCAPE reef, seen from the side. The heights, insets and the angle of the branches come from section 5.3 of
 * the game manual, and the height of the tag from section 5.8. The manual measures the height and inset of the highest point of each
 * branch.
 */
internal object Reef {
    val TAG_HEIGHT              : Distance = (6.875 + 10.5 / 2.0).inches    // Bottom of the panel + half of the panel
    val TROUGH_HEIGHT           : Distance = 18.0.inches                    // Front edge
    val CORAL_DIAMETER          : Distance = 4.5.inches
    val BRANCH_ANGLE            : Angle = 35.0.degrees                      // L2 and L3. L4 is vertical

    // The arm drops the CORAL from here. If the end effector goes into the branch, it can get stuck when the arm moves
    val ENDPOINT_DISTANCE       : Distance = 0.15.meters

    // Only for the drawing, they do not change the solutions
    val PIPE_INSET              : Distance = 0.307.meters                   // Approximate, from maple-sim's 2025 reef
    val L4_BEND_HEIGHT          : Distance = 1.4.meters                     // PLACEHOLDER: not in the manual

    /** @param inset How far behind the tag the point is. */
    fun fromTag(inset: Distance, heightFromFloor: Distance): Translation2d =
        Translation2d(-inset.meters, heightFromFloor.meters - TAG_HEIGHT.meters)

    /**
     * Every part of the reef as connected points, from the tag. The shape of the trough and the bend of L4 are simplified, because the
     * manual does not have their dimensions.
     */
    val SHAPES: Map<String, List<Translation2d>> by lazy {
        val floor = 0.0.meters
        val face = 0.0.meters
        val bendStart = fromTag(PIPE_INSET, L4_BEND_HEIGHT)

        /** How much a branch goes up between the pipe and [x] */
        fun branchRise(x: Double) = (x - bendStart.x) * tan(BRANCH_ANGLE.radians)
        fun branch(tip: Translation2d) = listOf(Translation2d(bendStart.x, tip.y - branchRise(tip.x)), tip)
        val l4 = ReefLevel.L4.scoringPoint

        mapOf(
            "Base" to listOf(fromTag(face, floor), fromTag(face, TROUGH_HEIGHT), fromTag(PIPE_INSET, TROUGH_HEIGHT)),
            "Pipe and L4 branch" to listOf(fromTag(PIPE_INSET, floor), bendStart, Translation2d(l4.x, bendStart.y + branchRise(l4.x)), l4),
            "L2 branch" to branch(ReefLevel.L2.scoringPoint),
            "L3 branch" to branch(ReefLevel.L3.scoringPoint),
        )
    }
}

/**
 * What the arm must do at each level. The CORAL goes to the [scoringPoint], but the arm stops [Reef.ENDPOINT_DISTANCE] before it, in the
 * direction from which it arrives.
 *
 * @param button Keys 1 to 4, see [ReefArmVisualization.configureBindings].
 * @param inset How far behind the tag the [scoringPoint] is.
 * @param entranceAngle Theta in the document. In L2 and L3, it is the angle of the branches.
 */
internal enum class ReefLevel(val button: Int, inset: Distance, heightFromFloor: Distance, entranceAngle: Angle) {
    // PLACEHOLDER: the manual does not have a point for L1. This one is inside the trough, one CORAL diameter above its edge
    L1(1, 0.1.meters, Reef.TROUGH_HEIGHT + Reef.CORAL_DIAMETER, 15.0.degrees),
    L2(2, 1.625.inches, 31.875.inches, Reef.BRANCH_ANGLE),
    L3(3, 1.625.inches, 47.625.inches, Reef.BRANCH_ANGLE),
    L4(4, 1.125.inches, 72.0.inches, 30.0.degrees);

    /** The highest point of the branch, from the tag. In L1, a point inside the trough. */
    val scoringPoint: Translation2d = Reef.fromTag(inset, heightFromFloor)

    // Tag 18 is one of the reef. It is not used here, because the example already knows the distance from the tag
    val target = ArmTarget(tagId = 18, entranceAngle = entranceAngle,
        tagToEndpoint = scoringPoint + Translation2d(Reef.ENDPOINT_DISTANCE.meters, Rotation2d(entranceAngle)))

    /**
     * The solution for a robot in front of the tag, without lateral or heading errors.
     *
     * @param distance From the tag to the center of the robot.
     */
    fun solve(distance: Distance = ReefArmVisualization.IDEAL_DISTANCE): ArmSolution =
        ArmSystem.solve(target, ReefArmVisualization.getTagToRobot(distance), ArmPoseSource.VISION,
            ChassisAlignment(distance - ReefArmVisualization.IDEAL_DISTANCE, 0.0.meters, 0.0.degrees), ArmSystemConstants.WRIST_OFFSET)
}

/**
 * Example to see in AdvantageScope what [ArmSystem] and [ArmMotionPlanner] calculate for each level of the 2025 reef. How to open it is
 * explained in docs/INVERSE_KINEMATICS_3DOF.md.
 *
 * **It is only math**: it does not use or move any subsystem, sensor or simulated motor. The robot only moves in the drawing, straight
 * towards the tag or away from it. To see the planner working, an ideal arm follows its setpoints at constant speed.
 *
 * It is a [SubsystemBase] only to be updated on every loop. It is not part of the robot, and is only created in simulation.
 */
class ReefArmVisualization : SubsystemBase("Reef Arm Visualization") {
    private val controller = CommandGenericHID(CONTROLLER_PORT)
    private val planner = ArmMotionPlanner()
    private val canvas = ArmCanvas("${RobotTelemetry.ARM_VISUALIZATION_TAB}/Reef")

    /** Null when the arm is in idle, or going there */
    internal var selectedLevel: ReefLevel? = null
        private set
    internal var idealArm: ArmPosition = IDLE_POSITION
        private set

    /** From the tag to the center of the robot */
    internal var distance: Distance = IDEAL_DISTANCE
        private set
    private var targetDistance: Distance = IDEAL_DISTANCE

    init {
        drawReef()
    }

    /**
     * Press 1, 2, 3 or 4 to go to that level of the reef, and 5 to go to the idle position. The arm stays there until another key is
     * pressed, to look at it calmly. It also works with the robot disabled.
     *
     * Press 6 to move the robot away from the reef, and 7 to return to the ideal distance. The arm can move at the same time.
     *
     * In a real robot, the driver should hold the button instead, and releasing it should command the idle position.
     */
    fun configureBindings() {
        ReefLevel.entries.forEach { controller.button(it.button).onTrue(goTo(it)) }
        controller.button(IDLE_BUTTON).onTrue(goTo(null))

        controller.button(FAR_BUTTON).onTrue(driveTo(FAR_DISTANCE))
        controller.button(IDEAL_DISTANCE_BUTTON).onTrue(driveTo(IDEAL_DISTANCE))
    }

    /** @param level Null to go to the idle position. */
    private fun goTo(level: ReefLevel?): Command = runOnce { selectedLevel = level }.ignoringDisable(true)

    private fun driveTo(newDistance: Distance): Command = runOnce { targetDistance = newDistance }.ignoringDisable(true)

    override fun periodic() {
        distance = moveTowards(distance.meters, targetDistance.meters, CHASSIS_SPEED.metersPerSecond).meters
        ArmCanvas.moveRobot(getTagToRobot(distance))

        val solution = selectedLevel?.solve(distance)

        val setpoints = if (solution != null) {
            ArmSystem.log(solution)
            planner.update(solution, idealArm)
        } else {
            ArmSystem.hideVectors()
            planner.update(IDLE_POSITION, idealArm, canExtend = false, ArmSystemConstants.WRIST_OFFSET)
        }
        idealArm = moveIdealArm(setpoints)

        Logger.recordOutput("${RobotTelemetry.ARM_VISUALIZATION_TAB}/Target", selectedLevel?.name ?: "Idle")
        Logger.recordOutput("${RobotTelemetry.ARM_VISUALIZATION_TAB}/Distance From Tag (m)", distance.meters)
        // While the robot moves, it must stay close to 0. It is only large while the arm goes to another level
        getEndpointError()?.let { Logger.recordOutput("${RobotTelemetry.ARM_VISUALIZATION_TAB}/Endpoint Error (cm)", it.meters * 100.0) }
        drawRobot()
        canvas.log()
    }

    /** How far the game piece is from the target of the reef, which does not move. Null in the idle position. */
    internal fun getEndpointError(): Distance? {
        val target = selectedLevel?.target?.tagToEndpoint ?: return null
        val tagToPivot = getTagToRobot(distance) + RobotTransformations.ROBOT_TO_PIVOT_IN_TAG_AXES
        val tagToGamePiece = tagToPivot + idealArm.pivotToWrist + idealArm.getWristToGamePiece(ArmSystemConstants.WRIST_OFFSET)
        return tagToGamePiece.getDistance(target).meters
    }

    /** Where an arm without mass or inertia would be on the next loop */
    private fun moveIdealArm(setpoints: ArmSetpoints): ArmPosition {
        val pivotSpeed = setpoints.pivotMotionTargets.cruiseVelocity.degreesPerSecond
        // PLACEHOLDER: there is no wrist in the project, so it uses the normal speed of the pivot
        val wristSpeed = SubsystemsMotionTargets.JOINT_PRIMARY_MOTION_TARGETS.cruiseVelocity.degreesPerSecond
        val elevatorSpeed = SubsystemsMotionTargets.ELEVATOR_PRIMARY_MOTION_TARGETS.cruiseVelocity.metersPerSecond

        return ArmPosition(
            moveTowards(idealArm.pivotAngle.degrees, setpoints.pivotAngle.degrees, pivotSpeed).degrees,
            moveTowards(idealArm.elevatorDisplacement.meters, setpoints.elevatorDisplacement.meters, elevatorSpeed).meters,
            moveTowards(idealArm.wristAngleFromElevator.degrees, setpoints.wristAngleFromElevator.degrees, wristSpeed).degrees,
        )
    }

    private fun moveTowards(current: Double, target: Double, speed: Double): Double {
        val maximumMovement = speed * RobotConstants.LOOP_TIME.seconds
        val movement = target - current
        return if (movement.absoluteValue <= maximumMovement) target else current + movement.sign * maximumMovement
    }

    private fun drawRobot() {
        val halfLength = RobotDimensions.ROBOT_LENGTH.meters / 2.0
        val height = RobotDimensions.BUMPERS_HEIGHT.meters

        canvas.drawPath("Robot", listOf(
            Translation2d(-halfLength, 0.0), Translation2d(-halfLength, height),
            Translation2d(halfLength, height), Translation2d(halfLength, 0.0),
            Translation2d(-halfLength, 0.0),
        ).map { ArmCanvas.robot + it }, ArmVisualization.KNOWN_VECTORS_COLOR, ArmVisualization.THIN_LINE)
    }

    private fun drawReef() {
        val floorToTag = Translation2d(0.0, Reef.TAG_HEIGHT.meters)

        Reef.SHAPES.forEach { (name, points) ->
            canvas.drawPath(name, points.map { floorToTag + it }, ArmVisualization.FIELD_COLOR)
        }

        // The tag, slightly in front of the base to see it
        val tagHalfSize = 8.125.inches.meters / 2.0
        canvas.drawPath("Tag", listOf(Translation2d(0.01, -tagHalfSize), Translation2d(0.01, tagHalfSize)).map { floorToTag + it },
            ArmVisualization.SETPOINT_COLOR, ArmVisualization.THICK_LINE)
    }

    internal companion object {
        /** The simulation GUI already assigns the number keys of the keyboard to this port (as "Keyboard 1") */
        private const val CONTROLLER_PORT: Int = 5
        private const val IDLE_BUTTON: Int = 5
        private const val FAR_BUTTON: Int = 6
        private const val IDEAL_DISTANCE_BUTTON: Int = 7

        // From the tag to the center of the robot. With the current constants, the 4 levels are only possible between 0.69 m (L1 is too
        // close for the elevator) and 1.0 m (L4 is too far for it)
        val IDEAL_DISTANCE: Distance = 0.8.meters                           // PLACEHOLDER: 43 cm between the robot and the reef
        val FAR_DISTANCE: Distance = 1.0.meters
        val CHASSIS_SPEED: LinearVelocity = 0.25.metersPerSecond            // PLACEHOLDER

        /** T1. The robot can be at any distance, but the tag is always at the same height. */
        fun getTagToRobot(distance: Distance): Translation2d = Translation2d(distance.meters, -Reef.TAG_HEIGHT.meters)

        /** The example robot's idle position. PLACEHOLDER: the wrist, folded so that it does not touch the reef */
        val IDLE_POSITION: ArmPosition = ArmPosition(
            SubsystemsPresetTargets.JOINT_IDLE_ANGLE, SubsystemsPresetTargets.ELEVATOR_IDLE_DISPLACEMENT, (-35.0).degrees)
    }
}
