package frc.tecdroid3354.constants

import com.ctre.phoenix6.CANBus
import com.ctre.phoenix6.CANBus.roboRIO
import edu.wpi.first.math.geometry.Rotation3d
import edu.wpi.first.math.geometry.Transform3d
import edu.wpi.first.math.geometry.Translation2d
import edu.wpi.first.math.geometry.Translation3d
import edu.wpi.first.units.AngleUnit
import edu.wpi.first.units.measure.Angle
import edu.wpi.first.units.measure.Distance
import edu.wpi.first.units.measure.Mass
import edu.wpi.first.units.measure.MomentOfInertia
import edu.wpi.first.units.measure.Temperature
import edu.wpi.first.units.measure.Time
import edu.wpi.first.wpilibj.DriverStation
import edu.wpi.first.wpilibj.RobotBase
import edu.wpi.first.wpilibj.util.Color
import edu.wpi.first.wpilibj.util.Color8Bit
import frc.tecdroid3354.systems.ArmRule
import frc.tecdroid3354.utils.controlProfiles.AngularMotionTargets
import frc.tecdroid3354.utils.degrees
import frc.tecdroid3354.utils.degreesCelsius
import frc.tecdroid3354.utils.degreesPerSecond
import frc.tecdroid3354.utils.inches
import frc.tecdroid3354.utils.kilogramSquareMeters
import frc.tecdroid3354.utils.kilograms
import frc.tecdroid3354.utils.meters
import frc.tecdroid3354.utils.milliseconds
import frc.tecdroid3354.utils.safety.MeasureLimits
import frc.tecdroid3354.utils.seconds
import java.util.function.BooleanSupplier

enum class RobotMode {
    REAL,
    SIM,
    REPLAY
}

object RobotConstants {
    val ROBOT_MODE                      : RobotMode = if (RobotBase.isReal()) RobotMode.REAL else RobotMode.SIM
    val IS_ROBOT_SIM                    : Boolean = ROBOT_MODE == RobotMode.SIM
    val LOOP_TIME                       : Time = 20.0.milliseconds
    val IS_RED_ALLIANCE                 : BooleanSupplier =
        { DriverStation.getAlliance().isPresent && DriverStation.getAlliance().get() == DriverStation.Alliance.Red }

    const val TUNING_MODE               : Boolean = true // Enables live tuning through Elastic.
    const val MAIN_CONTROLLER_PORT      : Int = 0
}

/** Contains robot-level values that affect movement calculations, such as mass, MOI and wheel cof */
object RobotPhysics {
    val RobotMass       : Mass              = 52.896.kilograms
    // Measured from Tutankabot's CAD as of 02/08/2026 -> Selected all Main Layout and picked Lzz MOI from Mass & Properties
    // This gives around ~ 5.396 kg * m^2
    val RobotMOI        : MomentOfInertia   = (18_440.2857 * SimConstants.FREEDOM_UNITS_TO_METRIC_MOI).kilogramSquareMeters

    // This is an estimate that assumes the robot as a solid rectangular plate of uniformly-distributed mass.
    // Since the robot tends to have non-uniformly distributed mass, this tends to be an underestimate.
    // In this case, this gives around ~ 3.8 kg * m^2
//    val RobotMOI        : MomentOfInertia   = ((1/12) * (RobotMass.kilograms) *
//            (RobotLength.meters.pow(2) + RobotWidth.meters.pow(2))).kilogramSquareMeters

    const val WHEEL_COF : Double            = 1.2
}

/**
 * Contains all fixed dimensions of the robot that may be relevant. This includes measures relevant for simulation.
 */
object RobotDimensions {
    val BUMPERS_HEIGHT                  : Distance = 5.0.inches
    val BUMPERS_DEPTH                   : Distance = 2.5.inches

    val ROBOT_LENGTH                    : Distance = 26.5.inches.plus(BUMPERS_DEPTH)
    val ROBOT_WIDTH                     : Distance = 26.5.inches.plus(BUMPERS_DEPTH)
    val ROBOT_HEIGHT                    : Distance = 0.6.meters

    val INTAKE_LENGTH                   : Distance = 7.5.inches // Examples only, not included in template
    val INTAKE_WIDTH                    : Distance = 26.5.inches

    val JOINT_WIDTH                     : Distance = 6.5.inches
    val JOINT_FORWARD_OFFSET            : Distance = (-0.19685).meters
    val JOINT_UPWARD_OFFSET             : Distance = 0.1048.meters

    val ELEVATOR_MINIMUM_LENGTH         : Distance = 0.8.meters     // Note that "length" differs from "displacement"
    val ELEVATOR_MAXIMUM_LENGTH         : Distance = 2.32.meters    // Minimum + Maximum displacement

    // |g| in docs/INVERSE_KINEMATICS_3DOF.md: from the wrist's axis to the point of the game piece that must reach the target
    val WRIST_TO_GAME_PIECE_LENGTH      : Distance = 0.3.meters     // PLACEHOLDER: measure from CAD
}

/**
 * Contains all [edu.wpi.first.math.geometry.Translation2d] and [edu.wpi.first.math.geometry.Translation3d]
 * relevant to the robot. This includes simulation-relevant transformations.
 *
 * i.e., Robot's transformation from center to a subsystem.
 */
object RobotTransformations {
    val ROBOT_TO_SHOOTER = Transform3d(0.0.meters, (-0.15).meters, 0.5.meters,
        Rotation3d(0.0.degrees, 0.0.degrees, 180.0.degrees))
    val ROBOT_TO_INTAKE = Translation2d(0.0.meters, 0.25.meters)

    /**
     * T2 in docs/INVERSE_KINEMATICS_3DOF.md. From the center of the robot, **at floor level**, to the axis of the arm's pivot.
     * WPILib axes: X forward, Y left, Z up.
     */
    val ROBOT_TO_PIVOT = Translation3d(RobotDimensions.JOINT_FORWARD_OFFSET, 0.0.meters, RobotDimensions.JOINT_UPWARD_OFFSET)

    /**
     * [ROBOT_TO_PIVOT] in the axes of the tag: X out of it, Y up. X is negated because the front of the robot points towards the tag,
     * against that axis.
     */
    val ROBOT_TO_PIVOT_IN_TAG_AXES = Translation2d(-ROBOT_TO_PIVOT.x, ROBOT_TO_PIVOT.z)
}

/**
 * Only for [frc.tecdroid3354.systems.ArmSystem], the inverse kinematics of a pivot + elevator + wrist arm. It is not
 * connected to the example robot. The math is explained in docs/INVERSE_KINEMATICS_3DOF.md.
 *
 * The pivot and elevator reuse [RobotDimensions] and [SubsystemsMovementLimits], to match what their motors can do.
 */
object ArmSystemConstants {
    // From the direction in which the game piece comes out (g) to the direction of the wrist (w). In the 2025 robot, the CORAL came out
    // from the side opposite to the wrist. Give it to the solver, which uses 0 degrees by default.
    val WRIST_OFFSET                    : Angle = 180.0.degrees

    // Where the wrist (w) points when its sensor reads 0 degrees, relative to the elevator. In the 2025 robot, perpendicular to it, towards
    // the back of the robot, so the game piece came out to the front. If WRIST_OFFSET is 0, this would probably be -90 degrees.
    val WRIST_ZERO                      : Angle = 90.0.degrees

    // Measured from WRIST_ZERO, NOT from the horizontal
    val WRIST_POSITION_LIMITS           : MeasureLimits<AngleUnit> =
        MeasureLimits((-75.0).degrees .. 135.0.degrees)                     // PLACEHOLDER: the minimum is approximately the one of 2025

    // Limitations between mechanisms. Add one for each collision that the individual limits cannot prevent.
    val COLLISION_RULES                 : List<ArmRule> = listOf(
        // PLACEHOLDER: approximate values of the 2025 robot, measure them again
        ArmRule("Wrist hits the floor or robot with a low pivot",
            pivotRange = MeasureLimits(20.0.degrees .. 35.0.degrees),
            wristLimits = MeasureLimits((-30.0).degrees .. 135.0.degrees)),
    )

    // Order of the movement, used by ArmMotionPlanner
    val ELEVATOR_TRAVEL_DISPLACEMENT    : Distance = 10.0.inches            // PLACEHOLDER: maximum while the chassis may move
    val SMALL_PIVOT_MOVEMENT            : Angle = 5.0.degrees               // PLACEHOLDER: allowed while the elevator moves

    // Speed of the pivot with the elevator beyond ELEVATOR_TRAVEL_DISPLACEMENT, since the arm is more fragile.
    // PLACEHOLDER: half the speed of JOINT_PRIMARY_MOTION_TARGETS
    val EXTENDED_PIVOT_MOTION_TARGETS   : AngularMotionTargets = AngularMotionTargets(45.0.degreesPerSecond, 0.1.seconds, 0.1.seconds)

    // To consider that each mechanism arrived. They must be larger than the error that the real mechanism has when it stops.
    val PIVOT_TOLERANCE                 : Angle = 1.5.degrees               // PLACEHOLDER
    val ELEVATOR_TOLERANCE              : Distance = 0.02.meters            // PLACEHOLDER
    val WRIST_TOLERANCE                 : Angle = 2.0.degrees               // PLACEHOLDER

    // Vision readings of a single tag get noisy with distance. Beyond this one, odometry is used.
    val MAXIMUM_VISION_DISTANCE         : Distance = 2.0.meters             // PLACEHOLDER: test with the real cameras

    // The arm waits until the errors reported by the chassis are inside these tolerances. The arm corrects the distance by itself, so
    // that one is only how early it can start to move while the robot approaches. It cannot correct the other two.
    val DISTANCE_TOLERANCE              : Distance = 0.4.meters             // PLACEHOLDER: test with the real robot
    val LATERAL_TOLERANCE               : Distance = 0.03.meters            // PLACEHOLDER: depends on the end effector
    val HEADING_TOLERANCE               : Angle = 1.0.degrees               // PLACEHOLDER: 1 degree is ~2 cm at 1.1 m of reach

    // Example of a target. X out of the tag, Y up
    val EXAMPLE_TAG_TO_ENDPOINT         : Translation2d = Translation2d(0.1, 0.8)   // PLACEHOLDER: t, from field drawings
    val EXAMPLE_ENTRANCE_ANGLE          : Angle = 35.0.degrees                      // PLACEHOLDER: theta, from field drawings
}

/**
 * Contains the name of each canbus present in the robot.
 * While every subsystem stores its own variable for this, said variable must be assigned to one of these values
 * to prevent any mismatch between IDs.
 */
object CanBuses {
    val RIO_CANBUS         : CANBus = roboRIO()
    val CANIVORE_CANBUS    : CANBus = CANBus("canivore", "./logs/example.hoot")
}

/** Stores values that are only used for simulation */
object SimConstants {
    // Based off Falcon 500, which should be fairly similar to Kraken x60 MOI
    val ESTIMATED_MOTOR_MOI                     : MomentOfInertia = (3.6e-5).kilogramSquareMeters
    const val FREEDOM_UNITS_TO_METRIC_MOI       : Double = 0.00029263965
}

/**
 * For robot-wise telemetry tabs.
 */
object RobotTelemetry {
    const val CONNECTION_ALERTS_TAB             : String = "Connection Alerts" // Usage: thisTab/Canbus/subsystemName + motor id
    const val ROBOT_MODE_TAB                    : String = "RobotMode"
    const val ARM_SYSTEM_TAB                    : String = "Arm System"
    const val ARM_VISUALIZATION_TAB             : String = "Arm Visualization"
    const val SUBSYSTEM_VISUALIZATION_2D_TAB    : String = "Subsystems Mechanism2d"
    const val SUBSYSTEM_VISUALIZATION_3D_TAB    : String = "Subsystems Pose3d"
}

/**
 * For all 2D / 3D robot visualization constants, which will then assemble all subsystems inside [frc.tecdroid3354.RobotVisualizer]
 */
object RobotVisualization {
    const val MECHANISMS_ORIGIN_2D_NAME                     : String = "${RobotTelemetry.SUBSYSTEM_VISUALIZATION_2D_TAB} Origin"
    const val MECHANISMS_ARM_GUIDING_RAIL_2D_NAME           : String = "${RobotTelemetry.SUBSYSTEM_VISUALIZATION_2D_TAB} Guiding Rail"
    const val MECHANISMS_ARM_DISPLACEMENT_LIGAMENT_2D_NAME  : String = "${RobotTelemetry.SUBSYSTEM_VISUALIZATION_2D_TAB} Displacement Ligament"
    const val MECHANISMS_ARM_END_EFFECTOR_2D_NAME           : String = "${RobotTelemetry.SUBSYSTEM_VISUALIZATION_2D_TAB} Carriage"

    val CANVAS_WIDTH                                        : Distance = 5.0.meters
    val CANVAS_HEIGHT                                       : Distance = 3.0.meters
    val CANVAS_COLOR                                        : Color8Bit = Color8Bit(Color.kDarkGray)

    val ARM_GUIDING_RAIL_WIDTH                              : Double = 6.0 // Who knows the unit of this
    val GUIDING_RAIL_COLOR                                  : Color8Bit = Color8Bit(Color.kDarkViolet)

    val ARM_DISPLACEMENT_LIGAMENT_WIDTH                     : Double = 4.0
    val ARM_DISPLACEMENT_LIGAMENT_INITIAL_ANGLE             : Angle = 0.0.degrees // Relative to guiding rail
    val ARM_DISPLACEMENT_LIGAMENT_COLOR                     : Color8Bit = Color8Bit(Color.kBlack)

    val ARM_END_EFFECTOR_WIDTH                              : Double = 6.0
    val ARM_END_EFFECTOR_HEIGHT                             : Distance = 0.05.meters
    val ARM_END_EFFECTOR_RELATIVE_ANGLE                     : Angle = 0.0.degrees // Relative to displacement ligament
    val ARM_END_EFFECTOR_COLOR                              : Color8Bit = Color8Bit(Color.kGold)

    // Of the arrows that show the velocity of the chassis in the 3D field, so that they are above the robot's bumpers
    val VELOCITY_VECTORS_HEIGHT                             : Distance = 0.5.meters
}

/**
 * To draw the vectors of [frc.tecdroid3354.systems.ArmSystem] in AdvantageScope, through [frc.tecdroid3354.visualization.ArmCanvas].
 * The colors are the same as in the original drawing, included in docs/INVERSE_KINEMATICS_3DOF.md.
 */
object ArmVisualization {
    val CANVAS_WIDTH                    : Distance = 3.0.meters
    val CANVAS_HEIGHT                   : Distance = 2.7.meters
    val CANVAS_COLOR                    : Color8Bit = Color8Bit(50, 50, 50)
    // The point of the floor below the tag. The robot is to its right, up to 2 meters away
    val TAG_ON_CANVAS                   : Translation2d = Translation2d(0.6, 0.1)

    const val THICK_LINE                : Double = 6.0
    const val NORMAL_LINE               : Double = 4.0
    const val THIN_LINE                 : Double = 2.0

    val KNOWN_VECTORS_COLOR             : Color8Bit = Color8Bit(255, 170, 60)       // T1, T2 and t
    val F_AND_G_COLOR                   : Color8Bit = Color8Bit(40, 210, 245)
    val W_COLOR                         : Color8Bit = Color8Bit(255, 90, 170)       // The only one that is not in the drawing
    val R_COLOR                         : Color8Bit = Color8Bit(170, 70, 255)
    val E_COLOR                         : Color8Bit = Color8Bit(140, 200, 60)
    val SETPOINT_COLOR                  : Color8Bit = Color8Bit(255, 255, 255)      // What the planner commands
    val MEASURED_COLOR                  : Color8Bit = Color8Bit(255, 235, 60)       // Where the mechanisms say they are
    val FIELD_COLOR                     : Color8Bit = Color8Bit(240, 20, 20)
}