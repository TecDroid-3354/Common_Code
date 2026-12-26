package frc.tecdroid3354.subsystems.templates.angularVelocity

import com.ctre.phoenix6.CANBus
import com.ctre.phoenix6.configs.*
import com.ctre.phoenix6.signals.InvertedValue
import com.ctre.phoenix6.signals.MotorAlignmentValue
import com.ctre.phoenix6.signals.NeutralModeValue
import edu.wpi.first.units.measure.Current
import edu.wpi.first.units.measure.MomentOfInertia
import edu.wpi.first.units.measure.Time
import frc.tecdroid3354.constants.*
import frc.tecdroid3354.utils.amps
import frc.tecdroid3354.utils.devices.KrakenMotors
import frc.tecdroid3354.utils.kilogramSquareMeters
import frc.tecdroid3354.utils.mechanical.Reduction
import frc.tecdroid3354.utils.rotationsPerSecond
import frc.tecdroid3354.utils.safety.HomingConfig
import frc.tecdroid3354.utils.safety.StallConfig
import frc.tecdroid3354.utils.seconds
import kotlin.math.pow

object IntakeRollersConstants {
    /**
     * Contains the ID Of any hardware related to the subsystem and the CANBUS it is on
     */
    object Identification {
        val INTAKE_ROLLERS_CANBUS: CANBus = CanBuses.CANIVORE_CANBUS
        const val LEAD_MOTOR_ID: Int = 21
        const val FOLLOWER_MOTOR_ID: Int = 22
    }

    /**
     * Only for gear ratio ([Reduction]) and MOI (for simulation)
     * In the case of linear subsystems, the sprocket also goes here.
     */
    object Mechanical {
        val REDUCTION: Reduction = Reduction(2.0)

        const val NUMBER_OF_MOTORS: Int = 2

        // From OnShape as of 26/08/2026
        private val MECHANISM_INERTIA: MomentOfInertia = (20.454.times(SimConstants.FREEDOM_UNITS_TO_METRIC_MOI)).kilogramSquareMeters

        // From mechanism perspective
        // Check: https://www.motioncontroltips.com/how-do-gearmotors-impact-reflected-mass-inertia-from-the-load/
        // which refers to the same formula but from motor perspective (reflected load inertia)
        val MOMENT_OF_INERTIA: MomentOfInertia =
            MECHANISM_INERTIA
                .plus(
                    SimConstants.ESTIMATED_MOTOR_MOI
                    .times(NUMBER_OF_MOTORS.toDouble())
                    .times(REDUCTION.getRatio().pow(2))
                )
    }

    /**
     * Contains initial configuration for the subsystem motors assuming Phoenix API.
     * Configurations meant to be tunable live, limits, control gains, motion targets and movement presets
     * are all stored in a separate file where they are next to those of all other subsystems (excluding drivetrain).
     * This structure is to have a single file that is regularly consulted by the Software Team, whereas this one
     * remains mostly untouched unless the Design or Electrical Teams change something.
     */
    object PhoenixMotorConfiguration {
        const val ENABLE_HIGHER_FREQUENCY: Boolean = false

        val followerMotorAlignment: MotorAlignmentValue = MotorAlignmentValue.Opposed

        val motorDirection: InvertedValue = InvertedValue.CounterClockwise_Positive
        private val neutralMode: NeutralModeValue = NeutralModeValue.Coast

        private val supplyCurrentLimit: Current = 40.0.amps
        private val statorCurrentLimit: Current = 60.0.amps

        val initialMotorsConfiguration: TalonFXConfiguration = KrakenMotors.createTalonFXConfiguration(
            motorOutputs = KrakenMotors.configureMotorOutputs(neutralMode, motorDirection),
            currentLimits = KrakenMotors.configureCurrentLimits(supplyCurrentLimit, statorCurrentLimit),
            slot0 = SubsystemsControlGains.INTAKE_ROLLERS_MOTOR_PRIMARY_GAINS.updatePhoenixSlot0Configs(),
            motionMagic = KrakenMotors.configureAngularMotionMagic(
                    SubsystemsMotionTargets.INTAKE_ROLLERS_MOTION_TARGETS,
                    Mechanical.REDUCTION)
        )
    }

    /**
     * Filters for logged subsystem measurements. They do not affect motor control, and the unfiltered velocity is still
     * logged in the inputs of each motor.
     */
    object Filtering {
        // Higher = smoother, but slower to show real changes (takes ~3 time constants to show 95% of a sudden change)
        val VELOCITY_TIME_CONSTANT: Time = 0.02.seconds
    }

    /**
     * Stores the [StallConfig] and [HomingConfig], if applicable, for the subsystem motors. This defines whether
     * stalling will be tracked and prevented, and how it will be treated. It also defines the homing constraints.
     */
    object Safety {
        val STALL_CONFIGS: StallConfig = StallConfig(
            enabled = true,
            stallCurrent = 60.0.amps,
            stallVelocity = 0.5.rotationsPerSecond,
            debounceTime = 0.5.seconds,
        )
    }

    /**
     * Merely contains the folder names for different Telemetry tabs.
     *
     * **NOTE:** All alerts share a common parent folder defined in [RobotTelemetry.CONNECTION_ALERTS_TAB] for
     * easier alert visualization in Elastic.
     */
    object Telemetry {
        const val SUBSYSTEM_TAB                         : String = "Intake Rollers"
        const val LEAD_MOTOR_INPUTS_TAB                 : String = "${SUBSYSTEM_TAB}/Lead Motor"
        const val FOLLOWER_MOTOR_INPUTS_TAB             : String = "${SUBSYSTEM_TAB}/Follower Motor"
        const val SUBSYSTEM_PRIMARY_GAINS               : String = "$SUBSYSTEM_TAB Primary Gains"

        val LEAD_MOTOR_CONNECTION_ALERT_TAB       : String =
            "${RobotTelemetry.CONNECTION_ALERTS_TAB}/${Identification.INTAKE_ROLLERS_CANBUS.name}" +
                    "/${SUBSYSTEM_TAB} Motor id=${Identification.LEAD_MOTOR_ID}"
        val FOLLOWER_MOTOR_CONNECTION_ALERT_TAB   : String =
            "${RobotTelemetry.CONNECTION_ALERTS_TAB}/${Identification.INTAKE_ROLLERS_CANBUS.name}" +
                    "/${SUBSYSTEM_TAB} Motor id=${Identification.FOLLOWER_MOTOR_ID}"
    }
}
