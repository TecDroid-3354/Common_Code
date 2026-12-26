package frc.tecdroid3354.subsystems.templates.linearDisplacement

import com.ctre.phoenix6.CANBus
import com.ctre.phoenix6.configs.TalonFXConfiguration
import com.ctre.phoenix6.signals.InvertedValue
import com.ctre.phoenix6.signals.MotorAlignmentValue
import com.ctre.phoenix6.signals.NeutralModeValue
import edu.wpi.first.units.measure.Current
import edu.wpi.first.units.measure.Mass
import frc.tecdroid3354.constants.CanBuses
import frc.tecdroid3354.constants.RobotTelemetry
import frc.tecdroid3354.constants.SubsystemsControlGains
import frc.tecdroid3354.constants.SubsystemsMotionTargets
import frc.tecdroid3354.utils.mechanical.Reduction
import frc.tecdroid3354.utils.Sprocket
import frc.tecdroid3354.utils.amps
import frc.tecdroid3354.utils.devices.KrakenMotors
import frc.tecdroid3354.utils.inches
import frc.tecdroid3354.utils.kilograms
import frc.tecdroid3354.utils.rotations
import frc.tecdroid3354.utils.rotationsPerSecond
import frc.tecdroid3354.utils.safety.HomingConfig
import frc.tecdroid3354.utils.safety.HomingDirection
import frc.tecdroid3354.utils.safety.StallConfig
import frc.tecdroid3354.utils.seconds
import frc.tecdroid3354.utils.volts

/**
 * Intended to contain ALL values that will not change without manual manipulation.
 * Separated into different objects to categorize.
 */
object ElevatorConstants {
    /**
     * All constants for hardware identification
     */
    object Identification {
        val ELEVATOR_CANBUS: CANBus = CanBuses.CANIVORE_CANBUS
        const val LEAD_MOTOR_ID = 30
        const val FOLLOWER_MOTOR_ID = 31
    }
    /**
     * All constants that have physical contact with the elevator
     * All values are placeholders and must be tuned for your specific robot.
     */
    object Mechanical {
        val REDUCTION                   : Reduction = Reduction(8.9285)                    // Gear ratio motor - elevator
        const val NUMBER_OF_MOTORS      : Int = 2
        val SPROCKET                    : Sprocket = Sprocket.fromRadius((1.0 + 1.0 / 8.0).inches)    // Rotational -> Linear Motion
        val MASS                        : Mass = 8.0.kilograms                          // Simulation purposes
    }

    /**
     * Stores all initial configuration of the subsystem motor(s) assuming they are accessed through the
     * Phoenix API.
     *
     * In case you subsystem motors use RevLib or other API, it must be specified in the object name.
     */
    object PhoenixMotorConfiguration {
        const val ENABLE_HIGHER_FREQUENCY: Boolean = false

        val followerMotorAlignment: MotorAlignmentValue = MotorAlignmentValue.Aligned

        private val neutralMode: NeutralModeValue = NeutralModeValue.Brake
        val motorDirection: InvertedValue = InvertedValue.CounterClockwise_Positive

        private val supplyCurrentLimit: Current = 30.0.amps
        private val statorCurrentLimit: Current = 80.0.amps

        val initialMotorsConfiguration: TalonFXConfiguration = KrakenMotors.createTalonFXConfiguration(
            motorOutputs = KrakenMotors.configureMotorOutputs(neutralMode, motorDirection),
            currentLimits = KrakenMotors.configureCurrentLimits(supplyCurrentLimit, statorCurrentLimit),
            // NOTE: Only primary gains are used in this subsystem.
            // Motion is altered through MotionTargets in this example, which uses the same SlotConfigs
            // but with different cruise velocity, acceleration and jerk.
            slot0 = SubsystemsControlGains.ELEVATOR_MOTOR_PRIMARY_GAINS.updatePhoenixSlot0Configs(),
            motionMagic =  KrakenMotors.configureLinearMotionMagic(
                    SubsystemsMotionTargets.ELEVATOR_PRIMARY_MOTION_TARGETS, // May be changed through dynamic requests
                    Mechanical.REDUCTION, Mechanical.SPROCKET)
        )
    }

    /**
     * Stores the [StallConfig] and [HomingConfig], if applicable, for the subsystem motors. This defines whether
     * stalling will be tracked and prevented, and how it will be treated. It also defines the homing constraints.
     */
    object Safety {
        val STALL_CONFIGS: StallConfig = StallConfig(
            enabled = true,
            stallCurrent = 40.0.amps,
            stallVelocity = 0.2.rotationsPerSecond,
            debounceTime = 0.5.seconds,
        )

        val HOMING_CONFIGS: HomingConfig = HomingConfig(
            homingVoltage = 2.0.volts,
            homingDirection = HomingDirection.BACKWARD, // Towards the lower hard stop
            homedMotorPosition = 0.0.rotations, // Fully retracted
            stallCurrent = 40.0.amps,
            stallVelocity = 0.2.rotationsPerSecond,
            debounceTime = 0.5.seconds,
        )
    }

    /**
     * Stores the tab name for all elevator fields. This includes the tab + message for alerts.
     */
    object Telemetry {
        const val SUBSYSTEM_TAB                         : String = "Elevator"
        const val LEAD_MOTOR_INPUTS_TAB                 : String = "${SUBSYSTEM_TAB}/Lead Motor"
        const val FOLLOWER_MOTOR_INPUTS_TAB             : String = "${SUBSYSTEM_TAB}/Follower Motor"
        const val SUBSYSTEM_PRIMARY_GAINS               : String = "$SUBSYSTEM_TAB Primary Gains"
        val LEAD_MOTOR_CONNECTION_ALERT_TAB       : String =
            "${RobotTelemetry.CONNECTION_ALERTS_TAB}/${Identification.ELEVATOR_CANBUS.name}" +
                    "/${SUBSYSTEM_TAB} Motor id=${Identification.LEAD_MOTOR_ID}"
        val FOLLOWER_MOTOR_CONNECTION_ALERT_TAB   : String =
            "${RobotTelemetry.CONNECTION_ALERTS_TAB}/${Identification.ELEVATOR_CANBUS.name}" +
                    "/${SUBSYSTEM_TAB} Motor id=${Identification.FOLLOWER_MOTOR_ID}"

        const val SUBSYSTEM_VISUALIZATION_2D_TAB        : String =
            "${RobotTelemetry.SUBSYSTEM_VISUALIZATION_2D_TAB}/${SUBSYSTEM_TAB}"
        const val SUBSYSTEM_VISUALIZATION_3D_TAB        : String =
            "${RobotTelemetry.SUBSYSTEM_VISUALIZATION_3D_TAB}/${SUBSYSTEM_TAB}"
    }
}