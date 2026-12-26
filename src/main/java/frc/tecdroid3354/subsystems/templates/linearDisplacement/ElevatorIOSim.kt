package frc.tecdroid3354.subsystems.templates.linearDisplacement

import com.ctre.phoenix6.signals.InvertedValue
import com.ctre.phoenix6.signals.MotorAlignmentValue
import com.ctre.phoenix6.sim.ChassisReference
import com.ctre.phoenix6.sim.TalonFXSimState
import edu.wpi.first.math.MathUtil
import edu.wpi.first.math.system.plant.DCMotor
import edu.wpi.first.math.system.plant.LinearSystemId
import edu.wpi.first.math.util.Units
import edu.wpi.first.units.Units.Inches
import edu.wpi.first.units.measure.Angle
import edu.wpi.first.units.measure.AngularVelocity
import edu.wpi.first.units.measure.Distance
import edu.wpi.first.units.measure.MutDistance
import edu.wpi.first.wpilibj.simulation.ElevatorSim
import frc.tecdroid3354.constants.RobotConstants
import frc.tecdroid3354.constants.SubsystemsControlGains
import frc.tecdroid3354.constants.SubsystemsControlRequests
import frc.tecdroid3354.constants.SubsystemsMotionTargets
import frc.tecdroid3354.constants.SubsystemsMovementLimits
import frc.tecdroid3354.constants.SubsystemsPresetTargets
import frc.tecdroid3354.utils.interfaces.MotorIO
import frc.tecdroid3354.utils.devices.OpTalonFX
import frc.tecdroid3354.utils.inches
import frc.tecdroid3354.utils.kilograms
import frc.tecdroid3354.utils.meters
import frc.tecdroid3354.utils.metersPerSecond
import frc.tecdroid3354.utils.seconds

/**
 * Simulation layer for the [ElevatorSubsystem]. You will notice that all control methods are **EXACTLY**
 * equal to those of [ElevatorIOTalonFX], that is on purpose due to how simulation between WPILIB Physics Simulation
 * and Phoenix6 API works and to better reflect the behaviour of the real subsystem.
 *
 * The only difference in this layer is that we retrieve the [TalonFXSimState] from each subsystem motor, which get
 * the output voltage reading of the calculations inside the "real" motor so that we can update the
 * WPILIB Physics Simulation.
 *
 * All updates are done through the updateInputs method, so that it's called periodically (which is a **MUST**)
 * inside [ElevatorSubsystem].
 */
class ElevatorIOSim: ElevatorIO {
    private val subsystemSim: ElevatorSim = ElevatorSim( // WPILIB Physics Simulation
        LinearSystemId.createElevatorSystem(
            DCMotor.getKrakenX60Foc(ElevatorConstants.Mechanical.NUMBER_OF_MOTORS),
            ElevatorConstants.Mechanical.MASS.kilograms,
            ElevatorConstants.Mechanical.SPROCKET.radius.meters,
            ElevatorConstants.Mechanical.REDUCTION.getRatio()
        ),
        DCMotor.getKrakenX60Foc(ElevatorConstants.Mechanical.NUMBER_OF_MOTORS),
        (SubsystemsMovementLimits.ELEVATOR_DISPLACEMENT_LIMITS.minimum as Distance).meters,
        (SubsystemsMovementLimits.ELEVATOR_DISPLACEMENT_LIMITS.maximum as Distance).meters,
        true,
        SubsystemsPresetTargets.ELEVATOR_HOME_DISPLACEMENT.meters,
    )

    //
    // NOTE: Real motors are declared and configured, since these are the ones to be commanded so that
    //      their simStates get the calculated outputs, which are then passed to the subsystemSim.
    //
    //      This will not interfere with the hardware layer, since this class is only called during simulation,
    //      which should be used while connected to the robot.
    //
    private val leadMotorReal: OpTalonFX =OpTalonFX(
        id = ElevatorConstants.Identification.LEAD_MOTOR_ID,
        canBus = ElevatorConstants.Identification.ELEVATOR_CANBUS,
        useHigherFrequency = ElevatorConstants.PhoenixMotorConfiguration.ENABLE_HIGHER_FREQUENCY,
        stallConfig = ElevatorConstants.Safety.STALL_CONFIGS,
        homingConfig = ElevatorConstants.Safety.HOMING_CONFIGS
    )
    private val followerMotorReal: OpTalonFX = OpTalonFX(
        id = ElevatorConstants.Identification.FOLLOWER_MOTOR_ID,
        canBus = ElevatorConstants.Identification.ELEVATOR_CANBUS,
        useHigherFrequency = ElevatorConstants.PhoenixMotorConfiguration.ENABLE_HIGHER_FREQUENCY,
        stallConfig = ElevatorConstants.Safety.STALL_CONFIGS,
        homingConfig = ElevatorConstants.Safety.HOMING_CONFIGS
    )

    // It is important that the Sim Motors come directly from real motors
    private val leadMotorSim: TalonFXSimState = leadMotorReal.getMotorInstance().simState
    private val followerMotorSim: TalonFXSimState = followerMotorReal.getMotorInstance().simState

    /**
     * Simulated motors ignore the [InvertedValue] of the configuration: by default, their voltage and rotor readings are
     * always counterclockwise positive. Matching their orientation to the configured direction makes a positive output
     * move the simulated mechanism in its positive direction, exactly as in the real one.
     */
    private val simOrientation: ChassisReference = when(ElevatorConstants.PhoenixMotorConfiguration.motorDirection) {
        InvertedValue.CounterClockwise_Positive -> ChassisReference.CounterClockwise_Positive
        InvertedValue.Clockwise_Positive -> ChassisReference.Clockwise_Positive
    }

    private val inverseMotorReading: Boolean = when(ElevatorConstants.PhoenixMotorConfiguration.followerMotorAlignment) {
        MotorAlignmentValue.Aligned -> false
        MotorAlignmentValue.Opposed -> true
    }

    init {
        leadMotorSim.Orientation = simOrientation
        followerMotorSim.Orientation = simOrientation
    }

    private val elevatorTargetDisplacement      : MutDistance = Inches.mutable(0.0)
    private val elevatorManualTargetDisplacement: MutDistance = Inches.mutable(0.0)

    override fun updateElevatorInputs(inputs: ElevatorIO.ElevatorIOInputs,
                                      leadMotorInputs: MotorIO.MotorIOInputs, followerMotorInputs: MotorIO.MotorIOInputs) {
        // Make sure you update motor inputs before doing anything with them. This ensures fresh data.
        leadMotorReal.updateInputs(leadMotorInputs)
        followerMotorReal.updateInputs(followerMotorInputs)

        //
        // START OF PHYSICS UPDATE
        //

        val appliedVolts = leadMotorSim.motorVoltage // Gotten from the "real" motor calculations

        subsystemSim.setInputVoltage(appliedVolts)
        subsystemSim.update(RobotConstants.LOOP_TIME.seconds)

        // Real motors are only accessed for their auxiliary mechanism -> motor units here
        val motorPosition: Angle = leadMotorReal.getLinearSubsystemToMotorPosition(
            subsystemSim.positionMeters.meters,
            ElevatorConstants.Mechanical.REDUCTION,
            ElevatorConstants.Mechanical.SPROCKET
        )
        val motorVelocity: AngularVelocity = leadMotorReal.getLinearSubsystemToMotorVelocity(
            subsystemSim.velocityMetersPerSecond.metersPerSecond,
            ElevatorConstants.Mechanical.REDUCTION,
            ElevatorConstants.Mechanical.SPROCKET
        )

        leadMotorSim.setRawRotorPosition(motorPosition)
        leadMotorSim.setRotorVelocity(motorVelocity)

        followerMotorSim.setRawRotorPosition(if (inverseMotorReading) motorPosition.unaryMinus() else motorPosition)
        followerMotorSim.setRotorVelocity(if (inverseMotorReading) motorVelocity.unaryMinus() else motorVelocity)

        //
        // END OF PHYSICS UPDATE
        //

        inputs.elevatorDisplacementInches = Units.metersToInches(subsystemSim.positionMeters)
        inputs.elevatorTargetDisplacementInches = elevatorTargetDisplacement.inches
        inputs.elevatorManualTargetDisplacementInches = elevatorManualTargetDisplacement.inches
    }

    override fun updateElevatorManualDisplacement(newElevatorManualDisplacement: Distance) {
        this.elevatorManualTargetDisplacement.mut_replace(newElevatorManualDisplacement)
    }

    override fun updateElevatorMotorsControlGains(slot: Int) {
        // Make sure the selected slot is either 0, 1, or 2
        val validatedSlot = MathUtil.clamp(slot, 0, 2)

        when (validatedSlot) { // Update the corresponding Slot Configs. No secondary / tertiary gains declared
            0 -> {
                leadMotorReal.applySlot0Configs(SubsystemsControlGains.ELEVATOR_MOTOR_PRIMARY_GAINS.updatePhoenixSlot0Configs())
            }
            1 -> {
                leadMotorReal.applySlot1Configs(SubsystemsControlGains.ELEVATOR_MOTOR_PRIMARY_GAINS.updatePhoenixSlot1Configs())
            }
            else -> { // Can assume else {} branch to be 2, but defaults to primary since tertiary are not declared.
                leadMotorReal.applySlot2Configs(SubsystemsControlGains.ELEVATOR_MOTOR_PRIMARY_GAINS.updatePhoenixSlot2Configs())
            }
        }
    }

    override fun setElevatorManualTargetDisplacement(): Runnable {
        return {
            this.elevatorTargetDisplacement.mut_replace(elevatorManualTargetDisplacement)

            leadMotorReal.linearSubsystemPositionDynamicRequest(
                controlType = SubsystemsControlRequests.ELEVATOR_CONTROL_TYPE,
                subsystemDisplacement = elevatorManualTargetDisplacement,
                limits = SubsystemsMovementLimits.ELEVATOR_DISPLACEMENT_LIMITS,
                sprocket = ElevatorConstants.Mechanical.SPROCKET,
                reduction = ElevatorConstants.Mechanical.REDUCTION,
                // Note how the SECONDARY motion targets are used when using manual target displacement
                newSubsystemMotionTargets = SubsystemsMotionTargets.ELEVATOR_SECONDARY_MOTION_TARGETS
            )
        }
    }

    override fun setElevatorTargetDisplacement(elevatorTargetDisplacement: Distance): Runnable {
        return {
            this.elevatorTargetDisplacement.mut_replace(elevatorTargetDisplacement)

            leadMotorReal.linearSubsystemPositionDynamicRequest(
                controlType = SubsystemsControlRequests.ELEVATOR_CONTROL_TYPE,
                subsystemDisplacement = elevatorTargetDisplacement,
                limits = SubsystemsMovementLimits.ELEVATOR_DISPLACEMENT_LIMITS,
                sprocket = ElevatorConstants.Mechanical.SPROCKET,
                reduction = ElevatorConstants.Mechanical.REDUCTION,
                newSubsystemMotionTargets = SubsystemsMotionTargets.ELEVATOR_PRIMARY_MOTION_TARGETS
            )
        }
    }

    override fun stopElevator(): Runnable {
        return { leadMotorReal.stopMotor() }
    }

    override fun startElevatorHoming(): Runnable {
        return { leadMotorReal.startHoming() }
    }

    override fun stopElevatorHoming(): Runnable {
        return { leadMotorReal.stopHoming() }
    }

    override fun clearElevatorStallState(): Runnable {
        return { leadMotorReal.clearStallState() }
    }

    override fun coastElevatorMotors(): Runnable {
        return {
            leadMotorReal.coast()
            followerMotorReal.coast()
        }
    }

    override fun brakeElevatorMotors(): Runnable {
        return {
            leadMotorReal.brake()
            followerMotorReal.brake()
        }
    }

    override fun initialMotorConfiguration() {
        leadMotorReal.applyFullConfigAndClearFaults(ElevatorConstants.PhoenixMotorConfiguration.initialMotorsConfiguration)
        followerMotorReal.applyFullConfigAndClearFaults(ElevatorConstants.PhoenixMotorConfiguration.initialMotorsConfiguration)

        followerMotorReal.follow(
            leadMotorReal.getMotorInstance(),
            ElevatorConstants.PhoenixMotorConfiguration.followerMotorAlignment)
    }
}
