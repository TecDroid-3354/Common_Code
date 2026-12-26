package frc.tecdroid3354.subsystems.templates.angularVelocity

import com.ctre.phoenix6.signals.InvertedValue
import com.ctre.phoenix6.signals.MotorAlignmentValue
import com.ctre.phoenix6.sim.ChassisReference
import com.ctre.phoenix6.sim.TalonFXSimState
import edu.wpi.first.math.MathUtil
import edu.wpi.first.math.filter.LinearFilter
import edu.wpi.first.math.system.plant.DCMotor
import edu.wpi.first.math.system.plant.LinearSystemId
import edu.wpi.first.units.Units.DegreesPerSecond
import edu.wpi.first.units.measure.AngularAcceleration
import edu.wpi.first.units.measure.AngularVelocity
import edu.wpi.first.units.measure.MutAngularVelocity
import edu.wpi.first.wpilibj.simulation.FlywheelSim
import frc.tecdroid3354.constants.*
import frc.tecdroid3354.utils.devices.OpTalonFX
import frc.tecdroid3354.utils.interfaces.MotorIO
import frc.tecdroid3354.utils.kilogramSquareMeters
import frc.tecdroid3354.utils.rotationsPerMinute
import frc.tecdroid3354.utils.seconds

class IntakeRollersIOSim : IntakeRollersIO {
    private val subsystemSim: FlywheelSim = FlywheelSim(
        LinearSystemId.createFlywheelSystem(
            DCMotor.getKrakenX60Foc(IntakeRollersConstants.Mechanical.NUMBER_OF_MOTORS),
            IntakeRollersConstants.Mechanical.MOMENT_OF_INERTIA.kilogramSquareMeters,
            IntakeRollersConstants.Mechanical.REDUCTION.getRatio()
        ),
        DCMotor.getKrakenX60Foc(IntakeRollersConstants.Mechanical.NUMBER_OF_MOTORS),
    )

    private val leadMotorReal: OpTalonFX = OpTalonFX(
        id = IntakeRollersConstants.Identification.LEAD_MOTOR_ID,
        canBus = IntakeRollersConstants.Identification.INTAKE_ROLLERS_CANBUS,
        useHigherFrequency = IntakeRollersConstants.PhoenixMotorConfiguration.ENABLE_HIGHER_FREQUENCY,
        stallConfig = IntakeRollersConstants.Safety.STALL_CONFIGS
    )
    private val followerMotorReal: OpTalonFX = OpTalonFX(
        id = IntakeRollersConstants.Identification.FOLLOWER_MOTOR_ID,
        canBus = IntakeRollersConstants.Identification.INTAKE_ROLLERS_CANBUS,
        useHigherFrequency = IntakeRollersConstants.PhoenixMotorConfiguration.ENABLE_HIGHER_FREQUENCY,
        stallConfig = IntakeRollersConstants.Safety.STALL_CONFIGS
    )

    private val leadMotorSim: TalonFXSimState = leadMotorReal.getMotorInstance().simState
    private val followerMotorSim: TalonFXSimState = followerMotorReal.getMotorInstance().simState

    /**
     * Simulated motors ignore the [InvertedValue] of the configuration: by default, their voltage and rotor readings are
     * always counterclockwise positive. Matching their orientation to the configured direction makes a positive output
     * move the simulated mechanism in its positive direction, exactly as in the real one.
     */
    private val simOrientation: ChassisReference = when(IntakeRollersConstants.PhoenixMotorConfiguration.motorDirection) {
        InvertedValue.CounterClockwise_Positive -> ChassisReference.CounterClockwise_Positive
        InvertedValue.Clockwise_Positive -> ChassisReference.Clockwise_Positive
    }

    private val inverseMotorReading: Boolean = when(IntakeRollersConstants.PhoenixMotorConfiguration.followerMotorAlignment) {
        MotorAlignmentValue.Aligned -> false
        MotorAlignmentValue.Opposed -> true
    }

    init {
        leadMotorSim.Orientation = simOrientation
        followerMotorSim.Orientation = simOrientation
    }

    /**
     * Note that [intakeRollersVelocityTarget] may contain the same value as [manualIntakeRollersVelocityTarget] when
     * [enableIntakeRollersManualVelocity] is commanded.
     */
    private val manualIntakeRollersVelocityTarget: MutAngularVelocity = DegreesPerSecond.mutable(0.0)
    private val intakeRollersVelocityTarget: MutAngularVelocity = DegreesPerSecond.mutable(0.0)

    /** Smooths the logged subsystem velocity only. Call calculate() exactly once per loop, since it stores past values. */
    private val velocityFilter: LinearFilter = LinearFilter.singlePoleIIR(
        IntakeRollersConstants.Filtering.VELOCITY_TIME_CONSTANT.seconds,
        RobotConstants.LOOP_TIME.seconds
    )

    override fun updateIntakeRollersInputs(inputs: IntakeRollersIO.IntakeRollersIOInputs,
                                           leadMotorInputs: MotorIO.MotorIOInputs, followerMotorInputs: MotorIO.MotorIOInputs) {
        leadMotorReal.updateInputs(leadMotorInputs)
        followerMotorReal.updateInputs(followerMotorInputs)

        //
        // START PHYSICS UPDATE
        //
        val appliedVolts = leadMotorSim.motorVoltage

        subsystemSim.setInputVoltage(appliedVolts)
        subsystemSim.update(RobotConstants.LOOP_TIME.seconds)

        val motorVelocity: AngularVelocity = leadMotorReal.getAngularSubsystemToMotorVelocity(
            subsystemSim.angularVelocity,
            IntakeRollersConstants.Mechanical.REDUCTION)
        val motorAcceleration: AngularAcceleration = leadMotorReal.getAngularSubsystemToMotorAcceleration(
            subsystemSim.angularAcceleration,
            IntakeRollersConstants.Mechanical.REDUCTION
        )

        leadMotorSim.setRotorVelocity(motorVelocity)
        leadMotorSim.setRotorAcceleration(motorAcceleration)

        followerMotorSim.setRotorVelocity(if (inverseMotorReading) motorVelocity.unaryMinus() else motorVelocity)
        followerMotorSim.setRotorAcceleration(if (inverseMotorReading) motorAcceleration.unaryMinus() else motorAcceleration)

        //
        // END PHYSICS UPDATE
        //

        inputs.intakeRollersActualVelocityRpm = velocityFilter.calculate(subsystemSim.angularVelocity.rotationsPerMinute)
        inputs.intakeRollersTargetVelocityRpm = intakeRollersVelocityTarget.rotationsPerMinute
        inputs.intakeRollersManualTargetVelocityRpm = manualIntakeRollersVelocityTarget.rotationsPerMinute
        inputs.intakeRollersPresetVelocityRpm = SubsystemsPresetTargets.INTAKE_ROLLERS_PRESET_RPM.rotationsPerMinute
    }

    override fun updateIntakeRollersManualVelocity(newIntakeRollersManualVelocity: AngularVelocity) {
        manualIntakeRollersVelocityTarget.mut_replace(newIntakeRollersManualVelocity)
    }

    override fun updateIntakeRollersMotorsControlGains(slot: Int) {
        // Make sure the selected slot is either 0, 1, or 2
        val validatedSlot = MathUtil.clamp(slot, 0, 2)

        when (validatedSlot) { // Update the corresponding Slot Configs. No secondary / tertiary gains declared
            0 -> {
                leadMotorReal.applySlot0Configs(SubsystemsControlGains.INTAKE_ROLLERS_MOTOR_PRIMARY_GAINS.updatePhoenixSlot0Configs())
            }
            1 -> {
                leadMotorReal.applySlot1Configs(SubsystemsControlGains.INTAKE_ROLLERS_MOTOR_PRIMARY_GAINS.updatePhoenixSlot1Configs())
            }
            else -> { // Can assume else {} branch to be 2, but defaults to primary since tertiary are not declared.
                leadMotorReal.applySlot2Configs(SubsystemsControlGains.INTAKE_ROLLERS_MOTOR_PRIMARY_GAINS.updatePhoenixSlot2Configs())
            }
        }
    }

    override fun enableIntakeRollersManualVelocity(): Runnable {
        return {
            intakeRollersVelocityTarget.mut_replace(manualIntakeRollersVelocityTarget) // Update target velocity

            leadMotorReal.angularSubsystemVelocityRequest(
                controlType = SubsystemsControlRequests.INTAKE_ROLLERS_CONTROL_TYPE,
                subsystemVelocity = manualIntakeRollersVelocityTarget,
                limits = SubsystemsMovementLimits.INTAKE_ROLLERS_VELOCITY_LIMITS,
                reduction = IntakeRollersConstants.Mechanical.REDUCTION
            )
        }
    }

    override fun enableIntakeRollersVelocity(targetVelocity: AngularVelocity): Runnable {
        return {
            intakeRollersVelocityTarget.mut_replace(targetVelocity) // Update target velocity

            leadMotorReal.angularSubsystemVelocityRequest(
                controlType = SubsystemsControlRequests.INTAKE_ROLLERS_CONTROL_TYPE,
                subsystemVelocity = targetVelocity,
                limits = SubsystemsMovementLimits.INTAKE_ROLLERS_VELOCITY_LIMITS,
                reduction = IntakeRollersConstants.Mechanical.REDUCTION
            )
        }
    }

    override fun stopIntakeRollers(): Runnable {
        return {
            intakeRollersVelocityTarget.mut_replace(0.0.rotationsPerMinute)
            leadMotorReal.stopMotor()
        }
    }

    override fun clearIntakeRollersStallState(): Runnable {
        return { leadMotorReal.clearStallState() }
    }

    override fun coastIntakeRollersMotors(): Runnable {
        return {
            leadMotorReal.coast()
            followerMotorReal.coast()
        }
    }

    override fun brakeIntakeRollersMotors(): Runnable {
        return {
            leadMotorReal.brake()
            followerMotorReal.brake()
        }
    }

    override fun initialMotorConfiguration() {
        leadMotorReal.applyFullConfigAndClearFaults(IntakeRollersConstants.PhoenixMotorConfiguration.initialMotorsConfiguration)
        followerMotorReal.applyFullConfigAndClearFaults(IntakeRollersConstants.PhoenixMotorConfiguration.initialMotorsConfiguration)

        followerMotorReal.follow(
            leadMotorReal.getMotorInstance(),
            IntakeRollersConstants.PhoenixMotorConfiguration.followerMotorAlignment)
    }
}
