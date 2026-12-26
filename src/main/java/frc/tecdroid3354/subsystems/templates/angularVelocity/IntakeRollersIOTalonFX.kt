package frc.tecdroid3354.subsystems.templates.angularVelocity

import edu.wpi.first.math.MathUtil
import edu.wpi.first.math.filter.LinearFilter
import edu.wpi.first.units.Units.DegreesPerSecond
import edu.wpi.first.units.measure.AngularVelocity
import edu.wpi.first.units.measure.MutAngularVelocity
import frc.tecdroid3354.constants.RobotConstants
import frc.tecdroid3354.constants.SubsystemsControlGains
import frc.tecdroid3354.constants.SubsystemsControlRequests
import frc.tecdroid3354.constants.SubsystemsMovementLimits
import frc.tecdroid3354.constants.SubsystemsPresetTargets
import frc.tecdroid3354.utils.devices.OpTalonFX
import frc.tecdroid3354.utils.interfaces.MotorIO
import frc.tecdroid3354.utils.rotationsPerMinute
import frc.tecdroid3354.utils.seconds

/**
 * Hardware layer for TalonFX motor controllers. Only file where [com.ctre.phoenix6.hardware.TalonFX]
 * motors are instantiated for this subsystem.
 *
 * **NOTE:** All methods implemented from the interface will inherit their comments. It is not necessary to repeat
 * those comments here.
 */
class IntakeRollersIOTalonFX: IntakeRollersIO {
    private val leadMotorController: OpTalonFX = OpTalonFX(
        id = IntakeRollersConstants.Identification.LEAD_MOTOR_ID,
        canBus = IntakeRollersConstants.Identification.INTAKE_ROLLERS_CANBUS,
        useHigherFrequency = IntakeRollersConstants.PhoenixMotorConfiguration.ENABLE_HIGHER_FREQUENCY,
        stallConfig = IntakeRollersConstants.Safety.STALL_CONFIGS
    )
    private val followerMotorController: OpTalonFX = OpTalonFX(
        id = IntakeRollersConstants.Identification.FOLLOWER_MOTOR_ID,
        canBus = IntakeRollersConstants.Identification.INTAKE_ROLLERS_CANBUS,
        useHigherFrequency = IntakeRollersConstants.PhoenixMotorConfiguration.ENABLE_HIGHER_FREQUENCY,
        stallConfig = IntakeRollersConstants.Safety.STALL_CONFIGS
    )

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
        // Make sure motor inputs are updated BEFORE subsystem inputs so that data is fresh.
        leadMotorController.updateInputs(leadMotorInputs)
        followerMotorController.updateInputs(followerMotorInputs)

        inputs.intakeRollersActualVelocityRpm = velocityFilter.calculate(
            leadMotorController.getMotorToAngularSubsystemVelocity(
                IntakeRollersConstants.Mechanical.REDUCTION
            ).rotationsPerMinute
        )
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
                leadMotorController.applySlot0Configs(SubsystemsControlGains.INTAKE_ROLLERS_MOTOR_PRIMARY_GAINS.updatePhoenixSlot0Configs())
            }
            1 -> {
                leadMotorController.applySlot1Configs(SubsystemsControlGains.INTAKE_ROLLERS_MOTOR_PRIMARY_GAINS.updatePhoenixSlot1Configs())
            }
            else -> { // Can assume else {} branch to be 2, but defaults to primary since tertiary are not declared.
                leadMotorController.applySlot2Configs(SubsystemsControlGains.INTAKE_ROLLERS_MOTOR_PRIMARY_GAINS.updatePhoenixSlot2Configs())
            }
        }
    }

    override fun enableIntakeRollersManualVelocity(): Runnable {
        return {
            intakeRollersVelocityTarget.mut_replace(manualIntakeRollersVelocityTarget) // Update target velocity

            leadMotorController.angularSubsystemVelocityRequest(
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

            leadMotorController.angularSubsystemVelocityRequest(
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
            leadMotorController.stopMotor()
        }
    }

    override fun clearIntakeRollersStallState(): Runnable {
        return { leadMotorController.clearStallState() }
    }

    override fun coastIntakeRollersMotors(): Runnable {
        return {
            leadMotorController.coast()
            followerMotorController.coast()
        }
    }

    override fun brakeIntakeRollersMotors(): Runnable {
        return {
            leadMotorController.brake()
            followerMotorController.brake()
        }
    }

    override fun initialMotorConfiguration() {
        leadMotorController.applyFullConfigAndClearFaults(IntakeRollersConstants.PhoenixMotorConfiguration.initialMotorsConfiguration)
        followerMotorController.applyFullConfigAndClearFaults(IntakeRollersConstants.PhoenixMotorConfiguration.initialMotorsConfiguration)

        followerMotorController.follow(
            leadMotorController.getMotorInstance(),
            IntakeRollersConstants.PhoenixMotorConfiguration.followerMotorAlignment)
    }
}