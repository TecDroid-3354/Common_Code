package frc.tecdroid3354.subsystems.templates.linearDisplacement

import edu.wpi.first.math.MathUtil
import edu.wpi.first.units.Units.Inches
import edu.wpi.first.units.measure.Distance
import edu.wpi.first.units.measure.MutDistance
import frc.tecdroid3354.constants.SubsystemsControlGains
import frc.tecdroid3354.constants.SubsystemsControlRequests
import frc.tecdroid3354.constants.SubsystemsMotionTargets
import frc.tecdroid3354.constants.SubsystemsMovementLimits
import frc.tecdroid3354.utils.devices.OpTalonFX
import frc.tecdroid3354.utils.inches
import frc.tecdroid3354.utils.interfaces.MotorIO

/**
 * Hardware layer for TalonFX motor controllers. Only file where [com.ctre.phoenix6.hardware.TalonFX]
 * motors are instantiated for this subsystem.
 *
 * **NOTE:** All methods implemented from the interface will inherit their comments. It is not necessary to repeat
 * those comments here.
 */
class ElevatorIOTalonFX : ElevatorIO {
    // Make sure to configure it.
    private val leadMotorController : OpTalonFX = OpTalonFX(
        id = ElevatorConstants.Identification.LEAD_MOTOR_ID,
        canBus = ElevatorConstants.Identification.ELEVATOR_CANBUS,
        useHigherFrequency = ElevatorConstants.PhoenixMotorConfiguration.ENABLE_HIGHER_FREQUENCY,
        stallConfig = ElevatorConstants.Safety.STALL_CONFIGS,
        homingConfig = ElevatorConstants.Safety.HOMING_CONFIGS
    )
    // Make sure to configure it and set it as follower.
    private val followerMotorController : OpTalonFX = OpTalonFX(
        id = ElevatorConstants.Identification.FOLLOWER_MOTOR_ID,
        canBus = ElevatorConstants.Identification.ELEVATOR_CANBUS,
        useHigherFrequency = ElevatorConstants.PhoenixMotorConfiguration.ENABLE_HIGHER_FREQUENCY,
        stallConfig = ElevatorConstants.Safety.STALL_CONFIGS,
        homingConfig = ElevatorConstants.Safety.HOMING_CONFIGS
    )

    private val elevatorTargetDisplacement : MutDistance = Inches.mutable(0.0)
    private val elevatorManualTargetDisplacement: MutDistance = Inches.mutable(0.0)

    override fun updateElevatorInputs(inputs: ElevatorIO.ElevatorIOInputs,
                                      leadMotorInputs: MotorIO.MotorIOInputs, followerMotorInputs: MotorIO.MotorIOInputs) {
        // Make sure you update motor inputs before doing anything with them. This ensures fresh data.
        leadMotorController.updateInputs(leadMotorInputs)
        followerMotorController.updateInputs(followerMotorInputs)

        inputs.elevatorDisplacementInches = leadMotorController.getMotorToLinearSubsystemDisplacement(
            ElevatorConstants.Mechanical.REDUCTION, ElevatorConstants.Mechanical.SPROCKET).inches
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
                leadMotorController.applySlot0Configs(SubsystemsControlGains.ELEVATOR_MOTOR_PRIMARY_GAINS.updatePhoenixSlot0Configs())
            }
            1 -> {
                leadMotorController.applySlot1Configs(SubsystemsControlGains.ELEVATOR_MOTOR_PRIMARY_GAINS.updatePhoenixSlot1Configs())
            }
            else -> { // Can assume else {} branch to be 2, but defaults to primary since tertiary are not declared.
                leadMotorController.applySlot2Configs(SubsystemsControlGains.ELEVATOR_MOTOR_PRIMARY_GAINS.updatePhoenixSlot2Configs())
            }
        }
    }

    override fun setElevatorManualTargetDisplacement(): Runnable {
        return {
            this.elevatorTargetDisplacement.mut_replace(elevatorManualTargetDisplacement)

            leadMotorController.linearSubsystemPositionDynamicRequest(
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

            leadMotorController.linearSubsystemPositionDynamicRequest(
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
        return { leadMotorController.stopMotor() }
    }

    override fun startElevatorHoming(): Runnable {
        return { leadMotorController.startHoming() }
    }

    override fun stopElevatorHoming(): Runnable {
        return { leadMotorController.stopHoming() }
    }

    override fun clearElevatorStallState(): Runnable {
        return { leadMotorController.clearStallState() }
    }

    override fun coastElevatorMotors(): Runnable {
        return {
            leadMotorController.coast()
            followerMotorController.coast()
        }
    }

    override fun brakeElevatorMotors(): Runnable {
       return {
            leadMotorController.brake()
            followerMotorController.brake()
       }
    }

    override fun initialMotorConfiguration() {
        leadMotorController.applyFullConfigAndClearFaults(ElevatorConstants.PhoenixMotorConfiguration.initialMotorsConfiguration)
        followerMotorController.applyFullConfigAndClearFaults(ElevatorConstants.PhoenixMotorConfiguration.initialMotorsConfiguration)

        followerMotorController.follow(
            leadMotorController.getMotorInstance(),
            ElevatorConstants.PhoenixMotorConfiguration.followerMotorAlignment)
    }
}