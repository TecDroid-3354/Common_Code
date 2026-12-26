package frc.tecdroid3354.subsystems.templates.angularPosition

import edu.wpi.first.math.MathUtil
import edu.wpi.first.units.Units.Degrees
import edu.wpi.first.units.measure.Angle
import edu.wpi.first.units.measure.MutAngle
import frc.tecdroid3354.constants.SubsystemsControlGains
import frc.tecdroid3354.constants.SubsystemsControlRequests
import frc.tecdroid3354.constants.SubsystemsMotionTargets
import frc.tecdroid3354.constants.SubsystemsMovementLimits
import frc.tecdroid3354.utils.degrees
import frc.tecdroid3354.utils.interfaces.MotorIO
import frc.tecdroid3354.utils.devices.OpTalonFX

class JointIOTalonFX: JointIO {
    private val leadMotorController: OpTalonFX = OpTalonFX(
        id = JointConstants.Identification.LEAD_MOTOR_ID,
        canBus = JointConstants.Identification.JOINT_CANBUS,
        useHigherFrequency = JointConstants.PhoenixMotorConfiguration.ENABLE_HIGHER_FREQUENCY,
        stallConfig = JointConstants.Safety.STALL_CONFIGS,
        homingConfig = JointConstants.Safety.HOMING_CONFIGS
    )
    private val followerMotorController: OpTalonFX = OpTalonFX(
        id = JointConstants.Identification.FOLLOWER_MOTOR_ID,
        canBus = JointConstants.Identification.JOINT_CANBUS,
        useHigherFrequency = JointConstants.PhoenixMotorConfiguration.ENABLE_HIGHER_FREQUENCY,
        stallConfig = JointConstants.Safety.STALL_CONFIGS,
        homingConfig = JointConstants.Safety.HOMING_CONFIGS
    )

    private val jointTargetPosition: MutAngle = Degrees.mutable(0.0)
    private val jointManualTargetPosition: MutAngle = Degrees.mutable(0.0)

    override fun updateJointInputs(inputs: JointIO.JointIOInputs,
                                   leadMotorInputs: MotorIO.MotorIOInputs, followerMotorInputs: MotorIO.MotorIOInputs) {
        // Make sure you update motor inputs before doing anything with them. This ensures fresh data.
        leadMotorController.updateInputs(leadMotorInputs)
        followerMotorController.updateInputs(followerMotorInputs)

        inputs.jointActualPositionDegrees = leadMotorController.getMotorToAngularSubsystemPosition(
            JointConstants.Mechanical.REDUCTION).degrees
        inputs.jointTargetPositionDegrees = jointTargetPosition.degrees
        inputs.jointManualTargetPositionDegrees = jointManualTargetPosition.degrees
    }

    override fun updateJointManualPosition(newJointPosition: Angle) {
        jointManualTargetPosition.mut_replace(newJointPosition)
    }

    override fun updateJointMotorsControlGains(slot: Int) {
        // Make sure the selected slot is either 0, 1, or 2
        val validatedSlot = MathUtil.clamp(slot, 0, 2)

        when (validatedSlot) { // Update the corresponding Slot Configs. No secondary / tertiary gains declared
            0 -> {
                leadMotorController.applySlot0Configs(SubsystemsControlGains.JOINT_MOTOR_PRIMARY_GAINS.updatePhoenixSlot0Configs())
            }
            1 -> {
                leadMotorController.applySlot1Configs(SubsystemsControlGains.JOINT_MOTOR_PRIMARY_GAINS.updatePhoenixSlot1Configs())
            }
            else -> { // Can assume else {} branch to be 2, but defaults to primary since tertiary are not declared.
                leadMotorController.applySlot2Configs(SubsystemsControlGains.JOINT_MOTOR_PRIMARY_GAINS.updatePhoenixSlot2Configs())
            }
        }
    }

    override fun setJointManualPosition(): Runnable {
        return {
            jointTargetPosition.mut_replace(jointManualTargetPosition)

            leadMotorController.angularSubsystemPositionDynamicRequest(
                controlType = SubsystemsControlRequests.JOINT_CONTROL_TYPE,
                subsystemPosition = jointManualTargetPosition,
                limits = SubsystemsMovementLimits.JOINT_POSITION_LIMITS,
                reduction = JointConstants.Mechanical.REDUCTION,
                newSubsystemMotionTargets = SubsystemsMotionTargets.JOINT_SECONDARY_MOTION_TARGETS
            )
        }
    }

    override fun setJointPosition(jointPosition: Angle): Runnable {
        return {
            jointTargetPosition.mut_replace(jointPosition)

            leadMotorController.angularSubsystemPositionDynamicRequest(
                controlType = SubsystemsControlRequests.JOINT_CONTROL_TYPE,
                subsystemPosition = jointPosition,
                limits = SubsystemsMovementLimits.JOINT_POSITION_LIMITS,
                reduction = JointConstants.Mechanical.REDUCTION,
                newSubsystemMotionTargets = SubsystemsMotionTargets.JOINT_PRIMARY_MOTION_TARGETS
            )
        }
    }

    override fun stopJoint(): Runnable {
        return { leadMotorController.stopMotor() }
    }

    override fun startJointHoming(): Runnable {
        return { leadMotorController.startHoming() }
    }

    override fun stopJointHoming(): Runnable {
        return { leadMotorController.stopHoming() }
    }

    override fun clearJointStallState(): Runnable {
        return { leadMotorController.clearStallState() }
    }

    override fun coastJointMotors(): Runnable {
        return {
            leadMotorController.coast()
            followerMotorController.coast()
        }
    }

    override fun brakeJointMotors(): Runnable {
        return {
            leadMotorController.brake()
            followerMotorController.brake()
        }
    }

    override fun initialMotorConfiguration() {
        leadMotorController.applyFullConfigAndClearFaults(JointConstants.PhoenixMotorConfiguration.initialMotorsConfiguration)
        followerMotorController.applyFullConfigAndClearFaults(JointConstants.PhoenixMotorConfiguration.initialMotorsConfiguration)

        followerMotorController.follow(
            leadMotorController.getMotorInstance(),
            JointConstants.PhoenixMotorConfiguration.followerMotorAlignment)
    }
}