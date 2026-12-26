package frc.tecdroid3354.subsystems.templates.angularPosition

import com.ctre.phoenix6.signals.InvertedValue
import com.ctre.phoenix6.signals.MotorAlignmentValue
import com.ctre.phoenix6.sim.ChassisReference
import com.ctre.phoenix6.sim.TalonFXSimState
import edu.wpi.first.math.MathUtil
import edu.wpi.first.math.system.plant.DCMotor
import edu.wpi.first.math.system.plant.LinearSystemId
import edu.wpi.first.units.Units.Degrees
import edu.wpi.first.units.measure.Angle
import edu.wpi.first.units.measure.MutAngle
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim
import frc.tecdroid3354.constants.RobotConstants
import frc.tecdroid3354.constants.RobotDimensions
import frc.tecdroid3354.constants.SubsystemsControlGains
import frc.tecdroid3354.constants.SubsystemsControlRequests
import frc.tecdroid3354.constants.SubsystemsMotionTargets
import frc.tecdroid3354.constants.SubsystemsMovementLimits
import frc.tecdroid3354.constants.SubsystemsPresetTargets
import frc.tecdroid3354.utils.degrees
import frc.tecdroid3354.utils.interfaces.MotorIO
import frc.tecdroid3354.utils.devices.OpTalonFX
import frc.tecdroid3354.utils.kilogramSquareMeters
import frc.tecdroid3354.utils.meters
import frc.tecdroid3354.utils.radians
import frc.tecdroid3354.utils.radiansPerSecond
import frc.tecdroid3354.utils.seconds

class JointIOSim: JointIO {
    private val subsystemSim: SingleJointedArmSim = SingleJointedArmSim(
        LinearSystemId.createSingleJointedArmSystem(
            DCMotor.getKrakenX60Foc(JointConstants.Mechanical.NUMBER_OF_MOTORS),
            JointConstants.Mechanical.MOMENT_OF_INERTIA.kilogramSquareMeters,
            JointConstants.Mechanical.REDUCTION.getRatio()
        ),
        DCMotor.getKrakenX60Foc(JointConstants.Mechanical.NUMBER_OF_MOTORS),
        JointConstants.Mechanical.REDUCTION.getRatio(),
        RobotDimensions.ELEVATOR_MINIMUM_LENGTH.meters,
        (SubsystemsMovementLimits.JOINT_POSITION_LIMITS.minimum as Angle).radians,
        (SubsystemsMovementLimits.JOINT_POSITION_LIMITS.maximum as Angle).radians,
        true,
        SubsystemsPresetTargets.JOINT_HOME_ANGLE.radians
    )

    private val leadMotorReal     : OpTalonFX = OpTalonFX(
        id = JointConstants.Identification.LEAD_MOTOR_ID,
        canBus = JointConstants.Identification.JOINT_CANBUS,
        useHigherFrequency = JointConstants.PhoenixMotorConfiguration.ENABLE_HIGHER_FREQUENCY,
        stallConfig = JointConstants.Safety.STALL_CONFIGS,
        homingConfig = JointConstants.Safety.HOMING_CONFIGS
    )
    private val followerMotorReal : OpTalonFX = OpTalonFX(
        id = JointConstants.Identification.FOLLOWER_MOTOR_ID,
        canBus = JointConstants.Identification.JOINT_CANBUS,
        useHigherFrequency = JointConstants.PhoenixMotorConfiguration.ENABLE_HIGHER_FREQUENCY,
        stallConfig = JointConstants.Safety.STALL_CONFIGS,
        homingConfig = JointConstants.Safety.HOMING_CONFIGS
    )

    private val leadMotorSim        : TalonFXSimState = leadMotorReal.getMotorInstance().simState
    private val followerMotorSim    : TalonFXSimState = followerMotorReal.getMotorInstance().simState

    /**
     * Simulated motors ignore the [InvertedValue] of the configuration: by default, their voltage and rotor readings are
     * always counterclockwise positive. Matching their orientation to the configured direction makes a positive output
     * move the simulated mechanism in its positive direction, exactly as in the real one.
     */
    private val simOrientation: ChassisReference = when(JointConstants.PhoenixMotorConfiguration.motorDirection) {
        InvertedValue.CounterClockwise_Positive -> ChassisReference.CounterClockwise_Positive
        InvertedValue.Clockwise_Positive -> ChassisReference.Clockwise_Positive
    }

    private val inverseMotorReading: Boolean = when(JointConstants.PhoenixMotorConfiguration.followerMotorAlignment) {
        MotorAlignmentValue.Aligned -> false
        MotorAlignmentValue.Opposed -> true
    }

    init {
        leadMotorSim.Orientation = simOrientation
        followerMotorSim.Orientation = simOrientation
    }

    private val jointTargetPosition: MutAngle = Degrees.mutable(0.0)
    private val jointManualTargetPosition: MutAngle = Degrees.mutable(0.0)

    @Suppress("DuplicatedCode")
    override fun updateJointInputs(inputs: JointIO.JointIOInputs,
                                   leadMotorInputs: MotorIO.MotorIOInputs, followerMotorInputs: MotorIO.MotorIOInputs)  {
        // Make sure you update motor inputs before doing anything with them. This ensures fresh data.
        leadMotorReal.updateInputs(leadMotorInputs)
        followerMotorReal.updateInputs(followerMotorInputs)

        //
        // START PHYSICS UPDATE
        //
        val appliedVolts = leadMotorSim.motorVoltage

        subsystemSim.setInputVoltage(appliedVolts)
        subsystemSim.update(RobotConstants.LOOP_TIME.seconds)

        val motorPosition = leadMotorReal.getAngularSubsystemToMotorPosition(
            subsystemSim.angleRads.radians,
            JointConstants.Mechanical.REDUCTION
        )
        val motorVelocity = leadMotorReal.getAngularSubsystemToMotorVelocity(
            subsystemSim.velocityRadPerSec.radiansPerSecond,
            JointConstants.Mechanical.REDUCTION
        )
        val motorPositionFollower = if (inverseMotorReading) motorPosition.unaryMinus() else motorPosition
        val motorVelocityFollower = if (inverseMotorReading) motorVelocity.unaryMinus() else motorVelocity

        leadMotorSim.setRawRotorPosition(motorPosition)
        leadMotorSim.setRotorVelocity(motorVelocity)

        followerMotorSim.setRawRotorPosition(motorPositionFollower)
        followerMotorSim.setRotorVelocity(motorVelocityFollower)
        //
        // END PHYSICS UPDATE
        //
        inputs.jointActualPositionDegrees = Math.toDegrees(subsystemSim.angleRads)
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
                leadMotorReal.applySlot0Configs(SubsystemsControlGains.JOINT_MOTOR_PRIMARY_GAINS.updatePhoenixSlot0Configs())
            }
            1 -> {
                leadMotorReal.applySlot1Configs(SubsystemsControlGains.JOINT_MOTOR_PRIMARY_GAINS.updatePhoenixSlot1Configs())
            }
            else -> { // Can assume else {} branch to be 2, but defaults to primary since tertiary are not declared.
                leadMotorReal.applySlot2Configs(SubsystemsControlGains.JOINT_MOTOR_PRIMARY_GAINS.updatePhoenixSlot2Configs())
            }
        }
    }

    override fun setJointManualPosition(): Runnable {
        return {
            jointTargetPosition.mut_replace(jointManualTargetPosition)

            leadMotorReal.angularSubsystemPositionDynamicRequest(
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

            leadMotorReal.angularSubsystemPositionDynamicRequest(
                controlType = SubsystemsControlRequests.JOINT_CONTROL_TYPE,
                subsystemPosition = jointPosition,
                limits = SubsystemsMovementLimits.JOINT_POSITION_LIMITS,
                reduction = JointConstants.Mechanical.REDUCTION,
                newSubsystemMotionTargets = SubsystemsMotionTargets.JOINT_PRIMARY_MOTION_TARGETS
            )
        }
    }

    override fun stopJoint(): Runnable {
        return { leadMotorReal.stopMotor() }
    }

    override fun startJointHoming(): Runnable {
        return { leadMotorReal.startHoming() }
    }

    override fun stopJointHoming(): Runnable {
        return { leadMotorReal.stopHoming() }
    }

    override fun clearJointStallState(): Runnable {
        return { leadMotorReal.clearStallState() }
    }

    override fun coastJointMotors(): Runnable {
        return {
            leadMotorReal.coast()
            followerMotorReal.coast()
        }
    }

    override fun brakeJointMotors(): Runnable {
        return {
            leadMotorReal.brake()
            followerMotorReal.brake()
        }
    }

    override fun initialMotorConfiguration() {
        leadMotorReal.applyFullConfigAndClearFaults(JointConstants.PhoenixMotorConfiguration.initialMotorsConfiguration)
        followerMotorReal.applyFullConfigAndClearFaults(JointConstants.PhoenixMotorConfiguration.initialMotorsConfiguration)

        followerMotorReal.follow(
            leadMotorReal.getMotorInstance(),
            JointConstants.PhoenixMotorConfiguration.followerMotorAlignment)
    }
}