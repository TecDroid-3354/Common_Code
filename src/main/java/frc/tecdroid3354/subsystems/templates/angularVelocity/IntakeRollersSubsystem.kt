package frc.tecdroid3354.subsystems.templates.angularVelocity

import edu.wpi.first.wpilibj.Alert
import edu.wpi.first.wpilibj2.command.Command
import edu.wpi.first.wpilibj2.command.SubsystemBase
import frc.tecdroid3354.constants.RobotConstants.TUNING_MODE
import frc.tecdroid3354.constants.SubsystemsControlGains
import frc.tecdroid3354.constants.SubsystemsPresetTargets
import frc.tecdroid3354.constants.SubsystemsThresholds
import frc.tecdroid3354.constants.SubsystemsTunableValues
import frc.tecdroid3354.utils.InstantCommand
import frc.tecdroid3354.utils.InstantCommandIgnoreDisabled
import frc.tecdroid3354.utils.interfaces.MotorIOInputsAutoLogged
import frc.tecdroid3354.utils.rotationsPerMinute
import org.littletonrobotics.junction.Logger
import kotlin.math.abs

class IntakeRollersSubsystem(private val io: IntakeRollersIO) : SubsystemBase(IntakeRollersConstants.Telemetry.SUBSYSTEM_TAB) {
    // Auto generated file (by @AutoLog annotation in IO Layer)
    private val inputs: IntakeRollersIOInputsAutoLogged = IntakeRollersIOInputsAutoLogged()
    private val leadMotorInputs: MotorIOInputsAutoLogged = MotorIOInputsAutoLogged()
    private val followerMotorInputs: MotorIOInputsAutoLogged = MotorIOInputsAutoLogged()

    /**
     * START OF CONNECTION ALERT VARIABLES. These alerts are published separately from other inputs.
     * This is to make sure all connection alerts are found in a shared folder.
     */
    private val leadMotorConnectionAlert: Alert =
        Alert(IntakeRollersConstants.Telemetry.LEAD_MOTOR_CONNECTION_ALERT_TAB, Alert.AlertType.kError)
    private val followerMotorConnectionAlert: Alert =
        Alert(IntakeRollersConstants.Telemetry.FOLLOWER_MOTOR_CONNECTION_ALERT_TAB, Alert.AlertType.kError)
    /**
     * END OF CONNECTION ALERT VARIABLES
     */

    /**
     * Used for all sensors / actuators configuration.
     */
    init {
        io.initialMotorConfiguration()
    }

    /**
     * Updates and logs all inputs defined in [IntakeRollersIO.IntakeRollersIOInputs].
     * Updates connection alerts based on inputs.
     * Listens to updates through [frc.tecdroid3354.utils.controlProfiles.LoggedTunableNumber]
     */
    override fun periodic() {
        // IMPORTANT: This must be the first line in periodic() so that all other methods work with fresh data.
        io.updateIntakeRollersInputs(inputs, leadMotorInputs, followerMotorInputs)

        // Logs every field to the specified directory. It can be seen live through Elastic & AdvantageScope.
        Logger.processInputs(IntakeRollersConstants.Telemetry.SUBSYSTEM_TAB, inputs)
        Logger.processInputs(IntakeRollersConstants.Telemetry.LEAD_MOTOR_INPUTS_TAB, leadMotorInputs)
        Logger.processInputs(IntakeRollersConstants.Telemetry.FOLLOWER_MOTOR_INPUTS_TAB, followerMotorInputs)

        // Update motor alerts based on inputs.
        leadMotorConnectionAlert.set(leadMotorInputs.isConnected.not())
        followerMotorConnectionAlert.set(followerMotorInputs.isConnected.not())

        // Check if ControlGains coefficients were changed live and update the motors.
        if (SubsystemsControlGains.INTAKE_ROLLERS_MOTOR_PRIMARY_GAINS.hadTunableUpdated() && TUNING_MODE) {
            io.updateIntakeRollersMotorsControlGains(0) // Updates Slot0 because is the primary set
        }

        // Check if the manual target RPMs were changed live and update the target.
        if (SubsystemsTunableValues.INTAKE_ROLLERS_MANUAL_RPM.hasChanged(hashCode()) && TUNING_MODE) {
            io.updateIntakeRollersManualVelocity(
                SubsystemsTunableValues.INTAKE_ROLLERS_MANUAL_RPM.get().rotationsPerMinute)
        }
    }

    /**
     * Enables live-tuned velocity. See implementation comment for details.
     */
    fun enableIntakeRollersManualVelocity(): Command {
        return io.enableIntakeRollersManualVelocity().InstantCommand(this)
    }

    /**
     * Enables pre-stored velocity. See implementation comment for details.
     */
    fun enableIntakeRollersPresetVelocity(): Command {
        return io.enableIntakeRollersVelocity(SubsystemsPresetTargets.INTAKE_ROLLERS_PRESET_RPM).InstantCommand(this)
    }

    fun enableOuttakeRollersPresetVelocity(): Command {
        return io.enableIntakeRollersVelocity(SubsystemsPresetTargets.INTAKE_ROLLERS_PRESET_RPM.unaryMinus()).InstantCommand(this)
    }

    /** Checks if the rollers' velocity magnitude is greater than its active threshold. */
    fun getIsActive(): Boolean {
        return abs(inputs.intakeRollersActualVelocityRpm) > SubsystemsThresholds.INTAKE_ACTIVE_THRESHOLD.rotationsPerMinute
    }

    /**
     * Stops the subsystem. See implementation for details.
     */
    fun stopIntakeRollers(): Command {
        return io.stopIntakeRollers().InstantCommandIgnoreDisabled(this)
    }

    fun clearIntakeRollersStallState(): Command {
        return io.clearIntakeRollersStallState().InstantCommandIgnoreDisabled(this)
    }

    /**
     * Changes NeutralMode / IdleMode of the motors to Coast.
     */
    fun coastIntakeRollersMotors(): Command {
        return io.coastIntakeRollersMotors().InstantCommandIgnoreDisabled(this)
    }

    /**
     * Changes NeutralMode / IdleMode of the motors to Brake.
     */
    fun brakeIntakeRollersMotors(): Command {
        return io.brakeIntakeRollersMotors().InstantCommandIgnoreDisabled(this)
    }

}

