package frc.tecdroid3354.subsystems.templates.angularVelocity;

import edu.wpi.first.units.measure.AngularVelocity;
import frc.tecdroid3354.utils.interfaces.MotorIO;
import org.littletonrobotics.junction.AutoLog;

/**
 * I/O (Input/Output) interface intended for any {@link AngularVelocity} driven subsystem.
 * Duplicate the motor-related fields inside {@link IntakeRollersIOInputs} for the number of motors in your subsystem,
 * or delete the follower motor fields if your subsystem is single-motor.
 * <p>
 * Any changes to this or any template present in the repository must be discussed with the area Lead(s) and Captain.
 * </p>
 * <p>
 * Why is this file in Java if our primary language is Kotlin?
 *  <p>
 *  - Java annotations (i.e. {@link AutoLog @AutoLog}) are not present in kotlin.
 *      This is solvable using kapt, yet having this sort of bridge can make builds / deploys take significantly longer.
 *      Note that kapt is still being used, yet only to read the {@link AutoLog @AutoLog}
 *      generated files in kotlin classes, not to create them.
 *  </p>
 *  <p>
 *  - When using kapt to generate classes, we have to mark every field of the {@link IntakeRollersIOInputs}
 *      as @JvmField, which is just annoying and impacts readability.
 *  </p>
 * </p>
 */
public interface IntakeRollersIO {
    /**
     * Class intended to log all relevant fields that might change during a match.
     * These inputs may be used for:
     *  <p>- Creating alerts (i.e. when a motor disconnects)</p>
     *  <p>- Tune PIDF constants in AdvantageScope (using Mechanical Advantage's LoggedTunableNumber)</p>
     *  <p>- Replay a match in AdvantageScope (using Replay Mode)</p>
     *
     *  All of these fields should be published periodically through
     *  {@link org.littletonrobotics.junction.Logger Logger.processInputs(String, IOInputsAutoLogged)}
     *
     *  <p>
     *      If you are having trouble with your generated {@link IntakeRollersIOInputsAutoLogged}, it is most probably
     *      because of wrong kapt configuration. Ask an Area Lead or Captain.
     *  </p>
     */
    @AutoLog
    class IntakeRollersIOInputs {
        /** Subsystem wise fields */
        public double intakeRollersActualVelocityRpm = 0.0;
        public double intakeRollersTargetVelocityRpm = 0.0;
        public double intakeRollersManualTargetVelocityRpm = 0.0;
        public double intakeRollersPresetVelocityRpm = 0.0; // If applicable
    }

    /**
     * Intended to update any relevant fields in {@link IntakeRollersIOInputs}.
     * Might change depending on the implementation (i.e. simulation does not need to check motors' connectivity).
     * @param inputs The generated {@link IntakeRollersIOInputs} object keeping track of everything.
     */
    default void updateIntakeRollersInputs(IntakeRollersIOInputs inputs,
                                   MotorIO.MotorIOInputs leadMotorInputs, MotorIO.MotorIOInputs followerMotorInputs) { }

    /**
     * Used to update the in-file variable containing the manual target velocity. This resets with every code reload.
     * Testing / Showcase purposes.
     * @param newIntakeRollersManualVelocity Obtained live through Elastic.
     */
    default void updateIntakeRollersManualVelocity(AngularVelocity newIntakeRollersManualVelocity) { }

    /**
     * Used to re-configure the motors with the new PID, SVAG gains. These gains reset with every code reload.
     * All other settings are obtained through the pre-established motor configurations.
     * The gains will be gathered from the respective {@link frc.tecdroid3354.utils.controlProfiles.TunableControlGains}
     * inside {@link frc.tecdroid3354.constants.SubsystemsControlGains}, based on the desired slot.
     * @param slot Which control gains slot to update [0, 1, 2]
     */
    default void updateIntakeRollersMotorsControlGains(int slot) { }

    /**
     * Sets the subsystem to the manually set velocity through Elastic. This resets with every code reload.
     * <p>Make sure to update your subsystem target velocity variable for telemetry</p>
     * @see #updateIntakeRollersManualVelocity(AngularVelocity)
     * @return A {@link Runnable} setting the subsystem manual target velocity
     */
    default Runnable enableIntakeRollersManualVelocity() { return () -> {}; }

    /**
     * Only if applicable.
     * <p>Sets the subsystem to the given velocity.</p>
     * <p>This does not change live, only in-code.</p>
     * <p>Make sure to update your subsystem target velocity variable for telemetry</p>
     * @return A {@link Runnable} setting the subsystem preset target velocity
     */
    default Runnable enableIntakeRollersVelocity(AngularVelocity targetVelocity) { return () -> {}; }

    /**
     * Disables the subsystem motors.
     * @return A {@link Runnable} stopping the subsystem
     */
    default Runnable stopIntakeRollers() { return () -> {}; }

    /**
     * If the motors are stalled, they will automatically stop and block any control request. If this was caused by
     * a game piece jam or a mechanism malfunction that got solved mid-match, you need to manually called this method
     * to re-enable motor control. Make sure it has a binding in the controller.
     */
    default Runnable clearIntakeRollersStallState() { return () -> {}; }

    /**
     * Merely changes the Neutral / Idle mode of the motors to coast for easier manipulation.
     * @return A {@link Runnable} coasting all subsystem motors
     */
    default Runnable coastIntakeRollersMotors() { return () -> {}; }

    /**
     * Merely changes the Neutral / Idle mode of the motors to brake to avoid unintended movement during match.
     * @return A {@link Runnable} braking all subsystem motors
     */
    default Runnable brakeIntakeRollersMotors() { return () -> {}; }

    /**
     * Applies the configuration inside {@link IntakeRollersConstants.PhoenixMotorConfiguration}. Follower commands are included.
     */
    default void initialMotorConfiguration() { }
}
