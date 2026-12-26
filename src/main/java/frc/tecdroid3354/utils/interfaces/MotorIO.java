package frc.tecdroid3354.utils.interfaces;

import org.littletonrobotics.junction.AutoLog;

public interface MotorIO {

    /**
     * <p>For motors to have their own inputs object, allowing subsystem input objects to focus in subsystem-wise inputs.
     * Note that you will need to process this inputs separately inside your subsystem periodic() method.</p>
     *
     * <p>All closedLoop* inputs do not specify a unit because the motor controller (TalonFX / TalonFXS, check for others),
     * automatically adjust the units based off the motor active request - see base units in the order of
     * closedLoopReference, closedLoopReferenceSlope, closedLoopError:</p>
     *
     * <p>  - Position Request: Rotations, RPS, Rotations</p>
     * <p>  - Velocity Request: RPS, RPS^2, RPS</p>
     */
    @AutoLog
    class MotorIOInputs {
        public boolean isConnected = false;

        public boolean isStalled = false;
        public boolean isHoming = false;

        public double currentPositionRot = 0.0;
        public double currentVelocityRps = 0.0;
        public double currentAccelerationRpsSqr = 0.0;

        public double currentTemperatureCelsius = 0.0;
        public double outputVoltage = 0.0;
        public double supplyCurrent = 0.0;
        public double torqueCurrent = 0.0;

        public double closedLoopReference = 0.0;
        public double closedLoopReferenceSlope = 0.0;
        public double closedLoopError = 0.0;

        public double dutyCycle = 0.0;
    }

    default void updateInputs(MotorIOInputs inputs) {}
}
