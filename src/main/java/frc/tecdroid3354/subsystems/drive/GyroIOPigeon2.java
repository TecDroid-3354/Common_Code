// Copyright 2021-2024 FRC 6328
// http://github.com/Mechanical-Advantage
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// version 3 as published by the Free Software Foundation or
// available in the root directory of this project.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
// GNU General Public License for more details.

package frc.tecdroid3354.subsystems.drive;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.hardware.Pigeon2;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import frc.tecdroid3354.constants.CanBuses;
import frc.tecdroid3354.generated.SwerveTunerConstants;

import java.util.Queue;

/**
 * IO implementation for Pigeon 2.
 *
 * <p>Axis conventions (same as WPILib): X points to the front of the robot, Y to its left and Z up. Every rotation is
 * positive counterclockwise when looking from the tip of its axis towards the robot (right-hand rule):
 * <ul>
 *   <li><b>Yaw:</b> around Z. Positive when turning left.
 *   <li><b>Pitch:</b> around Y. Positive with the nose down.
 *   <li><b>Roll:</b> around X. Positive with the left side up.
 * </ul>
 *
 * <p>This expects the Pigeon to be mounted flat, with its X axis pointing to the front of the robot. If it is mounted in
 * any other way, do NOT swap the signals here: set its mount pose in the {@link Pigeon2Configuration} instead, which
 * corrects all the angles and the "World" velocities used in this class.
 */
public class GyroIOPigeon2 implements GyroIO {
    private final Pigeon2 pigeon =
            new Pigeon2(SwerveTunerConstants.DrivetrainConstants.Pigeon2Id, CanBuses.INSTANCE.getCANIVORE_CANBUS());
    private final StatusSignal<Angle> yaw = pigeon.getYaw();
    private final Queue<Double> yawPositionQueue;
    private final Queue<Double> yawTimestampQueue;
    // Yaw is around the Z axis
    private final StatusSignal<AngularVelocity> yawVelocity = pigeon.getAngularVelocityZWorld();

    private final StatusSignal<Angle> pitch = pigeon.getPitch();
    private final Queue<Double> pitchPositionQueue;
    private final Queue<Double> pitchTimestampQueue;
    // Pitch is around the Y axis
    private final StatusSignal<AngularVelocity> pitchVelocity = pigeon.getAngularVelocityYWorld();

    private final StatusSignal<Angle> roll = pigeon.getRoll();
    private final Queue<Double> rollPositionQueue;
    private final Queue<Double> rollTimestampQueue;
    // Roll is around the X axis
    private final StatusSignal<AngularVelocity> rollVelocity = pigeon.getAngularVelocityXWorld();

    public GyroIOPigeon2() {
        pigeon.getConfigurator().apply(new Pigeon2Configuration());
        pigeon.getConfigurator().setYaw(0.0);
        BaseStatusSignal.setUpdateFrequencyForAll(
                Drive.ODOMETRY_FREQUENCY,
                yaw, pitch, roll
        );
        BaseStatusSignal.setUpdateFrequencyForAll(
                50.0,
                yawVelocity, pitchVelocity, rollVelocity
        );

        pigeon.optimizeBusUtilization();
        yawTimestampQueue = PhoenixOdometryThread.getInstance().makeTimestampQueue();
        yawPositionQueue = PhoenixOdometryThread.getInstance().registerSignal(pigeon.getYaw());

        pitchTimestampQueue = PhoenixOdometryThread.getInstance().makeTimestampQueue();
        pitchPositionQueue = PhoenixOdometryThread.getInstance().registerSignal(pigeon.getPitch());

        rollTimestampQueue = PhoenixOdometryThread.getInstance().makeTimestampQueue();
        rollPositionQueue = PhoenixOdometryThread.getInstance().registerSignal(pigeon.getRoll());
    }

    @Override
    public void updateInputs(GyroIOInputs inputs) {
        inputs.connected = BaseStatusSignal.refreshAll(
                yaw, yawVelocity,
                pitch, pitchVelocity,
                roll, rollVelocity).equals(StatusCode.OK);

        // Yaw inputs
        inputs.yawPosition = Rotation2d.fromDegrees(yaw.getValueAsDouble());
        inputs.yawVelocityRadPerSec = Units.degreesToRadians(yawVelocity.getValueAsDouble());

        inputs.odometryYawTimestamps =
                yawTimestampQueue.stream().mapToDouble((Double value) -> value).toArray();
        inputs.odometryYawPositions =
                yawPositionQueue.stream().map(Rotation2d::fromDegrees).toArray(Rotation2d[]::new);
        yawTimestampQueue.clear();
        yawPositionQueue.clear();

        // Pitch inputs
        inputs.pitchPosition = Rotation2d.fromDegrees(pitch.getValueAsDouble());
        inputs.pitchVelocityRadPerSec = Units.degreesToRadians(pitchVelocity.getValueAsDouble());

        inputs.odometryPitchTimestamps =
                pitchTimestampQueue.stream().mapToDouble((Double value) -> value).toArray();
        inputs.odometryPitchPositions =
                pitchPositionQueue.stream().map(Rotation2d::fromDegrees).toArray(Rotation2d[]::new);
        pitchTimestampQueue.clear();
        pitchPositionQueue.clear();

        // Roll inputs
        inputs.rollPosition = Rotation2d.fromDegrees(roll.getValueAsDouble());
        inputs.rollVelocityRadPerSec = Units.degreesToRadians(rollVelocity.getValueAsDouble());

        inputs.odometryRollTimestamps =
                rollTimestampQueue.stream().mapToDouble((Double value) -> value).toArray();
        inputs.odometryRollPositions =
                rollPositionQueue.stream().map(Rotation2d::fromDegrees).toArray(Rotation2d[]::new);
        rollTimestampQueue.clear();
        rollPositionQueue.clear();
    }
}
