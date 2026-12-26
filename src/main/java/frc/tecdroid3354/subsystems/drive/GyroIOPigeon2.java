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

/** IO implementation for Pigeon 2. */
public class GyroIOPigeon2 implements GyroIO {
    private final Pigeon2 pigeon =
            new Pigeon2(SwerveTunerConstants.DrivetrainConstants.Pigeon2Id, CanBuses.INSTANCE.getCANIVORE_CANBUS());
    private final StatusSignal<Angle> yaw = pigeon.getYaw();
    private final Queue<Double> yawPositionQueue;
    private final Queue<Double> yawTimestampQueue;
    private final StatusSignal<AngularVelocity> yawVelocity = pigeon.getAngularVelocityZWorld();

    private final StatusSignal<Angle> pitch = pigeon.getPitch();
    private final Queue<Double> pitchPositionQueue;
    private final Queue<Double> pitchTimestampQueue;
    private final StatusSignal<AngularVelocity> pitchVelocity = pigeon.getAngularVelocityXWorld();

    private final StatusSignal<Angle> roll = pigeon.getRoll();
    private final Queue<Double> rollPositionQueue;
    private final Queue<Double> rollTimestampQueue;
    private final StatusSignal<AngularVelocity> rollVelocity = pigeon.getAngularVelocityYWorld();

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
        inputs.connected = BaseStatusSignal.refreshAll(yaw, yawVelocity).equals(StatusCode.OK);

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
