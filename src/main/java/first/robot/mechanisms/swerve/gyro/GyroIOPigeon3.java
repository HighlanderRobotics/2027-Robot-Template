package first.robot.mechanisms.swerve.gyro;

import java.util.Optional;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.units.Units;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Pigeon3Configuration;
import com.ctre.phoenix6.hardware.Pigeon3;
import com.google.common.collect.ImmutableSet;

import first.robot.mechanisms.swerve.odometry.PhoenixOdometryThread;
import first.robot.mechanisms.swerve.odometry.PhoenixOdometryThread.Registration;
import first.robot.mechanisms.swerve.odometry.PhoenixOdometryThread.SignalType;

public class GyroIOPigeon3 implements GyroIO {

  private final Pigeon3 pigeon;

  private final StatusSignal<Angle> yaw;
  private final StatusSignal<Angle> pitch;
  private final StatusSignal<Angle> roll;
  private final StatusSignal<AngularVelocity> yawVelocity;

  public GyroIOPigeon3(int id, Pigeon3Configuration config, CANBus canbus) {
    pigeon = new Pigeon3(id, canbus);

    yaw = pigeon.getYaw();
    pitch = pigeon.getPitch();
    roll = pigeon.getRoll();
    yawVelocity = pigeon.getAngularVelocityZWorld();

    BaseStatusSignal.setUpdateFrequencyForAll(50.0, pitch, roll, yawVelocity);
    yaw.setUpdateFrequency(PhoenixOdometryThread.ODOMETRY_FREQUENCY_HZ);
    PhoenixOdometryThread.getInstance()
        .registerSignals(
            new Registration(pigeon, Optional.empty(), SignalType.GYRO, ImmutableSet.of(yaw)));

    pigeon.getConfigurator().apply(config);

    pigeon.optimizeBusUtilization();
  }

  @Override
  public void updateInputs(GyroIOInputs inputs) {
    BaseStatusSignal.refreshAll(yaw, pitch, roll, yawVelocity);

    inputs.isConnected = BaseStatusSignal.isAllGood(yaw, pitch, roll, yawVelocity);
    inputs.yaw = new Rotation2d(yaw.getValue());
    inputs.pitch = new Rotation2d(pitch.getValue());
    inputs.roll = new Rotation2d(roll.getValue());
    inputs.yawVelocityRadPerSec = yawVelocity.getValue().in(Units.RadiansPerSecond);
  }

  @Override
  public void setYaw(Rotation2d yaw) {
    pigeon.setYaw(yaw.getDegrees());
  }
}
