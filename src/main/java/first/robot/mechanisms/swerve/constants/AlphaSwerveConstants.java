// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.mechanisms.swerve.constants;

import static org.wpilib.units.Units.Pound;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.ctre.phoenix6.sim.TalonFXSimState.MotorType;
import first.robot.components.camera.Camera.CameraConstants;
import first.robot.mechanisms.swerve.gyro.config.GyroConfig.GyroConfigWrapper;
import first.robot.mechanisms.swerve.gyro.config.GyroConfig.Pigeon2ConfigWrapper;
import first.robot.mechanisms.swerve.module.Module.ModuleConstants;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.linalg.MatBuilder;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.numbers.N8;
import org.wpilib.math.util.Nat;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.units.measure.Mass;

/** Add your docs here. */
// TODO: UPDATE w/ ALPHA BOT CONSTANTS
public class AlphaSwerveConstants extends SwerveConstants {

  @Override
  public CameraConstants[] getCameraConstants() {
    // TODO all these numbers need to be redone :thumbsup:
    final Matrix<N3, N3> BACK_LEFT_CAMERA_MATRIX =
        MatBuilder.fill(
            Nat.N3(), Nat.N3(), 906.46, 0.0, 675.30, 0.0, 907.49, 394.45, 0.0, 0.0, 1.0);
    final Matrix<N8, N1> BACK_LEFT_DIST_COEFFS =
        MatBuilder.fill(
            Nat.N8(), Nat.N1(), 0.039, -0.057, -0.005, 0.001, -0.004, -0.001, 0.003, 0.001);
    final Matrix<N3, N3> BACK_RIGHT_CAMERA_MATRIX =
        MatBuilder.fill(
            Nat.N3(), Nat.N3(), 925.82, 0.0, 633.65, 0.0, 927.87, 386.90, 0.0, 0.0, 1.0);
    final Matrix<N8, N1> BACK_RIGHT_DIST_COEFFS =
        MatBuilder.fill(
            Nat.N8(), Nat.N1(), 0.058, -0.09, 0.006, -0.003, 0.022, -0.002, 0.004, -0.001);
    final Matrix<N3, N3> FRONT_RIGHT_CAMERA_MATRIX =
        MatBuilder.fill(
            Nat.N3(), Nat.N3(), 911.67, 0.0, 663.03, 0.0, 909.82, 408.72, 0.0, 0.0, 1.0);
    final Matrix<N8, N1> FRONT_RIGHT_DIST_COEFFS =
        MatBuilder.fill(
            Nat.N8(), Nat.N1(), 0.044, -0.069, 0.001, 0.001, 0.013, -0.002, 0.004, 0.001);
    final Matrix<N3, N3> FRONT_LEFT_CAMERA_MATRIX =
        MatBuilder.fill(
            Nat.N3(), Nat.N3(), 920.37, 0.0, 657.16, 0.0, 921.82, 412.98, 0.0, 0.0, 1.0);
    final Matrix<N8, N1> FRONT_LEFT_DIST_COEFFS =
        MatBuilder.fill(
            Nat.N8(), Nat.N1(), 0.057, -0.09, -0.001, 0.002, 0.043, -0.002, 0.004, -0.002);

    final CameraConstants frontRightCamConstants =
        new CameraConstants(
            "Front_Right",
            new Transform3d(
                new Translation3d(
                    UnitConversions.inchesToMeters(9.859),
                    UnitConversions.inchesToMeters(-9.665),
                    UnitConversions.inchesToMeters(8.844)),
                new Rotation3d(
                    UnitConversions.degreesToRadians(0.0),
                    UnitConversions.degreesToRadians(-90 + 61.875), // -61.875 - 45 + 90),
                    UnitConversions.degreesToRadians(63.835 - 90))),
            FRONT_RIGHT_CAMERA_MATRIX,
            FRONT_RIGHT_DIST_COEFFS);
    final CameraConstants frontLeftCamConstants =
        new CameraConstants(
            "Front_Left",
            new Transform3d(
                new Translation3d(
                    UnitConversions.inchesToMeters(9.859),
                    UnitConversions.inchesToMeters(9.665),
                    UnitConversions.inchesToMeters(8.844)),
                new Rotation3d(
                    UnitConversions.degreesToRadians(0.0),
                    UnitConversions.degreesToRadians(-90 + 61.875), // -61.875 - 45 + 90),
                    UnitConversions.degreesToRadians(90 - 63.835))),
            FRONT_LEFT_CAMERA_MATRIX,
            FRONT_LEFT_DIST_COEFFS);

    final CameraConstants backRightCamConstants =
        new CameraConstants(
            "Back_Right",
            new Transform3d(
                new Translation3d(
                    UnitConversions.inchesToMeters(-9.859),
                    UnitConversions.inchesToMeters(-9.665),
                    UnitConversions.inchesToMeters(8.844)),
                new Rotation3d(
                    UnitConversions.degreesToRadians(0.0),
                    UnitConversions.degreesToRadians(-90 + 61.875), // -61.875 - 45 + 90),
                    UnitConversions.degreesToRadians(-63.835 - 90))),
            BACK_RIGHT_CAMERA_MATRIX,
            BACK_RIGHT_DIST_COEFFS);
    final CameraConstants backLeftCamConstants =
        new CameraConstants(
            "Back_Left",
            new Transform3d(
                new Translation3d(
                    UnitConversions.inchesToMeters(-9.859),
                    UnitConversions.inchesToMeters(9.665),
                    UnitConversions.inchesToMeters(8.844)),
                new Rotation3d(
                    UnitConversions.degreesToRadians(0.0),
                    UnitConversions.degreesToRadians(-90 + 61.875), // -61.875 - 45 + 90),
                    UnitConversions.degreesToRadians(63.835 + 90))),
            BACK_LEFT_CAMERA_MATRIX,
            BACK_LEFT_DIST_COEFFS);

    return new CameraConstants[] {
      frontRightCamConstants, frontLeftCamConstants, backRightCamConstants, backLeftCamConstants
    };
  }

  @Override
  public String getName() {
    return "Alpha";
  }

  @Override
  public double getTrackWidthX() {
    return UnitConversions.inchesToMeters(20.25);
  }

  @Override
  public double getTrackWidthY() {
    return UnitConversions.inchesToMeters(20.25);
  }

  @Override
  public double getBumperWidth() {
    return UnitConversions.inchesToMeters(33.6);
  }

  @Override
  public double getBumperLength() {
    return UnitConversions.inchesToMeters(33.6);
  }

  @Override
  public double getMaxLinearSpeed() {
    // From https://www.swervedrivespecialties.com/products/mk4n-swerve-module, L2+ with KrakenX60
    // and FOC
    return UnitConversions.feetToMeters(17.1);
  }

  @Override
  public double getMaxLinearAcceleration() {
    // copied from kelpie
    return 14.0;
  }

  @Override
  public double getDriveGearRatio() {
    // Taken from https://www.swervedrivespecialties.com/products/mk4n-swerve-module, L2+
    // configuration
    return (50.0 / 16.0) * (17.0 / 27.0) * (45.0 / 15.0);
  }

  @Override
  public double getTurnGearRatio() {
    // For SDS Mk4n
    return 18.75;
  }

  @Override
  public Mass getMass() {
    // this is for JUST the drivebase, battery, and bumpers
    return Pound.of(91.08);
  }

  @Override
  public ModuleConstants getFrontLeftModuleConstants() {
    return new ModuleConstants(
        0, "Front Left", 0, 1, 0, Rotation2d.fromRotations(-0.29).plus(Rotation2d.k180deg));
  }

  @Override
  public ModuleConstants getFrontRightModuleConstants() {
    return new ModuleConstants(1, "Front Right", 2, 3, 1, Rotation2d.fromRotations(0.012));
  }

  @Override
  public ModuleConstants getBackLeftModuleConstants() {
    return new ModuleConstants(
        2, "Back Left", 4, 5, 2, Rotation2d.fromRotations(0.229).plus(Rotation2d.k180deg));
  }

  @Override
  public ModuleConstants getBackRightModuleConstants() {
    return new ModuleConstants(3, "Back Right", 6, 7, 3, Rotation2d.fromRotations(-0.205));
  }

  @Override
  public MotorType getTurnMotorType() {
    return MotorType.KrakenX60;
  }

  @Override
  public MotorType getDriveMotorType() {
    return MotorType.KrakenX60;
  }

  @Override
  public int getGyroID() {
    return 0;
  }

  @Override
  public GyroConfigWrapper getGyroConfig() {
    Pigeon2Configuration config = new Pigeon2Configuration();
    config.MountPose.MountPosePitch = 0.18661323189735413;
    config.MountPose.MountPoseRoll = -0.706454336643219;
    config.MountPose.MountPoseYaw = 1.1713746786117554;
    return new Pigeon2ConfigWrapper(config);
  }

  @Override
  public TalonFXConfiguration getDriveConfig() {
    var driveConfig = new TalonFXConfiguration();
    // Current limits
    driveConfig.CurrentLimits.SupplyCurrentLimit = 40.0;
    driveConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
    driveConfig.CurrentLimits.StatorCurrentLimit = 120.0;
    driveConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    // Inverts
    driveConfig.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    driveConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    // Sensor
    // Meters per second
    driveConfig.Feedback.SensorToMechanismRatio = getDriveRotorToMeters();
    // Current control gains
    // Gains copied from Kelpie Swerve Constants
    // May need tuning
    driveConfig.Slot0.kV = 5.0;
    // kT (stall torque / stall current) converted to linear wheel frame
    driveConfig.Slot0.kA = 0.0; // (9.37 / 483.0) / getDriveRotorToMeters(); // 3.07135116146;
    driveConfig.Slot0.kS = 10.0;
    driveConfig.Slot0.kP = 300.0;
    driveConfig.Slot0.kD = 0.0; // 1.0;

    driveConfig.TorqueCurrent.TorqueNeutralDeadband = 10.0;

    driveConfig.MotionMagic.MotionMagicCruiseVelocity = getMaxLinearSpeed();
    driveConfig.MotionMagic.MotionMagicAcceleration = getMaxLinearAcceleration();

    return driveConfig;
  }

  @Override
  public TalonFXConfiguration getTurnConfig(int cancoderID) {
    var turnConfig = new TalonFXConfiguration();
    // Current limits
    turnConfig.CurrentLimits.SupplyCurrentLimit = 20.0;
    turnConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
    // Inverts
    turnConfig.MotorOutput.Inverted =
        getTurnMotorInverted()
            ? InvertedValue.Clockwise_Positive
            : InvertedValue.CounterClockwise_Positive;
    turnConfig.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    // Fused Cancoder
    turnConfig.Feedback.FeedbackSensorSource = FeedbackSensorSourceValue.FusedCANcoder;
    turnConfig.Feedback.FeedbackRemoteSensorID = cancoderID;
    turnConfig.Feedback.RotorToSensorRatio = getTurnGearRatio();
    turnConfig.Feedback.SensorToMechanismRatio = 1.0;
    turnConfig.Feedback.FeedbackRotorOffset = 0.0;
    // Controls Gains
    // Copied from Kelpie
    turnConfig.Slot0.kV = 0.42962962963; // ((5800 / 60) / getTurnGearRatio()) / 12
    turnConfig.Slot0.kA = 0.031543;
    turnConfig.Slot0.kS = 0.27;
    turnConfig.Slot0.kP = 20.0;
    turnConfig.Slot0.kD = 0.68275;
    turnConfig.MotionMagic.MotionMagicCruiseVelocity = (5500.0 / 60.0) / getTurnGearRatio();
    turnConfig.MotionMagic.MotionMagicAcceleration = (5500.0 / 60.0) / (getTurnGearRatio() * 0.005);
    turnConfig.ClosedLoopGeneral.ContinuousWrap = true;

    return turnConfig;
  }

  @Override
  public CANcoderConfiguration getCancoderConfig(Rotation2d cancoderOffset) {
    final CANcoderConfiguration cancoderConfig = new CANcoderConfiguration();
    cancoderConfig.MagnetSensor.MagnetOffset = cancoderOffset.getRotations();
    cancoderConfig.MagnetSensor.SensorDirection =
        getTurnMotorInverted()
            ? SensorDirectionValue.CounterClockwise_Positive
            : SensorDirectionValue.Clockwise_Positive;
    return cancoderConfig;
  }

  @Override
  public double getHeadingVelocityKP() {
    // copied from kelpie
    return 6.0;
  }
}
