package first.robot.mechanisms.swerve;

import static org.wpilib.units.Units.Volts;

import com.ctre.phoenix6.CANBus;
import first.robot.Robot;
import first.robot.Robot.RobotMode;
import first.robot.components.camera.Camera;
import first.robot.components.camera.CameraIOReal;
import first.robot.mechanisms.swerve.constants.AlphaSwerveConstants;
import first.robot.mechanisms.swerve.constants.SwerveConstants;
import first.robot.mechanisms.swerve.gyro.GyroIO;
import first.robot.mechanisms.swerve.gyro.GyroIOInputsAutoLogged;
import first.robot.mechanisms.swerve.gyro.GyroIOPigeon2;
import first.robot.mechanisms.swerve.gyro.GyroIOPigeon3;
import first.robot.mechanisms.swerve.gyro.config.GyroConfig.Pigeon2ConfigWrapper;
import first.robot.mechanisms.swerve.gyro.config.GyroConfig.Pigeon3ConfigWrapper;
import first.robot.mechanisms.swerve.module.Module;
import first.robot.mechanisms.swerve.module.ModuleIOReal;
import first.robot.mechanisms.swerve.odometry.OdometryThreadIO;
import first.robot.mechanisms.swerve.odometry.OdometryThreadIO.OdometryThreadIOInputs;
import first.robot.mechanisms.swerve.odometry.PhoenixOdometryThread;
import first.robot.mechanisms.swerve.odometry.PhoenixOdometryThread.Samples;
import first.robot.mechanisms.swerve.odometry.PhoenixOdometryThread.SignalID;
import first.robot.mechanisms.swerve.odometry.PhoenixOdometryThread.SignalType;
import first.robot.util.Tracer;
import java.util.Arrays;
import java.util.List;
import java.util.Map;
import java.util.function.Supplier;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.sysid.SysIdRoutine;
import org.wpilib.command3.sysid.SysIdRoutine.Config;
import org.wpilib.command3.sysid.SysIdRoutine.Direction;
import org.wpilib.command3.sysid.SysIdRoutine.SysIdMechanism;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;

public class SwerveMechanism implements Mechanism {
  public static final SwerveConstants SWERVE_CONSTANTS = new AlphaSwerveConstants();

  private final Module[] modules; // Front Left, Front Right, Back Left, Back Right
  private final GyroIO gyroIO;
  private final GyroIOInputsAutoLogged gyroInputs = new GyroIOInputsAutoLogged();
  private final Camera[] cameras;
  private final Pose3d[] cameraPoses;
  private final OdometryThreadIO odometryThread;
  private final OdometryThreadIOInputs odometryThreadInputs = new OdometryThreadIOInputs();
  private double lastOdometryUpdateTimestamp = 0.0;

  private SwerveDriveKinematics kinematics;

  private SwerveDrivePoseEstimator estimator;

  private SwerveModulePosition[] lastModulePositions =
      new SwerveModulePosition[] {
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition()
      };
  private Rotation2d rawGyroRotation = new Rotation2d();

  private static final SignalID GYRO_SIGNAL_ID =
      new SignalID(SignalType.GYRO, PhoenixOdometryThread.GYRO_MODULE_ID);
  private static final SignalID[] DRIVE_SIGNAL_IDS = {
    new SignalID(SignalType.DRIVE, 0),
    new SignalID(SignalType.DRIVE, 1),
    new SignalID(SignalType.DRIVE, 2),
    new SignalID(SignalType.DRIVE, 3)
  };
  private static final SignalID[] TURN_SIGNAL_IDS = {
    new SignalID(SignalType.TURN, 0),
    new SignalID(SignalType.TURN, 1),
    new SignalID(SignalType.TURN, 2),
    new SignalID(SignalType.TURN, 3)
  };
  private Alert usingSyncOdoAlert = new Alert("Using Sync Odometry", Level.LOW);
  private Alert missingModuleData = new Alert("Missing Module Data", Level.HIGH);
  private Alert missingGyroData = new Alert("Missing Gyro Data", Level.MEDIUM);

  private final SysIdRoutine turnSysid;

  public SwerveMechanism(CANBus canbus) {
    // TODO: SIM VERSIONS (NON MAPLE SIM + ONCE MAPLE SIM UPDATED)
    modules =
        new Module[] {
          new Module(new ModuleIOReal(SWERVE_CONSTANTS.getFrontLeftModuleConstants(), canbus)),
          new Module(new ModuleIOReal(SWERVE_CONSTANTS.getFrontRightModuleConstants(), canbus)),
          new Module(new ModuleIOReal(SWERVE_CONSTANTS.getBackLeftModuleConstants(), canbus)),
          new Module(new ModuleIOReal(SWERVE_CONSTANTS.getBackRightModuleConstants(), canbus))
        };

    cameras =
        Arrays.stream(SWERVE_CONSTANTS.getCameraConstants())
            .map((constants) -> new Camera(new CameraIOReal(constants)))
            .toArray(Camera[]::new);

    this.cameraPoses = new Pose3d[cameras.length];
    // needed to prevent NPE
    for (int i = 0; i < cameras.length; i++) {
      cameraPoses[i] = Pose3d.ZERO;
    }

    if (SWERVE_CONSTANTS.getGyroConfig() instanceof Pigeon2ConfigWrapper configWrapper) {
      this.gyroIO = new GyroIOPigeon2(SWERVE_CONSTANTS.getGyroID(), configWrapper.inner(), canbus);
    } else if (SWERVE_CONSTANTS.getGyroConfig() instanceof Pigeon3ConfigWrapper configWrapper) {
      this.gyroIO = new GyroIOPigeon3(SWERVE_CONSTANTS.getGyroID(), configWrapper.inner(), canbus);
    } else {
      // TODO: UNIT TEST THIS
      throw new IllegalArgumentException("Gyro Configuration is of unknown type");
    }

    this.kinematics = new SwerveDriveKinematics(SWERVE_CONSTANTS.getModuleTranslations());
    // Std devs copied from reefscape
    this.estimator =
        new SwerveDrivePoseEstimator(
            kinematics,
            rawGyroRotation,
            lastModulePositions,
            new Pose2d(),
            VecBuilder.fill(0.6, 0.6, 0.07),
            VecBuilder.fill(0.9, 0.9, 0.4));

    this.odometryThread = PhoenixOdometryThread.getInstance();

    this.turnSysid =
        new SysIdRoutine(
            new Config(
                null,
                null,
                null,
                (state) ->
                    Logger.recordOutput(
                        "Swerve/" + modules[0].getPrefix() + "/Sysid State", state.toString())),
            new SysIdMechanism(
                (voltage) -> modules[0].setTurnVoltage(voltage.in(Volts)), null, this));
  }

  // Call from robot periodic
  public void periodic() {
    Tracer.trace(
        "Swerve Periodic",
        () -> {
          Tracer.trace(
              "Update odo thread inputs",
              () -> odometryThread.updateInputs(odometryThreadInputs, lastOdometryUpdateTimestamp));
          Logger.processInputs("AsyncOdo", odometryThreadInputs);
          if (!odometryThreadInputs.sampledStates.isEmpty()) {
            lastOdometryUpdateTimestamp =
                odometryThreadInputs
                    .sampledStates
                    .get(odometryThreadInputs.sampledStates.size() - 1)
                    .timestamp();
          }

          Tracer.trace("Update gyro inputs", () -> gyroIO.updateInputs(gyroInputs));
          Logger.processInputs("Swerve/Gyro", gyroInputs);

          for (Module module : modules) {
            Tracer.trace("Update module inputs for " + module.getPrefix(), module::periodic);
          }

          for (Camera camera : cameras) {
            Tracer.trace("Camera " + camera.getName() + " Periodic", camera::periodic);
          }

          Tracer.trace("Update odometry", this::updateOdometry);
          Tracer.trace("Update vision", this::updateVision);

          // Logger.recordOutput("Current Hub Pose", FieldUtils.getCurrentHubPose());
        });
  }

  private void updateOdometry() {
    List<Samples> sampledStates = odometryThreadInputs.sampledStates;
    // Use sync samples if there aren't any async ones
    if (sampledStates.size() == 0
        || Robot.isSimulation()
        || sampledStates.get(0).values().isEmpty()) {
      usingSyncOdoAlert.set(true);
      sampledStates = getSyncSamples();
    } else {
      usingSyncOdoAlert.set(false);
    }
    // Update for each set of samples
    for (Samples sample : sampledStates) {
      SwerveModulePosition[] modulePositions = new SwerveModulePosition[4];
      SwerveModulePosition[] moduleDeltas = new SwerveModulePosition[4];
      boolean hasNullModulePosition = false;
      boolean hasNullGyroRotation = false;
      // Get the positions and deltas for each module
      for (int moduleIndex = 0; moduleIndex < 4; moduleIndex++) {
        Double dist = sample.values().get(DRIVE_SIGNAL_IDS[moduleIndex]);
        if (dist == null) {
          // No value at timestamp
          hasNullModulePosition = true;
          break;
        }

        Double rot = sample.values().get(TURN_SIGNAL_IDS[moduleIndex]);
        if (rot == null) {
          hasNullModulePosition = true;
          break;
        }

        // All data exists at this timestamp
        modulePositions[moduleIndex] =
            new SwerveModulePosition(dist, Rotation2d.fromRotations(rot)); // Values from thread
        // Change since last sample
        moduleDeltas[moduleIndex] =
            new SwerveModulePosition(
                modulePositions[moduleIndex].distance - lastModulePositions[moduleIndex].distance,
                modulePositions[moduleIndex].angle.minus(lastModulePositions[moduleIndex].angle));

        lastModulePositions[moduleIndex] = modulePositions[moduleIndex];
      }

      hasNullGyroRotation =
          !gyroInputs.isConnected || (sample.values().get(GYRO_SIGNAL_ID) == null);

      // Set DS alerts
      missingModuleData.set(hasNullModulePosition);
      missingGyroData.set(hasNullGyroRotation);

      if (hasNullModulePosition && hasNullGyroRotation) {
        // Can't really do anything else rn bc theres no data
        continue;
      } else if (hasNullModulePosition && !hasNullGyroRotation) {
        rawGyroRotation = Rotation2d.fromDegrees(sample.values().get(GYRO_SIGNAL_ID));

        // If we're missing data, just update with the gyro and the previous module positions
        estimator.updateWithTime(sample.timestamp(), rawGyroRotation, lastModulePositions);
        continue;
      } else if (!hasNullModulePosition && hasNullGyroRotation) {
        Twist2d twist = kinematics.toTwist2d(moduleDeltas);
        // If theres no gyro data, update the rotation with the change in position
        rawGyroRotation = rawGyroRotation.plus(new Rotation2d(twist.dtheta));
      } else if (!hasNullModulePosition && !hasNullGyroRotation) {
        // We have all of our data
        rawGyroRotation = Rotation2d.fromDegrees(sample.values().get(GYRO_SIGNAL_ID));
      }

      // Apply update
      estimator.updateWithTime(sample.timestamp(), rawGyroRotation, modulePositions);
    }
  }

  private void updateVision() {
    for (int i = 0; i < cameras.length; i++) {
      cameras[i].updateCamera(estimator);
      cameraPoses[i] = cameras[i].getPose();
    }
    // only do all this logging stuff if we're not irl for performance

    // Logger.recordOutput("Vision/Camera Poses", cameraPoses);
    Pose3d[] arr = new Pose3d[cameras.length];
    for (int k = 0; k < cameras.length; k++) {
      // honetsly not sure if this distinction is the way to go but
      if (Robot.ROBOT_MODE == RobotMode.SIM)
        // If we're in sim, use the maplesim pose to calculate vision
        // TODO: USE MAPLE SIM POSE WHEN AVAILABLE
        arr[k] = getPose3d().transformBy(cameras[k].getCameraConstants().robotToCamera());
      else {
        // if we're in replay, use whatever the pose was
        arr[k] = getPose3d().transformBy(cameras[k].getCameraConstants().robotToCamera());
      }
    }
    // Logger.recordOutput("Vision/Camera Poses on Robot", arr);
  }

  /**
   * Generates a set of samples without using the async thread. Makes lots of Objects, so be careful
   * when using it irl!
   */
  private List<Samples> getSyncSamples() {
    return List.of(
        new Samples(
            Logger.getTimestampNanos() / 1.0e9,
            Map.of(
                new SignalID(SignalType.DRIVE, 0), modules[0].getPosition().distance,
                new SignalID(SignalType.TURN, 0), modules[0].getPosition().angle.getRotations(),
                new SignalID(SignalType.DRIVE, 1), modules[1].getPosition().distance,
                new SignalID(SignalType.TURN, 1), modules[1].getPosition().angle.getRotations(),
                new SignalID(SignalType.DRIVE, 2), modules[2].getPosition().distance,
                new SignalID(SignalType.TURN, 2), modules[2].getPosition().angle.getRotations(),
                new SignalID(SignalType.DRIVE, 3), modules[3].getPosition().distance,
                new SignalID(SignalType.TURN, 3), modules[3].getPosition().angle.getRotations(),
                new SignalID(SignalType.GYRO, PhoenixOdometryThread.GYRO_MODULE_ID),
                    gyroInputs.yaw.getDegrees())));
  }

  /**
   * Runs the modules to the specified ChassisVelocities (robot velocity)
   *
   * @param speeds the ChassisVelocities to run the drivetrain at
   * @param openLoop boolean for if the drivetrain should run with feedforward control (open loop)
   *     or with feedback control (closed loop)
   */
  private void drive(ChassisVelocities speeds, boolean openLoop) {
    // Converts time continuous chassis speeds to setpoints after the specified time (dtSeconds)
    speeds = speeds.discretize(0.02);

    // Convert drivetrain setpoint into individual module setpoints
    SwerveModuleVelocity[] states = kinematics.toSwerveModuleVelocities(speeds);
    // Makes sure each wheel isn't asked to go above its max. Recalcs the states if needed
    states =
        SwerveDriveKinematics.desaturateWheelVelocities(
            states, SWERVE_CONSTANTS.getMaxLinearSpeed());
    Logger.recordOutput("SwerveStates/Setpoints", states);

    Logger.recordOutput("Swerve/Target Speeds", speeds);

    SwerveModuleVelocity[] optimizedStates = new SwerveModuleVelocity[modules.length];

    for (int i = 0; i < optimizedStates.length; i++) {
      if (openLoop) {
        // Heuristic to enable/disable FOC
        // enables FOC if the robot is moving at less than 90% of drivetrain max speed
        final boolean focEnable =
            Math.sqrt(
                    Math.pow(this.getVelocityRobotRelative().vx, 2)
                        + Math.pow(this.getVelocityRobotRelative().vy, 2))
                < SWERVE_CONSTANTS.getMaxLinearSpeed() * 0.9; // 0.9 is 90% of drivetrain max speed
        optimizedStates[i] = modules[i].runOpenLoop(states[i], focEnable);
      } else {
        optimizedStates[i] = modules[i].runClosedLoop(states[i]);
      }
    }

    Logger.recordOutput("SwerveStates/SetpointsOptimized", optimizedStates);
  }

  /**
   * Drive closed-loop at robot relative speeds
   *
   * @param speeds robot relative speed setpoint
   * @return a command driving to target speeds
   */
  public Command driveClosedLoopRobotRelative(Supplier<ChassisVelocities> speeds) {
    return runRepeatedly(() -> drive(speeds.get(), false)).named("drive c");
  }

  /**
   * Drive closed-loop at field relative speeds
   *
   * @param speeds field relative speed setpoint
   * @return a command driving to target speeds
   */
  public Command driveClosedLoopFieldRelative(Supplier<ChassisVelocities> speeds) {
    return driveClosedLoopRobotRelative(() -> speeds.get().toRobotRelative(getRotation()));
  }

  /**
   * Drive open-loop at robot relative speeds
   *
   * @param speeds robot relative speed setpoint
   * @return a command driving to target speeds
   */
  public Command driveOpenLoopRobotRelative(Supplier<ChassisVelocities> speeds) {
    return runRepeatedly(() -> drive(speeds.get(), true)).named("drive o");
  }

  /**
   * Drive open-loop at field relative speeds
   *
   * @param speeds field relative speed setpoint
   * @return a command driving to target speeds
   */
  public Command driveOpenLoopFieldRelative(Supplier<ChassisVelocities> speeds) {
    return driveOpenLoopRobotRelative(() -> speeds.get().toRobotRelative(getRotation()));
  }

  /**
   * Stops all the modules
   *
   * @return a command stopping all the modules
   */
  public Command stop() {
    return this.run(
            (coroutine) -> {
              for (Module module : modules) {
                module.stop();
              }
            })
        .named("Stop swerve");
  }

  public Pose2d getPose() {
    return estimator.getEstimatedPosition();
  }

  public Pose3d getPose3d() {
    return new Pose3d(getPose());
  }

  public Rotation2d getRotation() {
    return getPose().getRotation();
    ;
  }

  /** Returns the module states (turn angles and drive velocities) for all of the modules. */
  @AutoLogOutput(key = "SwerveStates/Measured")
  private SwerveModuleVelocity[] getModuleVelocities() {
    SwerveModuleVelocity[] states =
        Arrays.stream(modules).map(Module::getState).toArray(SwerveModuleVelocity[]::new);
    return states;
  }

  @AutoLogOutput(key = "Odometry/Velocity Robot Relative")
  public ChassisVelocities getVelocityRobotRelative() {
    return kinematics.toChassisVelocities(getModuleVelocities());
  }

  @AutoLogOutput(key = "Odometry/Velocity Field Relative")
  public ChassisVelocities getVelocityFieldRelative() {
    return getVelocityRobotRelative().toFieldRelative(getRotation());
  }

  public void resetPose(Pose2d newPose) {
    estimator.resetPose(newPose);
    // TODO: SET MAPLE SIM POSE WHEN INTEGRATED
  }

  public void setYaw(Rotation2d newYaw) {
    resetPose(new Pose2d(getPose().getTranslation(), newYaw));
  }

  public void setGyroYaw(Rotation2d yaw) {
    gyroIO.setYaw(yaw);
  }

  public Command runTurnSysid() {
    return this.run(
            (coroutine) -> {
              coroutine.await(turnSysid.quasistatic(Direction.FORWARD));
              coroutine.await(turnSysid.quasistatic(Direction.REVERSE));
              coroutine.await(turnSysid.dynamic(Direction.FORWARD));
              coroutine.await(turnSysid.dynamic(Direction.REVERSE));
            })
        .named("Turn Sysid");
  }
}
