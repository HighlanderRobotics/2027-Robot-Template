// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.components.camera;

import first.robot.components.camera.Camera.CameraConstants;
import first.robot.mechanisms.swerve.SwerveMechanism;
import java.util.Optional;
import java.util.function.Supplier;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;
import org.wpilib.fields.Field;
import org.wpilib.fields.Field.OriginPosition;
import org.wpilib.math.geometry.Pose3d;

/** Add your docs here. */
public class CameraIOSim implements CameraIO {
  private final CameraConstants constants;
  private final VisionSystemSim sim;
  private final PhotonCamera camera;
  private final PhotonCameraSim simCamera;
  public final Supplier<Pose3d> poseSupplier;

  public CameraIOSim(CameraConstants constants, Supplier<Pose3d> poseSupplier) {
    this.sim = new VisionSystemSim(constants.name());
    var cameraProp = new SimCameraProperties();
    cameraProp.setCalibration(1080, 960, constants.intrinsicsMatrix(), constants.distCoeffs());
    cameraProp.setCalibError(0.0, 0.0);
    cameraProp.setFPS(50.0);
    cameraProp.setAvgLatencyMs(30.0);
    cameraProp.setLatencyStdDevMs(5.0); // constants and other things to mimic real world conditions
    this.camera = new PhotonCamera(constants.name());
    this.simCamera =
        new PhotonCameraSim(
            camera, cameraProp, SwerveMechanism.SWERVE_CONSTANTS.getFieldTagLayout());
    simCamera.enableDrawWireframe(true);
    simCamera.setMaxSightRange(7);
    this.constants = constants;
    sim.addCamera(simCamera, constants.robotToCamera());
    try {
      final Field field = SwerveMechanism.SWERVE_CONSTANTS.getFieldTagLayout();
      field.setOrigin(OriginPosition.FIELD_CENTER);
      sim.addAprilTags(field);
    } catch (Exception e) {
      e.printStackTrace();
    }
    this.poseSupplier = poseSupplier;
  }

  @Override
  public void updateInputs(CameraIOInputs inputs) {
    inputs.connected = true;
    sim.update(poseSupplier.get());
    var results = camera.getAllUnreadResults();
    if (results.size() > 0) {
      inputs.result = results.get(results.size() - 1);
      inputs.stale = false;
    } else {
      inputs.stale = true;
    }
  }

  @Override
  public void setSimPose(Optional<EstimatedRobotPose> simEst, boolean newResult) {
    simEst.ifPresentOrElse(
        est ->
            sim.getDebugField().getObject("VisionEstimation").setPose(est.estimatedPose.toPose2d()),
        () -> {
          if (newResult) sim.getDebugField().getObject("VisionEstimation").setPoses();
        });
  }

  @Override
  public String getName() {
    return constants.name();
  }

  @Override
  public CameraConstants getCameraConstants() {
    return constants;
  }
}
