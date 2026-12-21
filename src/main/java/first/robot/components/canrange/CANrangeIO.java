package first.robot.components.canrange;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANrangeConfiguration;
import com.ctre.phoenix6.hardware.CANrange;
import org.littletonrobotics.junction.AutoLog;
import org.wpilib.units.measure.Distance;

public class CANrangeIO {
  @AutoLog
  public static class CANrangeIOInputs {
    public boolean connected = false;
    public double distanceMeters = 0.0;
    public boolean isDetected = false;
  }

  private final CANrange canrange;

  private final StatusSignal<Distance> distance;
  private final StatusSignal<Boolean> isDetected;

  public CANrangeIO(int CANrangeID, CANBus canbus, double xFovDegrees) {
    canrange = new CANrange(CANrangeID, canbus);
    distance = canrange.getDistance();
    isDetected = canrange.getIsDetected();

    final CANrangeConfiguration config = new CANrangeConfiguration();
    config.ToFParams.UpdateFrequency = 50; // update frequency in Hz
    config.ProximityParams.ProximityThreshold = 0.254;
    config.FovParams.FOVRangeX = xFovDegrees;

    BaseStatusSignal.setUpdateFrequencyForAll(50.0, distance, isDetected);

    canrange.getConfigurator().apply(config);
    canrange.optimizeBusUtilization();
  }

  public void updateInputs(CANrangeIOInputs inputs) {
    BaseStatusSignal.refreshAll(distance, isDetected);

    inputs.connected = BaseStatusSignal.isAllGood(distance, isDetected);
    inputs.distanceMeters = distance.getValueAsDouble();
    inputs.isDetected = isDetected.getValue();
  }
}
