package first.robot.util;

import java.util.function.DoubleSupplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.driverstation.GenericHID.RumbleType;

/** A Mutexed CommandXboxController */
public class CommandXBoxControllerMechanism extends CommandXboxController implements Mechanism {

  public CommandXBoxControllerMechanism(int port) {
    super(port);
  }

  /** Rumble the controller at the specified power. */
  public Command rumbleCmd(DoubleSupplier left, DoubleSupplier right) {
    return this.run(
            coroutine -> {
              super.getHID().setRumble(RumbleType.LEFT_RUMBLE, left.getAsDouble());
              super.getHID().setRumble(RumbleType.RIGHT_RUMBLE, right.getAsDouble());
            })
        .whenExited(
            () -> {
              super.getHID().setRumble(RumbleType.LEFT_RUMBLE, 0.0);
              super.getHID().setRumble(RumbleType.RIGHT_RUMBLE, 0.0);
            })
        .named("Rumble Command");
  }

  /** Rumble the controller at the specified power. */
  public Command rumbleCmd(double left, double right) {
    return rumbleCmd(() -> left, () -> right);
  }
}
