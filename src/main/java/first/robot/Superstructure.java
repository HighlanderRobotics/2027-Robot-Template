package first.robot;

import com.google.common.annotations.VisibleForTesting;
import java.util.HashMap;
import java.util.Map;
import org.wpilib.command3.Command;
import org.wpilib.command3.StateMachine;
import org.wpilib.command3.StateMachine.State;

public class Superstructure {

  public enum SuperState {
    // TODO: ADD MORE STATES
    IDLE,
    INTAKE,
    SCORE,
    ANTI_JAM;
  }

  private StateMachine sm = new StateMachine("Superstructure State Machine");

  // Might be premature optimization, but the map will need to store exactly one commandsv3 state
  // for each enum state
  private HashMap<SuperState, State> stateMap = new HashMap<>(SuperState.values().length);

  public Superstructure() {
    stateMap.put(
        SuperState.IDLE,
        sm.addState(
            Command.noRequirements((_) -> {})
                .named("Do nothing"))); // TODO: USE ACTUAL MECHANISM COMMANDS

    stateMap.put(
        SuperState.INTAKE, sm.addState(Command.noRequirements((_) -> {}).named("Do nothing")));

    stateMap.put(
        SuperState.SCORE, sm.addState(Command.noRequirements((_) -> {}).named("Do nothing")));

    // stateMap.put(
    //     SuperState.ANTI_JAM, sm.addState(Command.noRequirements((_) -> {}).named("Do nothing")));

    // Required initialization method
    sm.setInitialState(stateMap.get(SuperState.IDLE));
  }

  @VisibleForTesting
  Map<SuperState, State> getStateMap() {
    return stateMap;
  }
}
