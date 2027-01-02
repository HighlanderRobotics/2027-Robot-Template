package first.robot;

import static org.junit.jupiter.api.Assertions.assertTrue;

import first.robot.Superstructure.SuperState;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

public class SuperstructureTest {
  Superstructure superstructure;

  @BeforeEach
  void setup() {
    superstructure = new Superstructure();

    // TODO: MAKE SURE ITS IN IDLE STATE TO START
  }

  @Test
  void stateMapContainsAllStates() {
    SuperState[] possibleStates = SuperState.values();

    for (SuperState state : possibleStates) {
      assertTrue(superstructure.getStateMap().containsKey(state));
    }
  }
}
