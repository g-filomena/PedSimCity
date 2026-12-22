package pedsim.core.agents;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;
import pedsim.core.parameters.Pars;

class FirstStepTest {

  @Test
  void theFirstMoveCoversWhatIsLeftOfTheStepAndTheNextOnesAllOfIt() {
    double before = Pars.moveRate;
    try {
      Pars.moveRate = 400.0;
      AgentMovement movement = new AgentMovement();
      movement.startAfter(0.75);
      movement.resetReach();
      assertEquals(100.0, movement.reach, 1e-9);
      movement.resetReach();
      assertEquals(400.0, movement.reach, 1e-9);
      movement.startAfter(-1.5);
      movement.resetReach();
      assertEquals(1000.0, movement.reach, 1e-9);
    } finally {
      Pars.moveRate = before;
    }
  }
}
