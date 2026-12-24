package pedsim.learning.memorability;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import pedsim.learning.parameters.LearningPars;

/** The weight a route carries into memory. */
class RouteMeaningfulnessTest {

  private double gainWas;

  @BeforeEach
  void pinTheGain() {
    gainWas = LearningPars.meaningfulnessGain;
    LearningPars.meaningfulnessGain = 0.5;
  }

  @AfterEach
  void restore() {
    LearningPars.meaningfulnessGain = gainWas;
  }

  @Test
  void meaningfulnessIsTheMeanOfTheTwoSharesAndStaysInUnitRange() {
    assertEquals(0.0, RouteMeaningfulness.of(0.0, 0.0), 0.0);
    assertEquals(1.0, RouteMeaningfulness.of(1.0, 1.0), 0.0);
    assertEquals(0.5, RouteMeaningfulness.of(1.0, 0.0), 0.0);
    assertEquals(1.0, RouteMeaningfulness.of(7.0, 3.0), 0.0);
    assertEquals(0.0, RouteMeaningfulness.of(-2.0, -1.0), 0.0);
  }

  @Test
  void anUndefinedShareCountsAsNothingRatherThanPoisoningTheWeight() {
    assertEquals(0.25, RouteMeaningfulness.of(Double.NaN, 0.5), 0.0);
    assertTrue(Double.isFinite(RouteMeaningfulness.walks(Double.NaN, Double.NaN)));
  }

  @Test
  void aRouteNeverCountsForLessThanOneWalk() {
    assertEquals(1.0, RouteMeaningfulness.walks(0.0, 0.0), 0.0);
    assertEquals(1.5, RouteMeaningfulness.walks(1.0, 1.0), 0.0);
    LearningPars.meaningfulnessGain = -3.0;
    assertEquals(1.0, RouteMeaningfulness.walks(1.0, 1.0), 0.0);
  }

  @Test
  void aGainOfZeroTurnsMeaningfulnessOff() {
    LearningPars.meaningfulnessGain = 0.0;
    assertEquals(1.0, RouteMeaningfulness.walks(1.0, 1.0), 0.0);
  }
}
