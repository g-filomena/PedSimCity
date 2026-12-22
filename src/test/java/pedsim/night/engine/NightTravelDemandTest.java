package pedsim.night.engine;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import pedsim.core.parameters.TimePars;
import pedsim.night.parameters.NightPars;

class NightTravelDemandTest {

  @Test
  void theRequestedPairsAreSpreadOverTheDarkEventsAndRoundedUp() {
    assertEquals(182, NightTravelDemand.pairsPerEvent(4000, 22));
    assertEquals(1, NightTravelDemand.pairsPerEvent(5, 5));
    assertEquals(2, NightTravelDemand.pairsPerEvent(6, 5));
  }

  @Test
  void aDateWithNoDarkEventSendsEverythingAtTheFirstOneThatComes() {
    assertEquals(4000, NightTravelDemand.pairsPerEvent(4000, 0));
  }

  @Test
  void pairsKeepTheirOwnCadenceWhateverTheReleaseEvents() {
    TimePars.setTemporalPars();
    int events = 0;
    for (double step = 1.0; step < 288.0; step += TimePars.releaseAgentsEverySteps) {
      if (NightTravelDemand.isPairEvent(step)) {
        events++;
      }
    }
    assertEquals(24 * 60 / NightPars.abReleaseEveryMinutes, events);
  }

  @Test
  void theEventsTogetherHoldTheWholeExperiment() {
    for (int requested = 1; requested <= 600; requested += 7) {
      for (int events = 1; events <= 40; events++) {
        int perEvent = NightTravelDemand.pairsPerEvent(requested, events);
        assertTrue(perEvent * events >= requested, requested + " pairs over " + events + " events");
        assertTrue(perEvent <= requested, requested + " pairs over " + events + " events");
      }
    }
  }
}
