package pedsim.core.cognition.cognitivemap;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;

import java.util.HashMap;
import java.util.Map;
import java.util.Set;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import pedsim.core.agents.Agent;
import pedsim.core.cognition.elements.Barrier;
import pedsim.core.engine.PedSimCity;

/** The barriers an agent perceives, as a set that searches read at every step. */
class KnownBarriersTest {

  private final Map<Integer, Barrier> before = new HashMap<>(PedSimCity.barriersMap);

  @BeforeEach
  void threeBarriers() {
    PedSimCity.barriersMap.clear();
    for (int id : new int[] {4, 8, 15}) {
      PedSimCity.barriersMap.put(id, new Barrier());
    }
  }

  @AfterEach
  void restore() {
    PedSimCity.barriersMap.clear();
    PedSimCity.barriersMap.putAll(before);
  }

  @Test
  void anAgentWithoutItsOwnMapPerceivesEveryBarrier() {
    assertEquals(Set.of(4, 8, 15), new CognitiveMap(new Agent() {}).getAgentKnownBarriers());
  }

  @Test
  void anAgentWithItsOwnMapPerceivesWhatItKnows() {
    CognitiveMap map = new CognitiveMap(new Agent() {});
    map.individualised = true;
    assertEquals(Set.of(), map.getAgentKnownBarriers());
    map.agentKnownBarriers.add(8);
    assertEquals(Set.of(8), map.getAgentKnownBarriers());
  }

  @Test
  void theSetIsForReadingOnly() {
    Set<Integer> barriers = new CognitiveMap(new Agent() {}).getAgentKnownBarriers();
    assertThrows(UnsupportedOperationException.class, () -> barriers.remove(4));
    assertEquals(3, PedSimCity.barriersMap.size());
  }
}
