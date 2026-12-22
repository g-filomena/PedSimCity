package pedsim.core.utilities;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.HashSet;
import java.util.Set;
import org.junit.jupiter.api.Test;

class SeedsTest {

  @Test
  void anyPartChangesTheBitsTheGeneratorTakes() {
    Set<Integer> low = new HashSet<>();
    for (int model = 0; model < 10; model++) {
      for (int purpose = 0; purpose < 5; purpose++) {
        for (int id = -500; id < 500; id++) {
          low.add((int) Seeds.of(model, purpose, id));
        }
      }
    }
    // 50,000 draws of 32 bits share about 0.3 values.
    assertTrue(low.size() > 49_990, "distinct: " + low.size());
    assertEquals(Seeds.of(1, 2, 3), Seeds.of(1, 2, 3));
    assertNotEquals(Seeds.of(1, 2), Seeds.of(2, 1));
  }
}
