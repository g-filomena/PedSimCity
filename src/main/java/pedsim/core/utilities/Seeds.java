package pedsim.core.utilities;

/** Seeds for generators that must not depend on one another. */
public final class Seeds {

  private Seeds() {}

  /**
   * Combines parts into one seed. Parts that differ anywhere give unrelated seeds, in the lower 32
   * bits too, the only ones {@code MersenneTwisterFast} takes.
   *
   * @param parts what the generator is for, such as the model's seed, a purpose and an agent's ID
   * @return the seed
   */
  public static long of(long... parts) {
    long seed = 0L;
    for (long part : parts) {
      seed = mix(seed + part);
    }
    return seed;
  }

  private static long mix(long key) {
    long z = key + 0x9E3779B97F4A7C15L;
    z = (z ^ (z >>> 30)) * 0xBF58476D1CE4E5B9L;
    z = (z ^ (z >>> 27)) * 0x94D049BB133111EBL;
    return z ^ (z >>> 31);
  }
}
