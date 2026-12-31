package pedsim.core.cognition.network;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.HashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.PriorityQueue;
import java.util.Set;
import java.util.concurrent.atomic.LongAdder;
import sim.graph.EdgeGraph;
import sim.graph.NodeGraph;

/**
 * Joins the separate parts of a set of streets with the shortest ways between them.
 *
 * <p>One search grows from all the parts at once. Where two of them meet there is a way from one to
 * the other, and the shortest of these that make one piece are taken: a minimum spanning tree of
 * the parts. Ties go to the lower ID, so the result does not depend on the order of the streets.
 */
final class PartsJoin {

  private static final LongAdder leftInPieces = new LongAdder();

  /** A junction the search has come to: from which part, how far, and by which street. */
  private record Reached(int part, double distance, EdgeGraph by) {}

  private record Step(NodeGraph junction, double distance) {}

  /** A street whose ends were reached from two parts, and the length of the way it closes. */
  private record Meeting(EdgeGraph street, double length) {}

  private PartsJoin() {}

  /**
   * @param streets the streets to join; not changed
   * @return the same streets, followed by those of the ways between their parts
   */
  static Set<EdgeGraph> join(Set<EdgeGraph> streets) {
    Set<EdgeGraph> joined = new LinkedHashSet<>(streets);
    Map<NodeGraph, Reached> reached = new HashMap<>();
    int parts = label(streets, reached);
    if (parts < 2) {
      return joined;
    }
    grow(reached);

    int[] group = identity(parts);
    int pieces = parts;
    for (Meeting meeting : meetings(reached)) {
      NodeGraph from = meeting.street().getFromNode();
      NodeGraph to = meeting.street().getToNode();
      int a = root(group, reached.get(from).part());
      int b = root(group, reached.get(to).part());
      if (a == b) {
        continue;
      }
      group[Math.max(a, b)] = Math.min(a, b);
      joined.add(meeting.street());
      addWayBack(from, reached, joined);
      addWayBack(to, reached, joined);
      pieces--;
      if (pieces == 1) {
        return joined;
      }
    }
    leftInPieces.increment();
    return joined;
  }

  /** How many sets were left in separate parts in this run, the city having no way between them. */
  static long leftInPieces() {
    return leftInPieces.sum();
  }

  /** Marks the junctions of the streets with the number of their part; returns how many parts. */
  private static int label(Set<EdgeGraph> streets, Map<NodeGraph, Reached> reached) {
    Map<NodeGraph, Integer> numbers = new HashMap<>();
    for (EdgeGraph street : streets) {
      numbers.putIfAbsent(street.getFromNode(), numbers.size());
      numbers.putIfAbsent(street.getToNode(), numbers.size());
    }
    int[] group = identity(numbers.size());
    for (EdgeGraph street : streets) {
      int a = root(group, numbers.get(street.getFromNode()));
      int b = root(group, numbers.get(street.getToNode()));
      group[Math.max(a, b)] = Math.min(a, b);
    }
    Map<Integer, Integer> parts = new HashMap<>();
    for (Map.Entry<NodeGraph, Integer> entry : numbers.entrySet()) {
      int part = parts.computeIfAbsent(root(group, entry.getValue()), unused -> parts.size());
      reached.put(entry.getKey(), new Reached(part, 0.0, null));
    }
    return parts.size();
  }

  /** Reaches every junction of the city from the part closest to it, along the streets. */
  private static void grow(Map<NodeGraph, Reached> reached) {
    PriorityQueue<Step> queue =
        new PriorityQueue<>(
            Comparator.comparingDouble(Step::distance)
                .thenComparingInt(step -> step.junction().getID()));
    for (NodeGraph junction : reached.keySet()) {
      queue.add(new Step(junction, 0.0));
    }
    while (!queue.isEmpty()) {
      Step step = queue.poll();
      Reached here = reached.get(step.junction());
      if (step.distance() > here.distance()) {
        continue;
      }
      for (EdgeGraph street : step.junction().getEdges()) {
        NodeGraph next = street.getOtherNode(step.junction());
        double distance = here.distance() + street.getLength();
        Reached before = reached.get(next);
        if (before == null || distance < before.distance()) {
          reached.put(next, new Reached(here.part(), distance, street));
          queue.add(new Step(next, distance));
        }
      }
    }
  }

  /** The streets where two parts meet, the shortest way first. */
  private static List<Meeting> meetings(Map<NodeGraph, Reached> reached) {
    List<Meeting> meetings = new ArrayList<>();
    for (Map.Entry<NodeGraph, Reached> entry : reached.entrySet()) {
      for (EdgeGraph street : entry.getKey().getEdges()) {
        if (street.getFromNode() != entry.getKey()) {
          continue;
        }
        Reached from = entry.getValue();
        Reached to = reached.get(street.getToNode());
        if (from.part() != to.part()) {
          meetings.add(new Meeting(street, from.distance() + street.getLength() + to.distance()));
        }
      }
    }
    meetings.sort(
        Comparator.comparingDouble(Meeting::length)
            .thenComparingInt(meeting -> meeting.street().getID()));
    return meetings;
  }

  /** Adds the streets from a junction back to the part it was reached from. */
  private static void addWayBack(
      NodeGraph junction, Map<NodeGraph, Reached> reached, Set<EdgeGraph> joined) {
    NodeGraph here = junction;
    for (EdgeGraph by = reached.get(here).by(); by != null; by = reached.get(here).by()) {
      joined.add(by);
      here = by.getOtherNode(here);
    }
  }

  private static int[] identity(int size) {
    int[] group = new int[size];
    for (int i = 0; i < size; i++) {
      group[i] = i;
    }
    return group;
  }

  private static int root(int[] group, int i) {
    int root = i;
    while (group[root] != root) {
      group[root] = group[group[root]];
      root = group[root];
    }
    return root;
  }
}
