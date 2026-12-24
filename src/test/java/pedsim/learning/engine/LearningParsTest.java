package pedsim.learning.engine;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import pedsim.learning.parameters.LearningPars;

class LearningParsTest {

  private final String levels = LearningPars.knowledgeLevels;

  @AfterEach
  void restore() {
    LearningPars.knowledgeLevels = levels;
  }

  @Test
  void everyoneHasTheWholeCommunityByDefault() {
    assertEquals(1.0, LearningPars.knowledgeShare(0));
    assertEquals(1.0, LearningPars.knowledgeShare(17));
  }

  @Test
  void learnersTakeTheLevelsInTurnByAgentId() {
    LearningPars.knowledgeLevels = "0, 0.5,0.85";
    assertEquals(0.0, LearningPars.knowledgeShare(0));
    assertEquals(0.5, LearningPars.knowledgeShare(1));
    assertEquals(0.85, LearningPars.knowledgeShare(2));
    assertEquals(0.0, LearningPars.knowledgeShare(3));
    assertEquals(0.85, LearningPars.knowledgeShare(11));
  }

  @Test
  void aShareIsKeptBetweenNothingAndAll() {
    LearningPars.knowledgeLevels = "-0.2,1.7";
    assertEquals(0.0, LearningPars.knowledgeShare(0));
    assertEquals(1.0, LearningPars.knowledgeShare(1));
  }
}
