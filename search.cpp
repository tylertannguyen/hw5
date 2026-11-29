/*
 * STUDENT CODE - EDIT THIS FILE
 */

#include "search.h"
#include <vector>
#include <algorithm>

Search::Search(Mothership &mothership)
    : mothership(mothership)
// , robotSelector(mothership, seafloorSurvey) /* EXAMPLE
{
}

SearchResult Search::findShipwreck()
{
  /* TOY APPROACH - Depth First Search - (CHANGE OR REPLACE) */
  const int robotCount = mothership.getRobotCount();
  std::vector<int> safeEnd(robotCount, TETHER_LENGTH);
  // Move each endpoint to just before that robot's first abyss
  for (const Location& abyss : mothership.getAbysses()) {
    safeEnd[abyss.robot] = std::min(safeEnd[abyss.robot], abyss.segment - 1);
}

  // Track each robot's current segment.
  std::vector<int> position(robotCount);
  for (int robot = 0; robot < robotCount; ++robot)
  {
    position[robot] = mothership.getRobotPosition(robot);
  }

  // Give each robot a turn before starting the next round.
  const int BATCH_SIZE = 2000;
  bool hasUnfinishedPath = true;

  while (hasUnfinishedPath)
  {
    hasUnfinishedPath = false;

    // Visit every robot that still has a reachable path ahead.
    for (int robot = 0; robot < robotCount; ++robot)
    {
      const int lastSegment = safeEnd[robot];

      if (position[robot] >= lastSegment)
      {
        continue;
      }

      hasUnfinishedPath = true;

      // Switching costs 200 ticks, so keep the active robot if possible.
      if (mothership.getActiveRobot() != robot)
      {
        mothership.switchToRobot(robot);
      }

      // Use batches for typical cases; finish each path in the large case.
      const int batchEnd =
          robotCount > 1000
              ? lastSegment
              : std::min(lastSegment, position[robot] + BATCH_SIZE);

      // Drive up to the batch endpoint without crossing an abyss.
      while (position[robot] < batchEnd)
      {
        const int safeDistance = batchEnd - position[robot];

        DriveResult result = mothership.driveActiveRobot(
            std::min(MAX_SEGMENTS_PER_DRIVE, safeDistance));

        // Debris or the wreck may stop a drive early.
        position[robot] += result.segmentsMoved;

        if (result.reason == DriveStopReason::ShipwreckFound)
        {
          return SearchResult{
              true,
              Location{robot, position[robot]}};
        }

        // Record debris for the signal-based decision in step four.
        if (result.reason == DriveStopReason::DebrisFound)
        {
          seafloorSurvey.recordDebris({robot, position[robot]});
        }
      }
    }
  }

  return SearchResult{false, Location{}};
}
