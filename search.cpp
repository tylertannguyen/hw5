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

  // Search each robot's reachable path.
  for (int robot = 0; robot < mothership.getRobotCount(); ++robot)
  {
    const int lastSegment = safeEnd[robot];

    if (position[robot] >= lastSegment)
    {
      continue;
    }
    mothership.switchToRobot(robot);

    while (position[robot] < lastSegment)
    {
      const int safeDistance = lastSegment - position[robot];
      DriveResult result = mothership.driveActiveRobot(
          std::min(MAX_SEGMENTS_PER_DRIVE, safeDistance));

      // Record the distance actually driven; debris can stop the robot early.
      position[robot] += result.segmentsMoved;

      if (result.reason == DriveStopReason::ShipwreckFound)
      {
        return SearchResult{true, Location{robot, position[robot]}};
      }

      if (result.reason == DriveStopReason::DebrisFound)
      {
        seafloorSurvey.recordDebris({robot, position[robot]});
      }
    }
  }

  return SearchResult{false, Location{}};
}
