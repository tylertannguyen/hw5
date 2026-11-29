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
  const std::vector<Location> &abysses = mothership.getAbysses();
  const int robotCount = mothership.getRobotCount();
  std::vector<int> safeEnd(robotCount, TETHER_LENGTH);
  // Move each endpoint to just before that robot's first abyss
  for (const Location& abyss : mothership.getAbysses()) {
    safeEnd[abyss.robot] = std::min(safeEnd[abyss.robot], abyss.segment - 1);
}
  // Search each robot's reachable path.
  for (int robot = 0; robot < mothership.getRobotCount(); ++robot)
  {
    const int lastSegment = safeEnd[robot];

    if (mothership.getRobotPosition(robot) >= lastSegment)
    {
      continue;
    }
    mothership.switchToRobot(robot);

    while (mothership.getRobotPosition(robot) < lastSegment)
    {
      const int safeDistance = lastSegment - mothership.getRobotPosition(robot);
      DriveResult result = mothership.driveActiveRobot(
          std::min(MAX_SEGMENTS_PER_DRIVE, safeDistance));

      if (result.reason == DriveStopReason::ShipwreckFound)
      {
        return SearchResult{true, Location{robot, mothership.getRobotPosition(robot)}};
      }

      if (result.reason == DriveStopReason::DebrisFound)
      {
        seafloorSurvey.recordDebris({robot, mothership.getRobotPosition(robot)});
      }
    }
  }

  return SearchResult{false, Location{}};
}
