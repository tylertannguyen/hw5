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

int Search::signalStrength(
    int robot,
    const std::vector<int> &position,
    const std::vector<std::vector<int>> &debrisByRobot) const
{
  const int robotCount = static_cast<int>(position.size());
  const int neighbors[3] = {
      robot,
      (robot + 1) % robotCount,
      (robot + robotCount - 1) % robotCount};

  int total = 0;

  // Check the robot's path and the paths on either side.
  for (int i = 0; i < 3; ++i)
  {
    const int neighbor = neighbors[i];

    // Avoid counting a path twice when there are only 1 or 2 robots.
    if ((i > 0 && neighbor == robot) ||
        (i == 2 && neighbor == neighbors[1]))
    {
      continue;
    }

    const std::vector<int> &found = debrisByRobot[neighbor];

    // Debris positions are ordered because robots only move forward.
    std::vector<int>::const_iterator first = std::lower_bound(
        found.begin(), found.end(), position[robot] - SIGNAL_RANGE);
    std::vector<int>::const_iterator last = std::upper_bound(
        first, found.end(), position[robot] + SIGNAL_RANGE);

    total += static_cast<int>(last - first);
  }

  return total;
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

  // Store discovered debris by robot. Each robot finds it in segment order.
  std::vector<std::vector<int>> debrisByRobot(robotCount);

  // Choose the next robot based on known debris and search progress.
  const int BATCH_SIZE = 2000;
  int nextLargeRobot = 0;

  while (true)
  {
    int selected = -1;
    int bestSignal = -1;

    if (robotCount > 1000)
    {
      // Search large numbers of robots sequentially for better runtime.
      while (nextLargeRobot < robotCount &&
             position[nextLargeRobot] >= safeEnd[nextLargeRobot])
      {
        ++nextLargeRobot;
      }

      if (nextLargeRobot < robotCount)
      {
        selected = nextLargeRobot;
      }
    }
    else
    {
      // Prefer nearby debris. Break ties by choosing the least
      // advanced robot so every reachable path is eventually searched.
      for (int robot = 0; robot < robotCount; ++robot)
      {
        if (position[robot] >= safeEnd[robot])
        {
          continue;
        }

        const int signal =
            signalStrength(robot, position, debrisByRobot);

        if (selected == -1 ||
            signal > bestSignal ||
            (signal == bestSignal &&
             position[robot] < position[selected]))
        {
          selected = robot;
          bestSignal = signal;
        }
      }
    }

    // Stop only when every reachable path is finished.
    if (selected == -1)
    {
      break;
    }

    // Avoid paying the switching cost when this robot is already active.
    if (mothership.getActiveRobot() != selected)
    {
      mothership.switchToRobot(selected);
    }

    // Check a promising path again sooner after driving it.
    int batchEnd;

    if (robotCount > 1000)
    {
      batchEnd = safeEnd[selected];
    }
    else
    {
      int batchLength = BATCH_SIZE;

      if (bestSignal > 0)
      {
        batchLength = 500;
      }

      batchEnd = std::min(
          safeEnd[selected],
          position[selected] + batchLength);
    }

    // Drive in steps of at most 100 without passing the safe endpoint.
    while (position[selected] < batchEnd)
    {
      const int safeDistance = batchEnd - position[selected];
      DriveResult result = mothership.driveActiveRobot(
          std::min(MAX_SEGMENTS_PER_DRIVE, safeDistance));

      position[selected] += result.segmentsMoved;

      if (result.reason == DriveStopReason::ShipwreckFound)
      {
        return SearchResult{
            true,
            Location{selected, position[selected]}};
      }

      if (result.reason == DriveStopReason::DebrisFound)
      {
        // The new clue may change which robot we should drive next.
        debrisByRobot[selected].push_back(position[selected]);
        break;
      }
    }
  }

  return SearchResult{false, Location{}};
}
