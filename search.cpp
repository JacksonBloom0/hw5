/*
 * STUDENT CODE - EDIT THIS FILE
 */

#include "search.h"

#include <algorithm>
#include <cmath>
#include <queue>
#include <functional>
#include <iostream>

std::priority_queue<Robot, std::vector<Robot>, std::greater<Robot> > Search::getDistanceHeap(const std::vector<int>& last_segs) const // min heap
{
	std::priority_queue<Robot, std::vector<Robot>, std::greater<Robot> > r_distances; // min heap
	for (int r = 0; r < mothership.getRobotCount(); ++r) { // O(N)
		if (mothership.getRobotPosition(r) <= last_segs[r]) {
			r_distances.push(Robot(r, distance(seafloorSurvey.last_debris_recorded(), r)));
		}
	}
	return r_distances;
}


Search::Search(Mothership &mothership)
    : mothership(mothership)
// , robotSelector(mothership, seafloorSurvey) /* EXAMPLE
{
}


double Search::distance(Location l, int robot) const
{
  int x = std::min(std::abs(robot - l.robot), (robot + l.robot) % mothership.getRobotCount());
	int y = std::abs(l.segment - mothership.getRobotPosition(robot));

	return std::sqrt(x * x + y * y);
}

SearchResult Search::findShipwreck()
{
	const std::vector<Location> &abysses = mothership.getAbysses();
	std::vector<int> last_segments(mothership.getRobotCount(), TETHER_LENGTH);

	// std::vector<int> distances(mothership.getRobotCount(), TETHER_LENGTH);

	for (const Location &abyss : abysses) // O(A)
	{
		// std::cout << "abyss at: " << abyss.robot << ", " << abyss.segment << std::endl;
		if (abyss.segment < last_segments[abyss.robot]) {
			last_segments[abyss.robot] = abyss.segment;
		}
	}

	// std::cout << "robot count: " << mothership.getRobotCount() << std::endl;

	int robot = 0;
	while(robot < mothership.getRobotCount() && !seafloorSurvey.hasDebris()) // O(N*MAX)
	{ 
		/* Find debris by sending robots out naively (no information currently) */
		mothership.switchToRobot(robot);
		// std::cout << "last segment: " << last_segments[robot] << std::endl;
		while (mothership.getRobotPosition(robot) < last_segments[robot]) {
			// std::cout << robot << ": " << mothership.getRobotPosition(robot) << std::endl;

			const int safeDistance = last_segments[robot] - mothership.getRobotPosition(robot) - 1;
			// std::cout << "safeDistance == "<< safeDistance << std::endl;
			// std::cout << "drive distance == "<< std::min(MAX_SEGMENTS_PER_DRIVE, safeDistance) << std::endl;
			
			DriveResult result = mothership.driveActiveRobot(
					std::min(MAX_SEGMENTS_PER_DRIVE - 1, safeDistance));

			// std::cout << "drove" << std::endl;

			if (result.reason == DriveStopReason::ShipwreckFound)
			{
				return SearchResult{true, Location{robot, mothership.getRobotPosition(robot)}};
			}

			if (result.reason == DriveStopReason::DebrisFound)
			{
				seafloorSurvey.recordDebris({robot, mothership.getRobotPosition(robot)});
				break;
			}
		}
		// std::cout << "incrementing robot" << std::endl;
		robot++;

	}

	if (robot == mothership.getRobotCount()) {
		throw std::logic_error("Error: Nothing found.");
	}


	std::priority_queue<Robot, std::vector<Robot>, std::greater<Robot> > r_distancs = getDistanceHeap(last_segments);
	/* Found information: 1 debris. We can assume that more debris or the ship is present...
	send nearby robots to look
	*/

	while(!r_distancs.empty()) {  // O(N*MAX)

		Robot closest_bot = r_distancs.top();
		int next_closest_dist = TETHER_LENGTH; // Max int
		r_distancs.pop();
		if (!r_distancs.empty()) {
			next_closest_dist = r_distancs.top().distance;
		}

		mothership.switchToRobot(closest_bot.robot);
		while(mothership.getRobotPosition(closest_bot.robot) < last_segments[closest_bot.robot] && 
					closest_bot.distance < next_closest_dist)
		{
			const int safeDistance = last_segments[closest_bot.robot] - mothership.getRobotPosition(closest_bot.robot) - 1;
			// std::cout << "closest_bot.distance: " << closest_bot.distance << ", last_segments[closest_bot.robot]: " << last_segments[closest_bot.robot] << std::endl;
			// std::cout << "safeDistance == " << safeDistance << std::endl;
			// std::cout << "drive distance == "<< std::min(MAX_SEGMENTS_PER_DRIVE, safeDistance) << std::endl;
			DriveResult result = mothership.driveActiveRobot(
					std::min(MAX_SEGMENTS_PER_DRIVE, safeDistance));

			if (result.reason == DriveStopReason::ShipwreckFound)
			{
				return SearchResult{true, Location{closest_bot.robot, mothership.getRobotPosition(closest_bot.robot)}};
			}

			if (result.reason == DriveStopReason::DebrisFound)
			{
				seafloorSurvey.recordDebris({closest_bot.robot, mothership.getRobotPosition(closest_bot.robot)});

				r_distancs = getDistanceHeap(last_segments);
				break;
			}
		}
	}

	return SearchResult{false, Location{}};

}

/*

// TOY APPROACH - Depth First Search - (CHANGE OR REPLACE)
const std::vector<Location> &abysses = mothership.getAbysses();
for (int robot = 0; robot < mothership.getRobotCount(); ++robot)
{
	bool hasAbyss = false;
	int abyssSegment = 0;
	for (const Location &abyss : abysses)
	{
		if (abyss.robot == robot)
		{
			hasAbyss = true;
			abyssSegment = abyss.segment;
			break;
		}
	}

	int lastSegment = TETHER_LENGTH;
	if (hasAbyss)
	{
		lastSegment = std::min(TETHER_LENGTH, abyssSegment - 1);
	}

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


*/
