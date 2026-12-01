/*
 * STUDENT CODE - EDIT THIS FILE
 */

 #include <cmath> // search.h uses std::abs
 #include "search.h"
 
 #include <algorithm>
 #include <queue>
 #include <functional>
 #include <vector>
 
 Search::Search(Mothership &mothership)
		 : mothership(mothership)
 {
 }

 int Search::getSignalStrength(int robot, const std::vector<std::vector<int> >& debris_segments) const {
	const int position = mothership.getRobotPosition(robot);
	const int paths[] = {robot, 
											(robot + mothership.getRobotCount() - 1) % mothership.getRobotCount(),
											(robot + 1) % mothership.getRobotCount()};
	int signal = 0;

	for (int i = 0; i < 3; ++i) {
		// Discoveries on each path are sorted because robots only move forward.
		const std::vector<int> &segments = debris_segments[paths[i]];
		auto first = std::lower_bound(segments.begin(), segments.end(), position - SIGNAL_RANGE);
		auto last = std::upper_bound(segments.begin(), segments.end(), position + SIGNAL_RANGE);
		signal += static_cast<int>(last - first);
	}
	return signal;
}

std::priority_queue<Robot, std::vector<Robot>, std::greater<Robot> > Search::getSignalHeap(const std::vector<int>& last_segs, 
																																													const std::vector<std::vector<int> >& debris_segs) const // min heap
{
	std::priority_queue<Robot, std::vector<Robot>, std::greater<Robot> > r_signals; // min heap
	for (int r = 0; r < mothership.getRobotCount(); ++r) {
		if (mothership.getRobotPosition(r) < last_segs[r]) {
			// Reuse Robot.distance as the priority: negative signal makes stronger signals win.
			r_signals.push(Robot(r, -getSignalStrength(r, debris_segs)));
		}
	}
	return r_signals;
};
 
 SearchResult Search::findShipwreck()
 {
	 const int robot_count = mothership.getRobotCount();
	 const std::vector<Location> &abysses = mothership.getAbysses();
	 std::vector<int> last_segments(robot_count, TETHER_LENGTH);
	 std::vector<std::vector<int> > debris_segments(robot_count);
 
	 for (const Location &abyss : abysses) // O(A)
	 {
		 // last_segments is the last safe segment, not the abyss itself.
		 last_segments[abyss.robot] = std::min(last_segments[abyss.robot], abyss.segment - 1);
	 }
 
	 int robot = 0;
	 while (robot < robot_count && !seafloorSurvey.hasDebris())
	 {
		 /* Find debris by sending robots out naively (no information currently). */
		 if (mothership.getRobotPosition(robot) >= last_segments[robot]) {
			 robot++;
			 continue;
		 }
		 mothership.switchToRobot(robot);
 
		 while (mothership.getRobotPosition(robot) < last_segments[robot]) {
			 const int safeDistance = last_segments[robot] - mothership.getRobotPosition(robot);
			 DriveResult result = mothership.driveActiveRobot(
					 std::min(MAX_SEGMENTS_PER_DRIVE, safeDistance));
 
			 if (result.reason == DriveStopReason::ShipwreckFound)
			 {
				 return SearchResult{true, Location{robot, mothership.getRobotPosition(robot)}};
			 }
 
			 if (result.reason == DriveStopReason::DebrisFound)
			 {
				 seafloorSurvey.recordDebris({robot, mothership.getRobotPosition(robot)});
				 debris_segments[robot].push_back(mothership.getRobotPosition(robot));
				 break;
			 }
		 }
		 robot++;
	 }
 
	 if (!seafloorSurvey.hasDebris()) {
		 return SearchResult{false, Location{}};
	 }
	 std::priority_queue<Robot, std::vector<Robot>, std::greater<Robot> > r_signals = getSignalHeap(last_segments, debris_segments);
	/* Found information: prioritize robots with more nearby discovered debris. */

	while (!r_signals.empty()) {
		Robot closest_bot = r_signals.top();
		r_signals.pop();
		bool rebuilt_heap = false;

		mothership.switchToRobot(closest_bot.robot);
		while (mothership.getRobotPosition(closest_bot.robot) < last_segments[closest_bot.robot])
		{
			const int safeDistance = last_segments[closest_bot.robot] - mothership.getRobotPosition(closest_bot.robot);
			DriveResult result = mothership.driveActiveRobot(
					std::min(MAX_SEGMENTS_PER_DRIVE, safeDistance));

			if (result.reason == DriveStopReason::ShipwreckFound)
			{
				return SearchResult{true, Location{closest_bot.robot, mothership.getRobotPosition(closest_bot.robot)}};
			}

			if (result.reason == DriveStopReason::DebrisFound)
			{
				seafloorSurvey.recordDebris({closest_bot.robot, mothership.getRobotPosition(closest_bot.robot)});
				debris_segments[closest_bot.robot].push_back(mothership.getRobotPosition(closest_bot.robot));

				r_signals = getSignalHeap(last_segments, debris_segments);
				rebuilt_heap = true;
				break;
			}

			closest_bot.distance = -getSignalStrength(closest_bot.robot, debris_segments);
			if (!r_signals.empty() && closest_bot.distance > r_signals.top().distance) {
				break;
			}
			// On equal signals, continue with this robot to avoid switching costs.
		}

		if (!rebuilt_heap && mothership.getRobotPosition(closest_bot.robot) < last_segments[closest_bot.robot]) {
			r_signals.push(closest_bot);
		}
	}

	return SearchResult{false, Location{}};
}