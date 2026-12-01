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
std::vector<Robot> robots;
robots.reserve(mothership.getRobotCount());
	for (int r = 0; r < mothership.getRobotCount(); ++r) {
		if (mothership.getRobotPosition(r) < last_segs[r]) {
		robots.push_back(Robot(r, -getSignalStrength(r, debris_segs), mothership.getRobotPosition(r)));
		}
	}
	// Heapify all entries together in O(N).
	return std::priority_queue<Robot, std::vector<Robot>, std::greater<Robot> >(
	std::greater<Robot>(), std::move(robots));
}

 
SearchResult Search::findShipwreck()
{
	const int robot_count = mothership.getRobotCount();
	const std::vector<Location> &abysses = mothership.getAbysses();
	std::vector<int> last_segments(robot_count, TETHER_LENGTH);
	std::vector<std::vector<int> > debris_segments(robot_count);
	const int search_batch = 2 * SIGNAL_RANGE;

	for (const Location &abyss : abysses)
	{
		last_segments[abyss.robot] = std::min(last_segments[abyss.robot], abyss.segment - 1);
	}

	bool has_debris = false;
	// Find initial debris, but give each robot a turn instead of exhausting one path.
	while (!has_debris)
	{
		bool made_progress = false;
		for (int robot = 0; robot < robot_count && !has_debris; ++robot)
		{
			if (mothership.getRobotPosition(robot) >= last_segments[robot]) {
				continue;
			}
			if (mothership.getActiveRobot() != robot) {
				mothership.switchToRobot(robot);
			}

			int segments_driven = 0;
			while (mothership.getRobotPosition(robot) < last_segments[robot] && segments_driven < search_batch)
			{
				const int safeDistance = last_segments[robot] - mothership.getRobotPosition(robot);
				DriveResult result = mothership.driveActiveRobot(
						std::min(MAX_SEGMENTS_PER_DRIVE, std::min(safeDistance, search_batch - segments_driven)));
				segments_driven += result.segmentsMoved;
				made_progress = true;

				if (result.reason == DriveStopReason::ShipwreckFound) {
					return SearchResult{true, Location{robot, mothership.getRobotPosition(robot)}};
				}
				if (result.reason == DriveStopReason::DebrisFound) {
					has_debris = true;
					debris_segments[robot].push_back(mothership.getRobotPosition(robot));
					break;
				}
			}
		}
		if (!made_progress) {
			return SearchResult{false, Location{}};
		}
	}

	std::priority_queue<Robot, std::vector<Robot>, std::greater<Robot> > r_signals = getSignalHeap(last_segments, debris_segments);
	std::vector<int> versions(robot_count, 0);

	while (!r_signals.empty()) {
		Robot closest_bot = r_signals.top();
		r_signals.pop();
		if (closest_bot.version != versions[closest_bot.robot] ||
				mothership.getRobotPosition(closest_bot.robot) >= last_segments[closest_bot.robot]) {
			continue;
		}

		if (mothership.getActiveRobot() != closest_bot.robot) {
			mothership.switchToRobot(closest_bot.robot);
		}
		int segments_driven = 0;
		while (mothership.getRobotPosition(closest_bot.robot) < last_segments[closest_bot.robot] &&
				segments_driven < search_batch)
		{
			const int safeDistance = last_segments[closest_bot.robot] - mothership.getRobotPosition(closest_bot.robot);
			DriveResult result = mothership.driveActiveRobot(
					std::min(MAX_SEGMENTS_PER_DRIVE, std::min(safeDistance, search_batch - segments_driven)));
			segments_driven += result.segmentsMoved;

			if (result.reason == DriveStopReason::ShipwreckFound) {
				return SearchResult{true, Location{closest_bot.robot, mothership.getRobotPosition(closest_bot.robot)}};
			}

			if (result.reason == DriveStopReason::DebrisFound)
			{
				debris_segments[closest_bot.robot].push_back(mothership.getRobotPosition(closest_bot.robot));

				// Only the two neighboring robots need new entries. Update this robot below.
				const int left = (closest_bot.robot + robot_count - 1) % robot_count;
				const int right = (closest_bot.robot + 1) % robot_count;
				const int neighbors[] = {left, right};
				for (int i = 0; i < 2; ++i) {
					const int r = neighbors[i];
					if (r == closest_bot.robot || (i == 1 && right == left) ||
							mothership.getRobotPosition(r) >= last_segments[r]) {
						continue;
					}
					++versions[r];
					r_signals.push(Robot(r, -getSignalStrength(r, debris_segments),
							mothership.getRobotPosition(r), versions[r]));
				}
			}

			closest_bot.distance = -getSignalStrength(closest_bot.robot, debris_segments);
			// priority_queue cannot replace an entry, so discard old versions when they reach the top.
			while (!r_signals.empty() &&
					(r_signals.top().version != versions[r_signals.top().robot] ||
					 mothership.getRobotPosition(r_signals.top().robot) >= last_segments[r_signals.top().robot])) {
				r_signals.pop();
			}
			if (!r_signals.empty() && closest_bot.distance > r_signals.top().distance) {
				break;
			}
			// Equal signals stay on this robot until its batch ends, saving switch costs.
		}

		if (mothership.getRobotPosition(closest_bot.robot) < last_segments[closest_bot.robot]) {
			closest_bot.position = mothership.getRobotPosition(closest_bot.robot);
			closest_bot.version = ++versions[closest_bot.robot];
			r_signals.push(closest_bot);
		}

		// Bound memory used by outdated entries; do not rebuild on every discovery.
		if (r_signals.size() > 2 * static_cast<std::size_t>(robot_count)) {
			r_signals = getSignalHeap(last_segments, debris_segments);
			std::fill(versions.begin(), versions.end(), 0);
		}
	}

	return SearchResult{false, Location{}};
}
