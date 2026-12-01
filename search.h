/*
 * STUDENT CODE - EDIT THIS FILE
 * Keep the class name and required interface.
 * Otherwise, add or change any data members or
 * member functions.
 */

#pragma once

#include "mothership.h"
#include "seafloor_survey.h"
#include <queue>

// #include "examples/robot_selector.h" // EXAMPLE

struct Robot {
	Robot(int r, double d=TETHER_LENGTH, int p=0, int v=0)
		: robot(r), distance(d), position(p), version(v) {}
	int robot;
	double distance; // Negative signal strength: smaller means stronger.
	int position; // Prefer less-explored paths when signals are equal.
	int version; // Identifies outdated heap entries.
	
	bool operator<(const Robot& rhs) const {
		return rhs > *this;
	}
	bool operator>(const Robot& rhs) const {
		if (distance != rhs.distance) return distance > rhs.distance;
		if (position != rhs.position) return position > rhs.position;
		return robot > rhs.robot;
	}
	bool operator==(const Robot& rhs) const {
		return std::abs(this->distance - rhs.distance) < 0.00001;
	}
};

struct RobotGreater {
  bool operator()(const Robot& lhs, const Robot& rhs) {
    return lhs > rhs;
  }
};

class Search
{
public:
  explicit Search(Mothership &mothership); // REQUIRED

  SearchResult findShipwreck(); // REQUIRED

private:
  Mothership &mothership; // REQUIRED

  SeafloorSurvey seafloorSurvey; // OPTIONAL


  // int robotsExplored = 0; // EXAMPLE
  // RobotSelector robotSelector; // EXAMPLE

  // bool isReachable(int robot) const; // EXAMPLE

  std::priority_queue<Robot, std::vector<Robot>, std::greater<Robot> > getSignalHeap(const std::vector<int>& last_segs, const std::vector<std::vector<int> >& debris_segs) const; // min heap

  int getSignalStrength(int robot, const std::vector<std::vector<int> >& debris_segments) const;


};
