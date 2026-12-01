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
	Robot(int r, double d=TETHER_LENGTH) : robot(r), distance(d) {}
	int robot;
	double distance;
	
	bool operator<(const Robot& rhs) const {
		return this->distance < rhs.distance;
	}
	bool operator>(const Robot& rhs) const {
		return this->distance > rhs.distance;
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

  double distance(Location, int robot) const;
  std::priority_queue<Robot, std::vector<Robot>, std::greater<Robot> > getSignalHeap(const std::vector<int>& last_segs, const std::vector<std::vector<int> >& debris_segs) const; // min heap

  int getSignalStrength(int robot, const std::vector<std::vector<int> >& debris_segments) const;


};
