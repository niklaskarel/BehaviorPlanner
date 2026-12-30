#pragma once

#include "planner/routing/Path.h"

#include <vector>

namespace planner::behavior
{
	/// Kinds of road users. The planner has different rules for each of them.
	enum class AgentType
	{
		Person,
		Vehicle,
		Aircraft
	};

	/// Somebody or something near the road. Its size is simplified to a circle.
	struct Agent
	{
		AgentType type = AgentType::Person;
		routing::Point position;    // Centre of the circle.
		double radius = 0;          // Metres.
		double heading = 0;         // Direction of travel in radians.
		double speed = 0;           // m/s.
	};

	/// The vehicle that the planner controls.
	struct Vehicle
	{
		routing::Point position;
		double heading = 0;    // Radians.
		double speed = 0;      // m/s.
	};

	/// Everything the planner knows about the world at one moment.
	struct WorldState
	{
		Vehicle vehicle;
		std::vector<Agent> agents;
	};
}    // namespace planner::behavior
