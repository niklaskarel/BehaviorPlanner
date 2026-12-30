#pragma once

#include "planner/behavior/PlannerConfig.h"
#include "planner/behavior/World.h"
#include "planner/routing/Path.h"

#include <optional>

namespace planner::behavior
{
	/// An agent that the vehicle has to stop for.
	struct Conflict
	{
		AgentType type = AgentType::Person;
		double freeRoad = 0;    // Metres of the route between the vehicle and the circle around the agent.
	};

	/// The world as seen from the route: only what matters for the next decision.
	struct Situation
	{
		double speed = 0;                    // Own speed in m/s.
		double distanceToGoal = 0;           // Metres left on the route.
		std::optional<Conflict> conflict;    // The nearest one. Empty if the road ahead is free.
	};

	/// Metres the vehicle needs to stop: reaction distance plus braking distance.
	double stoppingDistance(double speed, double braking, const PlannerConfig& config);

	/// Finds out what matters on the road ahead.
	Situation assess(const WorldState& world, const routing::Path& route, const PlannerConfig& config);
}    // namespace planner::behavior
