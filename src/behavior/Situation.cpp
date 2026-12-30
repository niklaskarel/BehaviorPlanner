#include "planner/behavior/Situation.h"

#include <cmath>

namespace planner::behavior
{
	namespace
	{
		// Changes of the distance to the route below this value count as "not moving", in m/s.
		constexpr double MinimumApproach = 0.1;

		/// An agent as seen from the route.
		struct AgentOnRoute
		{
			double freeRoad = 0;    // Metres of the route in front of it.
			double offset = 0;      // Metres between its centre and the route.
			double approach = 0;    // Speed towards the route in m/s. Negative when it moves away.
		};

		/// Decides if the vehicle has to stop for an agent that is ahead of it.
		bool mustStopFor(const Agent& agent, const AgentOnRoute& seen, double speed, const PlannerConfig& config)
		{
			if (seen.offset < config.laneHalfWidth + agent.radius)
				return true;    // it is on our lane

			// It is only near our lane. If we cannot stop in front of it any more, we clear the area instead.
			const double braking = config.hardBraking / config.brakingReserve;
			if (stoppingDistance(speed, braking, config) > seen.freeRoad)
				return false;

			switch (agent.type)
			{
			case AgentType::Person:
				return seen.offset < config.personDistance && seen.approach > -MinimumApproach;
			case AgentType::Aircraft:
				return seen.offset < config.aircraftDistance && seen.approach > MinimumApproach;
			case AgentType::Vehicle:
				return false;
			}
			return false;
		}
	}    // namespace

	double stoppingDistance(double speed, double braking, const PlannerConfig& config)
	{
		return speed * config.reactionTime.count() + speed * speed / (2 * braking);
	}

	Situation assess(const WorldState& world, const routing::Path& route, const PlannerConfig& config)
	{
		const double progress = route.project(world.vehicle.position, 0, route.length()).along;

		Situation situation;
		situation.speed = world.vehicle.speed;
		situation.distanceToGoal = route.length() - progress;

		for (const Agent& agent : world.agents)
		{
			const double reach = config.vehicleRadius + agent.radius;
			const double searchEnd = progress + config.lookAhead + reach;

			const routing::Projection now = route.project(agent.position, progress, searchEnd);
			if (now.along <= progress)
				continue;    // beside or behind the vehicle

			// Where the agent is in one second if it keeps its speed and direction.
			const routing::Point next{agent.position.x + agent.speed * std::cos(agent.heading),
									  agent.position.y + agent.speed * std::sin(agent.heading)};

			AgentOnRoute seen;
			seen.freeRoad = now.along - progress - reach;
			seen.offset = now.offset;
			seen.approach = now.offset - route.project(next, progress, searchEnd).offset;

			if (!mustStopFor(agent, seen, situation.speed, config))
				continue;
			if (!situation.conflict.has_value() || seen.freeRoad < situation.conflict->freeRoad)
				situation.conflict = Conflict{agent.type, seen.freeRoad};
		}
		return situation;
	}
}    // namespace planner::behavior
