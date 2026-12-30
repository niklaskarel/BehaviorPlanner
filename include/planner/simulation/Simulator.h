#pragma once

#include "planner/behavior/Decision.h"
#include "planner/behavior/World.h"
#include "planner/routing/Path.h"
#include "planner/simulation/Scenario.h"

#include <vector>

namespace planner::simulation
{
	/// Moves the vehicle along its route and the agents along their scripts.
	/// It takes the place of the real vehicle and its sensors.
	class Simulator
	{
	public:
		Simulator(routing::Path route, std::vector<ScriptedAgent> agents);

		/// Moves everything forward by one time step.
		void step(const behavior::SpeedCommand& command, Seconds timeStep);

		Seconds time() const;
		behavior::WorldState world() const;

	private:
		routing::Path m_route;
		std::vector<ScriptedAgent> m_agents;
		Seconds m_time{0};
		double m_driven = 0;    // Metres driven along the route.
		double m_speed = 0;     // m/s.
	};
}    // namespace planner::simulation
