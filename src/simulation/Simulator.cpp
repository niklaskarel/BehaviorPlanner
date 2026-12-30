#include "planner/simulation/Simulator.h"

#include <algorithm>
#include <utility>

namespace planner::simulation
{
	namespace
	{
		constexpr double Acceleration = 1.0;    // m/s^2.
	}

	Simulator::Simulator(routing::Path route, std::vector<ScriptedAgent> agents)
		: m_route(std::move(route))
		, m_agents(std::move(agents))
	{
	}

	void Simulator::step(const behavior::SpeedCommand& command, Seconds timeStep)
	{
		const double seconds = timeStep.count();
		const double change = std::clamp(command.targetSpeed - m_speed, -command.braking * seconds, Acceleration * seconds);
		const double newSpeed = m_speed + change;

		m_driven = std::min(m_driven + (m_speed + newSpeed) / 2 * seconds, m_route.length());
		m_speed = newSpeed;
		m_time += timeStep;
	}

	Seconds Simulator::time() const
	{
		return m_time;
	}

	behavior::WorldState Simulator::world() const
	{
		behavior::WorldState world;
		world.vehicle = {m_route.pointAt(m_driven), m_route.headingAt(m_driven), m_speed};
		for (const ScriptedAgent& agent : m_agents)
			world.agents.push_back(agent.at(m_time));
		return world;
	}
}    // namespace planner::simulation
