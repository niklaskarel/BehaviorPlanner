#pragma once

#include "planner/behavior/World.h"
#include "planner/routing/Path.h"
#include "planner/routing/RoadGraph.h"

#include <chrono>
#include <optional>
#include <string>
#include <vector>

namespace planner::simulation
{
	using Seconds = std::chrono::duration<double>;

	/// An agent with a fixed script: it stands at the start of its path, then moves along it and stops at the end.
	struct ScriptedAgent
	{
		behavior::AgentType type = behavior::AgentType::Person;
		double radius = 0;        // Metres.
		routing::Path path;
		double speed = 0;         // m/s while it moves.
		Seconds startTime{0};

		/// The agent at a moment of the simulation.
		behavior::Agent at(Seconds time) const;
	};

	/// Everything that is needed for one simulated drive.
	struct Scenario
	{
		routing::RoadGraph roads;
		routing::NodeId start = 0;
		routing::NodeId goal = 0;
		std::vector<ScriptedAgent> agents;
	};

	/// Names of the built-in scenarios.
	std::vector<std::string> scenarioNames();

	/// Creates a built-in scenario. The result is empty if the name is unknown.
	std::optional<Scenario> createScenario(const std::string& name);

	/// Shortest route from the start to the goal. Throws std::runtime_error if no road leads there.
	routing::Path routeOf(const Scenario& scenario);
}    // namespace planner::simulation
