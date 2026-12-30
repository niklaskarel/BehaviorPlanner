#pragma once

#include "planner/routing/RoadGraph.h"

#include <optional>

namespace planner::routing
{
	/// Finds the shortest route between two junctions with A*.
	/// The result is empty if no road leads to the goal.
	/// Throws std::invalid_argument if the start or the goal is not in the graph.
	std::optional<Path> findRoute(const RoadGraph& graph, NodeId start, NodeId goal);
}    // namespace planner::routing
