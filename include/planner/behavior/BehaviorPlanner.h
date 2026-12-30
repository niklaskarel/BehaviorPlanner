#pragma once

#include "planner/behavior/Actions.h"
#include "planner/behavior/Decision.h"
#include "planner/behavior/PlannerConfig.h"
#include "planner/behavior/World.h"
#include "planner/routing/Path.h"

#include <behaviortree_cpp/bt_factory.h>

namespace planner::behavior
{
	/// Decides in every cycle what the vehicle does next.
	/// The rules and their priorities are in a behavior tree.
	class BehaviorPlanner
	{
	public:
		BehaviorPlanner(routing::Path route, const PlannerConfig& config);

		// The nodes of the tree refer to m_data, so the planner cannot be copied or moved.
		BehaviorPlanner(const BehaviorPlanner&) = delete;
		BehaviorPlanner& operator=(const BehaviorPlanner&) = delete;

		/// Runs one planning cycle.
		Decision decide(const WorldState& world);

	private:
		routing::Path m_route;
		PlanningData m_data;
		BT::Tree m_tree;
	};
}    // namespace planner::behavior
