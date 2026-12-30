#pragma once

#include "planner/behavior/Decision.h"
#include "planner/behavior/PlannerConfig.h"
#include "planner/behavior/Situation.h"

#include <behaviortree_cpp/action_node.h>

#include <string>

namespace planner::behavior
{
	/// Data that the nodes of the behavior tree share.
	struct PlanningData
	{
		PlannerConfig config;
		Situation situation;    // Input: what is going on.
		Decision decision;      // Output: written by the action that is ticked.
	};

	/// Base of all actions in the behavior tree. An action writes its decision in every cycle.
	/// It stays RUNNING until it is finished or a branch with a higher priority takes over.
	class DrivingAction : public BT::StatefulActionNode
	{
	public:
		DrivingAction(const std::string& name, const BT::NodeConfig& nodeConfig, PlanningData& data);

		/// Required by BehaviorTree.CPP. The actions use PlanningData instead of ports.
		static BT::PortsList providedPorts();

	private:
		/// What the vehicle does in this cycle.
		virtual Decision decide(const Situation& situation, const PlannerConfig& config) const = 0;

		/// True when the action has nothing left to do.
		virtual bool isFinished(const Situation& situation) const = 0;

		BT::NodeStatus onStart() final;
		BT::NodeStatus onRunning() final;
		void onHalted() final;

		PlanningData& m_data;
	};

	/// Brakes hard until the vehicle stands.
	class EmergencyStopAction : public DrivingAction
	{
	public:
		using DrivingAction::DrivingAction;

	private:
		Decision decide(const Situation& situation, const PlannerConfig& config) const override;
		bool isFinished(const Situation& situation) const override;
	};

	/// Stops in front of a vehicle or an aircraft that blocks the road, for as long as it is there.
	class WaitAction : public DrivingAction
	{
	public:
		using DrivingAction::DrivingAction;

	private:
		Decision decide(const Situation& situation, const PlannerConfig& config) const override;
		bool isFinished(const Situation& situation) const override;
	};

	/// Stops in front of a person, for as long as the person needs the road.
	class YieldAction : public DrivingAction
	{
	public:
		using DrivingAction::DrivingAction;

	private:
		Decision decide(const Situation& situation, const PlannerConfig& config) const override;
		bool isFinished(const Situation& situation) const override;
	};

	/// Drives along the route and stops at the goal.
	class FollowRouteAction : public DrivingAction
	{
	public:
		using DrivingAction::DrivingAction;

	private:
		Decision decide(const Situation& situation, const PlannerConfig& config) const override;
		bool isFinished(const Situation& situation) const override;
	};
}    // namespace planner::behavior
