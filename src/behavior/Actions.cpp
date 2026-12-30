#include "planner/behavior/Actions.h"

#include <algorithm>
#include <cmath>

namespace planner::behavior
{
	namespace
	{
		constexpr double StandstillSpeed = 0.05;    // Slower than this counts as standing, in m/s.
		constexpr double StopTolerance = 0.1;       // Closer than this counts as "at the stopping point", in metres.

		/// Speed that lets the vehicle stop comfortably after a distance.
		SpeedCommand stopAfter(double distance, double speed, const PlannerConfig& config)
		{
			if (distance <= StopTolerance)
				return {0, config.comfortableBraking};

			// A part of the distance passes before the vehicle reacts. The rest is left for braking.
			const double rest = std::max(distance - speed * config.reactionTime.count(), 0.0);
			const double highestSpeed = std::sqrt(2 * config.comfortableBraking * rest);
			return {std::min(highestSpeed, config.cruiseSpeed), config.comfortableBraking};
		}

		/// Speed that lets the vehicle stop in front of the conflict. Without a conflict it stops at once.
		SpeedCommand stopBeforeConflict(const Situation& situation, const PlannerConfig& config)
		{
			const double freeRoad = situation.conflict.has_value() ? situation.conflict->freeRoad : 0;
			return stopAfter(freeRoad - config.stopGap, situation.speed, config);
		}
	}    // namespace

	// ---- DrivingAction ----

	DrivingAction::DrivingAction(const std::string& name, const BT::NodeConfig& nodeConfig, PlanningData& data)
		: BT::StatefulActionNode(name, nodeConfig)
		, m_data(data)
	{
	}

	BT::PortsList DrivingAction::providedPorts()
	{
		return {};
	}

	BT::NodeStatus DrivingAction::onStart()
	{
		return onRunning();
	}

	BT::NodeStatus DrivingAction::onRunning()
	{
		m_data.decision = decide(m_data.situation, m_data.config);
		return isFinished(m_data.situation) ? BT::NodeStatus::SUCCESS : BT::NodeStatus::RUNNING;
	}

	void DrivingAction::onHalted()
	{
		// Nothing to clean up: the action that takes over writes its own decision.
	}

	// ---- EmergencyStopAction ----

	Decision EmergencyStopAction::decide(const Situation&, const PlannerConfig& config) const
	{
		return {Behavior::EmergencyStop, {0, config.hardBraking}};
	}

	bool EmergencyStopAction::isFinished(const Situation& situation) const
	{
		return situation.speed < StandstillSpeed;
	}

	// ---- WaitAction ----

	Decision WaitAction::decide(const Situation& situation, const PlannerConfig& config) const
	{
		return {Behavior::Wait, stopBeforeConflict(situation, config)};
	}

	bool WaitAction::isFinished(const Situation&) const
	{
		return false;    // ends when the road is no longer blocked
	}

	// ---- YieldAction ----

	Decision YieldAction::decide(const Situation& situation, const PlannerConfig& config) const
	{
		return {Behavior::Yield, stopBeforeConflict(situation, config)};
	}

	bool YieldAction::isFinished(const Situation&) const
	{
		return false;    // ends when the person has left the road
	}

	// ---- FollowRouteAction ----

	Decision FollowRouteAction::decide(const Situation& situation, const PlannerConfig& config) const
	{
		const Behavior behavior = isFinished(situation) ? Behavior::Arrived : Behavior::FollowRoute;
		return {behavior, stopAfter(situation.distanceToGoal, situation.speed, config)};
	}

	bool FollowRouteAction::isFinished(const Situation& situation) const
	{
		return situation.distanceToGoal <= StopTolerance && situation.speed < StandstillSpeed;
	}
}    // namespace planner::behavior
