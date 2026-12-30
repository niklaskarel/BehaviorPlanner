#include "planner/behavior/BehaviorPlanner.h"

#include "planner/behavior/Situation.h"

#include <functional>
#include <utility>

namespace planner::behavior
{
	namespace
	{
		// The branches are tried from top to bottom in every cycle, so the order is the priority.
		//
		// ReactiveSequence asks its condition again in every cycle: Wait and Yield end as soon as the road is free.
		// Sequence remembers that its action is running: an emergency stop continues until the vehicle stands.
		constexpr const char* TreeXml = R"(
<root BTCPP_format="4">
  <BehaviorTree ID="Drive">
    <ReactiveFallback name="HighestPriorityFirst">
      <Sequence name="Emergency">
        <ObstacleTooClose/>
        <EmergencyStop/>
      </Sequence>
      <ReactiveSequence name="BlockedRoad">
        <RoadBlocked/>
        <Wait/>
      </ReactiveSequence>
      <ReactiveSequence name="PersonFirst">
        <PersonNearRoad/>
        <Yield/>
      </ReactiveSequence>
      <FollowRoute/>
    </ReactiveFallback>
  </BehaviorTree>
</root>)";

		/// True when comfortable braking is no longer enough to stop in front of the conflict.
		bool obstacleTooClose(const PlanningData& data)
		{
			const Situation& situation = data.situation;
			if (!situation.conflict.has_value())
				return false;

			const double needed = stoppingDistance(situation.speed, data.config.comfortableBraking, data.config);
			return situation.conflict->freeRoad < needed + data.config.emergencyGap;
		}

		/// True when a vehicle or an aircraft is the nearest conflict.
		bool roadBlocked(const PlanningData& data)
		{
			const auto& conflict = data.situation.conflict;
			return conflict.has_value() && conflict->type != AgentType::Person;
		}

		/// True when a person is the nearest conflict.
		bool personNearRoad(const PlanningData& data)
		{
			const auto& conflict = data.situation.conflict;
			return conflict.has_value() && conflict->type == AgentType::Person;
		}

		/// Makes a yes/no question usable as a condition in the tree.
		BT::SimpleConditionNode::TickFunctor condition(bool (*question)(const PlanningData&), const PlanningData& data)
		{
			return [question, &data](BT::TreeNode&) {
				return question(data) ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
			};
		}
	}    // namespace

	BehaviorPlanner::BehaviorPlanner(routing::Path route, const PlannerConfig& config)
		: m_route(std::move(route))
	{
		m_data.config = config;

		BT::BehaviorTreeFactory factory;
		factory.registerSimpleCondition("ObstacleTooClose", condition(obstacleTooClose, m_data));
		factory.registerSimpleCondition("RoadBlocked", condition(roadBlocked, m_data));
		factory.registerSimpleCondition("PersonNearRoad", condition(personNearRoad, m_data));
		factory.registerNodeType<EmergencyStopAction>("EmergencyStop", std::ref(m_data));
		factory.registerNodeType<WaitAction>("Wait", std::ref(m_data));
		factory.registerNodeType<YieldAction>("Yield", std::ref(m_data));
		factory.registerNodeType<FollowRouteAction>("FollowRoute", std::ref(m_data));
		m_tree = factory.createTreeFromText(TreeXml);
	}

	Decision BehaviorPlanner::decide(const WorldState& world)
	{
		m_data.situation = assess(world, m_route, m_data.config);
		m_data.decision = {Behavior::EmergencyStop, {0, m_data.config.hardBraking}};    // if no action writes one
		m_tree.tickExactlyOnce();
		return m_data.decision;
	}
}    // namespace planner::behavior
