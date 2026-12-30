#include "planner/behavior/BehaviorPlanner.h"
#include "planner/behavior/Decision.h"
#include "planner/behavior/PlannerConfig.h"
#include "planner/behavior/World.h"
#include "planner/routing/Path.h"
#include "planner/simulation/Scenario.h"
#include "planner/simulation/Simulator.h"

#include <gtest/gtest.h>

#include <chrono>
#include <functional>
#include <map>
#include <set>
#include <string>

namespace planner::simulation
{
	namespace
	{
		constexpr std::chrono::milliseconds CycleTime{100};
		constexpr std::chrono::minutes TimeLimit{5};

		using OnCycle = std::function<void(const behavior::WorldState& world, const behavior::Decision& decision)>;

		/// Drives a scenario from its start to its goal and reports every planning cycle.
		/// Returns false if the goal is not reached within the time limit.
		bool drive(const std::string& scenarioName, const behavior::PlannerConfig& config, const OnCycle& onCycle)
		{
			const Scenario scenario = createScenario(scenarioName).value();
			const routing::Path route = routeOf(scenario);
			behavior::BehaviorPlanner planner(route, config);
			Simulator simulator(route, scenario.agents);

			while (simulator.time() < TimeLimit)
			{
				const behavior::WorldState world = simulator.world();
				const behavior::Decision decision = planner.decide(world);
				onCycle(world, decision);

				if (decision.behavior == behavior::Behavior::Arrived)
					return true;
				simulator.step(decision.command, CycleTime);
			}
			return false;
		}
	}    // namespace

	/// Runs once for each built-in scenario.
	class ScenarioTest : public testing::TestWithParam<std::string>
	{
	};

	TEST_P(ScenarioTest, ReachesTheGoalWithoutCollision)
	{
		const behavior::PlannerConfig config;
		const bool arrived =
			drive(GetParam(), config, [&](const behavior::WorldState& world, const behavior::Decision& decision) {
				for (const behavior::Agent& agent : world.agents)
				{
					EXPECT_GT(distance(world.vehicle.position, agent.position), config.vehicleRadius + agent.radius)
						<< "Collision at x = " << world.vehicle.position.x << ", y = " << world.vehicle.position.y
						<< " during " << toString(decision.behavior);
				}
			});

		EXPECT_TRUE(arrived);
	}

	TEST_P(ScenarioTest, ShowsTheExpectedBehaviors)
	{
		const std::map<std::string, std::set<std::string>> expected{
			{"clear", {"FollowRoute", "Arrived"}},
			{"crossing", {"FollowRoute", "Yield", "Arrived"}},
			{"pushback", {"FollowRoute", "Wait", "Arrived"}},
			{"blocked", {"FollowRoute", "Wait", "Arrived"}},
			{"emergency", {"FollowRoute", "EmergencyStop", "Yield", "Arrived"}},
			{"full", {"FollowRoute", "Yield", "Wait", "Arrived"}},
		};

		std::set<std::string> seen;
		drive(GetParam(), behavior::PlannerConfig{}, [&](const behavior::WorldState&, const behavior::Decision& decision) {
			seen.insert(toString(decision.behavior));
		});

		EXPECT_EQ(seen, expected.at(GetParam()));
	}

	INSTANTIATE_TEST_SUITE_P(AllScenarios,
							 ScenarioTest,
							 testing::ValuesIn(scenarioNames()),
							 [](const testing::TestParamInfo<std::string>& info) { return info.param; });

	TEST(ScenarioNameTest, RejectsAnUnknownName)
	{
		EXPECT_FALSE(createScenario("unknown").has_value());
	}
}    // namespace planner::simulation
