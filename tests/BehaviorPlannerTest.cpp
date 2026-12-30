#include "planner/behavior/BehaviorPlanner.h"

#include <gtest/gtest.h>

#include <string>
#include <utility>
#include <vector>

namespace planner::behavior
{
	namespace
	{
		constexpr double Up = 1.5707963267948966;    // Direction of the y axis in radians.

		Agent person(double x, double y, double heading = 0, double speed = 0)
		{
			return {AgentType::Person, {x, y}, 0.3, heading, speed};
		}

		Agent tug(double x, double y)
		{
			return {AgentType::Vehicle, {x, y}, 1.5, 0, 0};
		}

		Agent aircraft(double x, double y, double heading = 0, double speed = 0)
		{
			return {AgentType::Aircraft, {x, y}, 19, heading, speed};
		}

		/// The vehicle on a straight road along the x axis, from x = 0 to the goal at x = 100.
		class BehaviorPlannerTest : public testing::Test
		{
		protected:
			Decision decide(double x, double speed, std::vector<Agent> agents)
			{
				return m_planner.decide({{{x, 0}, 0, speed}, std::move(agents)});
			}

			std::string behavior(double x, double speed, std::vector<Agent> agents)
			{
				return toString(decide(x, speed, std::move(agents)).behavior);
			}

			PlannerConfig m_config;

		private:
			BehaviorPlanner m_planner{routing::Path({{0, 0}, {100, 0}}), m_config};
		};
	}    // namespace

	// ---- Free road ----

	TEST_F(BehaviorPlannerTest, DrivesNormallyOnAFreeRoad)
	{
		const Decision decision = decide(20, 5, {});

		EXPECT_EQ(toString(decision.behavior), "FollowRoute");
		EXPECT_DOUBLE_EQ(decision.command.targetSpeed, m_config.cruiseSpeed);
	}

	TEST_F(BehaviorPlannerTest, SlowsDownBeforeTheGoal)
	{
		const Decision decision = decide(97, 5, {});

		EXPECT_EQ(toString(decision.behavior), "FollowRoute");
		EXPECT_LT(decision.command.targetSpeed, m_config.cruiseSpeed);
	}

	TEST_F(BehaviorPlannerTest, ArrivesWhenItStandsAtTheGoal)
	{
		EXPECT_EQ(behavior(100, 0, {}), "Arrived");
	}

	// ---- People ----

	TEST_F(BehaviorPlannerTest, YieldsToAPersonNearTheRoad)
	{
		EXPECT_EQ(behavior(20, 5, {person(40, 3)}), "Yield");
	}

	TEST_F(BehaviorPlannerTest, IgnoresAPersonWhoWalksAway)
	{
		EXPECT_EQ(behavior(20, 5, {person(40, 3, Up, 1.4)}), "FollowRoute");
	}

	TEST_F(BehaviorPlannerTest, IgnoresAPersonFarFromTheRoad)
	{
		EXPECT_EQ(behavior(20, 5, {person(40, 10)}), "FollowRoute");
	}

	TEST_F(BehaviorPlannerTest, IgnoresAPersonBehindTheVehicle)
	{
		EXPECT_EQ(behavior(20, 5, {person(15, 0)}), "FollowRoute");
	}

	TEST_F(BehaviorPlannerTest, StopsYieldingAsSoonAsThePersonIsGone)
	{
		EXPECT_EQ(behavior(20, 5, {person(40, 3)}), "Yield");
		EXPECT_EQ(behavior(20.5, 5, {}), "FollowRoute");
	}

	// ---- Vehicles ----

	TEST_F(BehaviorPlannerTest, WaitsForAVehicleOnTheLane)
	{
		EXPECT_EQ(behavior(20, 5, {tug(40, 0)}), "Wait");
	}

	TEST_F(BehaviorPlannerTest, IgnoresAVehicleBesideTheRoad)
	{
		EXPECT_EQ(behavior(20, 5, {tug(40, 4)}), "FollowRoute");
	}

	// ---- Aircraft ----

	TEST_F(BehaviorPlannerTest, WaitsForAnAircraftThatApproaches)
	{
		EXPECT_EQ(behavior(20, 5, {aircraft(60, -35, Up, 2)}), "Wait");
	}

	TEST_F(BehaviorPlannerTest, IgnoresAParkedAircraft)
	{
		EXPECT_EQ(behavior(20, 5, {aircraft(60, -35)}), "FollowRoute");
	}

	TEST_F(BehaviorPlannerTest, ClearsTheAreaIfItIsAlreadyBehindTheAircraft)
	{
		EXPECT_EQ(behavior(45, 5, {aircraft(60, -35, Up, 2)}), "FollowRoute");
	}

	// ---- Priorities ----

	TEST_F(BehaviorPlannerTest, ReactsToTheNearestConflict)
	{
		EXPECT_EQ(behavior(20, 5, {aircraft(62, -35, Up, 2), person(38, 3)}), "Yield");
	}

	TEST_F(BehaviorPlannerTest, BrakesHardWhenTheRoadIsSuddenlyBlocked)
	{
		const Decision decision = decide(20, 5, {person(28, 0)});

		EXPECT_EQ(toString(decision.behavior), "EmergencyStop");
		EXPECT_DOUBLE_EQ(decision.command.targetSpeed, 0);
		EXPECT_DOUBLE_EQ(decision.command.braking, m_config.hardBraking);
	}

	TEST_F(BehaviorPlannerTest, FinishesAnEmergencyStopEvenIfTheRoadIsFreeAgain)
	{
		EXPECT_EQ(behavior(20, 5, {person(28, 0)}), "EmergencyStop");
		EXPECT_EQ(behavior(21, 3, {}), "EmergencyStop");    // the person is gone, the vehicle still moves
		EXPECT_EQ(behavior(22, 0, {}), "EmergencyStop");    // it stands now, so the action is finished
		EXPECT_EQ(behavior(22, 0, {}), "FollowRoute");
	}
}    // namespace planner::behavior
