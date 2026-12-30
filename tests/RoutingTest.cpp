#include "planner/routing/Path.h"
#include "planner/routing/RoadGraph.h"
#include "planner/routing/RoutePlanner.h"

#include <gtest/gtest.h>

#include <optional>
#include <stdexcept>
#include <vector>

namespace planner::routing
{
	namespace
	{
		constexpr double Tolerance = 1e-9;

		constexpr NodeId Start = 1;
		constexpr NodeId Upper = 2;
		constexpr NodeId Lower = 3;
		constexpr NodeId Goal = 4;

		/// Two ways lead from the start to the goal. The one through the lower junction is shorter.
		RoadGraph createTwoWays()
		{
			RoadGraph roads;
			roads.addNode(Start, {0, 0});
			roads.addNode(Upper, {10, 10});
			roads.addNode(Lower, {10, -5});
			roads.addNode(Goal, {20, 0});
			roads.addRoad(Start, Upper);
			roads.addRoad(Upper, Goal);
			return roads;
		}
	}    // namespace

	// ---- Path ----

	TEST(PathTest, PointAtFollowsTheBend)
	{
		const Path path({{0, 0}, {10, 0}, {10, 10}});

		const Point point = path.pointAt(15);

		EXPECT_NEAR(point.x, 10, Tolerance);
		EXPECT_NEAR(point.y, 5, Tolerance);
		EXPECT_NEAR(path.length(), 20, Tolerance);
	}

	TEST(PathTest, PointAtStaysOnThePath)
	{
		const Path path({{0, 0}, {10, 0}});

		EXPECT_NEAR(path.pointAt(-5).x, 0, Tolerance);
		EXPECT_NEAR(path.pointAt(50).x, 10, Tolerance);
	}

	TEST(PathTest, ProjectFindsTheClosestPoint)
	{
		const Path path({{0, 0}, {10, 0}, {10, 10}});

		const Projection projection = path.project({13, 4}, 0, path.length());

		EXPECT_NEAR(projection.along, 14, Tolerance);
		EXPECT_NEAR(projection.offset, 3, Tolerance);
	}

	TEST(PathTest, ProjectSearchesOnlyTheGivenPart)
	{
		const Path path({{0, 0}, {10, 0}});

		// The closest point is at 2 m, but the search starts at 6 m.
		const Projection projection = path.project({2, 3}, 6, 10);

		EXPECT_NEAR(projection.along, 6, Tolerance);
		EXPECT_NEAR(projection.offset, 5, Tolerance);
	}

	TEST(PathTest, RejectsAnEmptyPath)
	{
		EXPECT_THROW(Path(std::vector<Point>{}), std::invalid_argument);
	}

	// ---- findRoute ----

	TEST(RoutePlannerTest, TakesTheShorterWay)
	{
		RoadGraph roads = createTwoWays();
		roads.addRoad(Start, Lower);
		roads.addRoad(Lower, Goal);

		const std::optional<Path> route = findRoute(roads, Start, Goal);

		ASSERT_TRUE(route.has_value());
		ASSERT_EQ(route->points().size(), 3U);
		EXPECT_NEAR(route->points()[1].y, -5, Tolerance);
	}

	TEST(RoutePlannerTest, DoesNotDriveAgainstAOneWayRoad)
	{
		RoadGraph roads = createTwoWays();
		roads.addRoad(Start, Lower);
		roads.addOneWayRoad(Goal, Lower);

		const std::optional<Path> route = findRoute(roads, Start, Goal);

		ASSERT_TRUE(route.has_value());
		ASSERT_EQ(route->points().size(), 3U);
		EXPECT_NEAR(route->points()[1].y, 10, Tolerance);
	}

	TEST(RoutePlannerTest, ReturnsNothingIfNoRoadLeadsToTheGoal)
	{
		const RoadGraph roads = createTwoWays();    // the lower junction has no road

		EXPECT_FALSE(findRoute(roads, Start, Lower).has_value());
	}

	TEST(RoutePlannerTest, RejectsAnUnknownNode)
	{
		EXPECT_THROW(findRoute(createTwoWays(), Start, 99), std::invalid_argument);
	}
}    // namespace planner::routing
