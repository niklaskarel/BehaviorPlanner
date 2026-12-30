#include "planner/simulation/Scenario.h"

#include "planner/routing/RoutePlanner.h"

#include <algorithm>
#include <functional>
#include <stdexcept>
#include <utility>

namespace planner::simulation
{
	namespace
	{
		using behavior::AgentType;
		using routing::NodeId;
		using routing::Path;

		// Places on the map.
		constexpr NodeId Depot = 1;
		constexpr NodeId BackRoadWestTurn = 2;
		constexpr NodeId BackRoadWest = 3;
		constexpr NodeId BackRoadEast = 4;
		constexpr NodeId BackRoadEastTurn = 5;
		constexpr NodeId BackRoadEnd = 6;
		constexpr NodeId Stand3 = 7;
		constexpr NodeId FrontRoadWest = 8;
		constexpr NodeId FrontRoadEast = 9;

		constexpr double PersonRadius = 0.3;
		constexpr double TugRadius = 1.5;
		constexpr double AircraftRadius = 19.0;    // Covers the wings and the tail of a medium-sized airliner.

		constexpr double WalkingSpeed = 1.4;
		constexpr double RunningSpeed = 3.0;
		constexpr double TugSpeed = 4.0;
		constexpr double PushbackSpeed = 2.0;

		/// A small airport apron, in metres. The aircraft stand between the front road and the back road.
		///
		///   y =  45     +---------------- back road ------------+---- end
		///               |                                       |
		///   y =   5     |    Stand 1        Stand 2         Stand 3 (goal)
		///   y =   0   Depot                                     |
		///   y = -15     +------ front road, one way <-----------+
		routing::RoadGraph createRoads()
		{
			routing::RoadGraph roads;
			roads.addNode(Depot, {0, 0});
			roads.addNode(BackRoadWestTurn, {0, 40});
			roads.addNode(BackRoadWest, {5, 45});
			roads.addNode(BackRoadEast, {125, 45});
			roads.addNode(BackRoadEastTurn, {130, 40});
			roads.addNode(BackRoadEnd, {170, 45});
			roads.addNode(Stand3, {130, 22});
			roads.addNode(FrontRoadWest, {0, -15});
			roads.addNode(FrontRoadEast, {130, -15});

			roads.addRoad(Depot, BackRoadWestTurn);
			roads.addRoad(BackRoadWestTurn, BackRoadWest);
			roads.addRoad(BackRoadWest, BackRoadEast);
			roads.addRoad(BackRoadEast, BackRoadEnd);
			roads.addRoad(BackRoadEast, BackRoadEastTurn);
			roads.addRoad(BackRoadEastTurn, Stand3);
			roads.addRoad(Depot, FrontRoadWest);
			roads.addRoad(Stand3, FrontRoadEast);
			roads.addOneWayRoad(FrontRoadEast, FrontRoadWest);
			return roads;
		}

		/// The aircraft on stand 1, which never moves.
		ScriptedAgent parkedAircraft()
		{
			return {AgentType::Aircraft, AircraftRadius, Path({{40, 5}, {40, 85}}), 0, Seconds{0}};
		}

		/// A tug that is parked beside the road, not on the lane.
		ScriptedAgent parkedTug()
		{
			return {AgentType::Vehicle, TugRadius, Path({{50, 49}}), 0, Seconds{0}};
		}

		/// Walks across the back road.
		ScriptedAgent crossingPerson(Seconds startTime)
		{
			return {AgentType::Person, PersonRadius, Path({{25, 37}, {25, 55}}), WalkingSpeed, startTime};
		}

		/// Runs onto the back road.
		ScriptedAgent runningPerson(Seconds startTime)
		{
			return {AgentType::Person, PersonRadius, Path({{60, 57}, {60, 33}}), RunningSpeed, startTime};
		}

		/// Is pushed back from stand 2, across the back road.
		ScriptedAgent pushedBackAircraft(Seconds startTime)
		{
			return {AgentType::Aircraft, AircraftRadius, Path({{85, 5}, {85, 85}}), PushbackSpeed, startTime};
		}

		/// Stands on the lane of the back road and leaves to the east.
		ScriptedAgent leavingTug(Seconds startTime)
		{
			return {AgentType::Vehicle, TugRadius, Path({{110, 45}, {170, 45}}), TugSpeed, startTime};
		}

		using AgentList = std::vector<ScriptedAgent>;

		/// Names of the scenarios and the functions that create their agents.
		const std::vector<std::pair<std::string, std::function<AgentList()>>>& builtInScenarios()
		{
			static const std::vector<std::pair<std::string, std::function<AgentList()>>> scenarios{
				{"clear", [] { return AgentList{parkedAircraft(), parkedTug()}; }},
				{"crossing", [] { return AgentList{parkedAircraft(), crossingPerson(Seconds{10})}; }},
				{"pushback", [] { return AgentList{parkedAircraft(), pushedBackAircraft(Seconds{16})}; }},
				{"blocked", [] { return AgentList{parkedAircraft(), leavingTug(Seconds{45})}; }},
				{"emergency", [] { return AgentList{parkedAircraft(), runningPerson(Seconds{18.4})}; }},
				{"full",
				 [] {
					 return AgentList{parkedAircraft(),
									  parkedTug(),
									  crossingPerson(Seconds{10}),
									  pushedBackAircraft(Seconds{22}),
									  leavingTug(Seconds{75})};
				 }},
			};
			return scenarios;
		}
	}    // namespace

	behavior::Agent ScriptedAgent::at(Seconds time) const
	{
		const double moved = std::clamp(speed * (time - startTime).count(), 0.0, path.length());
		const bool moves = moved > 0 && moved < path.length();

		behavior::Agent agent;
		agent.type = type;
		agent.position = path.pointAt(moved);
		agent.radius = radius;
		agent.heading = path.headingAt(moved);
		agent.speed = moves ? speed : 0;
		return agent;
	}

	std::vector<std::string> scenarioNames()
	{
		std::vector<std::string> names;
		for (const auto& [name, createAgents] : builtInScenarios())
			names.push_back(name);
		return names;
	}

	std::optional<Scenario> createScenario(const std::string& name)
	{
		const auto& scenarios = builtInScenarios();
		const auto found =
			std::find_if(scenarios.begin(), scenarios.end(), [&](const auto& entry) { return entry.first == name; });
		if (found == scenarios.end())
			return std::nullopt;

		Scenario scenario;
		scenario.roads = createRoads();
		scenario.start = Depot;
		scenario.goal = Stand3;
		scenario.agents = found->second();
		return scenario;
	}

	routing::Path routeOf(const Scenario& scenario)
	{
		const std::optional<routing::Path> route = routing::findRoute(scenario.roads, scenario.start, scenario.goal);
		if (!route.has_value())
			throw std::runtime_error("No road leads from node " + std::to_string(scenario.start) + " to node " +
									 std::to_string(scenario.goal));
		return route.value();
	}
}    // namespace planner::simulation
