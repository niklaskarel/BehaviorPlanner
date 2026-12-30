#include "planner/routing/RoutePlanner.h"

#include <algorithm>
#include <functional>
#include <queue>
#include <unordered_map>
#include <utility>
#include <vector>

namespace planner::routing
{
	namespace
	{
		/// A junction in the queue. The one with the smallest estimate comes out first.
		struct Candidate
		{
			NodeId node = 0;
			double travelled = 0;    // g: metres driven from the start.
			double estimate = 0;     // f = g + h: metres driven plus the straight line to the goal.

			bool operator>(const Candidate& other) const
			{
				return estimate > other.estimate;
			}
		};

		/// Walks back from the goal to the start and returns the points in driving order.
		Path buildPath(const RoadGraph& graph,
					   const std::unordered_map<NodeId, NodeId>& previous,
					   NodeId start,
					   NodeId goal)
		{
			std::vector<Point> points{graph.position(goal)};
			for (NodeId node = goal; node != start;)
			{
				node = previous.at(node);
				points.push_back(graph.position(node));
			}
			std::reverse(points.begin(), points.end());
			return Path(std::move(points));
		}
	}    // namespace

	std::optional<Path> findRoute(const RoadGraph& graph, NodeId start, NodeId goal)
	{
		const Point goalPosition = graph.position(goal);
		// h: the straight line is never longer than the road, so the shortest route is always found.
		const auto straightLine = [&](NodeId node) { return distance(graph.position(node), goalPosition); };

		std::priority_queue<Candidate, std::vector<Candidate>, std::greater<>> queue;
		std::unordered_map<NodeId, double> shortest{{start, 0.0}};    // Shortest known way to each junction.
		std::unordered_map<NodeId, NodeId> previous;                  // Junction before it on that way.

		queue.push({start, 0, straightLine(start)});
		while (!queue.empty())
		{
			const Candidate current = queue.top();
			queue.pop();

			if (current.node == goal)
				return buildPath(graph, previous, start, goal);
			if (current.travelled > shortest.at(current.node))
				continue;    // old entry: a shorter way was found in the meantime

			for (const RoadGraph::Edge& road : graph.edges(current.node))
			{
				const double travelled = current.travelled + road.length;
				const auto known = shortest.find(road.to);
				if (known != shortest.end() && known->second <= travelled)
					continue;

				shortest[road.to] = travelled;
				previous[road.to] = current.node;
				queue.push({road.to, travelled, travelled + straightLine(road.to)});
			}
		}
		return std::nullopt;
	}
}    // namespace planner::routing
