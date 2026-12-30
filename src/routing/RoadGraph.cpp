#include "planner/routing/RoadGraph.h"

#include <stdexcept>
#include <string>

namespace planner::routing
{
	void RoadGraph::addNode(NodeId id, Point position)
	{
		const bool added = m_nodes.emplace(id, Node{position, {}}).second;
		if (!added)
			throw std::invalid_argument("Node " + std::to_string(id) + " is already in the road graph");
	}

	void RoadGraph::addRoad(NodeId a, NodeId b)
	{
		addOneWayRoad(a, b);
		addOneWayRoad(b, a);
	}

	void RoadGraph::addOneWayRoad(NodeId from, NodeId to)
	{
		const double length = distance(position(from), position(to));
		m_nodes.at(from).edges.push_back({to, length});
	}

	Point RoadGraph::position(NodeId id) const
	{
		return node(id).position;
	}

	const std::vector<RoadGraph::Edge>& RoadGraph::edges(NodeId id) const
	{
		return node(id).edges;
	}

	const std::map<NodeId, RoadGraph::Node>& RoadGraph::nodes() const
	{
		return m_nodes;
	}

	const RoadGraph::Node& RoadGraph::node(NodeId id) const
	{
		const auto found = m_nodes.find(id);
		if (found == m_nodes.end())
			throw std::invalid_argument("Node " + std::to_string(id) + " is not in the road graph");
		return found->second;
	}
}    // namespace planner::routing
