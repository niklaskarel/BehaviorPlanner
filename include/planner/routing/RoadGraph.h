#pragma once

#include "planner/routing/Path.h"

#include <map>
#include <vector>

namespace planner::routing
{
	using NodeId = int;

	/// The road network: junctions are nodes, roads are edges with their length as cost.
	class RoadGraph
	{
	public:
		/// A road that leaves a junction.
		struct Edge
		{
			NodeId to = 0;
			double length = 0;    // Metres.
		};

		/// A junction and the roads that leave it.
		struct Node
		{
			Point position;
			std::vector<Edge> edges;
		};

		/// Throws std::invalid_argument if the id is already used.
		void addNode(NodeId id, Point position);

		/// Adds a road for both directions. Throws std::invalid_argument if a node is unknown.
		void addRoad(NodeId a, NodeId b);

		/// Adds a road for one direction. Throws std::invalid_argument if a node is unknown.
		void addOneWayRoad(NodeId from, NodeId to);

		/// Throws std::invalid_argument if the node is unknown.
		Point position(NodeId id) const;

		/// Roads that leave a junction. Throws std::invalid_argument if the node is unknown.
		const std::vector<Edge>& edges(NodeId id) const;

		/// All junctions, for drawing the map.
		const std::map<NodeId, Node>& nodes() const;

	private:
		const Node& node(NodeId id) const;

		std::map<NodeId, Node> m_nodes;
	};
}    // namespace planner::routing
