#include "Conversions.h"
#include "NodeHelpers.h"

#include "planner/routing/RoadGraph.h"

#include <behavior_planner/msg/agent_array.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/color_rgba.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <chrono>
#include <cstddef>
#include <cstdio>
#include <string>

namespace planner::ros
{
	namespace
	{
		using visualization_msgs::msg::Marker;
		using std_msgs::msg::ColorRGBA;

		constexpr std::chrono::milliseconds DrawPeriod{50};
		constexpr double RoadWidth = 4.0;

		ColorRGBA color(float red, float green, float blue, float alpha = 1)
		{
			ColorRGBA result;
			result.r = red;
			result.g = green;
			result.b = blue;
			result.a = alpha;
			return result;
		}

		/// Size of a drawn shape in metres. Length points in the direction of travel.
		struct Size
		{
			double length = 0;
			double width = 0;
			double height = 0;
		};
	}    // namespace

	/// Draws the roads, the vehicle, all agents and the current behavior for RViz.
	class VisualizerNode : public rclcpp::Node
	{
	public:
		VisualizerNode()
			: Node("visualizer")
			, m_roads(loadScenario(*this).roads)
		{
			m_markerPublisher = create_publisher<visualization_msgs::msg::MarkerArray>("markers", 10);

			m_odometrySubscription = create_subscription<nav_msgs::msg::Odometry>(
				"odom", 10, [this](const nav_msgs::msg::Odometry& message) { m_odometry = message; });
			m_agentsSubscription = create_subscription<behavior_planner::msg::AgentArray>(
				"agents", 10, [this](const behavior_planner::msg::AgentArray& message) { m_agents = message; });
			m_behaviorSubscription = create_subscription<std_msgs::msg::String>(
				"behavior", 10, [this](const std_msgs::msg::String& message) { m_behavior = message.data; });

			m_timer = create_wall_timer(DrawPeriod, [this] { draw(); });
		}

	private:
		void draw()
		{
			m_markers.markers.clear();
			drawRoads();
			drawVehicle();
			for (const behavior_planner::msg::Agent& agent : m_agents.agents)
				drawAgent(toAgent(agent));
			m_markerPublisher->publish(m_markers);
		}

		void drawRoads()
		{
			Marker& marker = add(Marker::LINE_LIST, toPose({0, 0}, 0), {RoadWidth, 0, 0}, color(0.35F, 0.35F, 0.35F));
			for (const auto& [id, node] : m_roads.nodes())
			{
				for (const routing::RoadGraph::Edge& road : node.edges)
				{
					marker.points.push_back(toPose(node.position, 0).position);
					marker.points.push_back(toPose(m_roads.position(road.to), 0).position);
				}
			}
		}

		void drawVehicle()
		{
			const geometry_msgs::msg::Pose& pose = m_odometry.pose.pose;
			const routing::Point position = toPoint(pose.position);
			addBox(position, toHeading(pose), {3.0, 2.0, 1.5}, color(0.1F, 0.5F, 1.0F));

			char speed[32];
			std::snprintf(speed, sizeof(speed), "  %.1f m/s", m_odometry.twist.twist.linear.x);
			Marker& text = add(Marker::TEXT_VIEW_FACING, toPose({position.x, position.y + 6}, 0), {0, 0, 4}, color(1, 1, 1));
			text.pose.position.z = 10;    // above everything else
			text.text = m_behavior + speed;
		}

		void drawAgent(const behavior::Agent& agent)
		{
			switch (agent.type)
			{
			case behavior::AgentType::Person:
				addBox(agent.position, agent.heading, {1.2, 1.2, 1.8}, color(1.0F, 0.5F, 0.0F));    // larger, to be visible
				break;
			case behavior::AgentType::Vehicle:
				addBox(agent.position, agent.heading, {3.0, 2.0, 1.5}, color(1.0F, 0.9F, 0.1F));
				break;
			case behavior::AgentType::Aircraft:
				drawAircraft(agent);
				break;
			}

			// The circle that the planner works with.
			const double diameter = 2 * agent.radius;
			Marker& circle = add(
				Marker::CYLINDER, toPose(agent.position, 0), {diameter, diameter, 0.1}, color(1.0F, 0.3F, 0.3F, 0.2F));
			circle.pose.position.z = 0.1;
		}

		/// Body, wings and tail. The aircraft moves backwards: its tail points in the direction of travel.
		void drawAircraft(const behavior::Agent& agent)
		{
			const ColorRGBA white = color(0.9F, 0.9F, 0.9F);
			const routing::Point tail{agent.position.x + 16 * std::cos(agent.heading),
									  agent.position.y + 16 * std::sin(agent.heading)};
			addBox(agent.position, agent.heading, {37, 4, 4}, white);
			addBox(agent.position, agent.heading, {5, 34, 1}, white);
			addBox(tail, agent.heading, {3, 12, 1}, white);
		}

		void addBox(routing::Point position, double heading, const Size& size, const ColorRGBA& boxColor)
		{
			Marker& box = add(Marker::CUBE, toPose(position, heading), size, boxColor);
			box.pose.position.z = size.height / 2;    // stands on the ground
		}

		/// Adds a shape to the drawing and returns it for further settings.
		Marker& add(int shape, const geometry_msgs::msg::Pose& pose, const Size& size, const ColorRGBA& shapeColor)
		{
			Marker marker;
			marker.header.frame_id = "map";
			marker.header.stamp = now();
			marker.id = static_cast<int>(m_markers.markers.size());
			marker.type = shape;
			marker.pose = pose;
			marker.scale.x = size.length;
			marker.scale.y = size.width;
			marker.scale.z = size.height;
			marker.color = shapeColor;
			m_markers.markers.push_back(marker);
			return m_markers.markers.back();
		}

		routing::RoadGraph m_roads;
		visualization_msgs::msg::MarkerArray m_markers;

		// The last received messages.
		nav_msgs::msg::Odometry m_odometry;
		behavior_planner::msg::AgentArray m_agents;
		std::string m_behavior;

		rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr m_markerPublisher;
		rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr m_odometrySubscription;
		rclcpp::Subscription<behavior_planner::msg::AgentArray>::SharedPtr m_agentsSubscription;
		rclcpp::Subscription<std_msgs::msg::String>::SharedPtr m_behaviorSubscription;
		rclcpp::TimerBase::SharedPtr m_timer;
	};
}    // namespace planner::ros

int main(int argc, char* argv[])
{
	return planner::ros::runNode<planner::ros::VisualizerNode>(argc, argv);
}
