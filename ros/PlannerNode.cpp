#include "Conversions.h"
#include "NodeHelpers.h"

#include "planner/behavior/BehaviorPlanner.h"
#include "planner/behavior/PlannerConfig.h"
#include "planner/routing/Path.h"

#include <behavior_planner/msg/agent_array.hpp>
#include <behavior_planner/msg/speed_command.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace planner::ros
{
	namespace
	{
		constexpr std::chrono::milliseconds PlanningPeriod{100};
	}

	/// Plans the route once, then decides 10 times per second what the vehicle does.
	class PlannerNode : public rclcpp::Node
	{
	public:
		PlannerNode()
			: Node("planner")
		{
			const routing::Path route = simulation::routeOf(loadScenario(*this));
			m_planner = std::make_unique<behavior::BehaviorPlanner>(route, behavior::PlannerConfig{});

			// transient_local: a node that starts later still receives the route.
			m_routePublisher = create_publisher<nav_msgs::msg::Path>("route", rclcpp::QoS(1).transient_local());
			m_commandPublisher = create_publisher<behavior_planner::msg::SpeedCommand>("speed_command", 10);
			m_behaviorPublisher = create_publisher<std_msgs::msg::String>("behavior", 10);

			m_odometrySubscription = create_subscription<nav_msgs::msg::Odometry>(
				"odom", 10, [this](const nav_msgs::msg::Odometry& message) { receiveOdometry(message); });
			m_agentsSubscription = create_subscription<behavior_planner::msg::AgentArray>(
				"agents", 10, [this](const behavior_planner::msg::AgentArray& message) { receiveAgents(message); });

			publishRoute(route);
			m_timer = create_wall_timer(PlanningPeriod, [this] { plan(); });
		}

	private:
		void publishRoute(const routing::Path& route)
		{
			nav_msgs::msg::Path message;
			message.header.stamp = now();
			message.header.frame_id = "map";
			for (const routing::Point& point : route.points())
			{
				geometry_msgs::msg::PoseStamped pose;
				pose.header = message.header;
				pose.pose = toPose(point, 0);
				message.poses.push_back(pose);
			}
			m_routePublisher->publish(message);
			RCLCPP_INFO(get_logger(), "Route: %.0f m", route.length());
		}

		void receiveOdometry(const nav_msgs::msg::Odometry& message)
		{
			m_vehicle = behavior::Vehicle{
				toPoint(message.pose.pose.position), toHeading(message.pose.pose), message.twist.twist.linear.x};
		}

		void receiveAgents(const behavior_planner::msg::AgentArray& message)
		{
			std::vector<behavior::Agent> agents;
			for (const behavior_planner::msg::Agent& agent : message.agents)
				agents.push_back(toAgent(agent));
			m_agents = agents;
		}

		void plan()
		{
			if (!m_vehicle.has_value() || !m_agents.has_value())
				return;    // nothing received yet

			const behavior::Decision decision = m_planner->decide({m_vehicle.value(), m_agents.value()});

			behavior_planner::msg::SpeedCommand command;
			command.header.stamp = now();
			command.header.frame_id = "base_link";
			command.target_speed = decision.command.targetSpeed;
			command.braking = decision.command.braking;
			m_commandPublisher->publish(command);

			std_msgs::msg::String behavior;
			behavior.data = toString(decision.behavior);
			m_behaviorPublisher->publish(behavior);

			if (behavior.data != m_lastBehavior)
				RCLCPP_INFO(get_logger(), "%s", behavior.data.c_str());
			m_lastBehavior = behavior.data;
		}

		std::unique_ptr<behavior::BehaviorPlanner> m_planner;
		std::optional<behavior::Vehicle> m_vehicle;             // Empty until the first message arrives.
		std::optional<std::vector<behavior::Agent>> m_agents;    // Empty until the first message arrives.
		std::string m_lastBehavior;

		rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr m_routePublisher;
		rclcpp::Publisher<behavior_planner::msg::SpeedCommand>::SharedPtr m_commandPublisher;
		rclcpp::Publisher<std_msgs::msg::String>::SharedPtr m_behaviorPublisher;
		rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr m_odometrySubscription;
		rclcpp::Subscription<behavior_planner::msg::AgentArray>::SharedPtr m_agentsSubscription;
		rclcpp::TimerBase::SharedPtr m_timer;
	};
}    // namespace planner::ros

int main(int argc, char* argv[])
{
	return planner::ros::runNode<planner::ros::PlannerNode>(argc, argv);
}
