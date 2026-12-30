#include "Conversions.h"
#include "NodeHelpers.h"

#include "planner/behavior/Decision.h"
#include "planner/behavior/PlannerConfig.h"
#include "planner/simulation/Simulator.h"

#include <behavior_planner/msg/agent_array.hpp>
#include <behavior_planner/msg/speed_command.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include <chrono>
#include <memory>
#include <utility>
#include <vector>

namespace planner::ros
{
	namespace
	{
		constexpr std::chrono::milliseconds StepPeriod{50};
		constexpr std::chrono::milliseconds CommandTimeout{500};
	}    // namespace

	/// Takes the place of the real vehicle and its sensors.
	/// It follows the speed commands and publishes where the vehicle and all agents are.
	class SimulatorNode : public rclcpp::Node
	{
	public:
		SimulatorNode()
			: Node("simulator")
			, m_agents(loadScenario(*this).agents)
			, m_transformBroadcaster(*this)
		{
			m_odometryPublisher = create_publisher<nav_msgs::msg::Odometry>("odom", 10);
			m_agentsPublisher = create_publisher<behavior_planner::msg::AgentArray>("agents", 10);

			m_routeSubscription = create_subscription<nav_msgs::msg::Path>(
				"route", rclcpp::QoS(1).transient_local(), [this](const nav_msgs::msg::Path& message) { start(message); });
			m_commandSubscription = create_subscription<behavior_planner::msg::SpeedCommand>(
				"speed_command", 10, [this](const behavior_planner::msg::SpeedCommand& message) {
					m_command = {message.target_speed, message.braking};
					m_lastCommand = Clock::now();
				});
		}

	private:
		using Clock = std::chrono::steady_clock;

		/// Starts a new drive at the beginning of the route.
		void start(const nav_msgs::msg::Path& message)
		{
			std::vector<routing::Point> points;
			for (const geometry_msgs::msg::PoseStamped& pose : message.poses)
				points.push_back(toPoint(pose.pose.position));

			m_simulator = std::make_unique<simulation::Simulator>(routing::Path(std::move(points)), m_agents);
			m_lastStep = Clock::now();
			m_timer = create_wall_timer(StepPeriod, [this] { step(); });
		}

		void step()
		{
			const Clock::time_point time = Clock::now();
			if (time - m_lastCommand > CommandTimeout)
				m_command = {0, behavior::PlannerConfig{}.hardBraking};    // no planner: stop

			m_simulator->step(m_command, time - m_lastStep);
			m_lastStep = time;
			publish(m_simulator->world());
		}

		void publish(const behavior::WorldState& world)
		{
			nav_msgs::msg::Odometry odometry;
			odometry.header.stamp = now();
			odometry.header.frame_id = "map";
			odometry.child_frame_id = "base_link";
			odometry.pose.pose = toPose(world.vehicle.position, world.vehicle.heading);
			odometry.twist.twist.linear.x = world.vehicle.speed;
			m_odometryPublisher->publish(odometry);

			behavior_planner::msg::AgentArray agents;
			agents.header = odometry.header;
			for (const behavior::Agent& agent : world.agents)
				agents.agents.push_back(toMessage(agent));
			m_agentsPublisher->publish(agents);

			geometry_msgs::msg::TransformStamped transform;
			transform.header = odometry.header;
			transform.child_frame_id = odometry.child_frame_id;
			transform.transform.translation.x = world.vehicle.position.x;
			transform.transform.translation.y = world.vehicle.position.y;
			transform.transform.rotation = odometry.pose.pose.orientation;
			m_transformBroadcaster.sendTransform(transform);
		}

		std::vector<simulation::ScriptedAgent> m_agents;
		std::unique_ptr<simulation::Simulator> m_simulator;    // Empty until the route arrives.
		behavior::SpeedCommand m_command;
		Clock::time_point m_lastCommand;
		Clock::time_point m_lastStep;

		tf2_ros::TransformBroadcaster m_transformBroadcaster;
		rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr m_odometryPublisher;
		rclcpp::Publisher<behavior_planner::msg::AgentArray>::SharedPtr m_agentsPublisher;
		rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr m_routeSubscription;
		rclcpp::Subscription<behavior_planner::msg::SpeedCommand>::SharedPtr m_commandSubscription;
		rclcpp::TimerBase::SharedPtr m_timer;
	};
}    // namespace planner::ros

int main(int argc, char* argv[])
{
	return planner::ros::runNode<planner::ros::SimulatorNode>(argc, argv);
}
