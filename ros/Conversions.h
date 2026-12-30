#pragma once

#include "planner/behavior/World.h"
#include "planner/routing/Path.h"

#include <behavior_planner/msg/agent.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose.hpp>

#include <cmath>

namespace planner::ros
{
	inline routing::Point toPoint(const geometry_msgs::msg::Point& message)
	{
		return {message.x, message.y};
	}

	/// Position and direction as a pose. ROS 2 describes directions as quaternions.
	inline geometry_msgs::msg::Pose toPose(routing::Point position, double heading)
	{
		geometry_msgs::msg::Pose pose;
		pose.position.x = position.x;
		pose.position.y = position.y;
		pose.orientation.z = std::sin(heading / 2);
		pose.orientation.w = std::cos(heading / 2);
		return pose;
	}

	/// Direction of a pose in radians. The pose may only be rotated around the vertical axis.
	inline double toHeading(const geometry_msgs::msg::Pose& pose)
	{
		return 2 * std::atan2(pose.orientation.z, pose.orientation.w);
	}

	inline behavior_planner::msg::Agent toMessage(const behavior::Agent& agent)
	{
		behavior_planner::msg::Agent message;
		switch (agent.type)
		{
		case behavior::AgentType::Person:
			message.type = behavior_planner::msg::Agent::PERSON;
			break;
		case behavior::AgentType::Vehicle:
			message.type = behavior_planner::msg::Agent::VEHICLE;
			break;
		case behavior::AgentType::Aircraft:
			message.type = behavior_planner::msg::Agent::AIRCRAFT;
			break;
		}
		message.position.x = agent.position.x;
		message.position.y = agent.position.y;
		message.radius = agent.radius;
		message.heading = agent.heading;
		message.speed = agent.speed;
		return message;
	}

	inline behavior::Agent toAgent(const behavior_planner::msg::Agent& message)
	{
		behavior::Agent agent;
		switch (message.type)
		{
		case behavior_planner::msg::Agent::VEHICLE:
			agent.type = behavior::AgentType::Vehicle;
			break;
		case behavior_planner::msg::Agent::AIRCRAFT:
			agent.type = behavior::AgentType::Aircraft;
			break;
		default:
			agent.type = behavior::AgentType::Person;    // also for unknown types: the most careful choice
			break;
		}
		agent.position = toPoint(message.position);
		agent.radius = message.radius;
		agent.heading = message.heading;
		agent.speed = message.speed;
		return agent;
	}
}    // namespace planner::ros
