#pragma once

#include "planner/simulation/Scenario.h"

#include <rclcpp/rclcpp.hpp>

#include <exception>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

namespace planner::ros
{
	/// Reads the parameter "scenario" of a node and creates the scenario.
	/// Throws std::invalid_argument if the name is unknown.
	inline simulation::Scenario loadScenario(rclcpp::Node& node)
	{
		const std::string name = node.declare_parameter<std::string>("scenario", "full");
		const std::optional<simulation::Scenario> scenario = simulation::createScenario(name);
		if (!scenario.has_value())
		{
			std::string message = "Unknown scenario: " + name + ". Known scenarios:";
			for (const std::string& known : simulation::scenarioNames())
				message += " " + known;
			throw std::invalid_argument(message);
		}
		return scenario.value();
	}

	/// Starts a node and keeps it running until Ctrl+C. Returns the exit code of the program.
	template <typename NodeType>
	int runNode(int argc, char* argv[])
	{
		rclcpp::init(argc, argv);
		int exitCode = 0;
		try
		{
			rclcpp::spin(std::make_shared<NodeType>());
		}
		catch (const std::exception& error)
		{
			RCLCPP_FATAL(rclcpp::get_logger("behavior_planner"), "%s", error.what());
			exitCode = 1;
		}
		rclcpp::shutdown();
		return exitCode;
	}
}    // namespace planner::ros
