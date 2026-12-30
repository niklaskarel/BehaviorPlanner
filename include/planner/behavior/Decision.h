#pragma once

#include <string>

namespace planner::behavior
{
	/// What the vehicle does.
	enum class Behavior
	{
		FollowRoute,
		Yield,            // Let a person pass.
		Wait,             // The road is blocked by a vehicle or an aircraft.
		EmergencyStop,
		Arrived
	};

	/// How fast the vehicle should drive and how hard it may brake to get there.
	struct SpeedCommand
	{
		double targetSpeed = 0;    // m/s.
		double braking = 0;        // m/s^2.
	};

	/// Result of one planning cycle.
	struct Decision
	{
		Behavior behavior = Behavior::Wait;
		SpeedCommand command;
	};

	/// Name of a behavior for logs and displays.
	inline std::string toString(Behavior behavior)
	{
		switch (behavior)
		{
		case Behavior::FollowRoute:
			return "FollowRoute";
		case Behavior::Yield:
			return "Yield";
		case Behavior::Wait:
			return "Wait";
		case Behavior::EmergencyStop:
			return "EmergencyStop";
		case Behavior::Arrived:
			return "Arrived";
		}
		return "Unknown";
	}
}    // namespace planner::behavior
