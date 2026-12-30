#pragma once

#include <chrono>

namespace planner::behavior
{
	/// All limits and distances of the planner. The values are examples, not data of a real vehicle.
	struct PlannerConfig
	{
		// Driving
		double cruiseSpeed = 5.0;                           // Speed on a free road, in m/s.
		double comfortableBraking = 1.5;                    // Braking for every planned stop, in m/s^2.
		double hardBraking = 4.0;                           // Braking for an emergency stop, in m/s^2.
		double brakingReserve = 1.2;                        // Safety factor for "can the vehicle still stop?".
		std::chrono::duration<double> reactionTime{0.2};    // Time until the vehicle follows a new command.

		// Size of the vehicle and its lane, in metres
		double vehicleRadius = 1.5;
		double laneHalfWidth = 1.75;

		// Distances, in metres
		double lookAhead = 25.0;           // Free road that is checked in front of the vehicle.
		double personDistance = 4.0;       // People closer than this to the route go first.
		double aircraftDistance = 40.0;    // Aircraft that approach the route and are closer than this go first.
		double stopGap = 3.0;              // Free road left in front of whatever the vehicle stops for.
		double emergencyGap = 1.0;         // Free road that has to remain in any case.
	};
}    // namespace planner::behavior
