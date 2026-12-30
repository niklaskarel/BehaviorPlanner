#pragma once

#include <cstddef>
#include <vector>

namespace planner::routing
{
	/// A position on the map in metres.
	struct Point
	{
		double x = 0;
		double y = 0;
	};

	/// Straight-line distance between two points in metres.
	double distance(Point a, Point b);

	/// Where a position lies relative to a path.
	struct Projection
	{
		double along = 0;     // Distance from the start of the path to its closest point, in metres.
		double offset = 0;    // Distance from the position to that closest point, in metres.
	};

	/// A line through several points, for example the route of the vehicle.
	/// A place on it is given by its distance from the start.
	class Path
	{
	public:
		/// Throws std::invalid_argument if there are no points.
		explicit Path(std::vector<Point> points);

		double length() const;
		const std::vector<Point>& points() const;

		/// Point at a distance from the start. Outside the path, its first or last point is returned.
		Point pointAt(double along) const;

		/// Direction of travel at a distance from the start, in radians. 0 points along the x axis.
		double headingAt(double along) const;

		/// Closest point of the path to a position, searched only between two distances from the start.
		Projection project(Point position, double from, double to) const;

	private:
		/// Index of the point that ends the segment at a distance from the start. Needs at least two points.
		std::size_t segmentEnd(double along) const;

		std::vector<Point> m_points;
		std::vector<double> m_distances;    // Distance from the start to each point, in metres.
	};
}    // namespace planner::routing
