#include "planner/routing/Path.h"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <stdexcept>
#include <utility>

namespace planner::routing
{
	double distance(Point a, Point b)
	{
		return std::hypot(b.x - a.x, b.y - a.y);
	}

	Path::Path(std::vector<Point> points)
		: m_points(std::move(points))
	{
		if (m_points.empty())
			throw std::invalid_argument("A path needs at least one point");

		m_distances.reserve(m_points.size());
		m_distances.push_back(0);
		for (std::size_t i = 1; i < m_points.size(); i++)
			m_distances.push_back(m_distances.back() + distance(m_points[i - 1], m_points[i]));
	}

	double Path::length() const
	{
		return m_distances.back();
	}

	const std::vector<Point>& Path::points() const
	{
		return m_points;
	}

	std::size_t Path::segmentEnd(double along) const
	{
		const auto end = std::lower_bound(m_distances.begin() + 1, m_distances.end() - 1, along);
		return static_cast<std::size_t>(std::distance(m_distances.begin(), end));
	}

	Point Path::pointAt(double along) const
	{
		if (along <= 0 || m_points.size() < 2)
			return m_points.front();
		if (along >= length())
			return m_points.back();

		const std::size_t end = segmentEnd(along);
		const Point a = m_points[end - 1];
		const Point b = m_points[end];
		const double share = (along - m_distances[end - 1]) / (m_distances[end] - m_distances[end - 1]);
		return {a.x + share * (b.x - a.x), a.y + share * (b.y - a.y)};
	}

	double Path::headingAt(double along) const
	{
		if (m_points.size() < 2)
			return 0;

		const std::size_t end = segmentEnd(along);
		const Point a = m_points[end - 1];
		const Point b = m_points[end];
		return std::atan2(b.y - a.y, b.x - a.x);
	}

	Projection Path::project(Point position, double from, double to) const
	{
		from = std::clamp(from, 0.0, length());
		to = std::clamp(to, from, length());

		Projection best{from, distance(position, pointAt(from))};
		for (std::size_t i = 1; i < m_points.size(); i++)
		{
			const double low = std::max(from, m_distances[i - 1]);
			const double high = std::min(to, m_distances[i]);
			const double segment = m_distances[i] - m_distances[i - 1];
			if (low > high || segment <= 0)
				continue;    // outside the searched part

			// Foot of the perpendicular from the position onto the segment.
			const Point a = m_points[i - 1];
			const Point b = m_points[i];
			const double foot = ((position.x - a.x) * (b.x - a.x) + (position.y - a.y) * (b.y - a.y)) / segment;

			const double along = std::clamp(m_distances[i - 1] + foot, low, high);
			const double offset = distance(position, pointAt(along));
			if (offset < best.offset)
				best = {along, offset};
		}
		return best;
	}
}    // namespace planner::routing
