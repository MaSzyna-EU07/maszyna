#pragma once

#include <cstddef>
#include <utility>
#include <vector>

#include <glm/glm.hpp>

// the tracks of Mostówka (line 29) as read off the GUGiK photo by eye, to about 0.1 m, for the tests done by hand on the real photo: t along
// the main track from N 519143.0 E 665400.95, l across it, to the east-south-east
namespace photo_read {

using axis = std::vector<std::pair<double, double>>; // t, l

constexpr double north0{519143.0};
constexpr double east0{665400.95};
constexpr double along_north{0.94202};
constexpr double along_east{0.33557};

inline glm::dvec2 way() { return {along_east, along_north}; }

inline glm::dvec2 at(double const T, double const L) { return {east0 + T * along_east + L * along_north, north0 + T * along_north - L * along_east}; }

// t and l of a point of the photo
inline glm::dvec2 read(glm::dvec2 const &Point) {
	auto const dn{Point.y - north0};
	auto const de{Point.x - east0};
	return {dn * along_north + de * along_east, -dn * along_east + de * along_north};
}

// l of an axis at the t
inline double between(axis const &Read, double const T) {
	if (T <= Read.front().first)
		return Read.front().second;
	for (std::size_t i = 0; i + 1 < Read.size(); ++i)
		if (T <= Read[i + 1].first)
			return Read[i].second + (Read[i + 1].second - Read[i].second) * (T - Read[i].first) / (Read[i + 1].first - Read[i].first);
	return Read.back().second;
}

} // namespace photo_read
