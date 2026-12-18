#include "stdafx.h"
#include "doctest.h"

#include "editor/editorGauge.hpp"

#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

// the widening of the gauge along a route (gauge::sections): every kind of gauge, both sides of a curve, the transitions
// ahead of the changes of the curvature and of the cant. the values of all the sections are summed up in one text, which
// is kept as a hash

namespace {

std::uint64_t fnv(std::string const &Text)
{
	std::uint64_t hash{14695981039346656037ull};
	for (auto const c : Text)
	{
		hash ^= static_cast<unsigned char>(c);
		hash *= 1099511628211ull;
	}
	return hash;
}

double curvatureAt(int const Index)
{
	if (Index < 8)
		return 0.0;
	if (Index < 25)
		return 1.0 / 180.0;
	if (Index < 32)
		return 0.0;
	if (Index < 50)
		return -1.0 / 320.0;
	if (Index < 60)
		return -1.0 / 120.0;
	if (Index < 70)
		return 5e-7;
	return 1.0 / 900.0;
}

double cantAt(int const Index)
{
	if (Index < 8)
		return 0.0;
	if (Index < 25)
		return 0.05 + 0.002 * Index;
	if (Index < 32)
		return 0.0;
	if (Index < 50)
		return 0.09;
	if (Index < 60)
		return 0.12;
	return 0.0;
}

std::string dump(gauge::kind const Kind)
{
	std::vector<double> chainage;
	std::vector<double> curvature;
	std::vector<double> cant;
	for (int i = 0; i < 80; ++i)
	{
		chainage.push_back(i * 4.0 + (i % 3) * 0.5);
		curvature.push_back(curvatureAt(i));
		cant.push_back(cantAt(i));
	}
	auto const result{gauge::sections(Kind, chainage, curvature, cant)};
	std::string out{std::to_string(result.size()) + "\n"};
	char buffer[512];
	for (auto const &section : result)
	{
		std::snprintf(buffer, sizeof buffer, "%.17g %.17g %.17g %.17g %.17g %.17g %.17g %.17g %.17g %.17g\n", section.base, section.upper[0], section.upper[1], section.lower[0], section.lower[1],
		              section.cant[0], section.cant[1], section.tilt, 0.0, 0.0);
		out += buffer;
	}
	return out;
}

} // namespace

TEST_CASE("gauge sections: the widening along a route is that of every kind of gauge on every side of a curve")
{
	CHECK(gauge::sections(gauge::kind::unified, {}, {}, {}).empty());
	auto const unified{dump(gauge::kind::unified)};
	auto const installation{dump(gauge::kind::installation)};
	auto const road{dump(gauge::kind::road)};
	CHECK(fnv(unified) == 16438071077065424465ull);
	CHECK(fnv(installation) == 17912128511201339309ull);
	CHECK(fnv(road) == 4067575538422187533ull);
}
