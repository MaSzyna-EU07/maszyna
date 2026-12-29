#include "stdafx.h"
#include "doctest.h"

#include "editor/editorGauge.hpp"

#include <cstdint>
#include <format>
#include <string>
#include <vector>

// the widening of the gauge along a route (gauge::sections): every kind of gauge, both sides of a curve, the transitions
// ahead of the changes of the curvature and of the cant. the values of all the sections are summed up in one text, which
// is kept as a hash

namespace {

std::uint64_t fnv(std::string const &Text)
{
	std::uint64_t hash{14695981039346656037ULL};
	for (auto const c : Text)
	{
		hash ^= static_cast<unsigned char>(c);
		hash *= 1099511628211ULL;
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
	std::string out{std::format("{}\n", result.size())};
	for (auto const &section : result)
	{
		out += std::format("{:.17g} {:.17g} {:.17g} {:.17g} {:.17g} {:.17g} {:.17g} {:.17g} {:.17g} {:.17g}\n", section.base, section.upper[0], section.upper[1], section.lower[0], section.lower[1],
		                   section.cant[0], section.cant[1], section.tilt, 0.0, 0.0);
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

namespace {

// the section in the middle of a curve of the radius to the left (m) with no cant, 200 m long: past the reach of its ends
gauge::section within(gauge::kind const Kind, double const Radius)
{
	std::vector<double> chainage;
	for (int i = 0; i <= 100; ++i)
		chainage.push_back(i * 2.0);
	std::vector const curvature(chainage.size(), 1.0 / Radius);
	std::vector const cant(chainage.size(), 0.0);
	return gauge::sections(Kind, chainage, curvature, cant)[50];
}

} // namespace

TEST_CASE("gauge sections: a curve sharper than 50 m widens the gauge as one of 50 m")
{
	// of the sharpest curve it widens for, on the inner side (the left one) and on the outer one
	auto const sharpest{50.0};
	auto const inner{50.0 / sharpest - 0.185};
	auto const outer{60.0 / sharpest - 0.225};
	for (auto const kind : {gauge::kind::unified, gauge::kind::installation})
	{
		for (auto const radius : {sharpest, 49.0, 20.0, 3.8})
		{
			CAPTURE(radius);
			auto const section{within(kind, radius)};
			CHECK(section.upper[1] == doctest::Approx(inner));
			CHECK(section.upper[0] == doctest::Approx(outer));
			CHECK(section.lower[1] == doctest::Approx(inner));
			CHECK(section.lower[0] == doctest::Approx(outer));
		}
	}
}

TEST_CASE("gauge sections: the widening in the curves of 50 m and more is that of the formula of the table")
{
	for (auto const radius : {50.0, 80.0, 100.0, 150.0, 180.0, 220.0, 249.0})
	{
		CAPTURE(radius);
		auto const section{within(gauge::kind::unified, radius)};
		CHECK(section.upper[1] == doctest::Approx(50.0 / radius - 0.185));
		CHECK(section.upper[0] == doctest::Approx(60.0 / radius - 0.225));
		CHECK(section.lower[1] == doctest::Approx(50.0 / radius - 0.185));
		CHECK(section.lower[0] == doctest::Approx(60.0 / radius - 0.225));
	}
	for (auto const radius : {250.0, 300.0, 1000.0})
	{
		CAPTURE(radius);
		auto const unified{within(gauge::kind::unified, radius)};
		CHECK(unified.upper[1] == 0.0);
		CHECK(unified.upper[0] == 0.0);
		CHECK(unified.lower[1] == doctest::Approx(3.75 / radius));
		CHECK(unified.lower[0] == doctest::Approx(3.75 / radius));
		CHECK(within(gauge::kind::installation, radius).upper[1] == doctest::Approx(3.75 / radius));
	}
}
