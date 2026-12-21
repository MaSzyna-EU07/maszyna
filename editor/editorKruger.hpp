/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <array>
#include <cmath>
#include <numbers>

// transverse Mercator on GRS80, Krüger series to the third order of n: millimetres over a zone, centimetres 15 degrees off it.
// a System gives its meridian (radians), scale, false_east and false_north
namespace editor_kruger
{

double constexpr degree{std::numbers::pi / 180.0};
double constexpr grs80_a{6378137.0};
double constexpr grs80_f{1.0 / 298.257222101};

struct coefficients
{
	double n;
	double big_a;
	std::array<double, 3> alpha;
	std::array<double, 3> beta;
	std::array<double, 3> delta;
	coefficients()
	{
		n = grs80_f / (2.0 - grs80_f);
		auto const n2{n * n};
		auto const n3{n2 * n};
		big_a = grs80_a / (1.0 + n) * (1.0 + n2 / 4.0 + n2 * n2 / 64.0);
		alpha[0] = n / 2.0 - 2.0 * n2 / 3.0 + 5.0 * n3 / 16.0;
		alpha[1] = 13.0 * n2 / 48.0 - 3.0 * n3 / 5.0;
		alpha[2] = 61.0 * n3 / 240.0;
		beta[0] = n / 2.0 - 2.0 * n2 / 3.0 + 37.0 * n3 / 96.0;
		beta[1] = n2 / 48.0 + n3 / 15.0;
		beta[2] = 17.0 * n3 / 480.0;
		delta[0] = 2.0 * n - 2.0 * n2 / 3.0 - 2.0 * n3;
		delta[1] = 7.0 * n2 / 3.0 - 8.0 * n3 / 5.0;
		delta[2] = 56.0 * n3 / 15.0;
	}
};

inline coefficients const &series()
{
	static coefficients const value;
	return value;
}

// latitude and longitude (radians) to easting and northing
template <typename System_>
void to_grid(System_ const &System, double const Latitude, double const Longitude, double &East, double &North)
{
	auto const &k{series()};
	auto const root{2.0 * std::sqrt(k.n) / (1.0 + k.n)};
	auto const t{std::sinh(std::atanh(std::sin(Latitude)) - root * std::atanh(root * std::sin(Latitude)))};
	auto const lambda{Longitude - System.meridian};
	auto const xi{std::atan2(t, std::cos(lambda))};
	auto const eta{std::atanh(std::sin(lambda) / std::sqrt(1.0 + t * t))};
	double x{xi};
	double y{eta};
	for (int j = 1; j <= 3; ++j)
	{
		x += k.alpha[j - 1] * std::sin(2.0 * j * xi) * std::cosh(2.0 * j * eta);
		y += k.alpha[j - 1] * std::cos(2.0 * j * xi) * std::sinh(2.0 * j * eta);
	}
	North = System.false_north + System.scale * k.big_a * x;
	East = System.false_east + System.scale * k.big_a * y;
}

template <typename System_>
void to_geographic(System_ const &System, double const East, double const North, double &Latitude, double &Longitude)
{
	auto const &k{series()};
	auto const xi{(North - System.false_north) / (System.scale * k.big_a)};
	auto const eta{(East - System.false_east) / (System.scale * k.big_a)};
	double x{xi};
	double y{eta};
	for (int j = 1; j <= 3; ++j)
	{
		x -= k.beta[j - 1] * std::sin(2.0 * j * xi) * std::cosh(2.0 * j * eta);
		y -= k.beta[j - 1] * std::cos(2.0 * j * xi) * std::sinh(2.0 * j * eta);
	}
	auto const chi{std::asin(std::sin(x) / std::cosh(y))};
	Latitude = chi;
	for (int j = 1; j <= 3; ++j)
		Latitude += k.delta[j - 1] * std::sin(2.0 * j * chi);
	Longitude = System.meridian + std::atan2(std::sinh(y), std::cos(x));
}

} // namespace editor_kruger
