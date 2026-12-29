/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "world/powerline_span.h"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <ranges>

namespace powerline
{

namespace
{

// forces of the catalogue closer than this are the same force (N)
double constexpr forceTolerance{1.0};
// poles of the catalogue closer than this are of the same length (m)
double constexpr lengthTolerance{0.01};

// the weight of a metre of the conductor over its loaded cross-section (N/m3)
double specificWeight(Conductor const &Wire, double const LoadFactor)
{
	return Wire.WeightPerMetre() * LoadFactor / Wire.LoadedArea();
}

// the positive root of s^3 - A s^2 - K = 0 (K > 0): the only one, as the cubic grows past it. Newton's method from a
// point past the root, where it only comes down
double stressRoot(double const A, double const K)
{
	auto stress{std::max(A, 0.0) + std::cbrt(K)};
	for (int iteration = 0; iteration < 100; ++iteration)
	{
		auto const value{stress * stress * (stress - A) - K};
		auto const slope{stress * (3.0 * stress - 2.0 * A)};
		if (slope <= 0.0)
		{
			break;
		}
		auto const next{stress - value / slope};
		if (std::abs(next - stress) <= 1e-9 * stress)
		{
			return next;
		}
		stress = next;
	}
	return stress;
}

} // namespace

double StressAt(Conductor const &Wire, double const Length, double const Temperature, double const LoadFactor)
{
	if (Wire.LoadedArea() <= 0.0 || Wire.stress <= 0.0 || Length <= 0.0)
	{
		return Wire.stress;
	}
	auto const modulus{Wire.modulus};
	auto const reference{Wire.stress};
	auto const weightThen{specificWeight(Wire, Wire.referenceLoad) * Length};
	auto const weightNow{specificWeight(Wire, LoadFactor) * Length};
	auto const a{reference - modulus * weightThen * weightThen / (24.0 * reference * reference) - Wire.expansion * modulus * (Temperature - Wire.temperature)};
	auto const k{modulus * weightNow * weightNow / 24.0};
	return stressRoot(a, k);
}

double TensionOf(Conductor const &Wire, double const Stress)
{
	return Stress * Wire.LoadedArea();
}

std::optional<double> RulingSpan(std::span<double const> const Lengths)
{
	if (Lengths.empty() || false == std::ranges::all_of(Lengths, [](double const Length) { return std::isfinite(Length) && Length > 0.0; }))
	{
		return std::nullopt;
	}
	auto cubes{0.0};
	auto sum{0.0};
	for (auto const length : Lengths)
	{
		cubes += length * length * length;
		sum += length;
	}
	return std::sqrt(cubes / sum);
}

double CatenaryParameter(Conductor const &Wire, double const Stress, double const LoadFactor)
{
	return Stress / specificWeight(Wire, LoadFactor);
}

std::vector<SpanPoint> SpanCurve(double const Length, double const Rise, double const Parameter, int const Samples)
{
	if (false == (std::isfinite(Length) && std::isfinite(Rise) && std::isfinite(Parameter) && Length > 0.0 && Parameter > 0.0 && Length / (2.0 * Parameter) <= SteepestHalfSpan))
	{
		return {};
	}
	auto const count{std::max(2, Samples)};
	std::vector<SpanPoint> points;
	points.reserve(static_cast<std::size_t>(count));
	// the lowest point of the curve (which may lie past a support of a steep span) is Vertex along the span
	auto const vertex{0.5 * Length - Parameter * std::asinh(Rise / (2.0 * Parameter * std::sinh(Length / (2.0 * Parameter))))};
	auto const startHeight{std::cosh(vertex / Parameter)};
	for (int i = 0; i < count; ++i)
	{
		auto const along{Length * i / (count - 1)};
		points.push_back({along, Parameter * (std::cosh((along - vertex) / Parameter) - startHeight)});
	}
	// the last point exactly on the support, whatever the rounding
	points.back().up = Rise;
	// a rise far beyond the span may still overflow cosh: no curve rather than one of infinities
	if (false == std::ranges::all_of(points, [](SpanPoint const &Point) { return std::isfinite(Point.up); }))
	{
		return {};
	}
	return points;
}

std::optional<double> MidSag(double const Length, double const Rise, double const Parameter)
{
	auto const curve{SpanCurve(Length, Rise, Parameter, 3)};
	if (curve.empty())
	{
		return std::nullopt;
	}
	return 0.5 * Rise - curve[1].up;
}

std::optional<double> LeastClearance(double const Length, double const Rise, double const Parameter, double const FromGround, double const ToGround, int const Samples)
{
	auto const curve{SpanCurve(Length, Rise, Parameter, Samples)};
	if (curve.empty())
	{
		return std::nullopt;
	}
	auto const above{[Length, FromGround, ToGround](SpanPoint const &Point) {
		return Point.up - std::lerp(FromGround, ToGround, Point.along / Length);
	}};
	return std::ranges::min(curve | std::views::transform(above));
}

double EquivalentTopForce(std::span<Pull const> Pulls, double const ForceHeight)
{
	if (ForceHeight <= 0.0)
	{
		return 0.0;
	}
	// the moments at the ground add up as vectors: opposite pulls of a straight line cancel out
	double momentX{0.0};
	double momentZ{0.0};
	for (auto const &pull : Pulls)
	{
		momentX += pull.towardX * pull.tension * pull.height;
		momentZ += pull.towardZ * pull.tension * pull.height;
	}
	return std::hypot(momentX, momentZ) / ForceHeight;
}

std::vector<WireState> WireStates(Conductor const &Wire, double const Temperature)
{
	// C, the temperature the normal ice is taken at
	double constexpr iced{-5.0};
	std::vector<WireState> states;
	states.emplace_back(Temperature, 1.0);
	if (Wire.referenceLoad > 1.0)
		states.emplace_back(iced, Wire.referenceLoad);
	return states;
}

std::optional<double> ClearanceIn(Conductor const &Wire, double const Ruling, WireState const &State, double const Length, double const Rise, double const FromGround, double const ToGround)
{
	auto const stress{StressAt(Wire, Ruling, State.temperature, State.load)};
	return LeastClearance(Length, Rise, CatenaryParameter(Wire, stress, State.load), FromGround, ToGround);
}

std::optional<double> HeightIn(Conductor const &Wire, double const Ruling, WireState const &State, double const Length, double const Rise, double const Along)
{
	auto const curve{SpanCurve(Length, Rise, CatenaryParameter(Wire, StressAt(Wire, Ruling, State.temperature, State.load), State.load), 65)};
	if (curve.empty())
	{
		return std::nullopt;
	}
	auto const place{std::clamp(Along / Length, 0.0, 1.0) * static_cast<double>(curve.size() - 1)};
	auto const index{std::min(static_cast<std::size_t>(place), curve.size() - 2)};
	return std::lerp(curve[index].up, curve[index + 1].up, place - static_cast<double>(index));
}

double GreatestTension(Conductor const &Wire, double const Ruling, double const Temperature)
{
	double tension{0.0};
	for (auto const &state : WireStates(Wire, Temperature))
		tension = std::max(tension, TensionOf(Wire, StressAt(Wire, Ruling, state.temperature, state.load)));
	return tension;
}

std::optional<Bending> BendingOf(std::span<Pull const> Pulls, PoleStrength const &Strength, double const Yaw)
{
	if (Strength.height <= 0.0 || Strength.along <= 0.0 || Strength.across <= 0.0)
		return std::nullopt;
	double sumX{0.0};
	double sumZ{0.0};
	for (auto const &pull : Pulls)
	{
		sumX += pull.towardX * (pull.tension * pull.height / Strength.height);
		sumZ += pull.towardZ * (pull.tension * pull.height / Strength.height);
	}
	if (Strength.round)
		return Bending{std::sqrt(sumX * sumX + sumZ * sumZ), Strength.along};
	// the axes of the pole turned by its yaw round +y: x along the line, z across it
	auto const yaw{Yaw * std::numbers::pi / 180.0};
	auto const along{std::abs(sumX * std::cos(yaw) - sumZ * std::sin(yaw))};
	auto const across{std::abs(sumX * std::sin(yaw) + sumZ * std::cos(yaw))};
	if (along / Strength.along >= across / Strength.across)
		return Bending{along, Strength.along};
	return Bending{across, Strength.across};
}

SpunPole const *PickSpun(Catalog const &Catalogue, double const Length, double const Force)
{
	SpunPole const *best{nullptr};
	for (auto const &pole : Catalogue.SpunPoles())
	{
		if (std::abs(pole.length - Length) > lengthTolerance || pole.force < Force)
		{
			continue;
		}
		if (best == nullptr || pole.force < best->force - forceTolerance || (std::abs(pole.force - best->force) <= forceTolerance && pole.mass < best->mass))
		{
			best = &pole;
		}
	}
	return best;
}

} // namespace powerline
