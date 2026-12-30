/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// Power lines: how a conductor hangs in a span and what it pulls the poles with.
// The stress of a conductor at a temperature follows from its reference state in the catalogue by the change-of-state
// equation of overhead lines,
//   s2 - E (g2 a)^2 / (24 s2^2) = s1 - E (g1 a)^2 / (24 s1^2) - alpha E (t2 - t1),
// s the horizontal stress, g the specific weight (the weight of a metre over the loaded cross-section), a the span, E the
// modulus and alpha the expansion of the conductor. The conductor then hangs in a catenary of the parameter s / g.
// Code independent of the rest of the simulator (the standard library only).

#include "world/powerline_catalog.h"

#include <optional>
#include <span>
#include <vector>

namespace powerline
{

// the horizontal stress (Pa) of the conductor in a span of Length (m) at Temperature (C). LoadFactor scales its own
// weight (1: the bare conductor; more with ice); the reference state of the catalogue has the load it names
double StressAt(Conductor const &Wire, double Length, double Temperature, double LoadFactor = 1.0);

// the span a tension section of the Lengths (m) of its spans behaves as (ruling span): sqrt(sum a^3 / sum a). A conductor
// strung through suspension fittings has one horizontal stress in all the spans of a section, the stress StressAt() gives for
// this span. nullopt for no spans, or a length not above 0 or not finite
std::optional<double> RulingSpan(std::span<double const> Lengths);

// the horizontal tension (N) the conductor pulls with at that stress
double TensionOf(Conductor const &Wire, double Stress);

// the parameter of the catenary the conductor hangs in at that stress (m): the horizontal tension over the weight of a metre
double CatenaryParameter(Conductor const &Wire, double Stress, double LoadFactor = 1.0);

// a point of a span: Along the span from its start (m), Up from the height of its start (m)
struct SpanPoint
{
	double along{0.0};
	double up{0.0};
};

// a catenary of the Parameter between two supports Length apart, the second Rise higher than the first. Samples points
// from the first support to the second, both of them included. A span hangs for Length and Parameter above 0, all three
// finite, and Length / (2 Parameter) up to SteepestHalfSpan; for any other the curve is empty, not a made-up one
std::vector<SpanPoint> SpanCurve(double Length, double Rise, double Parameter, int Samples);
// past it a rope would hang orders of magnitude lower than its span is long, which no conductor does (and cosh overflows)
double constexpr SteepestHalfSpan{50.0};

// how far the curve hangs below the straight line between its supports, in the middle of the span; nullopt for a span
// that doesn't hang (SpanCurve())
std::optional<double> MidSag(double Length, double Rise, double Parameter);

// the least height (m) of the curve of the span (SpanCurve()) over a ground running straight from FromGround to ToGround (m,
// below its first support and under its second, both from the height of the first support: below it, so negative), the
// span looked at in Samples points; nullopt for a span that doesn't hang
std::optional<double> LeastClearance(double Length, double Rise, double Parameter, double FromGround, double ToGround, int Samples = 65);

// the pull of a conductor (or of the conductors of a circuit together) on a pole
struct Pull
{
	double towardX{0.0}; // the level way from the pole toward the span, a unit vector in x and z
	double towardZ{0.0};
	double tension{0.0}; // N, horizontal
	double height{0.0}; // m above the ground it's fixed at
};

// the force at ForceHeight (m above the ground) that bends the pole as much as the pulls together
double EquivalentTopForce(std::span<Pull const> Pulls, double ForceHeight);

// a state a conductor is checked in: its Temperature (C) and the load of its own weight (1 bare, more under ice)
struct WireState
{
	double temperature{0.0};
	double load{1.0};
};

// the states the conductor is checked in for Temperature, as the design of a line takes them: bare at that temperature,
// and at -5 C under the normal ice where the catalogue gives its load (more than the bare conductor's)
std::vector<WireState> WireStates(Conductor const &Wire, double Temperature);

// the least height (m) the conductor hangs at over the ground in State (LeastClearance()), in a span of Length and Rise of a
// tension section behaving as Ruling (RulingSpan()); nullopt where it doesn't hang
std::optional<double> ClearanceIn(Conductor const &Wire, double Ruling, WireState const &State, double Length, double Rise, double FromGround, double ToGround);

// the height (m, from its first support) of the conductor Along (m) such a span; nullopt where it doesn't hang
std::optional<double> HeightIn(Conductor const &Wire, double Ruling, WireState const &State, double Length, double Rise, double Along);

// the most (N) the conductor pulls with in a tension section behaving as Ruling, of its states at Temperature (WireStates())
double GreatestTension(Conductor const &Wire, double Ruling, double Temperature);

// what a pole bears at its top as its maker gives it: the same every way for a round one, along and across the line for a
// ZN one; Height above the ground, where the force is given
struct PoleStrength
{
	double along{0.0}; // N
	double across{0.0}; // N
	double height{0.0}; // m
	bool round{true};
};

// the force (N) the pulls bend the pole with at the height of its strength, and the force it bears that way
struct Bending
{
	double force{0.0};
	double bears{0.0};
};

// how the Pulls bend a pole of that Strength turned by Yaw (degrees round +y: its x along the line, z across it); nullopt
// when the strength isn't given (a height or a force not above 0)
std::optional<Bending> BendingOf(std::span<Pull const> Pulls, PoleStrength const &Strength, double Yaw);

// the spun pole of the Length from the catalogue that holds Force at its top, the weakest (then the lightest) of those which
// do; nullptr when none does
SpunPole const *PickSpun(Catalog const &Catalogue, double Length, double Force);

} // namespace powerline
