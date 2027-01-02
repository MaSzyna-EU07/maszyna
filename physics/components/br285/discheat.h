/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the heat of the brake discs of the BR 285 (TRAXX F140 DE): the rings of cast iron on its wheels as two bodies, a thin
// layer under the faces the pads rub, which takes the heat of the braking, and the core of the rings behind it, which
// the layer passes its heat to; the faces give it to the air, by the air going past them and by their glow. over a
// temperature of the faces the pads lose a share of their friction (TraxxBrakeDiscs:). as the parts of the main circuit
// (maincircuit.h): the definition in `config`, the state behind queries and operations. the ice on the discs isn't
// theirs: weather_physics has it

#pragma once

#include <limits>

namespace physics::br285
{

class DiscHeat
{
  public:
	// TraxxBrakeDiscs: the numbers are those of the file alone: 0, the key isn't there; not a number for the
	// temperatures of the fade, which 0 would be one of
	struct Config
	{
		// Rings, alike, each OuterDiameter by InnerDiameter by Thickness [m], of a metal of Density [kg/m3],
		// SpecificHeat [J/(kg K)] and Conductivity [W/(m K)]
		int rings{0};
		double outerDiameter{0.0};
		double innerDiameter{0.0};
		double thickness{0.0};
		double density{0.0};
		double specificHeat{0.0};
		double conductivity{0.0};
		// SurfaceLayer: how deep under its faces the layer which takes the heat of the braking is [m]; HeatShare: the
		// share of the heat of the braking the rings take, the rest the pads
		double surfaceLayer{0.0};
		double heatShare{0.0};
		// what the faces give the air for a kelvin over it, Convection + ConvectionSpeed * v ^ ConvectionExponent
		// [W/(m2 K)] with v in km/h, and Emissivity of their glow
		double convection{0.0};
		double convectionSpeed{0.0};
		double convectionExponent{0.0};
		double emissivity{0.0};
		// the pads lose up to FadeLoss of their friction, evenly between FadeFrom and FadeTo [deg C] of the faces
		double fadeFrom{std::numeric_limits<double>::quiet_NaN()};
		double fadeTo{std::numeric_limits<double>::quiet_NaN()};
		double fadeLoss{0.0};

		// the discs can warm
		bool IsValid() const;
		// the face of a ring, on one side [m2]
		double FaceArea() const;
		// of a ring [kg]
		double RingMass() const;
		// of all the rings: the layer under the faces and the core behind it [kg]
		double LayerMass() const;
		double CoreMass() const;
		// what the layer passes the core for a kelvin over it [W/K]: through itself and half the way through the half
		// of the ring behind it
		double Conductance() const;
	};
	Config config; // written only by the reader of the .fiz

	struct Inputs
	{
		double power{0.0}; // of the friction brake of the vehicle, at the rims [W]
		double speed{0.0}; // [m/s]
		double ambient{20.0}; // [deg C]
		double dt{0.0}; // [s]
	};
	void Update(Inputs const &in);

	// of the faces and of the core [deg C], which their first step begins from that of the air
	double SurfaceTemperature() const { return surface; }
	double CoreTemperature() const { return core; }
	// the share of their friction the pads keep by the temperature of the faces: 1, falling by FadeLoss between
	// FadeFrom and FadeTo
	double FrictionShare() const;

	struct State
	{
		double surface{0.0};
		double core{0.0};
		bool warmed{false}; // it has had a step, so the temperatures are its own
	};
	State Save() const { return {surface, core, warmed}; }
	void Restore(State const &saved);

	// the temperature of the faces and of the core set [deg C], for a test
	void SetTemperatureForTest(double surfaceValue, double coreValue);

  private:
	// the most steps the conduction of a step of the game is taken in
	static constexpr double maxSteps{1000.0};
	// a step of the heat no longer than the time the layer takes to pass a tenth of its heat to the core
	void step(Inputs const &in, double dt);

	double surface{20.0};
	double core{20.0};
	bool warmed{false};
};

} // namespace physics::br285
