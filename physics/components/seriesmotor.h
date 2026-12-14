/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// a series-wound traction motor of a diesel-electric by its own physics rather than by a row of MotorParamTable
// (TractionMotor:), as the GDTM 533F of the ST43 (J. Gronowicz, H. Obremski, "Lokomotywy spalinowe serii ST43", ch. 3.3,
// fig. 3-11): the flux by the current of its field, which the shunting of a stage takes a share of and the reaction of the
// armature weakens; the resistance of its circuit by the stage and the temperature of the windings; the losses of its iron,
// bearings and commutation taken off the moment. the temperature of the windings follows the heat of the current.
// shared by the main circuits of diesel-electrics of each model (dieselelectricmaincircuit.h), held by the ST43's as `motor`
// (st43/dieselcircuit.h). as the parts of the main circuit (maincircuit.h): the definition in `config`, no state of its
// own: the motors keep theirs in the circuit (groupedmotors/seriesmotorgroups.h)

#pragma once

#include <algorithm>
#include <cmath>
#include <numbers>

namespace physics
{

class SeriesMotor
{
  public:
	struct Config
	{
		// the flux linkage [V s / rad] by the current of the field F [A]: FluxSat * tanh(F / FluxKnee) + FluxSlope * F
		double fluxSaturation{0.0}; // FluxSat [V s]
		double fluxKnee{1.0}; // FluxKnee [A]
		double fluxSlope{0.0}; // FluxSlope [V s / A]
		// ArmatureReaction: the share of the armature's current its reaction takes off the field
		double armatureReaction{0.0};
		double resistance{0.0}; // Resistance, of the circuit of the motor at ResistanceTemp [ohm]
		double resistanceTemperature{135.0}; // ResistanceTemp [deg C]
		double fieldShare{0.45}; // FieldResShare, of the field winding in that resistance: the part the shunting bypasses
		double brushDrop{2.0}; // BrushDrop [V]
		double idleLoss{0.0}; // IdleLoss, of the iron, the bearings and the air at RatedSpeed and RatedCurrent, the full field [W]
		double ironLossShare{0.5}; // IronLossShare, of the iron in them
		double loadLoss{0.0}; // LoadLoss, the additional losses at RatedCurrent [W]
		double ratedSpeed{1.0}; // RatedSpeed, of the continuous rating [rpm]
		double ratedCurrent{1.0}; // RatedCurrent, of the continuous rating [A]
		double inductance{0.006}; // Inductance, of the circuit of the motor [H]
		double temperatureRise{115.0}; // TempRise, of the windings at RatedCurrent, the blowers running [K]
		double thermalTime{3000.0}; // ThermalTime, of the windings with the blowers running [s]
	};
	Config config;

	// the temperature coefficient of copper: the resistance goes with 235 + t
	static constexpr double copperZero{235.0};
	// the current over which the brushes drop their whole voltage [A]
	static constexpr double brushCurrent{5.0};
	// the exponent of the losses of the iron by the speed
	static constexpr double ironLossExponent{1.3};
	// how much worse the windings cool with the blowers off
	static constexpr double stillAirCooling{0.25};
	// the share of the additional losses which heats the windings
	static constexpr double loadLossHeat{0.5};

	bool IsDefined() const { return config.fluxSaturation > 0.0 && config.resistance > 0.0; }

	// the flux linkage [V s / rad] at the current [A], the stage of shunting leaving FieldShare of it to the field. the field
	// turns round with the current, and the electromotive force with it
	double Flux(double const current, double const fieldShare) const
	{
		auto const field{std::max(fieldShare - config.armatureReaction, 0.0) * std::abs(current)};
		return std::copysign(config.fluxSaturation * std::tanh(field / config.fluxKnee) + config.fluxSlope * field, current);
	}
	// its slope by the current [V s / rad / A], the same either way of the current
	double FluxSlope(double const current, double const fieldShare) const
	{
		auto const share{std::max(fieldShare - config.armatureReaction, 0.0)};
		auto const cosh{std::cosh(share * std::abs(current) / config.fluxKnee)};
		return share * (config.fluxSaturation / config.fluxKnee / (cosh * cosh) + config.fluxSlope);
	}
	// the resistance of the circuit of the motor [ohm] with FieldShare of the current in its field, at the temperature [deg C]
	double Resistance(double const fieldShare, double const temperature) const
	{
		return config.resistance * (1.0 - config.fieldShare + config.fieldShare * fieldShare) * (copperZero + temperature) / (copperZero + config.resistanceTemperature);
	}
	// the drop on the brushes [V], with the sign of the current
	double BrushDrop(double const current) const { return config.brushDrop * std::tanh(current / brushCurrent); }
	// the losses [W]: of the bearings and the air, which go with the speed; of the iron, with the speed and the square of the
	// flux, so that the weakened field of a fast run loses little; and the additional ones of the load, with the speed too,
	// so that the load takes a moment off the shaft at any speed and no power at standstill
	double Losses(double const omega, double const current, double const fieldShare) const { return LossMoment(std::abs(omega), current, fieldShare) * std::abs(omega); }
	// the moment the losses take [N m], against the turning: as dry friction, through 0 with the direction of the turning
	double LossMoment(double const omega, double const current, double const fieldShare) const
	{
		auto const speed{std::abs(omega) / ratedOmega()};
		auto const flux{Flux(current, fieldShare) / Flux(config.ratedCurrent, 1.0)};
		auto const mechanical{config.idleLoss * (1.0 - config.ironLossShare)};
		auto const iron{config.idleLoss * config.ironLossShare * std::pow(speed, ironLossExponent - 1.0) * flux * flux};
		return (mechanical + iron + loadLossAtRatedSpeed(current)) / ratedOmega() * std::tanh(omega / reversalSpeed);
	}
	// the moment on the shaft [N m] at the current [A] and the angular speed [rad/s]
	double Moment(double const current, double const omega, double const fieldShare) const { return Flux(current, fieldShare) * current - LossMoment(omega, current, fieldShare); }
	// the temperature of the windings [deg C] a step later, carrying the current at the stage given in the air of Ambient
	double Heat(double const temperature, double const current, double const fieldShare, double const ambient, bool const blowersOn, double const dt) const
	{
		auto const heat{current * current * Resistance(fieldShare, temperature) + loadLossHeat * loadLossAtRatedSpeed(current)};
		auto const ratedCooling{config.ratedCurrent * config.ratedCurrent * config.resistance / config.temperatureRise};
		auto const cooling{ratedCooling * (blowersOn ? 1.0 : stillAirCooling)};
		// the heat capacity of the windings is that of ThermalTime with the blowers running: without them the time gets longer
		return temperature + (heat - cooling * (temperature - ambient)) / (ratedCooling * config.thermalTime) * dt;
	}

  private:
	double ratedOmega() const { return config.ratedSpeed * std::numbers::pi / 30.0; }
	// the additional losses of the load at RatedSpeed [W]
	double loadLossAtRatedSpeed(double const current) const
	{
		auto const load{std::abs(current) / config.ratedCurrent};
		return config.loadLoss * load * load * load;
	}
	// the angular speed over which the losses turn the other way with the motor [rad/s]
	static constexpr double reversalSpeed{0.5};
};

} // namespace physics
