/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the automatic train protection (ATP) on board a vehicle: the units of the systems it carries, each reading the points of its
// system along the track (physics/atp.h). Held by physics::Vehicle as atp.
//
// the vehicle hands the units the points its antenna ran over (Vehicle::AtpRead()) and what they need each step as plain values
// (AtpInputs); a unit answers with what it asks of the vehicle (AtpDemand), which the vehicle acts on. a new system is a unit of
// its own beside ShpUnit, listed in Atp::Units()

#pragma once

#include <array>

#include "physics/atp.h"

namespace physics
{

// what a unit asks of the vehicle while it protects the train
struct AtpDemand
{
	bool emergencyBrake{false}; // the brake pipe vented, as the alerter does
};

// what the vehicle tells the units each step
struct AtpInputs
{
	double velocity{0.0}; // [km/h]
	bool powered{false}; // the low voltage the equipment runs on is there
	int cab{0}; // the cab driven from: 1, -1, 0 for none
};

// a system of the train protection on board
class AtpUnit
{
  public:
	virtual ~AtpUnit() = default;
	virtual AtpSystem System() const = 0;
	// a point of the system run over. returns: true if the unit acts on it
	virtual bool Read(AtpTelegram const &Telegram) = 0;
	// a step of the simulation
	virtual AtpDemand Update(AtpInputs const &Inputs, double const dt) = 0;

  protected:
	AtpUnit() = default;
	AtpUnit(AtpUnit const &) = default;
	AtpUnit &operator=(AtpUnit const &) = default;
};

// SHP: a track resonator sets off the cab signal. the lamp, the buzzer, the acknowledgement and the emergency braking which
// follows without it are the cab signal of the security system (TSecuritySystem), which the vehicle sets off when the unit
// reports a resonator
class ShpUnit final : public AtpUnit
{
  public:
	AtpSystem System() const override { return AtpSystem::shp; }
	bool Read(AtpTelegram const &Telegram) override;
	AtpDemand Update(AtpInputs const &Inputs, double const dt) override;
	// a resonator was read since the last call: the cab signal is to go off
	bool TakeCabSignal();

  private:
	bool cabSignal{false};
};

// the train protection of the vehicle
class Atp
{
  public:
	struct Config
	{
		bool shp{false}; // Security: AwareSystem=CabSignal
		// Security: MagnetLocation, the place of the antenna: m from the end of the vehicle at the cab driven from, inwards
		double antennaLocation{0.0};
	};
	Config config;

	// the vehicle carries a system of the train protection: it reads the points along the track
	bool Equipped() const { return config.shp; }
	bool Has(AtpSystem const System) const;
	// a point run over, handed to the unit of its system. returns: true if a unit acts on it
	bool Read(AtpTelegram const &Telegram);
	// a step of the units: what they ask of the vehicle is kept until the next one (Demand())
	void Update(AtpInputs const &Inputs, double const dt);
	AtpDemand const &Demand() const { return demand; }
	// SHP: a resonator was read since the last call
	bool TakeCabSignal() { return shp.TakeCabSignal(); }

  private:
	// the units the vehicle carries
	std::array<AtpUnit *, 1> Units() { return {config.shp ? &shp : nullptr}; }

	ShpUnit shp;
	AtpDemand demand;
};

} // namespace physics
