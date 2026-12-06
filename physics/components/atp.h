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
#include <string_view>

#include "physics/atp.h"
#include "physics/components/atpunit.h"
#include "physics/etcs/etcsonboard.h"

namespace physics
{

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
		bool shp{false}; // Security: AwareSystem=CabSignal, or AtpSystems=SHP
		bool etcsLevel1{false}; // Security: AtpSystems=ETCSL1
		bool etcsLevel2{false}; // Security: AtpSystems=ETCSL2
		// Security: MagnetLocation, the place of the antenna: m from the end of the vehicle at the cab driven from, inwards
		double antennaLocation{0.0};
		double tractionCutOff{1.0}; // [s] Security: EtcsTractionCutOff, from the command of the brake to the traction gone
		// Security: EtcsTrainInterface=Yes, the vehicle lowers the pantographs over the powerless sections the ETCS orders it to,
		// and raises them again after. a neutral section is the driver's whatever this is
		bool etcsTrainInterface{false};
		double maxSpeed{0.0}; // [km/h] of the vehicle
	};
	Config config;

	// the units take what the .fiz gave them, once it's read
	void Configure();
	// the vehicle carries a system of the train protection: it reads the points along the track
	bool Equipped() const { return config.shp || EtcsEquipped(); }
	// the text of the cell of a point switches it off, whatever its system: "off", in any case
	static bool SwitchedOff(std::string_view const CellText);
	bool EtcsEquipped() const { return config.etcsLevel1 || config.etcsLevel2; }
	bool Has(AtpSystem const System) const;
	// a point run over, handed to the unit of its system. returns: true if a unit acts on it
	bool Read(AtpTelegram const &Telegram);
	// a step of the units: what they ask of the vehicle is kept until the next one (Demand())
	void Update(AtpInputs const &Inputs, double const dt);
	AtpDemand const &Demand() const { return demand; }
	// SHP acts: the vehicle has no ETCS, or its ETCS runs SHP as its national system or doesn't supervise the train
	bool ShpActive() const;
	// SHP: a resonator was read since the last call, while it acts
	bool TakeCabSignal();
	// the ETCS on board
	EtcsOnboard const &Etcs() const { return etcs; }
	// what the DMI of the ETCS hands over
	void EtcsRequest(physics::EtcsRequest const Request, int const Value);
	// a message of the radio block centre. returns: true if the ETCS takes it
	bool EtcsRadio(EtcsMessage const &Message);
	// the authority of the infill of level 1 (EtcsOnboard::Infill()). returns: true if the ETCS takes it
	bool EtcsInfill(EtcsMessage const &Message) { return EtcsEquipped() && etcs.Infill(Message); }
	// the test of the vehicle starts a mission directly
	void EtcsStartForTest(EtcsLevel const Level, EtcsTrainData const &Train) { etcs.StartForTest(Level, Train); }

  private:
	// the units the vehicle carries
	std::array<AtpUnit *, 2> Units() { return {config.shp ? &shp : nullptr, EtcsEquipped() ? &etcs : nullptr}; }

	ShpUnit shp;
	EtcsOnboard etcs;
	AtpDemand demand;
};

} // namespace physics
