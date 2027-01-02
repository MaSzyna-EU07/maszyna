/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the cooling of a diesel engine by its heat balance as physics::Vehicle steps it and reads it: the shared one of
// CoolingModel=HeatBalance (dieselcooling.h), or one of a vehicle type of its own which its main circuit holds and reads
// from sections of its own (DieselElectricMainCircuit::OwnCooling(), as physics/components/br285/enginecooling.h), so
// that a change to the cooling of one type leaves the others as they were

#pragma once

namespace physics
{

class EngineCooling
{
  public:
	struct Inputs
	{
		double fuel{0.0}; // the fuel the engine burns [kg/s]
		double shaftPower{0.0}; // the power the engine gives its shaft [W]
		double engineRpm{0.0};
		double ambient{20.0}; // [degrees C]
		double speed{0.0}; // of the vehicle [m/s]
		// the control from the desk: automatic, the thermostats work the shutters and the fan; by hand, the switches of
		// the water and oil shutters and of the fan open them and fill its coupling. the cylinders need air
		bool automatic{true};
		bool waterShutters{false};
		bool oilShutters{false};
		bool fan{false};
		bool air{true};
		bool heater{false}; // the water heater working, with a pump to run its water
		double dt{0.0};
		double ratedShaftPower{0.0}; // of the engine at its rated revolutions [W]
	};

	virtual ~EngineCooling() = default;

	virtual void Update(Inputs const &In) = 0;
	// all at the temperature
	virtual void Set(double Temperature) = 0;

	// [degrees C]
	virtual double EngineWater() const = 0;
	virtual double Oil() const = 0;
	virtual double OilWater() const = 0;
	// the charge air as its cooler gives it to the engine; without a cooler of its own, the water of the second circuit
	virtual double ChargeAir() const { return OilWater(); }
	virtual double FanRpm() const = 0;
	virtual double FanPower() const = 0; // [W], what the fan takes from the shaft
	virtual bool EngineShutters() const = 0;
	virtual bool OilShutters() const = 0;
	// the water heater runs its water by a pump of its own, without the water pump of the engine
	virtual bool HeaterOwnPump() const { return false; }
};

} // namespace physics
