#pragma once

#include "vehicle/Driver.h"
#include "vehicle/DynObj.h"
#include "physics/vehicle.h"

#include <memory>
#include <string>

namespace test {

// a vehicle made of what vehicle/DynObj.h holds, with a physics of its own which goes nowhere by itself, and with no model, no sounds
// and no driver
class Car
{
  public:
	explicit Car(std::string const &Name, int Cab = 0);
	~Car();
	Car(Car const &) = delete;
	Car &operator=(Car const &) = delete;

	// the driver of the vehicle: the one of the consist (Primary) or not, going Direction by the couplers of it
	TController &driven(bool Primary, int Direction = 1);
	// the driver of another vehicle leads this one
	void led_by(Car const &Leader);
	// goes with the Speed [m/s]
	void runs(double Speed);
	TDynamicObject &object() { return m_object; }
	TDynamicObject const &object() const { return m_object; }
	physics::Vehicle &physics() { return m_physics; }

  private:
	physics::Vehicle m_physics;
	TDynamicObject m_object;
	std::unique_ptr<TController> m_driver;
};

// couples the rear of the First with the front of the Second
void couple(Car &First, Car &Second);
void uncouple_all();
// the way across a crossroads the driver of the vehicle asks for, 0 where it has none
void wish_way(Car const &Vehicle, int Way);

// lets go of what the vehicles made by the game with TDynamicObject::Init() had: their physics, their drivers, their models. for the
// type "missing" it makes none, and for "broken" one which is on its track and is no good all the same; "smoky" has a chimney and
// "driverless" goes by itself
void release_made_vehicles();

} // namespace test
