// stand-ins for the vehicles and their drivers (vehicle/dynamic/, vehicle/ai/), whose files reach into the whole of the simulator:
// the classes are the game's, made of what their headers hold

#include "stdafx.h"
#include "vehicles.h"
#include "engine.h"
#include "tracks.h"

#include "world/mtable.h"

#include <cmath>
#include <format>
#include <map>

namespace {

struct Neighbours
{
	TDynamicObject *previous{nullptr};
	TDynamicObject *next{nullptr};
};

std::map<TDynamicObject const *, Neighbours> &couplings()
{
	static std::map<TDynamicObject const *, Neighbours> table;
	return table;
}

std::map<TDynamicObject const *, int> &wishes()
{
	static std::map<TDynamicObject const *, int> table;
	return table;
}

// the way the next driver made goes, as its class has no operation to set it
int &direction_of_next_driver()
{
	static int direction{1};
	return direction;
}

} // namespace

// the vehicles -------------------------------------------------------------------------------------------------------------

TDynamicObject::TDynamicObject() = default;
TDynamicObject::~TDynamicObject() = default;
TDynamicObject *TDynamicObject::Prev(CouplingSet const) const { return couplings()[this].previous; }
TDynamicObject *TDynamicObject::Next(CouplingSet const) const { return couplings()[this].next; }
double TDynamicObject::GetVelocity() const { return physics->Vel; }
int TDynamicObject::RouteWish(TTrack *tr)
{
	test::note(std::format("{} asked for its way across {}", name(), tr->name()));
	return wishes()[this];
}

// the parts of the vehicles, which do nothing here
AirCoupler::AirCoupler() = default;
AirCoupler::~AirCoupler() = default;
TAnim::~TAnim() = default;
sound_source::sound_source(sound_placement const, float const) {}
sound_source::~sound_source() = default;

// the drivers --------------------------------------------------------------------------------------------------------------

TController::TController(bool const, TDynamicObject *NewControll, bool const, bool const primary)
{
	pVehicle = NewControll;
	drivingFlags.primary = primary;
	iDirection = direction_of_next_driver();
}
TController::~TController() = default;
Mtable::TTrainParameters::TTrainParameters(std::string const &) {}

// the vehicles of a test ---------------------------------------------------------------------------------------------------

test::Car::Car(std::string const &Name, int const Cab) : m_physics{0.0, "test", Name, Cab}
{
	m_object.asName = Name;
	m_object.physics = &m_physics;
}

test::Car::~Car()
{
	couplings().erase(&m_object);
	wishes().erase(&m_object);
}

TController &test::Car::driven(bool const Primary, int const Direction)
{
	direction_of_next_driver() = Direction;
	m_driver = std::make_unique<TController>(true, &m_object, false, Primary);
	m_object.Mechanik = m_driver.get();
	m_object.ctOwner = m_driver.get();
	return *m_driver;
}

void test::Car::led_by(Car const &Leader)
{
	m_object.ctOwner = Leader.m_driver.get();
}

void test::Car::runs(double const Speed)
{
	m_physics.SetV(Speed);
	m_physics.Vel = std::abs(Speed) * 3.6;
}

void test::couple(Car &First, Car &Second)
{
	couplings()[&First.object()].next = &Second.object();
	couplings()[&Second.object()].previous = &First.object();
}

void test::uncouple_all()
{
	couplings().clear();
}

void test::wish_way(Car const &Vehicle, int const Way)
{
	wishes()[&Vehicle.object()] = Way;
}
