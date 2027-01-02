// stand-ins for the vehicles and their drivers (vehicle/dynamic/, vehicle/ai/), whose files reach into the whole of the simulator:
// the classes are the game's, made of what their headers hold

#include "stdafx.h"
#include "vehicles.h"
#include "engine.h"
#include "golden_text.h"
#include "tracks.h"

#include "model/Model3d.h"
#include "world/mtable.h"

#include <cmath>
#include <format>
#include <map>
#include <vector>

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

// what the vehicles the game makes are made of
struct MadeVehicles
{
	std::vector<std::unique_ptr<physics::Vehicle>> physics;
	std::vector<std::unique_ptr<TController>> drivers;
	std::vector<std::unique_ptr<TModel3d>> models;
};

MadeVehicles &made_vehicles()
{
	static MadeVehicles made;
	return made;
}

// the place at the Distance along a path, taken for a straight one
glm::dvec3 place_on(TTrack const &Track, double const Distance)
{
	auto const &points{Track.m_paths.front().points};
	auto const &from{points[segment_data::point::start]};
	return from + glm::normalize(points[segment_data::point::end] - from) * Distance;
}

// counts them in the isolated sections of the Track, as the vehicles of the game do
void put_axles(TDynamicObject &Vehicle, TTrack &Track)
{
	Vehicle.Axle0.Init(&Track, &Vehicle, 1.0);
	Vehicle.Axle1.Init(&Track, &Vehicle, 1.0);
}

} // namespace

// the vehicles -------------------------------------------------------------------------------------------------------------

TDynamicObject::TDynamicObject() = default;
TDynamicObject::~TDynamicObject() = default;
TDynamicObject *TDynamicObject::Prev(CouplingSet const) const { return couplings()[this].previous; }
TDynamicObject *TDynamicObject::Next(CouplingSet const) const { return couplings()[this].next; }
TDynamicObject *TDynamicObject::Neighbour(int &dir, CouplingSet const couplings)
{
	auto const ahead{dir == iDirection};
	auto *const neighbour{ahead ? Next(couplings) : Prev(couplings)};
	if (neighbour != nullptr)
	{
		dir = ahead ? neighbour->iDirection : 1 - neighbour->iDirection;
	}
	return neighbour;
}
bool TDynamicObject::is_connected(TDynamicObject const *Vehicle, CouplingSet const) const // NOSONAR(cpp:S5817) signature from vehicle/DynObj.h
{
	for (auto const *vehicle{this}; vehicle != nullptr; vehicle = vehicle->Next())
	{
		if (vehicle == Vehicle)
			return true;
	}
	for (auto const *vehicle{Prev()}; vehicle != nullptr; vehicle = vehicle->Prev())
	{
		if (vehicle == Vehicle)
			return true;
	}
	return false;
}
double TDynamicObject::GetVelocity() const { return physics->Vel; }
int TDynamicObject::RouteWish(TTrack const *tr) const // NOSONAR: signature from vehicle/DynObj.h
{
	test::note(std::format("{} asked for its way across {}", name(), tr->name()));
	return wishes()[this];
}

bool TDynamicObject::bDynamicRemove{false}; // NOSONAR(cpp:S5421) a member of the class of the game, set by the code tested

double TDynamicObject::Init(std::string const &Name, std::string const &BaseDir, std::string asReplacableSkin, std::string const &Type_Name, // NOSONAR: signature from vehicle/DynObj.h
                            TTrack *Track, double fDist, std::string DriverType, double fVel, std::string_view TrainName, float Load, // NOSONAR: as above
                            std::string const &LoadType, bool Reversed, std::string const &) // NOSONAR: as above
{
	test::note(std::format(R"(made {}: {} {} {} on {} at {} with {} at {} km/h, train "{}", {} of "{}"{})", Name, BaseDir, asReplacableSkin, Type_Name, test::name_of(Track), test::number(fDist), DriverType,
	                       fVel, TrainName, Load, LoadType, Reversed ? ", turned" : ""));
	asName = Name;
	if (Type_Name == "missing")
	{
		return 0.0;
	}
	auto &made{made_vehicles()};
	physics = made.physics.emplace_back(std::make_unique<physics::Vehicle>(fVel / 3.6, Type_Name, Name, 0)).get();
	physics->Dim.L = 4.0;
	put_axles(*this, *Track);
	Track->AddDynamicObject(this);
	vPosition = place_on(*Track, fDist);
	if (Type_Name == "broken")
	{
		return 0.0;
	}
	if (Type_Name == "smoky")
	{
		mdModel = made.models.emplace_back(std::make_unique<TModel3d>()).get();
		mdModel->find_smoke_sources();
	}
	if (Type_Name != "driverless")
	{
		Mechanik = made.drivers.emplace_back(std::make_unique<TController>(true, this, false, true)).get();
	}
	return physics->Dim.L;
}

void TDynamicObject::place_on_track(TTrack *Track, double fDist, bool Reversed)
{
	test::note(std::format("{} placed on {} at {}{}", name(), test::name_of(Track), test::number(fDist), Reversed ? ", turned" : ""));
	put_axles(*this, *Track);
	Track->AddDynamicObject(this);
	vPosition = place_on(*Track, fDist);
}

TSubModel::~TSubModel() = default;
TModel3d::~TModel3d() = default;
nameoffset_sequence const &TModel3d::find_smoke_sources()
{
	m_smokesources = {{"exhaust", {0.5f, 3.f, 1.f}}, {"fan", {0.f, 3.5f, 0.f}}};
	return m_smokesources;
}

// the parts of the vehicles, which do nothing here
AirCoupler::AirCoupler() = default;
AirCoupler::~AirCoupler() = default;
TAnim::~TAnim() = default;
sound_source::sound_source(sound_placement const, float const Range) : m_range(Range) {}
float sound_source::range() const { return m_range; }
glm::dvec3 sound_source::location() const { return {m_offset}; }
sound_source::~sound_source() = default;

// the drivers --------------------------------------------------------------------------------------------------------------

TController::TController(bool const Ai, TDynamicObject *NewControll, bool const, bool const primary) : aiControlled(Ai), pVehicle(NewControll)
{
	drivingFlags.primary = primary;
	iDirection = direction_of_next_driver();
}
TController::~TController() = default;
bool TController::PutCommand(std::string NewCommand, double NewValue1, double NewValue2, glm::dvec3 const *NewLocation, TStopReason) // NOSONAR: signature from vehicle/Driver.h
{
	test::note(std::format("driver of {} told {} {} {}{}", pVehicle->name(), NewCommand, NewValue1, NewValue2, NewLocation != nullptr ? " somewhere" : ""));
	return true;
}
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

void test::release_made_vehicles()
{
	made_vehicles() = {};
}
