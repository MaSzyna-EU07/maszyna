#pragma once

#include "input/command.h"
#include "physics/vehicle.h"
#include "vehicle/Driver.h"
#include "vehicle/DynObj.h"
#include "vehicle/Train.h"
#include "world/Track.h"

#include <array>
#include <cstdint>
#include <memory>
#include <string>

namespace test {

// the state of the train the uart sends, given by TTrain::get_state()
TTrain::state_t &trainState();

// the number commands reach the train of the player by; a test changes it for one of a player who moved to another vehicle
std::uint16_t &trainId();

// the control of the cab under the cursor, by its label in the definition of the cab ("mainctrl:"); none when empty
std::string &controlUnderCursor();

// what the cab keeps to itself: Cab::sounds() gives it to the cab, and takes it back
struct CabState
{
	float tachoCount{0.f};
	float tachoVelocity{0.f};
	float distance{-1.f}; // of the distance meter
	float radioVolume{0.75f};
};

// a vehicle with the cab of the player: the classes are the game's, made of what their headers hold, with no model and no .mmd read
class Cab
{
  public:
	// of the definition given, in the form of a .fiz file; without one the vehicle has nothing in it
	explicit Cab(std::string const &Definition = {});
	~Cab();
	Cab(Cab const &) = delete;
	Cab &operator=(Cab const &) = delete;

	physics::Vehicle &physics() { return m_physics; }
	TDynamicObject &vehicle() { return m_vehicle; }
	TTrain &train() { return *m_train; }
	TTrack &track() { return m_track; }
	CabState &state() { return m_state; }

	// how loud the driver's brake valve is, by the kinds of its sounds (s_fv4a_*)
	std::array<double, 5> &valve();
	// the wheels slipping, or not
	void slip(bool State);
	// the driver of the train, which is so long
	void drivenTrain(double Length);
	// the command given to the cab as the game gives it; only those of vehicle/cab/ listed in TTrain::Update() of fake_cab.cpp are done
	void command(user_command Command, int Action);
	// the sounds of the cab brought up to date (TTrain::update_sounds())
	void updateSounds(double Deltatime);

  private:
	physics::Vehicle m_physics{0.0, "test", "loco", 1};
	TTrack m_track{scene::node_data{}};
	TDynamicObject m_vehicle;
	std::unique_ptr<TTrain> m_train{std::make_unique<TTrain>()};
	std::unique_ptr<TController> m_driver;
	CabState m_state;
};

} // namespace test
