#pragma once

#include <cstddef>
#include <memory>
#include <vector>

#include "vehicle.h"
#include "physics/components/hosetrains.h"

class TDynamicObject;

namespace test {

// vehicles coupled into a train on a straight track, all facing forward, from the front one back, stepped the
// way vehicle_table::update() steps the vehicles of the game: the constants and neighbours of all of them,
// their forces, then their movement. couplers carry the forces, the air, the control and the power between
// the vehicles as in the game:
//   test::consist en57;
//   en57.add(definition::fiz("en57_v1/5bgb"), 1); // driven from the front cab
//   en57.add(definition::fiz("en57_v1/6ba_840"));
//   en57.add(definition::fiz("en57_v1/5bgb"));
class consist {
public:
	// everything a coupler can join, as two vehicles of a train coupled by a crew
	static constexpr CouplingSet full_coupling{Coupling::coupler | Coupling::brakeHose | Coupling::mainHose | Coupling::control | Coupling::gangway | Coupling::heating |
	                                   Coupling::permanent | Coupling::power110v | Coupling::power24v | Coupling::highVoltage};

	consist();
	~consist();
	consist(consist const &) = delete;
	consist &operator=(consist const &) = delete;

	// a vehicle at the back of the train, its front coupler joined to the rear one of the last vehicle with
	// the given coupling (coupling flags), Gap [m] between their buffers. Cab as for a vehicle. a vehicle
	// with no coupling (Coupling::none) is free on the same track, as one about to be coupled or hit
	vehicle &add(definition const &Definition, int Cab = 0, CouplingSet couplings = full_coupling, double Velocity = 0.0, double Gap = 0.0);

	vehicle &operator[](std::size_t Index) { return *m_vehicles[Index]; }
	std::size_t size() const { return m_vehicles.size(); }

	void step(track const &Track = {}, double Dt = 0.01);
	void run(double Seconds, track const &Track = {}, double Dt = 0.01);

	// distance between the couplers of the vehicle and the one behind it [m], negative when the buffers press
	double gap(std::size_t Index) const;
	// moves the vehicle along the track by Metres, forward positive, between two steps: what a frame of the game which
	// let it run on unchecked leaves, or a vehicle put down elsewhere
	void shift(std::size_t Index, double Metres);

	// whether the trains of the hose exchange are kept from one step to the next, as the game keeps them (the default), or
	// worked out again in every step
	void keep_hose_trains(bool Keep) { m_keephosetrains = Keep; }

private:
	void update_neighbours();
	void update_brake_pipes(double Dt);

	std::vector<std::unique_ptr<vehicle>> m_vehicles;
	std::vector<double> m_positions; // of the vehicles' middles along the track
	// the physics reaches a neighbouring vehicle through its TDynamicObject, for its physics alone.
	// the game's object can't be made without the rest of the game, so it's a stand-in: storage of its size
	// with that one member set, never constructed, which only the physics ever looks into
	std::vector<std::vector<std::byte>> m_objects;
	// the trains of the hoses kept from one step to the next, as vehicle_table::update_brake_pipes() keeps them
	physics::hose_trains_cache m_hosetrains;
	bool m_keephosetrains{true};
};

} // namespace test
