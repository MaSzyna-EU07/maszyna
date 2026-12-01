/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstdint>
#include <string_view>
#include <unordered_map>
#include <vector>

#include <glm/glm.hpp>

// the cloud of snow a vehicle throws up as it goes through the loose snow lying on the track (gfx.snow.wake). two parts:
// - the haze: the snow hanging in the air over the track, kept as slices of the air the vehicles stir as they pass (snow_wake::haze).
//   it rises along the train, rolls up behind its last vehicle, drifts with the wind, thins and settles; the renderers take it into
//   the fog of the main view (gfx::snow_wake_field), so it costs the same however many vehicles there are
// - the particles of the source particle_manager::insert_snow_wake() puts along each vehicle, the more and the faster the faster it
//   goes: the detail next to the camera only, and what the views without the fog volume (the mirrors) show of the cloud
namespace snow_wake {

// the levels of gfx.snow.wake
int constexpr LEVEL_NONE{0};
int constexpr LEVEL_MEDIUM{1};
int constexpr LEVEL_MAX{2};
// the level a value of gfx.snow.wake in eu07.ini stands for: no, medium or max, or its number; yes, as of a switch, is medium
int level(std::string_view const Value);

// what the vehicle meets: its speed, m/s, the snow lying on the track before it, m (TTrack::snow_at()), how much of the snow
// lying the wind can still carry, 0..1 (snow_cover::fresh()), and how wet it is, 0..1 (snow_cover::wetness())
struct conditions {
	double speed{0.0};
	double snow{0.0};
	float loose{0.f};
	float wetness{0.f};
};

// how much snow is thrown up, 0..1: none at a walking pace, on a track with a few centimetres or none, or in wet snow which
// packs instead of flying; full in deep dry powder once the vehicle goes faster than a run
float strength(conditions const &Conditions);
// the snow a vehicle throws up, m: Ahead what lies on the track before it, Beside the depth lying around (snow_cover::depth()). a vehicle
// behind another one goes over the track it cleared, yet the air the train drags along still lifts the loose snow beside the track
// and what the ones before it threw up: half of what lies there
double lifted(double const Ahead, double const Beside);
// what share of the velocity of the vehicle the particles born now get: the air it drags along carries the cloud after it.
// none up to 12 km/h, a sixth at 40 km/h, most of 0.6 from 80 km/h: the rest leaves the cloud trailing behind the source
float carried_share(double const Speed);
// what the spawn rate of a source is multiplied by: grows with the speed, four times the rate from 32 m/s
float rate_scale(double const Speed);
// what the launch velocity of the particles is multiplied by: the faster the vehicle, the further the snow flies
float velocity_scale(double const Speed);

// the particles of a vehicle at a level of gfx.snow.wake: the detail of the cloud next to the camera
struct detail {
	float rate{0.f}; // particles a second of a vehicle at the least speed which throws any, before rate_scale()
	std::size_t places{0}; // room for the particles of a vehicle
	float full{0.f}; // m from the camera up to which a vehicle throws all of them...
	float none{0.f}; // ...and from which none: the haze alone shows the cloud there
};
detail detail_of(int const Level);
// share of its particles a vehicle Distance m from the camera throws, 0..1
float detail_share(detail const &Detail, double const Distance);

// a vehicle stirring the air over a place of its track in an update
struct stir {
	glm::dvec3 place{0.0}; // on the track, at the heads of the rails
	glm::vec3 velocity{0.f}; // of the vehicle, m/s along the world axes
	float way{0.f}; // m it went in the update...
	float seconds{0.f}; // ...and how long the update was
	std::uint32_t pass{0}; // of haze::begin_pass(): the places one vehicle stirs in one update have the same
	float strength{0.f}; // how much snow it throws up, 0..1 (strength())
	float height{4.f}; // of the vehicle over the rails, m
	float width{3.f}; // of the vehicle, m
};

// a slice of the air over the track with the snow thrown up into it
struct slice {
	glm::dvec3 place{0.0}; // on the track, where it was stirred
	glm::vec3 velocity{0.f}; // of the vehicle which stirred it last
	float strength{0.f}; // the most snow a vehicle of the passage threw up there, 0..1
	float passed{0.f}; // m of vehicles which went over it in the passage: the cloud grows along the train
	float height{4.f};
	float width{3.f};
	double stirred{0.0}; // when it was stirred last, seconds of the haze
	std::uint64_t cell{0}; // its key in the grid of the places
	std::uint32_t serial{0}; // in the order the slices were made
	std::uint32_t pass{0}; // the last one which stirred it
};

// what a slice of the air is like at a time, for the drawing
struct cloud {
	glm::dvec3 centre{0.0}; // on the ground, where the wind and the air the train drags along took it
	float radius{0.f}; // across the track and along it, m: the haze fades out over it from the centre
	float top{0.f}; // m over the rails the haze reaches
	float density{0.f}; // extinction at the ground in its middle, 1/m; 0: nothing left of it
	bool thinned{false}; // wide enough to be left out for every other one of the slices beside it (odd serial)
};

// the wind at the ground, m/s along the world x and z
using ground_wind = glm::vec2;

// the snow hanging in the air over the tracks: the slices the vehicles stirred, each over a place of a grid of the ground
class haze {

public:
	// distance between the places of the grid, m: no slice is closer to another one
	static constexpr double SPACING{2.5};
	// the most slices kept: past it the vehicles stir none new until the old ones settled
	static constexpr std::size_t MOST{6000};
	// a vehicle is about to stir the air over the places under it in an update: the number its stirs go with, so a slice two of
	// them reach counts the way the vehicle went once
	std::uint32_t begin_pass() {
		return ++m_pass; }
	// the vehicle stirs the air over a place in this update: the slice there takes it, a new one is made where there's none
	void stir(snow_wake::stir const &Stir);
	// the time goes on by Timedelta seconds: the slices nothing is left of go
	void update(double const Timedelta, ground_wind const &Wind);
	// everything goes (a new scenery)
	void clear();
	std::vector<slice> const &slices() const {
		return m_slices; }
	// what a slice is like now
	cloud state(slice const &Slice) const {
		return state(Slice, m_time - Slice.stirred, m_wind); }
	// what a slice left alone for Age seconds in the wind is like
	static cloud state(slice const &Slice, double const Age, ground_wind const &Wind);
	double time() const {
		return m_time; }
	// changes with every stir and every update which changed what the slices are like: what was drawn of an older one is out of date
	std::uint64_t version() const {
		return m_version; }

private:
	static std::uint64_t cell_of(glm::dvec3 const &Place);
	std::vector<slice> m_slices;
	std::unordered_map<std::uint64_t, std::size_t> m_cells; // the slice of a place of the grid
	double m_time{0.0};
	ground_wind m_wind{0.f};
	std::uint32_t m_serial{0};
	std::uint32_t m_pass{0};
	std::vector<std::size_t> m_stirred; // the slices stirred since the last update: still under a vehicle
	std::uint64_t m_version{0};
};

} // namespace snow_wake
