/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <string_view>
#include <unordered_map>
#include <vector>

#include <glm/glm.hpp>

// the cloud of snow a vehicle throws up as it goes through the loose snow lying on the track (gfx.snow.wake). two parts:
// - the haze: the snow hanging in the air over the track, kept as slices of the air the vehicles stir as they pass (snow_wake::Haze).
//   it rises along the train, rolls up behind its last vehicle, drifts with the wind, thins and settles; the renderers take it into
//   the fog of the main view (gfx::SnowWakeField), so it costs the same however many vehicles there are
// - the particles of the source particle_manager::insert_snow_wake() puts along each vehicle, the more and the faster the faster it
//   goes: the detail next to the camera only, and what the views without the fog volume (the mirrors) show of the cloud
namespace snow_wake {

// the levels of gfx.snow.wake
int constexpr LEVEL_NONE{0};
int constexpr LEVEL_MEDIUM{1};
int constexpr LEVEL_MAX{2};
// the level a value of gfx.snow.wake in eu07.ini stands for: no, medium or max, or its number; yes, as of a switch, is medium
int ParseLevel(std::string_view const Value);

// what the vehicle meets: its speed, m/s, the snow lying on the track before it, m (TTrack::snow_at()), how much of the snow
// lying the wind can still carry, 0..1 (snow_cover::fresh()), and how wet it is, 0..1 (snow_cover::wetness())
struct Conditions {
	double speed{0.0};
	double snow{0.0};
	float loose{0.f};
	float wetness{0.f};
};

// how much snow is thrown up, 0..1: none at a walking pace, on a track with a few centimetres or none, or in wet snow which
// packs instead of flying; full in deep dry powder once the vehicle goes faster than a run
float Strength(Conditions const &Now);
// the snow a vehicle throws up, m: Ahead what lies on the track before it, Beside the depth lying around (snow_cover::depth()). a vehicle
// behind another one goes over the track it cleared, yet the air the train drags along still lifts the loose snow beside the track
// and what the ones before it threw up: half of what lies there
double Lifted(double const Ahead, double const Beside);
// what share of the velocity of the vehicle the particles born now get: the air it drags along carries the cloud after it.
// none up to 12 km/h, a sixth at 40 km/h, most of 0.6 from 80 km/h: the rest leaves the cloud trailing behind the source
float CarriedShare(double const Speed);
// what the spawn rate of a source is multiplied by: grows with the speed, four times the rate from 32 m/s
float RateScale(double const Speed);
// what the launch velocity of the particles is multiplied by: the faster the vehicle, the further the snow flies
float VelocityScale(double const Speed);

// the particles of a vehicle at a level of gfx.snow.wake: the detail of the cloud next to the camera
struct Detail {
	float rate{0.f}; // particles a second of a vehicle at the least speed which throws any, before RateScale()
	std::size_t places{0}; // room for the particles of a vehicle
	float fullUpTo{0.f}; // m from the camera up to which a vehicle throws all of them...
	float noneFrom{0.f}; // ...and from which none: the haze alone shows the cloud there
	std::size_t sources{0}; // of the particles, lent to the vehicles nearest the camera (SourcePool)
};
Detail DetailOf(int const Level);
// the places of particles the sources of a level take on the gpu at most, all of them together: they're simulated and looked
// through every frame, used or not
inline constexpr std::size_t MOST_PLACES{std::size_t{1} << 17};
// room for the particles of a source at a fidelity of the smoke (Global.SmokeFidelity, which multiplies the births): what a
// vehicle throws up in the life of a particle, as long as the sources together stay within MOST_PLACES
std::size_t PlacesOf(Detail const &Of, float const Fidelity);
// share of its particles a vehicle Distance m from the camera throws, 0..1
float DetailShare(Detail const &Of, double const Distance);

// m from the camera within which the vehicles stir the haze at most: past the map the renderers draw it from, so a train coming
// into it brings its cloud along
inline constexpr double HAZE_REACH{900.0};
// m from the camera within which the vehicles stir the haze: as far as the haze can be seen (Sight, m: the fog and the map of
// the renderer end it), and as far beyond as a camera going Speed m/s gets while a cloud stirred now hangs there.
// never more than HAZE_REACH; a standing camera in thick fog leaves the trains it can't see alone
double StirReach(double const Sight, double const Speed);

// a vehicle stirring the air over a place of its track in an update
struct Stir {
	glm::dvec3 place{0.0}; // on the track, at the heads of the rails
	glm::vec3 velocity{0.f}; // of the vehicle, m/s along the world axes
	float way{0.f}; // m it went in the update...
	float seconds{0.f}; // ...and how long the update was
	std::uint32_t pass{0}; // of Haze::BeginPass(): the places one vehicle stirs in one update have the same
	float strength{0.f}; // how much snow it throws up, 0..1 (Strength())
	float height{4.f}; // of the vehicle over the rails, m
	float width{3.f}; // of the vehicle, m
};

// a slice of the air over the track with the snow thrown up into it
struct Slice {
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
struct Cloud {
	glm::dvec3 centre{0.0}; // on the ground, where the wind and the air the train drags along took it
	float radius{0.f}; // across the track and along it, m: the haze fades out over it from the centre
	float top{0.f}; // m over the rails the haze reaches
	float density{0.f}; // extinction at the ground in its middle, 1/m; 0: nothing left of it
	bool thinned{false}; // wide enough to be left out for every other one of the slices beside it (odd serial)
};

// the wind at the ground, m/s in the axes of the world: level, (x, 0, z) on the plane; on a curved body the level wind turned into
// the world at the camera
using GroundWind = glm::vec3;

// the snow hanging in the air over the tracks: the slices the vehicles stirred, each over a place of a grid of the ground
class Haze {

public:
	// distance between the places of the grid, m: no slice is closer to another one
	static constexpr double SPACING{2.5};
	// the most slices kept: past it the vehicles stir none new until the old ones settled
	static constexpr std::size_t MOST{6000};
	// a vehicle is about to stir the air over the places under it in an update: the number its stirs go with, so a slice two of
	// them reach counts the way the vehicle went once
	std::uint32_t BeginPass() {
		return ++m_pass; }
	// the vehicle stirs the air over a place in this update: the slice there takes it, a new one is made where there's none
	void Stir(snow_wake::Stir const &Stirring);
	// the time goes on by Timedelta seconds: the slices nothing is left of go
	void Update(double const Timedelta, GroundWind const &Wind);
	// nothing hangs in the air any more: the vehicles were moved elsewhere (a snapshot put back)
	void Clear();
	std::vector<Slice> const &Slices() const {
		return m_slices; }
	// what a slice is like now
	Cloud State(Slice const &Of) const {
		return State(Of, m_time - Of.stirred, m_wind); }
	// what a slice left alone for Age seconds in the wind is like
	static Cloud State(Slice const &Of, double const Age, GroundWind const &Wind);
	double Time() const {
		return m_time; }
	// changes with every stir and every update which changed what the slices are like: what was drawn of an older one is out of date
	std::uint64_t Version() const {
		return m_version; }

private:
	static std::uint64_t cellOf(glm::dvec3 const &Place);
	std::vector<Slice> m_slices;
	std::unordered_map<std::uint64_t, std::size_t> m_cells; // the slice of a place of the grid
	double m_time{0.0};
	GroundWind m_wind{0.f};
	std::uint32_t m_serial{0};
	std::uint32_t m_pass{0};
	std::vector<std::size_t> m_stirred; // the slices stirred since the last update: still under a vehicle
	std::uint64_t m_version{0};
};

// a vehicle throwing up snow, as the sources of the particles see it in an update
struct Candidate {
	std::size_t vehicle{0}; // the caller's number for it, the same in every update and counted from 0
	double distance{0.0}; // from the camera, m
	// it throws snow up now: the time goes on for it on the tracks (TDynamicObject::bEnabled) and there's snow for it to lift at
	// its speed (Strength() over 0). one standing, or on a cleared track, holds no source
	bool throws{false};
};
// the sources of the particles of the cloud: a fixed number of them, made at once, each lent in turn to a vehicle within the
// reach of the particles, the nearest to the camera first. a source taken back from a vehicle throws no more and is lent again
// once the particles it threw are gone: the storage of the particles on the gpu is laid out once, and no particle goes over to
// another vehicle while it lives
class SourcePool {
public:
	// a source lent to no vehicle
	static constexpr std::size_t UNLENT{std::numeric_limits<std::size_t>::max()};
	// a vehicle keeps its source up to this share of the reach further: one going to and fro over its edge doesn't swap it
	static constexpr double KEEP{1.1};
	// a vehicle nearer the camera than the furthest one with a source by this much, m, takes the source over once it's free
	static constexpr double NEARER{25.0};
	// a source lent to a vehicle in an update, or taken back from it (vehicle UNLENT)
	struct Change {
		std::size_t source{0};
		std::size_t vehicle{UNLENT};
	};
	struct Rules {
		double reach{0.0}; // m from the camera within which a vehicle gets a source (Detail::noneFrom)
		double drain{0.0}; // s the particles of a source live after its last birth
	};
	explicit SourcePool(std::size_t const Size = 0);
	std::size_t Size() const {
		return m_sources.size(); }
	// the vehicle the source is lent to, UNLENT for none
	std::size_t VehicleOf(std::size_t const Source) const;
	// the sources lent and taken back in the update at Time, s, a clock which only goes forward
	std::vector<Change> const &Lend(std::span<Candidate const> const Candidates, double const Time, Rules const &By);
	// every source taken back at Time: the vehicles were moved elsewhere
	std::vector<Change> const &TakeBackAll(double const Time, double const Drain);
private:
	struct Lending {
		std::size_t vehicle{UNLENT};
		double freeAt{0.0}; // when the particles it threw are gone
	};
	void takeBack(std::size_t const Source, double const Free);
	void takeBackLeft(std::span<Candidate const> const Candidates, double const Time, Rules const &By);
	std::size_t freeSource(double const Time) const;
	std::size_t drainingCount(double const Time) const;
	std::size_t furthestLent(double const Beyond) const;
	std::vector<Lending> m_sources;
	// m from the camera of the vehicle of a number, as far as can be for one which throws no snow in the update or isn't there
	double distanceOf(std::size_t const Vehicle) const;
	std::vector<double> m_distances; // of the vehicles in the update, by their number
	std::vector<Candidate> m_waiting;
	std::vector<Change> m_changes;
};

} // namespace snow_wake
