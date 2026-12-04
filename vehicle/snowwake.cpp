/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "vehicle/snowwake.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <iterator>

namespace {

float smoothstep(float const Edge0, float const Edge1, float const Value)
{
	auto const t{std::clamp((Value - Edge0) / (Edge1 - Edge0), 0.f, 1.f)};
	return t * t * (3.f - 2.f * t);
}

// the haze of a slice of the air (snow_wake::Haze::State()). the figures are set by what trains in dry powder look like (films of
// trains passing stations at 160 to 200 km/h): a smooth haze, thin under the first vehicle and up to the roofs by the end of a long
// train, a cloud higher and wider than the train rolling up behind its last vehicle, thick for 3 to 6 seconds, gone in 10 to 15
//
// m of vehicles over which the cloud beside a train grows from the floor of the first one to the roofs: 63% of the way after it
float constexpr GROWTH_LENGTH{80.f};
// m over the rails the haze reaches under the first vehicle: about the floor of a car
float constexpr FLOOR_HEIGHT{1.2f};
// extinction of the haze at the ground beside a long train going fast through deep dry powder, 1/m: a car seen through 5 m of it
// keeps about half its contrast, and nothing is seen through 40 m of it along the track
float constexpr FULL_DENSITY{0.12f};
// seconds the air behind the last vehicle takes to roll the cloud up, and how much more snow it takes up doing so
float constexpr ROLL_TIME{1.f};
float constexpr ROLL_GAIN{2.2f};
// seconds over which the snow hanging in still air settles to 37%
float constexpr SETTLE_TIME{6.5f};
// the least extinction worth drawing, 1/m, and the longest a slice is kept, seconds
float constexpr LEAST_DENSITY{0.0015f};
double constexpr LONGEST{30.0};
// seconds after which a vehicle stirring a slice is a new passage: the cloud grows from the floor again
double constexpr NEW_PASSAGE{1.5};
// the radius the haze of a slice fades out over, in the widths the model works with
float constexpr RADIUS_SHARE{2.4f};
// from this width a slice is wide enough for every other one beside it to be left out of the drawing
float constexpr THIN_WIDTH{4.2f};

} // namespace

int snow_wake::ParseLevel(std::string_view const Value)
{
	if (std::array<std::string_view, 5> const off{"no", "false", "off", "none", "0"}; std::ranges::find(off, Value) != off.end())
	{
		return LEVEL_NONE;
	}
	if (std::array<std::string_view, 4> const most{"max", "high", "full", "2"}; std::ranges::find(most, Value) != most.end())
	{
		return LEVEL_MAX;
	}
	return LEVEL_MEDIUM;
}

snow_wake::Detail snow_wake::DetailOf(int const Level)
{
	// a particle lives up to about 3 seconds and a vehicle throws up to 4 times the rate (RateScale()): the places are the
	// most alive at once, with a margin. the sources: about the vehicles of two tracks within the reach, 20 m each; the ones
	// beyond them show the cloud with the haze alone. 32 * 700 and 48 * 1400 places, a small share of those of the gpu
	if (Level >= LEVEL_MAX)
	{
		return {90.f, 1400, 70.f, 200.f, 48};
	}
	if (Level == LEVEL_MEDIUM)
	{
		return {45.f, 700, 50.f, 110.f, 32};
	}
	return {};
}

std::size_t snow_wake::PlacesOf(Detail const &Of, float const Fidelity)
{
	if ((Of.sources == 0) || (Of.places == 0))
	{
		return 0;
	}
	auto const wanted{static_cast<std::size_t>(static_cast<float>(Of.places) * std::clamp(Fidelity, 0.25f, 4.f))};
	return std::min(wanted, MOST_PLACES / Of.sources);
}

double snow_wake::StirReach(double const Sight, double const Speed)
{
	// s a cloud stirred now is thick enough to be noticed: a tenth of what it was is left after 2.3 * SETTLE_TIME
	double constexpr seenFor{15.0};
	// m for the length of the vehicle whose middle the distance is taken to, and for the way of a frame
	double constexpr margin{50.0};
	if (false == (Sight >= 0.0) || false == (Speed >= 0.0))
	{
		// not a number: nothing is known of what can be seen
		return HAZE_REACH;
	}
	return std::min(Sight + Speed * seenFor + margin, HAZE_REACH);
}

float snow_wake::DetailShare(Detail const &Of, double const Distance)
{
	if (Of.noneFrom <= Of.fullUpTo)
	{
		return 0.f;
	}
	return 1.f - smoothstep(Of.fullUpTo, Of.noneFrom, static_cast<float>(Distance));
}

std::uint64_t snow_wake::Haze::cellOf(glm::dvec3 const &Place)
{
	// 26 bits of the place along x and along z, 12 of the height by 8 m (a track over another one keeps its own slices)
	auto const x{static_cast<std::uint64_t>(static_cast<std::int64_t>(std::floor(Place.x / SPACING))) & 0x3ffffffULL};
	auto const z{static_cast<std::uint64_t>(static_cast<std::int64_t>(std::floor(Place.z / SPACING))) & 0x3ffffffULL};
	auto const y{static_cast<std::uint64_t>(static_cast<std::int64_t>(std::floor(Place.y / 8.0))) & 0xfffULL};
	return (x << 38U) | (z << 12U) | y;
}

void snow_wake::Haze::Stir(snow_wake::Stir const &Stirring)
{
	if (Stirring.strength <= 0.f)
	{
		return;
	}
	auto const cell{cellOf(Stirring.place)};
	auto lookup{m_cells.find(cell)};
	if (lookup == m_cells.end())
	{
		if (m_slices.size() >= MOST)
		{
			return;
		}
		Slice fresh;
		fresh.place = Stirring.place;
		fresh.cell = cell;
		fresh.serial = m_serial++;
		fresh.stirred = m_time;
		fresh.height = Stirring.height;
		fresh.width = Stirring.width;
		m_slices.push_back(fresh);
		lookup = m_cells.try_emplace(cell, m_slices.size() - 1).first;
	}
	auto &air{m_slices[lookup->second]};
	if (m_time - air.stirred > NEW_PASSAGE)
	{
		// what is left of the passage before goes with it
		air.place = Stirring.place;
		air.passed = 0.f;
		air.strength = 0.f;
		air.height = Stirring.height;
		air.width = Stirring.width;
	}
	if (air.pass != Stirring.pass)
	{
		air.passed += Stirring.way;
		// a train slowing down throws up less: what it threw up before goes in a second or two
		air.strength *= std::exp(-std::max(Stirring.seconds, 0.f) / 1.5f);
	}
	air.pass = Stirring.pass;
	air.strength = std::max(air.strength, Stirring.strength);
	air.velocity = Stirring.velocity;
	air.height = std::max(air.height, Stirring.height);
	air.width = std::max(air.width, Stirring.width);
	air.stirred = m_time;
	m_stirred.push_back(lookup->second);
	++m_version;
}

void snow_wake::Haze::Clear()
{
	if (m_slices.empty())
	{
		return;
	}
	m_slices.clear();
	m_cells.clear();
	m_stirred.clear();
	// what was drawn of it is out of date: the map is cleared where it was
	++m_version;
}

void snow_wake::Haze::Update(double const Timedelta, GroundWind const &Wind)
{
	m_time += std::max(Timedelta, 0.0);
	m_wind = Wind;
	// the ones stirred since the last update are under a vehicle still
	for (auto const index : m_stirred)
	{
		if (index < m_slices.size())
		{
			m_slices[index].stirred = m_time;
		}
	}
	m_stirred.clear();
	// the ones nothing is left of go, the last one into the place of each
	std::size_t index{0};
	while (index < m_slices.size())
	{
		auto const &air{m_slices[index]};
		if ((m_time - air.stirred <= 0.0) || (State(air).density > 0.f))
		{
			++index;
			continue;
		}
		m_cells.erase(air.cell);
		if (index + 1 < m_slices.size())
		{
			m_slices[index] = m_slices.back();
			m_cells[m_slices[index].cell] = index;
		}
		m_slices.pop_back();
	}
	if (false == m_slices.empty())
	{
		++m_version;
	}
}

snow_wake::Cloud snow_wake::Haze::State(Slice const &Of, double const Age, GroundWind const &Wind)
{
	Cloud result;
	if ((Of.strength <= 0.f) || (Age > LONGEST))
	{
		return result;
	}
	auto const age{static_cast<float>(std::max(Age, 0.0))};
	auto const height{std::clamp(Of.height, 2.5f, 5.5f)};
	auto const width{std::clamp(Of.width, 2.f, 3.5f)};
	// beside the train: from the floor of the first vehicle up to the roofs, wider and thicker along it
	auto const grown{1.f - std::exp(-Of.passed / GROWTH_LENGTH)};
	auto const top{std::lerp(FLOOR_HEIGHT, 0.95f * height, grown)};
	auto const spread{0.3f * width + 1.f + 0.55f * grown};
	auto const density{Of.strength * FULL_DENSITY * (0.35f + 0.65f * grown)};
	// behind it: the air closing in after the last vehicle rolls the cloud up, higher and wider than the train, and takes more snow
	// up with it; then the cloud widens, drifts with the wind, thins and settles
	auto const rolled{1.f - std::exp(-age / ROLL_TIME)};
	auto const wind{glm::length(Wind)};
	auto const toplater{top + (std::max(top, height * (0.8f + 0.55f * grown)) - top) * rolled + 0.12f * age};
	auto const spreadlater{spread * (1.f + 0.35f * rolled) + (0.15f + 0.05f * wind) * age};
	auto const settled{std::exp(-age * (1.f + 0.06f * wind) / SETTLE_TIME)};
	// the same snow in a wider and higher cloud is thinner
	result.density = density * (1.f + ROLL_GAIN * rolled) * (spread * top) / (spreadlater * toplater) * settled;
	if (result.density < LEAST_DENSITY)
	{
		result.density = 0.f;
		return result;
	}
	// the air the train drags along takes the cloud some way after it, the wind takes it all the time
	auto const speed{glm::length(Of.velocity)};
	auto const dragged{0.3f * smoothstep(5.f, 25.f, speed) * (1.f - std::exp(-0.9f * age)) / 0.9f};
	result.centre = Of.place + glm::dvec3{Of.velocity * dragged} + glm::dvec3{Wind.x, 0.f, Wind.y} * static_cast<double>(0.9f * age);
	result.radius = RADIUS_SHARE * spreadlater;
	result.top = toplater;
	result.thinned = spreadlater > THIN_WIDTH;
	return result;
}

float snow_wake::Strength(Conditions const &Now)
{
	auto const speed{static_cast<float>(std::abs(Now.speed))};
	auto const snow{static_cast<float>(Now.snow)};
	// a few centimetres of snow make a little dust, a deep layer the full cloud
	auto const depth{smoothstep(0.01f, 0.10f, snow)};
	// the powder flies, the packed snow less, the wet snow hardly at all
	auto const powder{(0.35f + 0.65f * std::clamp(Now.loose, 0.f, 1.f)) * (1.f - 0.85f * std::clamp(Now.wetness, 0.f, 1.f))};
	// hardly any up to 10 km/h, building up from 25 km/h, full from 35 km/h
	return depth * powder * smoothstep(2.5f, 10.f, speed);
}

double snow_wake::Lifted(double const Ahead, double const Beside)
{
	constexpr double beside_share{0.5};
	return std::max(std::max(Ahead, 0.0), beside_share * std::max(Beside, 0.0));
}

float snow_wake::CarriedShare(double const Speed)
{
	return 0.6f * smoothstep(3.5f, 22.f, static_cast<float>(std::abs(Speed)));
}

float snow_wake::RateScale(double const Speed)
{
	return std::clamp(static_cast<float>(std::abs(Speed)) / 8.f, 0.5f, 4.f);
}

float snow_wake::VelocityScale(double const Speed)
{
	return 0.6f + 0.1f * std::min(static_cast<float>(std::abs(Speed)), 40.f);
}

snow_wake::SourcePool::SourcePool(std::size_t const Size) : m_sources(Size) {}

std::size_t snow_wake::SourcePool::VehicleOf(std::size_t const Source) const
{
	return (Source < m_sources.size() ? m_sources[Source].vehicle : UNLENT);
}

std::vector<snow_wake::SourcePool::Change> const &snow_wake::SourcePool::Lend(std::span<Candidate const> const Candidates, double const Time, Rules const &By)
{
	m_changes.clear();
	takeBackLeft(Candidates, Time, By);

	// the vehicles within the reach without a source, the nearest first
	m_waiting.clear();
	for (auto const &candidate : Candidates)
	{
		if (candidate.throws && (candidate.distance < By.reach))
		{
			m_waiting.emplace_back(candidate);
		}
	}
	for (auto const &source : m_sources)
	{
		std::erase_if(m_waiting, [&source](Candidate const &Waiting) { return Waiting.vehicle == source.vehicle; });
	}
	std::ranges::sort(m_waiting, {}, &Candidate::distance);

	// a source taken back and not free yet is kept for the nearest of those waiting, one each
	auto draining{drainingCount(Time)};
	for (auto const &waiting : m_waiting)
	{
		if (auto const source{freeSource(Time)}; source != UNLENT)
		{
			m_sources[source].vehicle = waiting.vehicle;
			m_changes.emplace_back(source, waiting.vehicle);
		}
		else if (draining > 0)
		{
			--draining;
		}
		else if (auto const furthest{furthestLent(waiting.distance + NEARER)}; furthest != UNLENT)
		{
			// the vehicle gets it once its particles are gone
			takeBack(furthest, Time + By.drain);
		}
	}
	return m_changes;
}

std::vector<snow_wake::SourcePool::Change> const &snow_wake::SourcePool::TakeBackAll(double const Time, double const Drain)
{
	m_changes.clear();
	for (std::size_t source = 0; source < m_sources.size(); ++source)
	{
		if (m_sources[source].vehicle != UNLENT)
		{
			takeBack(source, Time + Drain);
		}
	}
	return m_changes;
}

void snow_wake::SourcePool::takeBack(std::size_t const Source, double const Free)
{
	m_sources[Source].vehicle = UNLENT;
	m_sources[Source].freeAt = Free;
	m_changes.emplace_back(Source, UNLENT);
}

// the sources of the vehicles which went beyond the reach, left the tracks or are no more among the candidates are taken back
void snow_wake::SourcePool::takeBackLeft(std::span<Candidate const> const Candidates, double const Time, Rules const &By)
{
	std::ranges::fill(m_distances, std::numeric_limits<double>::infinity());
	for (auto const &candidate : Candidates)
	{
		if (false == candidate.throws)
		{
			continue;
		}
		if (candidate.vehicle >= m_distances.size())
		{
			m_distances.resize(candidate.vehicle + 1, std::numeric_limits<double>::infinity());
		}
		m_distances[candidate.vehicle] = std::min(m_distances[candidate.vehicle], candidate.distance);
	}
	for (std::size_t source = 0; source < m_sources.size(); ++source)
	{
		auto const vehicle{m_sources[source].vehicle};
		if (vehicle == UNLENT)
		{
			continue;
		}
		if (distanceOf(vehicle) >= By.reach * KEEP)
		{
			takeBack(source, Time + By.drain);
		}
	}
}

double snow_wake::SourcePool::distanceOf(std::size_t const Vehicle) const
{
	return (Vehicle < m_distances.size() ? m_distances[Vehicle] : std::numeric_limits<double>::infinity());
}

std::size_t snow_wake::SourcePool::freeSource(double const Time) const
{
	auto const found{std::ranges::find_if(m_sources, [Time](Lending const &Of) { return (Of.vehicle == UNLENT) && (Of.freeAt <= Time); })};
	return (found != m_sources.end() ? static_cast<std::size_t>(std::distance(m_sources.begin(), found)) : UNLENT);
}

std::size_t snow_wake::SourcePool::drainingCount(double const Time) const
{
	return static_cast<std::size_t>(std::ranges::count_if(m_sources, [Time](Lending const &Of) { return (Of.vehicle == UNLENT) && (Of.freeAt > Time); }));
}

// the source lent to the vehicle furthest from the camera, if it's further than Beyond m; UNLENT otherwise
std::size_t snow_wake::SourcePool::furthestLent(double const Beyond) const
{
	auto result{UNLENT};
	auto furthest{Beyond};
	for (std::size_t source = 0; source < m_sources.size(); ++source)
	{
		auto const vehicle{m_sources[source].vehicle};
		if (vehicle == UNLENT)
		{
			continue;
		}
		// one which throws no more was taken back in takeBackLeft(), so the distances left are real ones
		if (auto const distance{distanceOf(vehicle)}; std::isfinite(distance) && (distance > furthest))
		{
			furthest = distance;
			result = source;
		}
	}
	return result;
}
