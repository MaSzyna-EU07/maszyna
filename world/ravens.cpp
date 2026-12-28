/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/ravens.h"
#include <algorithm>
#include <cmath>
#include <format>
#include <numbers>
#include <string>
#include "world/animals.h"
#include "utilities/globalgraphics.h"
#include "utilities/utilities.h"
#include "utilities/Timer.h"
#include "utilities/Logs.h"
#include "model/AnimModel.h"
#include "scene/scene.h"
#include "simulation/simulation.h"
#include "vehicle/DynObj.h"
#include "vehicle/Train.h"
#include "physics/vehicle.h"
#include "world/worldgeometry.h"

namespace
{

// the wings of a raven (made by kruk2.py): two clips of 40 frames at 60 a second, 0.67 s each. 0 the beats (two in a clip, the
// wings up at its start), 1 the glide. at frame Glidepose of a beat the wings are where the glide holds them, so the beats and the
// glide follow one another there
constexpr animals::Clip Flight{"animals/kruk_lot", 60.0, 40.0, 2};
constexpr int Beating{0};
constexpr int Gliding{1};
constexpr double Beatframes{20.0};
constexpr double Glidepose{4.16};
// beating for Beat0-Beat1 seconds, gliding for Glide0-Glide1 (ravens mostly row with their wings, a short glide between)
constexpr double Beat0{6.0};
constexpr double Beat1{12.0};
constexpr double Glide0{1.5};
constexpr double Glide1{3.5};
// the share of the ravens of a new flock beating at first
constexpr double Beatingshare{0.8};
// a flock: crosses the track ahead of the train (along it, through the curves and the switches as set): mostly slantwise, going
// away from the train at Slant0-Slant1 degrees off square to the track (Squarechance of the flocks within Askew degrees of
// square instead), from Start0-Start1 metres aside, when the front of the train is still Ahead0-Ahead1 metres from there (the
// place no farther than Farthest metres ahead); Height0-Height1 metres over the track there; flies Speed0-Speed1 metres a
// second, straight till over the track, then turning by up to Turnrate degrees a second, another turn every
// Turnevery0-Turnevery1 seconds; out of sight past Gone metres from the camera (or after Oldest seconds). not before the camera
// is within Cameranear metres of the train; with no track that far ahead the next try after Retry seconds
constexpr double Ahead0{150.0};
constexpr double Ahead1{300.0};
constexpr double Farthest{1500.0};
constexpr double Askew{20.0};
constexpr double Squarechance{0.25};
constexpr double Slant0{35.0};
constexpr double Slant1{60.0};
constexpr double Start0{150.0};
constexpr double Start1{250.0};
constexpr double Retry{5.0};
// now and then (Alongchance of the flocks) a flock flies along the track instead, towards the train, from Along0-Along1 metres
// ahead of it, Alongside0-Alongside1 metres to the right or the left of the track
constexpr double Alongchance{0.15};
constexpr double Along0{350.0};
constexpr double Along1{550.0};
constexpr double Alongside0{2.0};
constexpr double Alongside1{12.0};
constexpr double Height0{15.0};
constexpr double Height1{30.0};
constexpr double Speed0{11.0};
constexpr double Speed1{14.0};
constexpr double Turnrate{2.0};
constexpr double Turnevery0{4.0};
constexpr double Turnevery1{10.0};
constexpr double Gone{600.0};
constexpr double Oldest{240.0};
constexpr double Cameranear{500.0};
// banking: degrees for a degree a second of the turn
constexpr double Rollrate{1.2};
// ravens in a flock (Ravens0 up to Global.ravens_flocksize), and their places in it: across, up and down, behind the leader,
// metres; weaving Wobble metres about it
constexpr double Ravens0{5.0};
constexpr double Spread{15.0};
constexpr double Spreadup{4.0};
constexpr double Behind{30.0};
constexpr double Wobble{1.5};
// flocks in the sky at once: 1 up to Global.ravens_maxflocks; the next one after Next0 (or less) up to Global.ravens_interval
// seconds, the first one First0-First1 seconds after the start
constexpr double Flocks0{1.0};
constexpr double Next0{8.0};
constexpr double First0{3.0};
constexpr double First1{10.0};
// a place ahead no farther than Ahead0 metres is looked for this many times, nearer by Nearer each time
constexpr int Tries{7};
constexpr double Nearer{0.7};

// the frame of the clip played now
double frameAt(double const Frame, double const Time, double const Now)
{
	auto const frame{std::fmod(Frame + (Now - Time) * Flight.fps, Flight.frames)};
	return frame < 0.0 ? frame + Flight.frames : frame;
}

// the place on the track Distance metres ahead of the front of the train the way it goes (the occupied cab when it stands), or
// nearer where the track ends before
bool aheadOfTrain(TDynamicObject const &Vehicle, double const Distance, animals::Place &Place)
{
	auto const front{animals::FrontOf(Vehicle)};
	// nearer where the paths end before (a crossing of roads), down to Ahead0
	auto distance{Distance};
	for (int attempt = 0; attempt < Tries; ++attempt)
	{
		if (false == (distance >= Ahead0))
		{
			break;
		}
		if (animals::PathAhead(front.track, front.offset, front.direction, distance, Place))
		{
			return true;
		}
		distance *= Nearer;
	}
	return false;
}

// flocks in the sky at once, at most, and the next one this many seconds later
std::size_t wantedFlocks()
{
	return static_cast<std::size_t>(LocalRandom(Flocks0, std::max(1.0, static_cast<double>(Global.ravens_maxflocks)) + 0.99));
}

double nextFlock()
{
	auto const longest{static_cast<double>(Global.ravens_interval)};
	return LocalRandom(std::min(Next0, longest), longest);
}

// the wings of a beat are where the glide holds them
bool glidePose(double const Frame)
{
	return std::abs(std::fmod(Frame, Beatframes) - Glidepose) < 1.0;
}

} // namespace

simulation::RavenFlocks &simulation::Ravens()
{
	static simulation::RavenFlocks instance;
	return instance;
}

void simulation::RavenFlocks::Clear()
{
	for (auto const &group : m_flocks)
	{
		for (auto const &member : group.ravens)
		{
			m_pool.Give(member.model);
		}
	}
	m_flocks.clear();
}

void simulation::RavenFlocks::Update(double const Deltatime)
{
	if (m_region != simulation::Region)
	{
		// another scenery: the flocks and the models went with the one they were put in, the models are made anew
		m_flocks.clear();
		m_pool.Forget();
		m_region = simulation::Region;
		m_preloaded = false;
		m_toldPut = false;
		m_toldNotPut = false;
	}
	auto const *vehicle{simulation::Train != nullptr ? simulation::Train->Dynamic() : nullptr};
	if ((false == Global.ravens) || (vehicle == nullptr) || (simulation::Region == nullptr))
	{
		Clear();
		return;
	}
	if (false == m_preloaded)
	{
		Preload();
	}
	if (false == m_found)
	{
		return;
	}
	auto const now{Timer::GetTime()};
	auto const camera{world_geometry::plan_point(glm::dvec3{Global.pCamera.Pos})};
	if (auto const train{world_geometry::plan_point(vehicle->GetPosition())}; (now >= m_nextSpawn) && (m_flocks.size() < m_wanted) && animals::FlyingWeather() && (glm::length(camera - train) < Cameranear))
	{
		// over the track when the front of the train is still Ahead0-Ahead1 metres from there; or now and then along it
		auto const speed{LocalRandom(Speed0, Speed1)};
		auto const aside{LocalRandom(Start0, Start1)};
		auto const along{LocalRandom(0.0, 1.0) < Alongchance};
		// off square to the track, degrees: towards the way the train goes, so that the flock goes away from it
		auto const slant{(LocalRandom(0.0, 1.0) < Squarechance) ? LocalRandom(-Askew, Askew) : LocalRandom(Slant0, Slant1)};
		auto const away{std::sin(slant * std::numbers::pi / 180.0)};
		// the train comes at the place over the track at its speed less the part of the flock's going along the track; the flock
		// starts aside * away metres nearer the train than that place
		auto const closing{std::max(1.0, std::abs(vehicle->physics->V()) - speed * away)};
		auto distance{std::min(LocalRandom(Ahead0, Ahead1) + closing * aside / speed + std::max(0.0, aside * away), Farthest)};
		if (along)
		{
			distance = LocalRandom(Along0, Along1);
		}
		if (animals::Place crossing; aheadOfTrain(*vehicle, distance, crossing))
		{
			Spawn(crossing, speed, along ? 0.0 : aside, slant, now);
			m_wanted = wantedFlocks();
			m_nextSpawn = now + nextFlock();
		}
		else
		{
			if (false == m_toldNotPut)
			{
				// once in a scenery: it's tried again every Retry seconds
				WriteLog("Ravens not put: the end of the track or a crossing of roads ahead");
				m_toldNotPut = true;
			}
			m_nextSpawn = now + Retry;
		}
	}
	std::erase_if(m_flocks, [this, &camera, Deltatime, now](Flock &Group) {
		if (false == Tend(Group, camera, Deltatime, now))
		{
			return false;
		}
		for (auto const &member : Group.ravens)
		{
			m_pool.Give(member.model);
		}
		return true;
	});
}

void simulation::RavenFlocks::Preload()
{
	m_preloaded = true;
	m_wanted = wantedFlocks();
	m_nextSpawn = Timer::GetTime() + LocalRandom(First0, First1);
	// without the model there are no ravens, quietly; as many models as the flocks have at most
	auto const poolsize{static_cast<std::size_t>(std::max(1.f, Global.ravens_maxflocks) * std::max(Ravens0, static_cast<double>(Global.ravens_flocksize)))};
	m_found = m_pool.Fill(Flight, Gliding, poolsize);
	if (false == m_found)
	{
		WriteLog(std::format("Ravens: no model of a raven ({}), no ravens", Flight.model));
		return;
	}
	WriteLog(std::format("Ravens: the model and the textures of a raven read, {} ravens made", m_pool.Size()));
}

void simulation::RavenFlocks::Spawn(animals::Place const &Crossing, double const Speed, double const Aside, double const Slant, double const Now)
{
	Flock group;
	auto const side{(LocalRandom(0.0, 1.0) < 0.5) ? -1.0 : 1.0};
	if (Aside > 0.0)
	{
		// across the track, from one side or the other, slantwise away from the train (Slant degrees off square towards the way
		// it goes), straight till over it
		auto const slant{Slant * std::numbers::pi / 180.0};
		group.heading = glm::normalize(animals::LeftOf(Crossing.forward) * (side * std::cos(slant)) + Crossing.forward * std::sin(slant));
		group.leader = Crossing.position - group.heading * Aside;
		group.nextTurn = Now + Aside / Speed;
	}
	else
	{
		// along the track towards the train, a little to one side, straight till out of sight
		group.heading = -Crossing.forward;
		group.leader = Crossing.position + animals::LeftOf(group.heading) * (side * LocalRandom(Alongside0, Alongside1));
		group.nextTurn = Now + Oldest;
	}
	group.leader.y = Crossing.position.y + LocalRandom(Height0, Height1);
	group.speed = Speed;
	group.born = Now;
	auto const count{static_cast<int>(LocalRandom(Ravens0, std::max(Ravens0, static_cast<double>(Global.ravens_flocksize)) + 0.99))};
	for (int index = 0; index < count; ++index)
	{
		Raven member;
		member.model = m_pool.Take();
		if (member.model == nullptr)
		{
			// all the ravens made are flying
			break;
		}
		member.offset = (index == 0) ? glm::dvec3{0.0} : glm::dvec3{LocalRandom(-Spread, Spread), LocalRandom(-Spreadup, Spreadup), LocalRandom(3.0, Behind)};
		member.wobbleRate = LocalRandom(0.05, 0.15);
		member.wobblePhase = LocalRandom(0.0, 2.0 * std::numbers::pi);
		member.clip = (LocalRandom(0.0, 1.0) < Beatingshare) ? Beating : Gliding;
		member.frame = LocalRandom(0.0, Flight.frames);
		member.time = Now;
		member.until = Now + LocalRandom(0.0, (member.clip == Beating) ? Beat1 : Glide1);
		group.ravens.emplace_back(member);
	}
	if (false == m_toldPut)
	{
		// the first flock of a scenery only
		WriteLog(std::format("Ravens put at {:.0f} {:.0f} {:.0f}, {} of them{}", group.leader.x, group.leader.y, group.leader.z, group.ravens.size(), Aside > 0.0 ? "" : ", along the track"));
		m_toldPut = true;
	}
	m_flocks.emplace_back(std::move(group));
}

void simulation::RavenFlocks::Pace(Raven &Member, double const Now)
{
	if (Now < Member.until)
	{
		return;
	}
	if (Member.clip == Gliding)
	{
		Member.clip = Beating;
		Member.frame = Glidepose;
		Member.time = Now;
		Member.until = Now + LocalRandom(Beat0, Beat1);
		return;
	}
	// the glide from a beat with the wings where the glide holds them
	if (glidePose(frameAt(Member.frame, Member.time, Now)))
	{
		Member.clip = Gliding;
		Member.frame = 0.0;
		Member.time = Now;
		Member.until = Now + LocalRandom(Glide0, Glide1);
	}
}

bool simulation::RavenFlocks::Tend(Flock &Group, glm::dvec3 const &Camera, double const Deltatime, double const Now) const
{
	if (glm::dvec3 const apart{Group.leader.x - Camera.x, 0.0, Group.leader.z - Camera.z}; (Now - Group.born > Oldest) || ((glm::length(apart) > Gone) && (glm::dot(apart, Group.heading) > 0.0)))
	{
		return true;
	}
	if (Now >= Group.nextTurn)
	{
		Group.turnRate = LocalRandom(-Turnrate, Turnrate);
		Group.nextTurn = Now + LocalRandom(Turnevery0, Turnevery1);
	}
	Group.heading = glm::normalize(animals::Turned(Group.heading, Group.turnRate * Deltatime));
	Group.leader += Group.heading * (Group.speed * Deltatime);
	Group.roll = std::lerp(Group.roll, -Group.turnRate * Rollrate, std::min(1.0, Deltatime));
	auto const left{animals::LeftOf(Group.heading)};
	auto const age{Now - Group.born};
	for (auto &member : Group.ravens)
	{
		Pace(member, Now);
		auto const weave{std::sin(member.wobbleRate * 2.0 * std::numbers::pi * age + member.wobblePhase) * Wobble};
		auto const position{Group.leader + left * (member.offset.x + weave) + glm::dvec3{0.0, member.offset.y + weave * 0.5, 0.0} - Group.heading * member.offset.z};
		auto *model{member.model};
		simulation::Region->erase(model);
		model->location(world_geometry::plan_world_point(position));
		model->Angles(glm::vec3{0.f, animals::VatTurn(Group.heading, Flight, member.clip, member.frame, member.time), static_cast<float>(Group.roll)});
		simulation::Region->insert(model);
	}
	return false;
}
