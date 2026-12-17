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
#include "utilities/Globals.h"
#include "utilities/utilities.h"
#include "utilities/Timer.h"
#include "utilities/Logs.h"
#include "model/AnimModel.h"
#include "model/MdlMngr.h"
#include "scene/scene.h"
#include "simulation/simulation.h"
#include "simulation/simulationenvironment.h"
#include "rendering/renderer.h"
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
// the sun this far below the horizon is the night, degrees; a rain heavier than this (the overcast past 1) keeps them in
constexpr double Night{-4.0};
constexpr double Heavyrain{1.5};

glm::dvec3 turnedBy(glm::dvec3 const &Vector, double const Angle)
{
	auto const angle{Angle * std::numbers::pi / 180.0};
	return {Vector.x * std::cos(angle) - Vector.z * std::sin(angle), 0.0, Vector.x * std::sin(angle) + Vector.z * std::cos(angle)};
}

// the left of a level heading
glm::dvec3 leftSide(glm::dvec3 const &Heading)
{
	return {Heading.z, 0.0, -Heading.x};
}

// the ravens fly: in the daytime, not in a heavy rain
bool ravenWeather()
{
	if (simulation::Environment.sun().getAngle() < Night)
	{
		return false;
	}
	return (Global.Weather != "rain:") || (Global.Overcast <= Heavyrain);
}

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
	auto const *mover{Vehicle.physics};
	auto forward{mover->V() > 0.1};
	if (std::abs(mover->V()) <= 0.1)
	{
		forward = (mover->CabOccupied() >= 0);
	}
	auto const &axle{forward ? Vehicle.Axle0 : Vehicle.Axle1};
	auto const direction{forward ? axle.GetDirection() : -axle.GetDirection()};
	// nearer where the paths end before (a crossing of roads), down to Ahead0
	for (auto distance{Distance}; distance >= Ahead0; distance *= 0.7)
	{
		if (animals::PathAhead(axle.GetTrack(), axle.GetTranslation(), direction, distance, Place))
		{
			return true;
		}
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

simulation::RavenFlocks simulation::Ravens;

void simulation::RavenFlocks::Clear()
{
	for (auto const &group : m_flocks)
	{
		for (auto const &member : group.ravens)
		{
			Give(member.model);
		}
	}
	m_flocks.clear();
}

TAnimModel *simulation::RavenFlocks::Take()
{
	if (m_pool.empty())
	{
		return nullptr;
	}
	auto *model{m_pool.back()};
	m_pool.pop_back();
	return model;
}

void simulation::RavenFlocks::Give(TAnimModel *Model)
{
	if ((Model != nullptr) && (simulation::Region != nullptr))
	{
		// out of the scenery, kept for the next flock
		simulation::Region->erase(Model);
		m_pool.emplace_back(Model);
	}
}

void simulation::RavenFlocks::Update(double const Deltatime)
{
	if (m_region != simulation::Region)
	{
		// another scenery: the flocks and the models went with the one they were put in, the models are made anew
		m_flocks.clear();
		m_pool.clear();
		m_region = simulation::Region;
		m_preloaded = false;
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
	auto const train{world_geometry::plan_point(vehicle->GetPosition())};
	if ((now >= m_nextSpawn) && (m_flocks.size() < m_wanted) && ravenWeather() && (glm::length(camera - train) < Cameranear))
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
			WriteLog("Ravens not put: the end of the track or a crossing of roads ahead");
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
			Give(member.model);
		}
		return true;
	});
}

void simulation::RavenFlocks::Preload()
{
	m_preloaded = true;
	m_wanted = wantedFlocks();
	m_nextSpawn = Timer::GetTime() + LocalRandom(First0, First1);
	auto const name{std::string{Flight.model}};
	// without the model there are no ravens, quietly
	m_found = (TModelsManager::GetModel(name + ".t3d", false, false) != nullptr);
	if (false == m_found)
	{
		WriteLog(std::format("Ravens: no model of a raven ({}), no ravens", name));
		return;
	}
	if (GfxRenderer != nullptr)
	{
		// the material of the model and its textures made now, kept when far away
		if (auto const material{GfxRenderer->Fetch_Material(name, true)}; material != null_handle)
		{
			for (auto const texture : GfxRenderer->Material(material)->GetAllTextures())
			{
				if (texture != null_handle)
				{
					GfxRenderer->Texture(texture).create(true);
				}
			}
		}
	}
	// the models of the ravens made now, out of the scenery till a flock takes them
	auto const now{Timer::GetTime()};
	glm::dvec3 const place{Global.pCamera.Pos};
	// as many as the flocks have at most
	auto const poolsize{static_cast<std::size_t>(std::max(1.f, Global.ravens_maxflocks) * std::max(Ravens0, static_cast<double>(Global.ravens_flocksize)))};
	while (m_pool.size() < poolsize)
	{
		auto *model{animals::MakeModel(Flight, place, animals::VatTurn(glm::dvec3{1.0, 0.0, 0.0}, Flight, Gliding, 0.0, now), 0.f, true)};
		if (model == nullptr)
		{
			break;
		}
		simulation::Region->erase(model);
		m_pool.emplace_back(model);
	}
	WriteLog(std::format("Ravens: the model and the textures of a raven read, {} ravens made", m_pool.size()));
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
		group.heading = glm::normalize(leftSide(Crossing.forward) * (side * std::cos(slant)) + Crossing.forward * std::sin(slant));
		group.leader = Crossing.position - group.heading * Aside;
		group.nextTurn = Now + Aside / Speed;
	}
	else
	{
		// along the track towards the train, a little to one side, straight till out of sight
		group.heading = -Crossing.forward;
		group.leader = Crossing.position + leftSide(group.heading) * (side * LocalRandom(Alongside0, Alongside1));
		group.nextTurn = Now + Oldest;
	}
	group.leader.y = Crossing.position.y + LocalRandom(Height0, Height1);
	group.speed = Speed;
	group.born = Now;
	auto const count{static_cast<int>(LocalRandom(Ravens0, std::max(Ravens0, static_cast<double>(Global.ravens_flocksize)) + 0.99))};
	for (int index = 0; index < count; ++index)
	{
		Raven member;
		member.model = Take();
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
	WriteLog(std::format("Ravens put at {:.0f} {:.0f} {:.0f}, {} of them{}", group.leader.x, group.leader.y, group.leader.z, group.ravens.size(), Aside > 0.0 ? "" : ", along the track"));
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
	glm::dvec3 const apart{Group.leader.x - Camera.x, 0.0, Group.leader.z - Camera.z};
	if ((Now - Group.born > Oldest) || ((glm::length(apart) > Gone) && (glm::dot(apart, Group.heading) > 0.0)))
	{
		return true;
	}
	if (Now >= Group.nextTurn)
	{
		Group.turnRate = LocalRandom(-Turnrate, Turnrate);
		Group.nextTurn = Now + LocalRandom(Turnevery0, Turnevery1);
	}
	Group.heading = glm::normalize(turnedBy(Group.heading, Group.turnRate * Deltatime));
	Group.leader += Group.heading * (Group.speed * Deltatime);
	Group.roll = std::lerp(Group.roll, -Group.turnRate * Rollrate, std::min(1.0, Deltatime));
	auto const left{leftSide(Group.heading)};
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
