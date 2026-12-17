/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "world/sparrows.h"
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
#include "world/Track.h"
#include "world/worldgeometry.h"
#include "world/Traction.h"

namespace
{

// the wings of a sparrow (made by wrobel_vat.py): two clips of 33 frames at 60 a second, 0.55 s each. 0 the bounding flight (5
// beats and the wings folded, the bird rising and falling in it), 1 the beats without a break. both start with the wings up
constexpr animals::Clip Flight{"animals/wrobel_lot", 60.0, 33.0, 2};
constexpr int Bounding{0};
constexpr int Beating{1};
// the leader of a flock: its speed, how soon it turns after it crossed the track, how fast it turns
constexpr double Leaderspeed{6.5};
constexpr double Turnevery0{1.2};
constexpr double Turnevery1{2.4};
constexpr double Turnrate{260.0};
// the height it flies at over the ground, metres: across the track, up from the wires (over the rails)
constexpr double Altitude0{2.0};
constexpr double Altitude1{5.5};
constexpr double Wirealtitude0{7.0};
constexpr double Wirealtitude1{11.0};
// the take-off: up to the height steeply, the leader turning every Takeoffturn0-Takeoffturn1 seconds by up to Takeoffangle
constexpr double Takeoffclimb{4.0};
constexpr double Takeoffturn0{0.35};
constexpr double Takeoffturn1{0.7};
constexpr double Takeoffangle{70.0};
// the birds: follow the leader up to Delay late, keep Spacing apart, the speeds and the sharpest turn they fly
constexpr double Delay{0.35};
constexpr double Spacing{0.7};
constexpr double Speedmin{3.0};
constexpr double Speedmax{9.0};
constexpr double Accelerationmax{45.0};
// the place in a flock: this far from the leader across and along, this far up and down, metres
constexpr double Spread{3.0};
constexpr double Spreadup{0.8};
// each bird darts about on its own: a pull of Jitter m/s^2 (Takeoffjitter in the take-off) in a way of its own, every
// Jitterevery0-Jitterevery1 seconds another; and weaves Wobble metres about its place
constexpr double Jitter{14.0};
constexpr double Takeoffjitter{26.0};
constexpr double Jitterevery0{0.15};
constexpr double Jitterevery1{0.35};
constexpr double Wobble{1.4};
// the take-off this long, the beats without a break in it, and in a turn sharper than this (m/s^2)
constexpr double Takeofftime{2.0};
constexpr double Sharpturn{15.0};
// banking: this many degrees for a m/s^2 of the turn, at most Maxroll
constexpr double Rollrate{1.6};
constexpr double Maxroll{50.0};
// and gets there by 1 - e^(-Rollsmooth t) in t seconds (a fifth a frame at 60 fps)
constexpr double Rollsmooth{13.4};
// a flock keeps this far from the track to its own side, metres; past Goneaside, away from it for good, it goes
constexpr double Keepaway{12.0};
constexpr double Goneaside{80.0};
// away it flies within Awayangle degrees of the way from the track, turning every Awayturn0-Awayturn1 seconds
constexpr double Awayangle{35.0};
constexpr double Awayturn0{0.8};
constexpr double Awayturn1{1.5};
// the wires a flock sits on: this far ahead of the train (by its speed, Wiretime seconds of it), metres; the contact wire of the
// catenary over the track or the one beside, this far from its axis and this high over its rails
constexpr double Wiretime{2.5};
constexpr double Wirenear{40.0};
constexpr double Wirefar{150.0};
constexpr double Wirestep{15.0};
constexpr double Wireaside{7.5};
constexpr double Wirelow{4.0};
constexpr double Wirehigh{9.0};
// the birds on the wires: so many, along this much of it either way, metres
constexpr double Wirebirds0{15.0};
constexpr double Wirebirds1{30.99};
constexpr double Wirespread{6.0};
// a crossing flock starts this far from the axis of the track, metres, and crosses it about Crossmargin seconds ahead of the train
constexpr double Crossaside{35.0};
constexpr double Crossmargin{1.0};
constexpr double Retrydistance{200.0};
// a flock goes when the train is past it (came this close and is this much farther now), when it flew this far, or this old
constexpr double Passedclose{200.0};
constexpr double Passedmargin{150.0};
constexpr double Farthest{900.0};
constexpr double Oldest{45.0};
// the newest flushed flock keeps another one off this long, seconds
constexpr double Flushpause{8.0};
// the models of the birds, made once and kept (as many as two flocks have at most): taken for a flock and given back when it goes
constexpr std::size_t Poolsize{50};
// the steps of the flight, seconds
constexpr double Stepmax{1.0 / 60.0};
// the sun this far below the horizon is the night, degrees; a rain heavier than this (the overcast past 1) keeps them in
constexpr double Night{-4.0};
constexpr double Heavyrain{1.5};

double degrees(double const Radians)
{
	return Radians * 180.0 / std::numbers::pi;
}

double radians(double const Degrees)
{
	return Degrees * std::numbers::pi / 180.0;
}

// the level vector Vector turned by Angle degrees about the vertical
glm::dvec3 turned(glm::dvec3 const &Vector, double const Angle)
{
	auto const c{std::cos(radians(Angle))};
	auto const s{std::sin(radians(Angle))};
	return {Vector.x * c - Vector.z * s, 0.0, Vector.x * s + Vector.z * c};
}

glm::dvec3 level(glm::dvec3 const &Vector)
{
	glm::dvec3 const flat{Vector.x, 0.0, Vector.z};
	auto const length{glm::length(flat)};
	return length > 1e-6 ? flat / length : glm::dvec3{1.0, 0.0, 0.0};
}

// the left of a level heading
glm::dvec3 leftOf(glm::dvec3 const &Heading)
{
	return {Heading.z, 0.0, -Heading.x};
}

// the sparrows fly: in the daytime, not in a heavy rain
bool flyingWeather()
{
	if (simulation::Environment.sun().getAngle() < Night)
	{
		return false;
	}
	return (Global.Weather != "rain:") || (Global.Overcast <= Heavyrain);
}

// birds in a flock: more of them in the winter
int flockSize()
{
	if (Global.Season == "winter:")
	{
		return static_cast<int>(LocalRandom(10.0, 18.99));
	}
	return static_cast<int>(LocalRandom(6.0, 12.99));
}

// the front end of the train the way it goes (the cab occupied when it stands): its track, the place on it and the way along it
struct TrainFront
{
	TTrack *track{nullptr};
	double offset{0.0};
	double direction{1.0};
};

TrainFront frontOf(TDynamicObject const &Vehicle)
{
	auto const *mover{Vehicle.physics};
	auto front{mover->V() > 0.1};
	if (std::abs(mover->V()) <= 0.1)
	{
		front = (mover->CabOccupied() >= 0);
	}
	auto const &axle{front ? Vehicle.Axle0 : Vehicle.Axle1};
	return {axle.GetTrack(), axle.GetTranslation(), front ? axle.GetDirection() : -axle.GetDirection()};
}

// how many times the clip the bird plays came round to its start by Now
double clipRounds(double const Frame, double const Time, double const Now)
{
	return std::floor((Frame + (Now - Time) * Flight.fps) / Flight.frames);
}

// the model of a bird moved to Position (in the world), turned by Turn and banked by Roll
void moveBird(TAnimModel &Model, glm::dvec3 const &Position, float const Turn, float const Roll)
{
	simulation::Region->erase(&Model);
	Model.location(Position);
	Model.Angles(glm::vec3{0.f, Turn, Roll});
	simulation::Region->insert(&Model);
}

// the contact wire of the catenary nearest to the place on the path: its point nearest to the place (the plan) and the way along it;
// false where there's none over the track or the one beside
struct WirePlace
{
	glm::dvec3 point{0.0};
	glm::dvec3 along{1.0, 0.0, 0.0};
	double distance{1e9};
};

void nearestOnWire(TTraction const &Wire, glm::dvec3 const &Place, WirePlace &Found)
{
	auto const start{world_geometry::plan_point(Wire.pPoint1)};
	auto const end{world_geometry::plan_point(Wire.pPoint2)};
	glm::dvec2 const span{end.x - start.x, end.z - start.z};
	auto const length2{glm::dot(span, span)};
	if (length2 < 1.0)
	{
		return;
	}
	auto const share{std::clamp(glm::dot(glm::dvec2{Place.x - start.x, Place.z - start.z}, span) / length2, 0.0, 1.0)};
	auto const point{glm::mix(start, end, share)};
	auto const distance{glm::length(glm::dvec2{point.x - Place.x, point.z - Place.z})};
	auto const height{point.y - Place.y};
	if ((distance < Wireaside) && (height > Wirelow) && (height < Wirehigh) && (distance < Found.distance))
	{
		Found = {point, level(end - start), distance};
	}
}

bool findWire(animals::Place const &Place, WirePlace &Found)
{
	auto const position{world_geometry::plan_world_point(Place.position)};
	for (auto const *section : simulation::Region->sections(position, static_cast<float>(Wireaside * 2.0)))
	{
		for (auto const &cell : section->m_cells)
		{
			if (glm::length(cell.m_area.center - position) > cell.m_area.radius + Wireaside * 2.0)
			{
				continue;
			}
			for (auto const *wire : cell.m_traction)
			{
				if (wire != nullptr)
				{
					nearestOnWire(*wire, Place.position, Found);
				}
			}
		}
	}
	return Found.distance < Wireaside;
}

// the wires ahead of the train with the place of the track under them; false where there are none
bool wiresAhead(TrainFront const &Front, double const Speed, WirePlace &Found, animals::Place &Track)
{
	auto const nearest{std::clamp(Speed * Wiretime, Wirenear, Wirefar)};
	auto const steps{static_cast<int>(std::floor((Wirefar + Wirestep * 4.0 - nearest) / Wirestep + 1e-6))};
	for (int step = 0; step <= steps; ++step)
	{
		auto const distance{nearest + Wirestep * static_cast<double>(step)};
		if (false == animals::PathAhead(Front.track, Front.offset, Front.direction, distance, Track))
		{
			return false;
		}
		if (findWire(Track, Found))
		{
			return true;
		}
	}
	return false;
}

} // namespace

simulation::SparrowFlocks simulation::Sparrows;

std::size_t simulation::SparrowFlocks::Count() const
{
	std::size_t count{0};
	for (auto const &group : m_flocks)
	{
		count += group.birds.size();
	}
	return count;
}

void simulation::SparrowFlocks::Clear()
{
	for (auto const &group : m_flocks)
	{
		for (auto const &member : group.birds)
		{
			Give(member.model);
		}
	}
	m_flocks.clear();
	m_travelled = 0.0;
}

TAnimModel *simulation::SparrowFlocks::Take()
{
	if (m_pool.empty())
	{
		return nullptr;
	}
	auto *model{m_pool.back()};
	m_pool.pop_back();
	return model;
}

void simulation::SparrowFlocks::Give(TAnimModel *Model)
{
	if ((Model != nullptr) && (simulation::Region != nullptr))
	{
		// out of the scenery, kept for the next flock
		simulation::Region->erase(Model);
		m_pool.emplace_back(Model);
	}
}

void simulation::SparrowFlocks::Update(double const Deltatime)
{
	if (m_region != simulation::Region)
	{
		// another scenery: the flocks and the models went with the one they were put in, the models are made anew
		m_flocks.clear();
		m_pool.clear();
		m_travelled = 0.0;
		m_region = simulation::Region;
		m_preloaded = false;
	}
	auto const *vehicle{simulation::Train != nullptr ? simulation::Train->Dynamic() : nullptr};
	if ((false == Global.sparrows) || (vehicle == nullptr) || (simulation::Region == nullptr))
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
	auto const *mover{vehicle->physics};
	auto const horn{(mover->WarningSignal() & 7) != 0};
	auto const weather{flyingWeather()};
	auto const now{Timer::GetTime()};
	if (horn && (false == m_horn) && weather && (LocalRandom(0.0, 1.0) < Global.sparrows_flushchance) &&
	    std::ranges::none_of(m_flocks, [now](Flock const &Group) { return (Group.kind == FlockKind::flushed) && (now - Group.born < Flushpause); }))
	{
		Flush(*vehicle);
	}
	m_horn = horn;
	m_travelled += std::abs(mover->V()) * Deltatime;
	if ((Global.sparrows_crossinterval > 0.0) && (m_travelled >= Global.sparrows_crossinterval))
	{
		m_travelled = 0.0;
		if (weather && (LocalRandom(0.0, 1.0) < Global.sparrows_crosschance) && (false == Cross(*vehicle)))
		{
			m_travelled = std::max(0.0, Global.sparrows_crossinterval - Retrydistance);
		}
	}
	auto const train{world_geometry::plan_point(vehicle->GetPosition())};
	std::erase_if(m_flocks, [this, &train, Deltatime, now](Flock &Group) { return Tend(Group, train, Deltatime, now); });
}

void simulation::SparrowFlocks::Preload()
{
	m_preloaded = true;
	auto const name{std::string{Flight.model}};
	// without the model there are no sparrows, quietly
	m_found = (TModelsManager::GetModel(name + ".t3d", false, false) != nullptr);
	if (false == m_found)
	{
		WriteLog(std::format("Sparrows: no model of a sparrow ({}), no sparrows", name));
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
	// the models of the birds made now, out of the scenery till a flock takes them
	auto const now{Timer::GetTime()};
	glm::dvec3 const place{Global.pCamera.Pos};
	while (m_pool.size() < Poolsize)
	{
		auto *model{animals::MakeModel(Flight, place, animals::VatTurn(glm::dvec3{1.0, 0.0, 0.0}, Flight, Bounding, 0.0, now), 0.f, true)};
		if (model == nullptr)
		{
			break;
		}
		simulation::Region->erase(model);
		m_pool.emplace_back(model);
	}
	WriteLog(std::format("Sparrows: the model and the textures of a sparrow read, {} birds made", m_pool.size()));
}

bool simulation::SparrowFlocks::Flush(TDynamicObject const &Vehicle)
{
	WirePlace wire;
	animals::Place track;
	if (false == wiresAhead(frontOf(Vehicle), std::abs(Vehicle.physics->V()), wire, track))
	{
		WriteLog("Sparrows not flushed: no wires of the catenary over the track ahead");
		return false;
	}
	auto const now{Timer::GetTime()};
	Flock group;
	group.kind = FlockKind::flushed;
	group.origin = track.position;
	group.across = leftOf(track.forward) * (LocalRandom(0.0, 1.0) < 0.5 ? -1.0 : 1.0);
	// over the rails
	group.ground = track.position.y;
	group.born = now;
	group.leader = wire.point;
	// up off the wires and away to a side, a little askew
	group.heading = turned(group.across, LocalRandom(-35.0, 35.0));
	group.headingTarget = group.heading;
	group.altitude = LocalRandom(Wirealtitude0, Wirealtitude1);
	group.nextTurn = now + LocalRandom(Takeoffturn0, Takeoffturn1);
	group.leaderVelocity = group.heading * (Leaderspeed * 0.4) + glm::dvec3{0.0, Takeoffclimb, 0.0};
	Populate(group, static_cast<int>(LocalRandom(Wirebirds0, Wirebirds1)), true, now);
	// sitting along the wire
	for (auto &member : group.birds)
	{
		member.position = wire.point + wire.along * LocalRandom(-Wirespread, Wirespread) + glm::dvec3{0.0, 0.06, 0.0};
	}
	WriteLog(std::format("Sparrows flushed off the wires at {:.1f} {:.1f} {:.1f}, {} of them", wire.point.x, wire.point.y, wire.point.z, group.birds.size()));
	m_flocks.emplace_back(std::move(group));
	return true;
}

bool simulation::SparrowFlocks::Cross(TDynamicObject const &Vehicle)
{
	auto const speed{std::abs(Vehicle.physics->V())};
	// about Crossmargin seconds ahead of the train when over the track
	auto const distance{std::clamp(speed * (Crossaside / Leaderspeed + Crossmargin) + 30.0, 50.0, 400.0)};
	auto const front{frontOf(Vehicle)};
	animals::Place place;
	if (false == animals::PathAhead(front.track, front.offset, front.direction, distance, place))
	{
		WriteLog("Sparrows not put: a switch, a crossing of roads or the end of the track ahead");
		return false;
	}
	auto const now{Timer::GetTime()};
	Flock group;
	group.kind = FlockKind::crossing;
	group.origin = place.position;
	group.across = leftOf(place.forward) * (LocalRandom(0.0, 1.0) < 0.5 ? -1.0 : 1.0);
	// over the rails
	group.ground = place.position.y;
	group.born = now;
	group.altitude = LocalRandom(Altitude0 + 0.5, Altitude1);
	group.leader = place.position - group.across * Crossaside + glm::dvec3{0.0, group.altitude, 0.0};
	group.heading = turned(group.across, LocalRandom(-25.0, 25.0));
	group.headingTarget = group.heading;
	group.leaderVelocity = group.heading * Leaderspeed;
	group.nextTurn = now;
	Populate(group, flockSize(), false, now);
	WriteLog(std::format("Sparrows put across the track at {:.1f} {:.1f} {:.1f}, {} of them", place.position.x, place.position.y, place.position.z, group.birds.size()));
	m_flocks.emplace_back(std::move(group));
	return true;
}

void simulation::SparrowFlocks::Populate(Flock &Group, int const Count, bool const Takeoff, double const Now)
{
	auto const count{Count};
	Group.history.push_back({Now, Group.leader, Group.leaderVelocity});
	for (int index = 0; index < count; ++index)
	{
		Bird member;
		member.offset = (index == 0) ? glm::dvec3{0.0} : glm::dvec3{LocalRandom(-Spread, Spread), LocalRandom(-Spreadup, Spreadup), LocalRandom(-Spread, Spread)};
		member.delay = (index == 0) ? 0.0 : LocalRandom(0.0, Delay);
		for (std::size_t axis = 0; axis < 3; ++axis)
		{
			member.wobbleRate[axis] = LocalRandom(0.3, 0.9);
			member.wobblePhase[axis] = LocalRandom(0.0, 2.0 * std::numbers::pi);
		}
		if (Takeoff)
		{
			// from where they sat, all at once
			member.position = Group.leader;
			member.velocity = Group.across * LocalRandom(0.5, 2.5) + glm::dvec3{LocalRandom(-1.5, 1.5), LocalRandom(2.0, 4.5), LocalRandom(-1.5, 1.5)};
			member.clip = Beating;
		}
		else
		{
			member.position = Group.leader + member.offset;
			member.velocity = Group.leaderVelocity;
			member.clip = Bounding;
		}
		member.frame = LocalRandom(0.0, Flight.frames);
		member.time = Now;
		member.model = Take();
		if (member.model == nullptr)
		{
			// all the birds made are flying
			return;
		}
		Group.birds.emplace_back(member);
	}
}

bool simulation::SparrowFlocks::Tend(Flock &Group, glm::dvec3 const &Train, double const Deltatime, double const Now)
{
	auto const distance{glm::length(Group.leader - Train)};
	Group.closest = std::min(Group.closest, distance);
	auto const age{Now - Group.born};
	auto const away{glm::dot(Group.leader - Group.origin, Group.across) > Goneaside};
	if (Group.birds.empty() || away || (distance > Farthest) || (age > Oldest) || ((Group.closest < Passedclose) && (distance > Group.closest + Passedmargin) && (age > 5.0)))
	{
		for (auto const &member : Group.birds)
		{
			Give(member.model);
		}
		return true;
	}
	// in steps of Stepmax seconds at most, the time of the frame shared out among them
	auto const steps{std::clamp(static_cast<int>(std::ceil(Deltatime / Stepmax)), 1, 10)};
	auto const step{Deltatime / static_cast<double>(steps)};
	for (int index = 0; index < steps; ++index)
	{
		Fly(Group, step, Now - Deltatime + step * static_cast<double>(index + 1));
	}
	Place(Group, Now);
	return false;
}

void simulation::SparrowFlocks::Fly(Flock &Group, double const Step, double const Now) const
{
	if ((Group.kind == FlockKind::crossing) && (false == Group.crossed) && (glm::dot(Group.leader - Group.origin, Group.across) > 15.0))
	{
		Group.crossed = true;
		Group.nextTurn = Now + LocalRandom(Turnevery0, Turnevery1);
	}
	if (Now >= Group.nextTurn)
	{
		Turn(Group, Now);
	}
	auto const angle{degrees(std::atan2(glm::dot(Group.headingTarget, leftOf(Group.heading)), glm::dot(Group.headingTarget, Group.heading)))};
	auto const most{Turnrate * Step};
	Group.heading = level(turned(Group.heading, -std::clamp(angle, -most, most)));
	auto velocity{Group.heading * Leaderspeed};
	auto const climb{((Group.kind == FlockKind::flushed) && (Now - Group.born < Takeofftime)) ? Takeoffclimb : 3.0};
	velocity.y = std::clamp((Group.ground + Group.altitude - Group.leader.y) * 1.2, -2.0, climb);
	Group.leaderVelocity = velocity;
	Group.leader += velocity * Step;
	Group.history.push_back({Now, Group.leader, Group.leaderVelocity});
	while ((Group.history.size() > 2) && (Group.history[1].time < Now - Delay - 0.05))
	{
		Group.history.pop_front();
	}
	for (auto &member : Group.birds)
	{
		Steer(Group, member, Step, Now);
	}
}

void simulation::SparrowFlocks::Turn(Flock &Group, double const Now)
{
	if ((Group.kind == FlockKind::crossing) && (false == Group.crossed))
	{
		// straight across the track first
		Group.nextTurn = Now + Turnevery0;
		return;
	}
	if ((Group.kind == FlockKind::flushed) && (Now - Group.born < Takeofftime))
	{
		// up off the wires this way and that, not back to the track
		auto target{turned(Group.heading, LocalRandom(-Takeoffangle, Takeoffangle))};
		if ((glm::dot(Group.leader - Group.origin, Group.across) < Keepaway) && (glm::dot(target, Group.across) < 0.0))
		{
			target -= Group.across * (2.0 * glm::dot(target, Group.across));
		}
		Group.headingTarget = level(target);
		Group.nextTurn = Now + LocalRandom(Takeoffturn0, Takeoffturn1);
		return;
	}
	// then away from the track for good, weaving a little, till out of sight
	Group.headingTarget = turned(Group.across, LocalRandom(-Awayangle, Awayangle));
	Group.nextTurn = Now + LocalRandom(Awayturn0, Awayturn1);
}

void simulation::SparrowFlocks::Steer(Flock &Group, Bird &Member, double const Step, double const Now) const
{
	// where the leader was Delay seconds ago
	auto const when{Now - Member.delay};
	auto const sample{std::ranges::find_if(Group.history, [when](Sample const &Moment) { return Moment.time >= when; })};
	auto const &lead{sample != Group.history.end() ? *sample : Group.history.back()};
	auto const t{Now - Group.born};
	glm::dvec3 const wobble{std::sin(Member.wobbleRate[0] * 2.0 * std::numbers::pi * t + Member.wobblePhase[0]),
	                        0.4 * std::sin(Member.wobbleRate[2] * 2.0 * std::numbers::pi * t + Member.wobblePhase[2]),
	                        std::sin(Member.wobbleRate[1] * 2.0 * std::numbers::pi * t + Member.wobblePhase[1])};
	auto const target{lead.position + Member.offset + wobble * Wobble};
	if (Now >= Member.nextJitter)
	{
		// darts off another way
		auto const takeoff{(Group.kind == FlockKind::flushed) && (t < Takeofftime)};
		auto const strength{takeoff ? Takeoffjitter : Jitter};
		// up rather than down in the take-off
		auto const up{takeoff ? LocalRandom(0.0, 0.9) : LocalRandom(-0.6, 0.6)};
		Member.jitter = level(glm::dvec3{LocalRandom(-1.0, 1.0), 0.0, LocalRandom(-1.0, 1.0)}) * strength + glm::dvec3{0.0, up * strength, 0.0};
		Member.nextJitter = Now + LocalRandom(Jitterevery0, Jitterevery1);
	}
	auto acceleration{(lead.velocity + (target - Member.position) * 1.8 - Member.velocity) * 6.0 + Member.jitter};
	for (auto const &other : Group.birds)
	{
		auto const apart{Member.position - other.position};
		if (auto const length{glm::length(apart)}; (&other != &Member) && (length > 1e-4) && (length < Spacing))
		{
			acceleration += apart / length * ((Spacing - length) * 25.0);
		}
	}
	if (auto const length{glm::length(acceleration)}; length > Accelerationmax)
	{
		acceleration *= Accelerationmax / length;
	}
	Member.lateral = glm::dot(acceleration, leftOf(level(Member.velocity)));
	Member.velocity += acceleration * Step;
	auto const speed{glm::length(Member.velocity)};
	if (speed > Speedmax)
	{
		Member.velocity *= Speedmax / speed;
	}
	else if ((speed > 1e-3) && (speed < Speedmin) && (t > Takeofftime * 0.5))
	{
		Member.velocity *= Speedmin / speed;
	}
	Member.position += Member.velocity * Step;
	// not into the ground it flies over
	Member.position.y = std::max(Member.position.y, Group.ground + 0.1);
}

void simulation::SparrowFlocks::Place(Flock &Group, double const Now) const
{
	auto const age{Now - Group.born};
	for (auto &member : Group.birds)
	{
		// the beats without a break in the take-off and in a sharp turn, the bounding flight otherwise; changed when the clip
		// played came round to its start since the bird was placed last (both start with the wings up), at any frame rate
		auto const wanted{((age < Takeofftime) || (std::abs(member.lateral) > Sharpturn)) ? Beating : Bounding};
		auto const before{std::max(member.placed, member.time)};
		if ((wanted != member.clip) && (clipRounds(member.frame, member.time, Now) > clipRounds(member.frame, member.time, before)))
		{
			member.clip = wanted;
			member.frame = 0.02; // a little after the start, never the end of the clip before
			member.time = Now;
		}
		// banking into the turn, as fast at any frame rate
		auto const roll{std::clamp(member.lateral * Rollrate, -Maxroll, Maxroll)};
		member.roll = std::lerp(member.roll, roll, 1.0 - std::exp(-Rollsmooth * std::max(0.0, Now - member.placed)));
		member.placed = Now;
		auto const heading{level(member.velocity)};
		moveBird(*member.model, world_geometry::plan_world_point(member.position), animals::VatTurn(heading, Flight, member.clip, member.frame, member.time),
		          static_cast<float>(member.roll));
	}
}
