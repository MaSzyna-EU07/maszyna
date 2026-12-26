/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// collisions of the ends, their crush and repair, derailment and putting back on the rails

#include "stdafx.h"
#include "physics/vehicle.h"
#include "vehicle/DynObj.h"
#include "physics/oerlikonest.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/Timer.h"
#include "utilities/parser.h"
#include "simulation/simulation.h"
#include "vehicle/fieldshunting.h"
#include <algorithm>
#include <charconv>
#include <cmath>
#include <format>
#include <functional>
#include <limits>
#include <optional>
#include <utility>
#include <vector>
#include "physics/components/internal.h"


double ComputeCollision(double &v1, double &v2, double m1, double m2, double beta, bool vc)
{ // oblicza zmiane predkosci i przyrost pedu wskutek kolizji

	if (v1 < v2 && vc == true)
		return 0;
	else
	{
		double sum = m1 + m2;
		double w1 = (m2 * v2 * 2.0 + v1 * (m1 - m2)) / sum;
		double w2 = (m1 * v1 * 2.0 + v2 * (m2 - m1)) / sum;
		// the collision changes the velocities directly: the bounce loses energy in the velocities relative to the
		// centre of mass only, the pair keeps its momentum. scaling the velocities themselves braked the vehicles
		// down with every step their couplers spent stretched or pressed in all the way (eu07/maszyna#553)
		auto const centre{(m1 * v1 + m2 * v2) / sum};
		// beta comes from the .fiz: one past 1 takes all of the bounce, rather than the root of a negative number (NaN)
		auto const loss{std::min(beta, 1.0)};
		auto const restitution{std::sqrt(1.0 - loss)};
		v1 = std::lerp(centre, w1, restitution);
		v2 = std::lerp(centre, w2, restitution);
		return m1 * (w2 - w1) * (1 - loss);
	}
}
namespace
{

// a derailed vehicle tears its brake hoses: the brake pipe vents and the rest of the train brakes in emergency
void tear_brake_hoses(physics::Vehicle &Vehicle)
{
	if (std::ranges::any_of(Vehicle.Couplers, [](auto const &Coupler) { return Coupler.CouplingFlag.HasAll(Coupling::brakeHose); }))
	{
		Vehicle.brakes.alarmChain = true;
	}
}

// the end crushes this deep before it reaches the running gear: the outer axle, of the bogie or of a two-axle vehicle,
// the buffers in front of the headstock left out [m]; none where the dimensions of its .fiz don't place the running gear
// behind the crush zone of the end (collision::running_gear_reach())
std::optional<double> running_gear_crush(physics::Vehicle const &Vehicle, VehicleEnd const End)
{
	return collision::running_gear_reach(Vehicle.Dim.L, Vehicle.BDist(), Vehicle.ADist(), derail_motion::buffer_length, Vehicle.crush_curve_at(End).densify);
}

// what the scenery and the test mode are told of a derailment the legacy way or in a collision
derailment::reason reason_of(DerailReason const Reason)
{
	switch (Reason)
	{
	using enum derailment::reason;
	case END_OF_TRACK: return end_of_track;
	case TOO_HIGH_SPEED: return overspeed;
	case GAUGE_MISMATCH: return track_gauge;
	case WRONG_TRACK_TYPE: return track_type;
	case COLLISION: return collision;
	case TRAILED_SWITCH: return trailed_switch;
	case COLLISION_OVERRIDE: return overriding;
	case COLLISION_PUSHED_OFF: return pushed_off;
	default: return other;
	}
}

// what they are told of a derailment by the criteria (physics.derailment new)
derailment::reason reason_of(derailment::verdict const &Verdict, derailment::track_state const &Track)
{
	// a buckle under it is what derailed it, whichever way it went
	if (Track.buckle_curvature != 0.0)
	{
		return derailment::reason::buckle;
	}
	return Verdict.result == derailment::outcome::overturned ? derailment::reason::overturned : derailment::reason::flange_climb;
}

// the log of a derailment the legacy way
void log_derailment(std::string const &Name, DerailReason const Reason)
{
	switch (Reason)
	{
	case END_OF_TRACK: ErrorLog("Bad driving: " + Name + " derailed due to end of track"); break;
	case TOO_HIGH_SPEED: ErrorLog("Bad driving: " + Name + " derailed due to too high speed"); break;
	case GAUGE_MISMATCH: ErrorLog("Bad dynamic: " + Name + " derailed due to track width"); break; // błąd w scenerii
	case WRONG_TRACK_TYPE: ErrorLog("Bad dynamic: " + Name + " derailed due to wrong track type"); break; // błąd w scenerii
	// this reason also generates its own message in `physics::Vehicle::CollisionDetect()`
	case COLLISION: WriteLog("Bad driving: " + Name + " derailed"); break;
	case TRAILED_SWITCH: ErrorLog("Bad driving: " + Name + " derailed trailing through a switch with a movable nose set the other way"); break;
	default: break;
	}
}

} // namespace

namespace
{

// the force of a hit by the legacy rule, and the models it is taken in
struct LegacyHit
{
	double force; // [N]
	bool physical; // the physical model of the couplers
	bool roads; // two road vehicles on a lane, physics.collisions.road
};

// the damage of a hit by the legacy rule: the coupler smashed by chance, the vehicles derailed by the difference of their
// velocities weighed by their masses, or the road vehicles made wrecks
void legacyHitDamage(physics::Vehicle &Vehicle, VehicleEnd const End, physics::Vehicle &Other, VehicleEnd const OtherEnd, LegacyHit const &Hit)
{
	auto const &thiscoupler{Vehicle.Couplers[End]};
	// the physical model breaks the coupling and crushes the buffers by the force of the hit (coupler_stop_hit())
	if (false == Hit.physical && -thiscoupler.Dist >= thiscoupler.DmaxB && FuzzyLogic(std::abs(Hit.force), 5.0 * (thiscoupler.FmaxC + 1.0), p_coupldmg))
	{
		// small chance to smash the coupler if it's hit with excessive force
		Vehicle.damage_coupler(End);
	}

	// HACK: limit excessive speed derailment checks to vehicles which aren't part of the same consist
	auto const outsideconsist{thiscoupler.CouplingFlag == Coupling::none || true == Other.DamageFlag.HasAll(VehicleDamage::derailed)};
	auto const velocitydifference{outsideconsist ? Vehicle.CollisionVelocity(End, Other, OtherEnd) : 0.0};

	if (velocitydifference > physics::Vehicle::SafeCollisionVelocity)
	{
		// HACK: crude estimation for potential derail, will take place with velocity difference > 15 km/h adjusted for vehicle mass ratio
		if (false == Vehicle.DamageFlag.HasAll(VehicleDamage::derailed) || false == Other.DamageFlag.HasAll(VehicleDamage::derailed))
		{
			WriteLog("Bad driving: " + Vehicle.Name + " and " + Other.Name + " collided with velocity " + to_string(velocitydifference, 0) + " km/h");
		}
		if (Hit.roads)
		{
			auto const why{std::format("{} and {} on a lane at {:.0f} km/h", Vehicle.Name, Other.Name, velocitydifference)};
			Vehicle.WreckOnRoad(why);
			Other.WreckOnRoad(why);
		}

		if (false == Hit.roads && velocitydifference > physics::Vehicle::SafeCollisionVelocity * (Vehicle.TotalMass() / Other.TotalMass()))
		{
			Vehicle.Derail(COLLISION);
		}
		if (false == Hit.roads && velocitydifference > physics::Vehicle::SafeCollisionVelocity * (Other.TotalMass() / Vehicle.TotalMass()))
		{
			Other.Derail(COLLISION);
		}
	}
}

} // namespace

// *************************************************************************************************
// Q: 20160716
// Wykrywanie kolizji
// *************************************************************************************************
void physics::Vehicle::CollisionDetect(VehicleEnd const End, double const dt)
{
	if (Neighbours[End].vehicle == nullptr)
	{
		return;
	} // shouldn't normally happen but, eh

	auto const &thiscoupler{Couplers[End]};
	auto *othervehicle{Neighbours[End].vehicle->physics};
	auto const otherend{Neighbours[End].FacingEnd()};
	auto const &othercoupler{othervehicle->Couplers[otherend]};

	auto const physical{coupler_physics_at(End)};
	// physics.collisions new: past the buffers the ends of rail vehicles crush (collision.h); a hit the steel takes stays
	// the legacy one, and so do the collisions of the road vehicles (the traffic of a scenery), with the legacy rule
	auto const rails{TestFlag(CategoryFlag, 1) && TestFlag(othervehicle->CategoryFlag, 1)};
	auto const crushing{Global.collisions == global_settings::collision_model::physical && rails};
	// physics.collisions.road: two road vehicles on a lane, one running into the other: a bump keeps the legacy exchange of the
	// momentum, a hit past the safe speed (the wreck speed of vehicle/roadcontact.h, 15 km/h too) makes wrecks of both
	auto const roads{Global.collisions == global_settings::collision_model::physical && Global.collisionsRoad && false == TestFlag(CategoryFlag, 1) &&
	                 false == TestFlag(othervehicle->CategoryFlag, 1)};
	if (crushing && (thiscoupler.hit_handled || crush_hit(End, dt)))
	{
		return;
	}
	// physics.collisions monitor: the legacy collision follows, the log tells what the crush would be
	if (Global.collisions == global_settings::collision_model::monitor && rails)
	{
		crush_hit(End, dt);
	}
	if (physical && false == coupler_stop_hit(End, *othervehicle, otherend))
	{
		return;
	}
	// the share of the energy of the relative motion the hit takes: in the physical model the springs gone solid give
	// for good, rather than spring back as the legacy model has it
	auto const loss{physical ? coupler_physics::solid_hit_loss(thiscoupler.physics, othercoupler.physics) : (thiscoupler.beta + othercoupler.beta) / 2.0};

	// the velocities along this vehicle's axis: the other vehicle's one is turned around when the vehicles face each
	// other (touch with the same ends), as in CouplerForce()
	auto const otherdirection{DirPatch(End, otherend)};
	auto velocity{travelSpeed};
	auto othervehiclevelocity{othervehicle->travelSpeed * otherdirection};
	// calculate collision force and new velocities for involved vehicles
	auto const VirtualCoupling{(thiscoupler.CouplingFlag == Coupling::none)};
	auto CCF{0.0};

	switch (End)
	{
	case VehicleEnd::front:
	{
		CCF = ComputeCollision(velocity, othervehiclevelocity, totalMass, othervehicle->totalMass, loss, VirtualCoupling) / dt;
		break; // yB: ej ej ej, a po
	}
	case VehicleEnd::rear:
	{
		CCF = ComputeCollision(othervehiclevelocity, velocity, othervehicle->totalMass, totalMass, loss, VirtualCoupling) / dt;
		break;
	}
	default:
	{
		break;
	}
	}

	// the new model crushes the ends and derails the vehicles by the crush, see crush_hit()
	if (Global.crash_damage && false == crushing)
	{
		legacyHitDamage(*this, End, *othervehicle, otherend, {CCF, physical, roads});
	}

	// adjust velocity and acceleration of affected vehicles. the physical model changes the velocities alone: the
	// integration of the next step (ComputeMovement()) would carry a quarter of an acceleration spike over into the
	// velocity once more, and the vehicles would bounce off the stop faster than they hit it
	auto const accelerationspike{physical ? 0.0 : 1.0};
	// derailed the legacy way a vehicle is a wall, off the rails by the new criteria it slides on and takes the hit. with
	// the crush, the vehicles coupled to the wall push it on (crush_hit())
	auto const coupled{thiscoupler.CouplingFlag != Coupling::none};
	auto const wall = [crushing, coupled](physics::Vehicle const &Vehicle) {
		return Vehicle.DamageFlag.HasAll(VehicleDamage::derailed) && (false == crushing || (Vehicle.derailOutcome == derailment::outcome::none && false == coupled));
	};
	if (false == wall(*this))
	{
		auto const accelerationchange{(velocity - travelSpeed) / dt};
		accS += accelerationchange * accelerationspike;
		travelSpeed = velocity;
	}
	if (false == wall(*othervehicle))
	{
		auto const othervehiclenewvelocity{othervehiclevelocity * otherdirection}; // back along the other vehicle's axis
		auto const othervehicleaccelerationchange{(othervehiclenewvelocity - othervehicle->travelSpeed) / dt};
		othervehicle->accS += othervehicleaccelerationchange * accelerationspike;
		othervehicle->travelSpeed = othervehiclenewvelocity;
	}
}

void physics::Vehicle::damage_coupler(VehicleEnd const End)
{

	auto &thiscoupler{Couplers[End]};

	if (thiscoupler.type() == TCouplerType::Articulated)
	{
		return;
	} // HACK: don't break articulated couplings no matter what

	if (DamageFlag.Set(VehicleDamage::coupling))
		eventFlag = true;

	auto const hosetorn{thiscoupler.CouplingFlag.HasAll(Coupling::brakeHose)};
	if (hosetorn)
	{
		// hamowanie nagle - zerwanie przewodow hamulcowych
		brakes.alarmChain = true;
	}

	thiscoupler.CouplingFlag = {};
	thiscoupler.broken = true;

	if (thiscoupler.Connected != nullptr)
	{
		// break connection with other vehicle, if there's any: on the end it's coupled with, which is the front one too
		// for vehicles facing each other
		auto &othercoupler{thiscoupler.Connected->Couplers[thiscoupler.ConnectedNr]};
		othercoupler.CouplingFlag = Coupling::none;
		// the coupling broke between the two, either end can be repaired
		othercoupler.broken = true;
		if (hosetorn && coupler_physics_at(End))
		{
			// the brake pipe of the other part of the train vents through the torn hose as well
			thiscoupler.Connected->brakes.alarmChain = true;
		}
	}

	WriteLog("Bad driving: " + Name + " broke a coupler");
}

// *************************************************************************************************
// physics.collisions new: the collisions past the buffers, see collision.h
// *************************************************************************************************
collision::vehicle_kind physics::Vehicle::collision_kind() const
{
	auto const powered{EngineType != TEngineType::None && EngineType != TEngineType::Dumb};
	auto const unit{is_multiple_unit()};
	auto const passengers{std::ranges::any_of(LoadAttributes, [](auto const &Load) { return ToLower(Load.name).starts_with("passenger"); })};
	// a coach heats its compartments; the crash zone is a matter of each end (crush_of())
	return collision::kind_of(powered, unit || passengers || (false == powered && trainHeating.config.power > 0.0), false);
}

collision::crush_curve physics::Vehicle::crush_curve_at(VehicleEnd const End) const
{
	return collision::crush_of(Couplers[End].collision, collision_kind());
}

double physics::Vehicle::buffer_height_at(VehicleEnd const End) const
{
	auto const loadshare{maxLoad > 0.f ? loadAmount / maxLoad : 0.0};
	return collision::buffer_height(Couplers[End].collision, collision_kind(), loadshare);
}

void physics::Vehicle::derail_in_collision(DerailReason const Reason, std::string const &Why)
{
	if (false == DamageFlag.Set(VehicleDamage::derailed))
	{
		return;
	}
	// upright, it slides on the sleepers and keeps passing the forces on
	derailOutcome = derailment::outcome::off_rails;
	derailCause = derail_motion::cause::collision;
	derailAcceleration = 0.0;
	derailSide = 0;
	collisionDerail = Reason;
	noteDerailment(reason_of(Reason));
	eventFlag = true;
	MainSwitch(false, range_t::local);
	if (Vel < 5.0)
	{
		// HACK: prevent permanent axle spin in static vehicle after a collision
		nrotValue = 0.0;
		slippingWheels = false;
		// the wheelsets of AdhesionModel=Polach as well
		wheelsetAdhesion.Reset();
	}
	// the brake hoses tear: the brake pipe vents and the rest of the train brakes in emergency
	tear_brake_hoses(*this);
	derailment_monitor.reset();
	pushed_off_monitor.reset();
	ErrorLog(std::format("Bad driving: {} derailed in a collision, {}: {}", Name, Reason == COLLISION_OVERRIDE ? "overriding" : "pushed off the track", Why));
}

void physics::Vehicle::derail_forked(int const Side, std::string const &Why)
{
	derail_at_switch(Side, derailment::reason::none, "running forked, " + Why);
}

void physics::Vehicle::derail_at_switch(int const Side, derailment::reason const Reason, std::string const &Why)
{
	if (false == DamageFlag.Set(VehicleDamage::derailed))
	{
		return;
	}
	if (Reason != derailment::reason::none)
	{
		noteDerailment(Reason);
	}
	// upright, the flange climbed the rail: it slides on the sleepers as one derailed by the criteria of derailment.h
	derailOutcome = derailment::outcome::off_rails;
	// physics.derailment new: it leaves the track to the side the other way of the switch lies on
	derailCause = derail_motion::cause::off_rails;
	derailAcceleration = 0.0;
	derailSide = Side;
	eventFlag = true;
	MainSwitch(false, range_t::local);
	if (Vel < 5.0)
	{
		// HACK: prevent permanent axle spin in static vehicle after a collision
		nrotValue = 0.0;
		slippingWheels = false;
		// the wheelsets of AdhesionModel=Polach as well
		wheelsetAdhesion.Reset();
	}
	// the brake hoses tear: the brake pipe vents and the rest of the train brakes in emergency
	tear_brake_hoses(*this);
	derailment_monitor.reset();
	ErrorLog(std::format("Bad driving: {} derailed {}", Name, Why));
}
namespace
{


char const *end_name(VehicleEnd const End)
{
	return End == VehicleEnd::front ? "front" : "rear";
}

char const *kind_name(collision::vehicle_kind const Kind)
{
	using enum collision::vehicle_kind;
	switch (Kind)
	{
	case locomotive:
		return "locomotive";
	case coach:
		return "coach";
	case crash_zone:
		return "crash zone";
	case wagon:
	default:
		return "wagon";
	}
}

// what the ends riding up would lead to, for the log of the collision monitor
std::string climb_outcome(collision::override_result const &Climbed, std::string const &Name, std::string const &Othername)
{
	if (Climbed.first && Climbed.second)
	{
		return "both would leave the rails";
	}
	if (Climbed.first)
	{
		return std::format("{} would ride up onto {}", Name, Othername);
	}
	if (Climbed.second)
	{
		return std::format("{} would ride up onto {}", Othername, Name);
	}
	return "both would stay on the rails";
}

} // namespace
namespace
{

// the steel parts of both ends in series [N/m]
double steel_stiffness(TCoupling const &First, TCoupling const &Second)
{
	auto const first{std::max(First.physics.link_stiffness, 1.0)};
	auto const second{std::max(Second.physics.link_stiffness, 1.0)};
	return first * second / (first + second);
}

// the hit of the pair in the step, for the push off the track: the peak force and how long it acted
void record_hit(TCoupling &Coupler, double const Force, double const Duration)
{
	Coupler.hit_force = std::max(Coupler.hit_force, Force);
	Coupler.hit_duration = std::max(Coupler.hit_duration, Duration);
}

// how far the ends of the pair go into each other at the stop of their buffers, the crush of both ends with it [m]
double buffer_stop_of(TCoupling const &First, TCoupling const &Second)
{
	return std::max(First.DmaxB + Second.DmaxB, First.physics.buffers.travel + Second.physics.buffers.travel) + First.crush + Second.crush;
}

} // namespace

void physics::Vehicle::note_meeting(VehicleEnd const End, double const dt)
{
	auto &thiscoupler{Couplers[End]};
	auto *othervehicle{Neighbours[End].vehicle->physics};
	auto &othercoupler{othervehicle->Couplers[Neighbours[End].FacingEnd()]};
	if (auto const closing{std::max(0.0, thiscoupler.closing)}; -Neighbours[End].distance > buffer_stop_of(thiscoupler, othercoupler) + collision::inside_margin + closing * dt)
	{
		return;
	}
	thiscoupler.met = othervehicle;
	othercoupler.met = this;
}

// a hit of the ends of two vehicles on the stop of their buffers, as crush_hit() goes through it in the step: the pair, what
// is worked out of it, and what it does to both vehicles
struct physics::Vehicle::CrushHit
{
	Vehicle &vehicle;
	Vehicle &other;
	VehicleEnd end;
	VehicleEnd otherEnd;
	TCoupling &coupler;
	TCoupling &otherCoupler;
	double closing; // the pair closes in at [m/s]
	// the vehicles which stay where they are, whatever hits them
	bool wall{false};
	bool otherWall{false};
	// what solve() works out
	collision::crush_curve curve{};
	collision::crush_curve otherCurve{};
	double reduced{0.0}; // the reduced mass of the pair [kg]
	double capacity{0.0}; // of the buffers of both ends [J]
	double hitVelocity{0.0}; // [m/s]
	collision::hit_input input{};
	collision::hit_result hit{};

	bool putDownInside(double dt);
	void findWalls();
	void solve(bool physical, double dt);
	collision::override_input climbing(double crush, double otherCrush) const;
	void tellMonitored();
	void takeElastic(double dt);
	void pushApart();
	std::string describe() const;
	void logCrushed(Vehicle const &crushedVehicle, VehicleEnd crushedEnd, double before, double after) const;
	void crushEnds();
	void tearCouplers();
	std::string describeClimb(collision::override_input const &climb, Vehicle const &climber, Vehicle const &climbed) const;
	void climbOver();
	void tearBodyOff(Vehicle &tornVehicle, VehicleEnd tornEnd) const;
};

// put down by the scenery inside each other: pressed past the stop of the buffers and the crush of the ends by more
// than a hit takes them in a step. the legacy collision pushes them apart; their springs, the stops at both ends
// and the neighbours found at either end there make up any closing velocity, not a hit
// ends that crushed in the last second are in a hit, not put down: in the game the distance to the neighbour lags the
// movement by the steps of a frame, and at 100 km/h and more it ran past this check right after the override
// (Szczekociny on td.scn: the EP09 stopped crushing at 0.37 m and the coaches behind it climbed one another). the
// crush left from an earlier hit doesn't count: a vehicle put down against a crushed end later is inside it. nor is
// a pair that met from outside put down, however far in it went after (note_meeting()): Szczekociny again, a knock
// of TLK coach 2 on coach 1 off the rails, left to the legacy collision, took them 0.5 m in in a frame, a second after
// their last crush. both ends keep it: a repair rebuilds the ends of the repaired vehicle alone, and a pair which one of
// them forgot is put down inside each other again, whichever of the two looks at it first
bool physics::Vehicle::CrushHit::putDownInside(double const dt)
{
	auto const stop{buffer_stop_of(coupler, otherCoupler)};
	auto const overlap{-static_cast<double>(vehicle.Neighbours[end].distance)};
	auto const inhit{coupler.since_crush < collision::hit_window || otherCoupler.since_crush < collision::hit_window};
	if (auto const met{coupler.met == &other && otherCoupler.met == &vehicle}; inhit || met || false == (overlap > stop + collision::inside_margin + closing * dt))
	{
		return false;
	}
	// nor is what their springs took in pressed past the stop and back a hit, for as long as the buffers touch
	coupler.contact.inside();
	otherCoupler.contact.inside();
	if (false == coupler.inside_reported)
	{
		coupler.inside_reported = true;
		otherCoupler.inside_reported = true;
		WriteLog(std::format("Bad scenery: {} and {} are inside each other, their buffers pressed {:.2f} m past their stop, no crush", vehicle.Name, other.Name, overlap - stop));
	}
	return true;
}

// a vehicle derailed the legacy way (the end of the track, say) stays where it is, whatever hits it from outside its
// train. the vehicles coupled to it push it on, as the train behind a derailed vehicle does: a wall to them, it
// stopped the whole train at once, and the vehicles behind it crushed by the energy of the train
void physics::Vehicle::CrushHit::findWalls()
{
	auto const coupled{coupler.CouplingFlag != Coupling::none};
	wall = false == coupled && vehicle.DamageFlag.HasAll(VehicleDamage::derailed) && vehicle.derailOutcome == derailment::outcome::none;
	otherWall = false == coupled && other.DamageFlag.HasAll(VehicleDamage::derailed) && other.derailOutcome == derailment::outcome::none;
}

// what the hit comes to over the step, nothing changed by it yet. physical: by the physical model of the couplers
void physics::Vehicle::CrushHit::solve(bool const physical, double const dt)
{
	constexpr double immovable{1e12};
	auto const mass{wall ? immovable : vehicle.totalMass};
	auto const othermass{otherWall ? immovable : other.totalMass};
	auto const loss{physical ? coupler_physics::solid_hit_loss(coupler.physics, otherCoupler.physics) : (coupler.beta + otherCoupler.beta) / 2.0};

	curve = vehicle.crush_curve_at(end);
	otherCurve = other.crush_curve_at(otherEnd);
	input.velocity = closing;
	input.mass1 = mass;
	input.mass2 = othermass;
	input.restitution = std::sqrt(std::max(0.0, 1.0 - loss));
	input.stiffness = steel_stiffness(coupler, otherCoupler);
	input.springs = compression_at(coupler, end);
	// the monitor takes the whole hit at once, over a second, longer than the crush of any hit lasts
	input.dt = Global.collisions == global_settings::collision_model::monitor ? 1.0 : dt;
	input.start_velocity = coupler.closing;
	// the crush takes only what the hit brings past what the buffers of EN 15551 of both ends take in. an automatic
	// coupler (or its adapter) has no buffers at the side: its draft gear takes in what its springs of the .fiz do
	reduced = mass * othermass / (mass + othermass);
	auto const central{coupler.type() == TCouplerType::Automatic || otherCoupler.type() == TCouplerType::Automatic || coupler.has_adapter() || otherCoupler.has_adapter()};
	capacity = central ? 0.0 : collision::buffer_capacity(coupler.collision, vehicle.collision_kind()) + collision::buffer_capacity(otherCoupler.collision, other.collision_kind());
	hitVelocity = std::max(closing, coupler.closing);
	input.budget = coupler.contact.budget(reduced, hitVelocity, capacity);
	hit = collision::hit({curve, coupler.crush}, {otherCurve, otherCoupler.crush}, input);
}

// the override, by the crush of both ends
collision::override_input physics::Vehicle::CrushHit::climbing(double const crush, double const otherCrush) const
{
	collision::override_input climb;
	climb.crush1 = crush;
	climb.crush2 = otherCrush;
	climb.mass1 = vehicle.totalMass - vehicle.mred;
	climb.mass2 = other.totalMass - other.mred;
	climb.height1 = vehicle.buffer_height_at(end);
	climb.height2 = other.buffer_height_at(otherEnd);
	// off the rails it sits lower, unless it got off them climbing onto another vehicle: then this end of it is up
	// there or still on its bogie on the rails
	climb.derailed1 = vehicle.DamageFlag.HasAll(VehicleDamage::derailed) && vehicle.collisionDerail != COLLISION_OVERRIDE;
	climb.derailed2 = other.DamageFlag.HasAll(VehicleDamage::derailed) && other.collisionDerail != COLLISION_OVERRIDE;
	climb.anticlimber1 = collision::anticlimber_of(coupler.collision, vehicle.collision_kind());
	climb.anticlimber2 = collision::anticlimber_of(otherCoupler.collision, other.collision_kind());
	climb.zone1 = curve.densify;
	climb.zone2 = otherCurve.densify;
	return climb;
}

// physics.collisions monitor: the log tells what the crush would be, once for a hit
void physics::Vehicle::CrushHit::tellMonitored()
{
	if (false == hit.crushing || coupler.crush_monitored)
	{
		return;
	}
	coupler.crush_monitored = true;
	otherCoupler.crush_monitored = true;
	++vehicle.crushreportsValue;
	auto const crush1{coupler.crush + hit.crush1};
	auto const crush2{otherCoupler.crush + hit.crush2};
	auto const climbed{collision::override_of(climbing(crush1, crush2))};
	auto const torn{std::max(crush1, crush2) >= collision::draw_gear_crush};
	auto const outcome{climb_outcome(climbed, vehicle.Name, other.Name)};
	WriteLog(std::format("collision monitor: {} and {} collided at {:.0f} km/h: the {} end of {} ({:.1f} t {}) would crush by {:.2f} m, the {} end of {} ({:.1f} t {}) by {:.2f} m, "
	                     "at {:.0f} kN; draw gear {}; {}",
	                     vehicle.Name, other.Name, closing * 3.6, end_name(end), vehicle.Name, vehicle.totalMass / 1000.0, kind_name(vehicle.collision_kind()), crush1, end_name(otherEnd), other.Name,
	                     other.totalMass / 1000.0, kind_name(other.collision_kind()), crush2, hit.force / 1000.0, torn ? "torn off" : "holds", outcome));
}

// the steel takes it, the legacy collision follows; its peak, under the force an end gives at, for the push off the track
void physics::Vehicle::CrushHit::takeElastic(double const dt)
{
	auto const weaker{std::min(curve.force(coupler.crush), otherCurve.force(otherCoupler.crush))};
	auto const peak{std::min(input.springs + coupler_physics::impact_force(closing, input.stiffness, input.mass1, input.mass2), weaker)};
	auto const duration{std::min(dt, (1.0 + input.restitution) * std::sqrt(reduced / input.stiffness))};
	record_hit(coupler, peak, duration);
	record_hit(otherCoupler, peak, duration);
}

void physics::Vehicle::CrushHit::pushApart()
{
	// the other vehicle doesn't take it again in this step
	coupler.hit_handled = true;
	otherCoupler.hit_handled = true;
	// the pair is in its hit, for the check of the vehicles put down inside each other
	coupler.since_crush = 0.0;
	otherCoupler.since_crush = 0.0;

	// the hit at the force the weaker end gives at pushes the vehicles apart: the velocities alone change, along this
	// vehicle's axis as in CollisionDetect()
	auto const otherdirection{DirPatch(end, otherEnd)};
	auto const apart{end == VehicleEnd::front ? -1.0 : 1.0};
	if (false == wall)
	{
		vehicle.travelSpeed += apart * hit.impulse / input.mass1;
	}
	if (false == otherWall)
	{
		other.travelSpeed -= apart * hit.impulse / input.mass2 * otherdirection;
	}
	record_hit(coupler, hit.force, hit.duration);
	record_hit(otherCoupler, hit.force, hit.duration);

	// the energy the crush took, for both vehicles' count of the contact
	coupler.contact.crushed(hit.work);
	otherCoupler.contact.crushed(hit.work);
}

// what the log tells of the pair, for the analysis of a crush
std::string physics::Vehicle::CrushHit::describe() const
{
	auto const kinetic{0.5 * reduced * hitVelocity * hitVelocity};
	return std::format("{} {:.1f} t {}, {} end crushed {:.2f} m, gives at {:.0f} kN; {} {:.1f} t {}, {} end crushed {:.2f} m, gives at {:.0f} kN; force {:.0f} kN, springs {:.0f} kN, "
	                   "closing at {:.1f} km/h at the start of the step; energy {:.0f} kJ of the motion and {:.0f} kJ in the buffers, past the {:.0f} kJ they take in, "
	                   "{:.0f} kJ crushed in the contact",
	                   vehicle.Name, vehicle.totalMass / 1000.0, kind_name(vehicle.collision_kind()), end_name(end), coupler.crush, curve.force(coupler.crush) / 1000.0, other.Name,
	                   other.totalMass / 1000.0, kind_name(other.collision_kind()), end_name(otherEnd), otherCoupler.crush,
	                   otherCurve.force(otherCoupler.crush) / 1000.0, hit.force / 1000.0, input.springs / 1000.0, input.start_velocity * 3.6, kinetic / 1000.0,
	                   coupler.contact.absorbed() / 1000.0, capacity / 1000.0, coupler.contact.crush_work() / 1000.0);
}

void physics::Vehicle::CrushHit::logCrushed(Vehicle const &crushedVehicle, VehicleEnd const crushedEnd, double const before, double const after) const
{
	if (before < collision::crush_mark && after >= collision::crush_mark)
	{
		ErrorLog(std::format("Bad driving: {} and {} collided at {:.0f} km/h, the {} end of {} crushed ({})", vehicle.Name, other.Name, closing * 3.6, end_name(crushedEnd), crushedVehicle.Name, describe()));
	}
}

void physics::Vehicle::CrushHit::crushEnds()
{
	auto const before{coupler.crush};
	auto const otherbefore{otherCoupler.crush};
	coupler.crush += hit.crush1;
	otherCoupler.crush += hit.crush2;
	logCrushed(vehicle, end, before, coupler.crush);
	logCrushed(other, otherEnd, otherbefore, otherCoupler.crush);
	// the bodies shorter by it, off the track
	vehicle.OffTrack.crushed(vehicle.Couplers[VehicleEnd::front].crush, vehicle.Couplers[VehicleEnd::rear].crush);
	other.OffTrack.crushed(other.Couplers[VehicleEnd::front].crush, other.Couplers[VehicleEnd::rear].crush);
}

// the crushed headstock tears off the draw gear, with the brake hose: both parts of the train brake in emergency.
// the coupler of an end not coupled is gone as well, it doesn't couple any more
void physics::Vehicle::CrushHit::tearCouplers()
{
	if (coupler.CouplingFlag != Coupling::none && std::max(coupler.crush, otherCoupler.crush) >= collision::draw_gear_crush)
	{
		auto const hose{coupler.CouplingFlag.HasAll(Coupling::brakeHose)};
		vehicle.damage_coupler(end);
		if (hose)
		{
			other.brakes.alarmChain = true;
		}
	}
	else if (coupler.CouplingFlag == Coupling::none)
	{
		if (coupler.crush >= collision::draw_gear_crush && false == coupler.broken)
		{
			vehicle.damage_coupler(end);
		}
		if (otherCoupler.crush >= collision::draw_gear_crush && false == otherCoupler.broken)
		{
			other.damage_coupler(otherEnd);
		}
	}
}

std::string physics::Vehicle::CrushHit::describeClimb(collision::override_input const &climb, Vehicle const &climber, Vehicle const &climbed) const
{
	// the one off the rails already sits lower
	std::string offrails;
	if (climb.derailed1 != climb.derailed2)
	{
		offrails = std::format(", {} off the rails", climb.derailed1 ? vehicle.Name : other.Name);
	}
	return std::format("{} rode up onto {} at {:.0f} km/h, the ends crushed by {:.2f} m, buffers at {:.0f} / {:.0f} mm{}, anticlimbers {} / {} ({})", climber.Name, climbed.Name, closing * 3.6,
	                   coupler.crush + otherCoupler.crush, climb.height1 * 1000.0, climb.height2 * 1000.0, offrails, climb.anticlimber1 ? "yes" : "no",
	                   climb.anticlimber2 ? "yes" : "no", describe());
}

// the end crushed deep enough lets one vehicle climb onto the other one
void physics::Vehicle::CrushHit::climbOver()
{
	auto const climb{climbing(coupler.crush, otherCoupler.crush)};
	auto const climbed{collision::override_of(climb)};
	if (climbed.first)
	{
		vehicle.derail_in_collision(COLLISION_OVERRIDE, describeClimb(climb, vehicle, other));
	}
	if (climbed.second)
	{
		other.derail_in_collision(COLLISION_OVERRIDE, describeClimb(climb, other, vehicle));
	}
}

// an end crushed back to its running gear tears the body off its bogie, off the rails it lifts or sinks to; the ET22
// of Szczekociny with its cab gone lay beside its bogies (PKBWK 1/2013)
void physics::Vehicle::CrushHit::tearBodyOff(Vehicle &tornVehicle, VehicleEnd const tornEnd) const
{
	auto const reach{running_gear_crush(tornVehicle, tornEnd)};
	if (false == reach.has_value() || tornVehicle.Couplers[tornEnd].crush < *reach)
	{
		return;
	}
	tornVehicle.derail_in_collision(COLLISION_OVERRIDE, std::format("its {} end crushed by {:.2f} m at {:.0f} km/h, into its running gear {:.2f} m behind the headstock: the body torn off it ({})",
	                                                                end_name(tornEnd), tornVehicle.Couplers[tornEnd].crush, closing * 3.6, *reach, describe()));
}

bool physics::Vehicle::crush_hit(VehicleEnd const End, double const dt)
{
	auto &thiscoupler{Couplers[End]};
	auto *othervehicle{Neighbours[End].vehicle->physics};
	auto const otherend{Neighbours[End].FacingEnd()};
	auto &othercoupler{othervehicle->Couplers[otherend]};

	auto const physical{coupler_physics_at(End)};
	// the buffers pressed all the way, not the draw gear pulled all the way, and the pair still closing in
	auto const buffers{physical ? thiscoupler.physics_state.stop < 0 : thiscoupler.Dist < 0.0};
	auto const closing{-CouplerVelocityDifference(End, *othervehicle, otherend) * DirF(End)};
	if (false == Global.crash_damage || false == buffers || closing <= 0.0)
	{
		// the hit is over, the next one is another one for the monitor
		thiscoupler.crush_monitored = false;
		othercoupler.crush_monitored = false;
		return false;
	}
	CrushHit pair{*this, *othervehicle, End, otherend, thiscoupler, othercoupler, closing};
	if (pair.putDownInside(dt))
	{
		return false;
	}
	// parting at the start of the step: what closes the pair in now is the knock of a hit of either vehicle in the step,
	// or of the vehicles inside each other next to it, not a hit of this pair. the legacy collision takes it; a pair
	// still closing in at the start of the next step is a hit
	if (thiscoupler.closing < 0.0)
	{
		return false;
	}
	pair.findWalls();
	if (pair.wall && pair.otherWall)
	{
		return false;
	}
	pair.solve(physical, dt);
	if (Global.collisions == global_settings::collision_model::monitor)
	{
		pair.tellMonitored();
		return false;
	}
	if (false == pair.hit.crushing)
	{
		pair.takeElastic(dt);
		return false;
	}
	pair.pushApart();
	pair.crushEnds();
	pair.tearCouplers();
	pair.climbOver();
	pair.tearBodyOff(*this, End);
	pair.tearBodyOff(*othervehicle, otherend);
	return true;
}

void physics::Vehicle::check_pushed_off(double const dt, double const Distance)
{
	if (Global.collisions != global_settings::collision_model::physical || false == Global.crash_damage || DamageFlag.HasAll(VehicleDamage::derailed) || false == TestFlag(CategoryFlag, 1) ||
	    DebugModeFlag)
	{
		pushed_off_monitor.reset();
		return;
	}
	collision::pushed_vehicle vehicle;
	vehicle.mass = totalMass - mred;
	vehicle.axles = nAxles > 0 ? nAxles : 4;
	vehicle.length = Dim.L;
	vehicle.pivots = bDist;
	vehicle.axle_base = aDist > 0.0 ? aDist : bDist;

	auto climbs{false};
	auto distance{0.0};
	auto lifted{false};
	auto duration{0.0};
	auto worst{0.0};
	auto worstforce{0.0};
	auto worstend{VehicleEnd::front};
	for (auto const end : VehicleEnds)
	{
		if (auto const *other{Neighbours[end].vehicle}; other == nullptr)
		{
			continue;
		}
		auto const &coupler{Couplers[end]};
		collision::pushed_end pushed;
		pushed.other_length = Neighbours[end].other_length;
		pushed.crush = coupler.crush;
		// the steady push of the springs over the step, or the peak of a hit for as long as it lasted: the flange climbs
		// over the distance the wheels rolled meanwhile, a wheel lifted off the rail goes in a short time, rolling or not
		for (auto const &[force, time] : {std::pair{compression_at(coupler, end), dt}, std::pair{coupler.hit_force, coupler.hit_duration}})
		{
			pushed.force = force;
			auto const wheel{collision::pushed_forces(vehicle, pushed, RunningShape.R)};
			auto const ratio{wheel.ratio()};
			if (ratio < derailment::climbing_limit)
			{
				continue;
			}
			climbs = true;
			distance = std::max(distance, Distance * std::clamp(time / std::max(dt, 1e-9), 0.0, 1.0));
			if (wheel.lifted())
			{
				lifted = true;
				duration = std::max(duration, time);
			}
			if (ratio > worst)
			{
				worst = ratio;
				worstforce = force;
				worstend = end;
			}
		}
	}
	if (pushed_off_monitor.update(climbs, distance, lifted, duration))
	{
		using enum VehicleEnd;
		derail_in_collision(COLLISION_PUSHED_OFF, std::format("{:.0f} kN pressing its {} end in, {}, at {:.0f} km/h, curve radius {:.0f} m: Y/Q {:.2f} ({:.1f} t {}, {} axles, "
		                                                      "springs {:.0f} / {:.0f} kN, hits {:.0f} / {:.0f} kN, crushed {:.2f} / {:.2f} m)",
		                                                      worstforce / 1000.0, end_name(worstend),
		                                                      lifted ? std::format("its wheels lifted off the rail for {:.3f} s", pushed_off_monitor.time())
		                                                             : std::format("the flange climbing over {:.2f} m", pushed_off_monitor.distance()),
		                                                      Vel, std::abs(RunningShape.R), std::min(worst, 99.0),
		                                                      vehicle.mass / 1000.0, kind_name(collision_kind()), vehicle.axles, compression_at(Couplers[front], front) / 1000.0,
		                                                      compression_at(Couplers[rear], rear) / 1000.0, Couplers[front].hit_force / 1000.0, Couplers[rear].hit_force / 1000.0,
		                                                      Couplers[front].crush, Couplers[rear].crush));
	}
}
namespace
{


// the end as it was built (physics.collisions new): not crushed, and nothing of a contact or a hit kept
void restore_end(TCoupling &Coupler)
{
	Coupler.crush = 0.0;
	Coupler.contact.reset();
	Coupler.hit_handled = false;
	Coupler.hit_force = 0.0;
	Coupler.hit_duration = 0.0;
	Coupler.since_crush = std::numeric_limits<double>::infinity();
	Coupler.crush_monitored = false;
	Coupler.inside_reported = false;
	Coupler.met = nullptr;
}

// the coupler as good as new, its end with it (the crush that tore the draw gear off), the vehicle without the coupler
// damage (and the emergency braking of the torn brake hose) once neither of its couplers is broken
void repair(physics::Vehicle &Vehicle, TCoupling &Coupler)
{
	Coupler.broken = false;
	Coupler.stretch_duration = 0.f;
	Coupler.physics_state.couple();
	restore_end(Coupler);
	if (Vehicle.Couplers[VehicleEnd::front].broken || Vehicle.Couplers[VehicleEnd::rear].broken)
	{
		return;
	}
	Vehicle.DamageFlag.Clear(VehicleDamage::coupling);
	// either vehicle of the pair may have been braking through the torn hose
	Vehicle.brakes.alarmChain = false;
}

} // namespace

bool physics::Vehicle::repair_coupler(VehicleEnd const End)
{
	auto &thiscoupler{Couplers[End]};
	if (false == thiscoupler.broken)
	{
		return false;
	}
	repair(*this, thiscoupler);
	// the other half of the coupling, which may be the vehicle flagged with the damage
	if (auto *other{thiscoupler.Connected}; other != nullptr && other->Couplers[thiscoupler.ConnectedNr].broken)
	{
		repair(*other, other->Couplers[thiscoupler.ConnectedNr]);
	}
	WriteLog(std::format("Coupler of {} repaired, at its {} end", Name, End == VehicleEnd::front ? "front" : "rear"));
	return true;
}

static_assert(derailment::track_damage::railwear == dtrack_railwear && derailment::track_damage::freerail == dtrack_freerail && derailment::track_damage::thinrail == dtrack_thinrail &&
              derailment::track_damage::railbend == dtrack_railbend);

double physics::Vehicle::centre_of_gravity() const
{
	auto const kind{EngineType == TEngineType::None ? derailment::vehicle_class::unpowered : derailment::vehicle_class::powered};
	auto const empty{CentreOfGravity > 0.0 ? CentreOfGravity : derailment::default_centre_of_gravity(Dim.H, kind)};
	auto const loadmass{totalMass - emptyMass - mred};
	auto const loadshare{maxLoad > 0.f ? loadAmount / maxLoad : 1.0};
	return derailment::loaded_centre_of_gravity(empty, emptyMass, loadmass, loadshare, Floor, Dim.H);
}

derailment::vehicle_state physics::Vehicle::DerailmentState() const
{
	derailment::vehicle_state vehicle;
	vehicle.mass = totalMass - mred;
	vehicle.axles = nAxles > 0 ? nAxles : 4;
	vehicle.length = Dim.L;
	vehicle.axle_base = aDist > 0.0 ? aDist : bDist;
	vehicle.centre_of_gravity = centre_of_gravity();
	return vehicle;
}

void physics::Vehicle::check_derailment(TTrackShape const &Shape, TTrackParam const &Track, double const Distance)
{
	if (DamageFlag.HasAll(VehicleDamage::derailed) || false == TestFlag(CategoryFlag, 1) || DebugModeFlag)
	{
		derailment_monitor.reset();
		return;
	}
	// standing still, with nothing held over a distance: the criteria have nothing to go on (derailment::monitor::idle())
	if (Distance == 0.0 && derailment_monitor.idle())
	{
		return;
	}
	auto vehicle{DerailmentState()};
	for (auto const end : VehicleEnds)
	{
		if (auto const *other{Neighbours[end].vehicle}; other == nullptr)
		{
			continue;
		}
		// the force of the coupling, or of the buffers touching, along this vehicle: forwards at the front pulls
		vehicle.ends[NumberOf(end)].compression = (end == VehicleEnd::front ? -1.0 : 1.0) * Couplers[end].CForce;
		vehicle.ends[NumberOf(end)].other_length = Neighbours[end].other_length;
	}
	derailment::track_state track;
	track.radius = Shape.R;
	track.cant = Shape.dHrail;
	track.gauge = TrackW;
	track.uneven_curvature = Shape.uneven_curvature;
	track.uneven_cross = Shape.uneven_cross;
	track.buckle_curvature = Shape.buckle_curvature;
	track.damage = Track.DamageFlag;

	auto const verdict{derailment_monitor.update(vehicle, track, travelSpeed, Distance)};
	if (verdict.result == derailment::outcome::none)
	{
		return;
	}
	auto const physical{Global.derailment == global_settings::derailment_model::physical};
	// physics.derailment.trustlimits: on a track whose limit the curve alone doesn't take, a defect of the scenery, the
	// curve and the couplings derail nothing under its trusted speed (derailment.h)
	auto const trusted{physical && Global.derailment_trust_limits &&
	                   derailment::limited_verdict(verdict, derailment::limit_answers_for(verdict, vehicle, track, travelSpeed, Track.Velmax), travelSpeed, Track.Velmax).result ==
	                       derailment::outcome::none};
	if (physical && false == trusted)
	{
		derail(verdict, vehicle, track, Track.Name);
		return;
	}
	// physics.derailment monitor: the legacy draw decides, the log tells what the criteria would do; or the verdict held
	// back. once on a track
	if (derailment_reported.has_value() && *derailment_reported == Track.Name)
	{
		return;
	}
	derailment_reported = Track.Name;
	++derailmentreportsValue;
	auto const trackname{Track.Name != nullptr ? *Track.Name : std::string{}};
	WriteLog(trusted ? "derailment monitor: data: " + Name + " " + derailment::held_back_report(verdict, vehicle, track, travelSpeed, Track.Velmax, trackname)
	                 : "derailment monitor: " + Name + " " + derailment::report(verdict, vehicle, track, travelSpeed, trackname));
}

void physics::Vehicle::derail(derailment::verdict const &Verdict, derailment::vehicle_state const &Vehicle, derailment::track_state const &Track, std::string const *TrackName)
{
	if (false == DamageFlag.Set(VehicleDamage::derailed))
	{
		return;
	}
	derailOutcome = Verdict.result;
	derailCause = Verdict.result == derailment::outcome::overturned ? derail_motion::cause::overturned : derail_motion::cause::off_rails;
	noteDerailment(reason_of(Verdict, Track));
	// out of the curve; a buckle bending the line against the curve more than the curve does throws it into the curve
	derailAcceleration = std::abs(Track.radius) > 1e-3 && derailment::line_curvature(Track) < 0.0 ? -Verdict.acceleration : Verdict.acceleration;
	derailSide = 0;
	eventFlag = true;
	MainSwitch(false, range_t::local);
	// the brake hoses tear: the brake pipe vents and the rest of the train brakes in emergency
	tear_brake_hoses(*this);
	ErrorLog("Bad driving: " + Name + " " + derailment::report(Verdict, Vehicle, Track, travelSpeed, TrackName != nullptr ? *TrackName : std::string{}));
	if (Track.buckle_curvature != 0.0)
	{
		ErrorLog(std::format("Bad driving: {} derailed on buckled track, the buckle bending the line by 1/{:.0f} m {} the curve", Name, 1.0 / std::abs(Track.buckle_curvature),
		                     Track.buckle_curvature > 0.0 ? "with" : "against"));
	}
}

void physics::Vehicle::rerail()
{
	DamageFlag.Clear(VehicleDamage::derailed);
	// the brake hoses its derailment tore (tear_brake_hoses()) are whole again; the ones of a broken coupler wait for the
	// repair of the coupler
	if (derailOutcome != derailment::outcome::none && std::ranges::none_of(Couplers, [](auto const &Coupler) { return Coupler.broken; }))
	{
		brakes.alarmChain = false;
	}
	derailOutcome = derailment::outcome::none;
	derailedBy = derailment::reason::none;
	derailVelocity = 0.0;
	// and back on the track; what derailed it before has no say in how it leaves the track the next time
	OffTrack.reset();
	derailCause = derail_motion::cause::off_rails;
	derailAcceleration = 0.0;
	derailSide = 0;
	derailment_monitor.reset();
	derailmentDistance = 0.0;
	derailment_reported.reset();
	// nor derailed in a collision
	collisionDerail = NONE;
	pushed_off_monitor.reset();
	// back on the axis of the track, which the derailment shifted the vehicle off aside and down (a road vehicle keeps
	// its place on the road)
	if (TestFlag(CategoryFlag, 1))
	{
		offsetTrackH = 0.0;
		offsetTrackV = 0.0;
	}
	// a derailed vehicle which stopped sleeps (Global.physics_sleepheld) with the friction of the derailment in FStand and
	// where the derailment put it, until something wakes it: the physics on, for the friction of the rails and its place on
	// them. it is put back by a command (resetconsist, SetDamage) or by the road spawner, which sets it going anyway
	switch_physics(true, wake_cause::command);
}

void physics::Vehicle::repair_damage()
{
	DamageFlag = {};
	// with what they did to the delays and the compressor, not the flags alone
	SetEquipmentFaults({});
	wheelFlat = 0.0;
	brakes.alarmChain = false;
	// the crushed ends rebuilt, and the couplers torn apart good for coupling again
	for (auto &coupler : Couplers)
	{
		// with the other half of a torn coupling, as in repair_coupler(): the vehicle it is on may be in the other part of the train,
		// which isn't repaired, and the two wouldn't couple again
		if (auto *other{coupler.Connected}; coupler.broken && other != nullptr && other->Couplers[coupler.ConnectedNr].broken)
		{
			repair(*other, other->Couplers[coupler.ConnectedNr]);
		}
		restore_end(coupler);
		coupler.broken = false;
		coupler.stretch_duration = 0.f;
	}
	rerail();
}

void physics::Vehicle::Derail(DerailReason const Reason)
{
	if (false == DamageFlag.Set(VehicleDamage::derailed))
	{
		return;
	}
	noteDerailment(reason_of(Reason));
	eventFlag = true;
	MainSwitch(false, range_t::local);

	auto const velocity{travelSpeed};
	accS *= 0.65;
	travelSpeed *= 0.65;
	// physics.collisions new: the vehicles coupled to it lose the speed with it. the cut in a step stands for the
	// train coming to a stop with the vehicle; the coupled ones keeping their speed would run into it at a third of
	// the speed of the train, and crush their ends and ride up onto it for a hit no train had
	if (Global.collisions == global_settings::collision_model::physical && TestFlag(CategoryFlag, 1))
	{
		change_train_velocity(travelSpeed - velocity);
	}
	RunningShape.R = 0;
	if (Vel < 5.0)
	{
		// HACK: prevent permanent axle spin in static vehicle after a collision
		nrotValue = 0.0;
		slippingWheels = false;
		// the wheelsets of AdhesionModel=Polach as well
		wheelsetAdhesion.Reset();
	}
	// physics.derailment new: off the end of the track the vehicle runs on straight on its wheels, sliding on the
	// ground as the vehicles the criteria derail do, and its brake hoses tear
	if (Reason == END_OF_TRACK && Global.derailment == global_settings::derailment_model::physical && TestFlag(CategoryFlag, 1))
	{
		derailOutcome = derailment::outcome::off_rails;
		derailCause = derail_motion::cause::end_of_track;
		derailAcceleration = 0.0;
		derailSide = 0;
		tear_brake_hoses(*this);
	}

	log_derailment(Name, Reason);
}

void physics::Vehicle::noteDerailment(derailment::reason const Reason)
{
	derailedBy = Reason;
	derailVelocity = std::abs(travelSpeed) * 3.6;
}

bool physics::Vehicle::leaves_track() const
{
	if (Global.derailment != global_settings::derailment_model::physical || false == DamageFlag.HasAll(VehicleDamage::derailed) || derailOutcome == derailment::outcome::none ||
	    OffTrack.active())
	{
		return false;
	}
	// of the road vehicles only the wrecks of the road collisions leave their lanes
	if (false == TestFlag(CategoryFlag, 1))
	{
		return derailCause == derail_motion::cause::road;
	}
	// one that climbed onto another one (or got its body torn off its bogie) is carried along the line by the underframe it
	// rides on for as long as the ends of the pair crush on: it goes its own way once nothing closes in on a crushed end.
	// a body off the track meets the others as a rigid one, which stopped the EP09 of Szczekociny within a metre
	auto const crushing = [this](VehicleEnd const End) {
		auto const *other{Neighbours[End].vehicle};
		return other != nullptr && false == Neighbours[End].off_track && Couplers[End].crush > 0.0 && Couplers[End].closing > collision::carried_closing;
	};
	return collisionDerail != COLLISION_OVERRIDE || std::ranges::none_of(VehicleEnds, crushing);
}

void physics::Vehicle::DerailFlank(int const Side, double const Acceleration, std::string const &Why)
{
	if (false == DamageFlag.Set(VehicleDamage::derailed))
	{
		return;
	}
	// upright, the flange climbed the rail the push across took it over; physics.derailment new: off the track to that side
	derailOutcome = derailment::outcome::off_rails;
	derailCause = derail_motion::cause::pulled_off;
	derailAcceleration = Acceleration;
	derailSide = Side;
	noteDerailment(derailment::reason::flank_collision);
	eventFlag = true;
	MainSwitch(false, range_t::local);
	if (Vel < 5.0)
	{
		// HACK: prevent permanent axle spin in static vehicle after a collision
		nrotValue = 0.0;
		slippingWheels = false;
		// the wheelsets of AdhesionModel=Polach as well
		wheelsetAdhesion.Reset();
	}
	// the brake hoses tear: the brake pipe vents and the rest of the train brakes in emergency
	tear_brake_hoses(*this);
	derailment_monitor.reset();
	pushed_off_monitor.reset();
	ErrorLog(std::format("Bad driving: {} derailed in a flank collision, {}", Name, Why));
}

void physics::Vehicle::WreckOnRoad(std::string_view const Why)
{
	if (false == DamageFlag.Set(VehicleDamage::derailed))
	{
		return;
	}
	if (Global.derailment == global_settings::derailment_model::physical)
	{
		derailOutcome = derailment::outcome::off_rails;
		derailCause = derail_motion::cause::road;
	}
	derailAcceleration = 0.0;
	derailSide = 0;
	noteDerailment(derailment::reason::road_collision);
	eventFlag = true;
	MainSwitch(false, range_t::local);
	derailment_monitor.reset();
	pushed_off_monitor.reset();
	ErrorLog(std::format("Bad driving: {} wrecked in a road collision, {}", Name, Why));
}

bool physics::Vehicle::RoadWreck() const
{
	return DamageFlag.HasAll(VehicleDamage::derailed) && derailedBy == derailment::reason::road_collision;
}

void physics::Vehicle::CrushEnd(VehicleEnd const End, double const Depth, std::string_view const Why)
{
	auto &crush{Couplers[End].crush};
	auto const crushed{std::min(crush + std::max(Depth, 0.0), crush_curve_at(End).limit)};
	if (crushed <= crush)
	{
		return;
	}
	crush = crushed;
	ErrorLog(std::format("Bad driving: the {} end of {} crushed to {:.2f} m in a road collision, {}", End == VehicleEnd::front ? "front" : "rear", Name, crush, Why));
}

double physics::Vehicle::EndGivesAt(VehicleEnd const End) const
{
	return crush_curve_at(End).force(Couplers[End].crush);
}

void physics::Vehicle::pull_off(int const Side, double const Acceleration, std::string const &Why)
{
	if (Global.derailment != global_settings::derailment_model::physical || false == DamageFlag.Set(VehicleDamage::derailed))
	{
		return;
	}
	// upright, its flange climbs the rail the coupling pulls it over
	derailOutcome = derailment::outcome::off_rails;
	derailCause = derail_motion::cause::pulled_off;
	derailAcceleration = Acceleration;
	derailSide = Side;
	noteDerailment(derailment::reason::pulled_off);
	eventFlag = true;
	MainSwitch(false, range_t::local);
	tear_brake_hoses(*this);
	derailment_monitor.reset();
	ErrorLog(std::format("Bad driving: {} pulled off the track by the vehicle coupled to it, {}", Name, Why));
}
