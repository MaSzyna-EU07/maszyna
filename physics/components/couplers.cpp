/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// attaching and detaching, the forces in the couplers and the automatic coupling

#include "stdafx.h"
#include "physics/vehicle.h"
#include "vehicle/DynObj.h"
#include "utilities/globalsimulation.h"
#include "utilities/Logs.h"
#include <algorithm>
#include <cmath>
#include <format>
#include <utility>
#include <vector>
#include "physics/components/internal.h"
#include "world/worldgeometry.h"

// Ra: tu należy przenosić funcje z physics.pas, które nie są z niego wywoływane.
// Jeśli jakieś zmienne nie są używane w physics.pas, też można je przenosić.
// Przeniesienie wszystkiego na raz zrobiło by zbyt wielki chaos do ogarnięcia.

const double dEpsilon = 0.01; // 1cm (zależy od typu sprzęgu...)

double physics::Vehicle::Distance(const TLocation &Loc1, const TLocation &Loc2, const TDimension &Dim1, const TDimension &Dim2)
{ // zwraca odległość pomiędzy pojazdami (Loc1) i (Loc2) z uwzględnieneim ich długości (kule!)
	// on a curved body (world.planet) the vertical isn't the Z of the location, so the distance is taken in all three axes; on the
	// plane in the plan, as it always was
	if (world_geometry::current_body().curved())
		return glm::length(glm::dvec3{Loc2.X - Loc1.X, Loc1.Y - Loc2.Y, Loc2.Z - Loc1.Z}) - 0.5 * (Dim2.L + Dim1.L);
	return hypot(Loc2.X - Loc1.X, Loc1.Y - Loc2.Y) - 0.5 * (Dim2.L + Dim1.L);
};

double physics::Vehicle::CouplerDist(physics::Vehicle const *Left, physics::Vehicle const *Right)
{ // obliczenie odległości pomiędzy sprzęgami (kula!)
	return Distance(Left->location, Right->location, Left->Dim, Right->Dim); // odległość pomiędzy sprzęgami (kula!)
};

bool physics::Vehicle::Attach(int ConnectNo, int ConnectToNr, physics::Vehicle *ConnectTo, CouplingSet CouplingType, bool Enforce, bool Audible)
{ // łączenie do swojego sprzęgu (ConnectNo) pojazdu (ConnectTo) stroną (ConnectToNr)
	// Ra: zwykle wykonywane dwukrotnie, dla każdego pojazdu oddzielnie
	// Ra: trzeba by odróżnić wymóg dociśnięcia od uszkodzenia sprzęgu przy podczepianiu AI do składu

	if (ConnectTo == nullptr || CouplingType == Coupling::none)
	{
		return false;
	}

	auto &thiscoupler{Couplers[ConnectNo]};
	auto const otherend{ConnectToNr != 2 ? ConnectToNr : thiscoupler.ConnectedNr};
	auto &othercoupler = ConnectTo->Couplers[otherend];
	auto const distance{CouplerDist(this, ConnectTo) - (thiscoupler.adapter_length + othercoupler.adapter_length)};


	if (auto const couplercheck{Enforce || (distance <= dEpsilon && thiscoupler.type() != TCouplerType::NoCoupler && thiscoupler.type() == othercoupler.type())}; false == couplercheck)
	{
		return false;
	}

	// no multiple-unit control between an electric and a diesel locomotive, whoever asks for it: the scenario, the AI
	// or the player (eu07/maszyna#520)
	if (auto const compatible{CompatibleCoupling(static_cast<VehicleEnd>(ConnectNo), *ConnectTo, static_cast<VehicleEnd>(otherend), CouplingType)}; compatible != CouplingType)
	{
		WriteLog(std::format(R"(Vehicles "{}" and "{}" can't share their control, coupled without the control connection)", Name, ConnectTo->Name));
		CouplingType = compatible;
		if (CouplingType == Coupling::none)
		{
			return false;
		}
	}

	// stykaja sie zderzaki i kompatybilne typy sprzegow, chyba że łączenie na starcie
	if (thiscoupler.CouplingFlag == Coupling::none)
	{
		// a new coupling: the play of the coupling as set up anew, without the stretch of the one before
		thiscoupler.physics_state.couple();
		othercoupler.physics_state.couple();
		// jeśli wcześniej nie było połączone, ustalenie z której strony rysować sprzęg
		thiscoupler.Render = true; // tego rysować
		othercoupler.Render = false; // a tego nie
	}
	auto const couplingchange{CouplingType ^ thiscoupler.CouplingFlag};
	thiscoupler.Connected = ConnectTo;
	thiscoupler.CouplingFlag = CouplingType; // ustawienie typu sprzęgu
	if (ConnectToNr != 2)
	{
		thiscoupler.ConnectedNr = ConnectToNr; // 2=nic nie podłączone
	}
	othercoupler.Connected = this;
	othercoupler.CouplingFlag = CouplingType;
	othercoupler.ConnectedNr = ConnectNo;

	if (true == Audible && false == couplingchange.Empty())
	{
		// set sound event flag
		int soundflag{sound::none};
		std::vector<std::pair<Coupling, int>> const soundmappings = {{Coupling::coupler, sound::attachcoupler},   {Coupling::brakeHose, sound::attachbrakehose},
		                                                               {Coupling::mainHose, sound::attachmainhose}, {Coupling::control, sound::attachcontrol},
		                                                               {Coupling::gangway, sound::attachgangway},   {Coupling::heating, sound::attachheating}};
		for (auto const &[mappingcoupling, mappingsound] : soundmappings)
		{
			if (couplingchange.HasAny(mappingcoupling))
			{
				soundflag |= mappingsound;
			}
		}
		SetFlag(thiscoupler.sounds, soundflag);
	}

	return true;
}

int physics::Vehicle::DettachStatus(int ConnectNo)
{ // Ra: sprawdzenie, czy odległość jest dobra do rozłączania
	// powinny być 3 informacje: =0 sprzęg już rozłączony, <0 da się rozłączyć. >0 nie da się rozłączyć
	if (!Couplers[ConnectNo].Connected)
		return 0; // nie ma nic, to rozłączanie jest OK
	if (false == Couplers[ConnectNo].CouplingFlag.HasAny(Coupling::coupler))
		return -Couplers[ConnectNo].CouplingFlag.Bits(); // hak nie połączony - rozłączanie jest OK
	if (DamageFlag.HasAll(VehicleDamage::coupling))
		return -Couplers[ConnectNo].CouplingFlag.Bits(); // hak urwany - rozłączanie jest OK
	//    CouplerDist(ConnectNo);
	if (Couplers[ConnectNo].type() != TCouplerType::Screw || Neighbours[ConnectNo].distance < 0.01)
		return -Couplers[ConnectNo].CouplingFlag.Bits(); // można rozłączać, jeśli dociśnięty
	return Neighbours[ConnectNo].distance > 0.2 ? -Couplers[ConnectNo].CouplingFlag.Bits() : Couplers[ConnectNo].CouplingFlag.Bits();
};

bool physics::Vehicle::Dettach(int ConnectNo)
{ // rozlaczanie
	using Coupling::coupler;
	using Coupling::brakeHose;
	using Coupling::mainHose;
	using Coupling::control;
	using Coupling::gangway;
	using Coupling::heating;

	auto &thiscoupler{Couplers[ConnectNo]};
	auto &othervehicle{thiscoupler.Connected};

	if (othervehicle == nullptr)
	{
		return true;
	} // nie ma nic, to odczepiono

	auto &othercoupler{othervehicle->Couplers[thiscoupler.ConnectedNr]};
	auto couplingchange{thiscoupler.CouplingFlag}; // presume we'll uncouple all active flags
	auto const couplingstate{DettachStatus(ConnectNo)}; // stan sprzęgu
	if (couplingstate < 0)
	{
		// gdy scisniete zderzaki, chyba ze zerwany sprzeg (wirtualnego nie odpinamy z drugiej strony)
		std::tie(othercoupler.Connected, othercoupler.ConnectedNr, othercoupler.CouplingFlag) = std::make_tuple(nullptr, -1, Coupling::none);
		std::tie(thiscoupler.Connected, thiscoupler.ConnectedNr, thiscoupler.CouplingFlag) = std::make_tuple(nullptr, -1, Coupling::none);
	}
	else if (couplingstate > 0)
	{ // odłączamy węże i resztę, pozostaje sprzęg fizyczny, który wymaga dociśnięcia (z wirtualnym nic)
		thiscoupler.CouplingFlag &= coupler;
		othercoupler.CouplingFlag &= coupler;
	}
	// set sound event flag
	couplingchange ^= thiscoupler.CouplingFlag; // remaining bits were removed from coupling
	if (false == couplingchange.Empty())
	{
		int soundflag{sound::detach}; // HACK: use detach flag to indicate removal of listed coupling
		std::vector<std::pair<Coupling, int>> const soundmappings = {{coupler, sound::attachcoupler},   {brakeHose, sound::attachbrakehose},
		                                                               {mainHose, sound::attachmainhose}, {control, sound::attachcontrol},
		                                                               {gangway, sound::attachgangway},   {heating, sound::attachheating}};
		for (auto const &[mappingcoupling, mappingsound] : soundmappings)
		{
			if (couplingchange.HasAny(mappingcoupling))
			{
				soundflag |= mappingsound;
			}
		}
		SetFlag(thiscoupler.sounds, soundflag);
	}

	return couplingstate < 0;
};

// *************************************************************************************************
// prędkość zbliżania się stykających się końców pojazdów przy zderzeniu, w km/h
// *************************************************************************************************
double physics::Vehicle::CollisionVelocity(VehicleEnd const End, physics::Vehicle const &Other, VehicleEnd const OtherEnd) const
{
	auto const velocitydifference{CouplerVelocityDifference(End, Other, OtherEnd)};
	// the front end closes in on the other vehicle when this one moves forward faster, the rear end when it's slower
	return (End == VehicleEnd::front ? velocitydifference : -velocitydifference) * 3.6; // m/s -> km/h
}

double physics::Vehicle::CouplerVelocityDifference(VehicleEnd const End, physics::Vehicle const &Other, VehicleEnd const OtherEnd) const
{
	// V runs along the vehicle's own axis, towards its front; the other vehicle's velocity is turned around when the
	// vehicles face each other (touch with the same ends)
	return travelSpeed - Other.travelSpeed * DirPatch(End, OtherEnd);
}

bool physics::Vehicle::AutomaticCouplingSafe(VehicleEnd const End, physics::Vehicle const &Other, VehicleEnd const OtherEnd) const
{
	return false == Global.crash_damage || CollisionVelocity(End, Other, OtherEnd) <= SafeCollisionVelocity;
}
namespace
{


// the kind of traction a vehicle's engine stands for, as far as its multiple-unit control goes
enum class traction_kind
{
	none,
	electric,
	diesel
};

traction_kind traction_of(TEngineType const Engine)
{
	using traction_kind::electric;
	using traction_kind::diesel;
	using enum TEngineType;
	switch (Engine)
	{
	case ElectricSeriesMotor:
	case ElectricInductionMotor:
		return electric;
	case DieselEngine:
	case DieselElectric:
		return diesel;
	default:
		return traction_kind::none;
	}
}

} // namespace

bool physics::Vehicle::ControlCouplingAllowed(VehicleEnd const End, physics::Vehicle const &Other, VehicleEnd const OtherEnd) const
{
	if (false == Global.control_coupling_engine_check)
	{
		return true;
	}
	// the same control system named on both couplers is the vehicle authors' word that they work together
	if (auto const &controltype{Couplers[End].control_type}; false == controltype.empty() && controltype == Other.Couplers[OtherEnd].control_type)
	{
		return true;
	}
	auto const traction{traction_of(EngineType)};
	auto const othertraction{traction_of(Other.EngineType)};
	return traction == traction_kind::none || othertraction == traction_kind::none || traction == othertraction;
}

CouplingSet physics::Vehicle::CompatibleCoupling(VehicleEnd const End, physics::Vehicle const &Other, VehicleEnd const OtherEnd, CouplingSet const CouplingType) const
{
	using Coupling::control;
	using Coupling::permanent;
	if (false == CouplingType.HasAny(control) || CouplingType.HasAny(permanent) || ControlCouplingAllowed(End, Other, OtherEnd))
	{
		return CouplingType;
	}
	return CouplingType.Without(control);
}

namespace
{

// the damping of a coupling and the force it is scaled by: of the coupler alone without a coupling
struct CouplingDamping
{
	double beta;
	double fmax;
};

// how much of the springs and of the damping of a coupling a step of the physics can follow, 1 all of it
struct CouplingShare
{
	double drawGear{1.0};
	double buffers{1.0};
	double damping{1.0};

	bool all() const { return drawGear >= 1.0 && buffers >= 1.0 && damping >= 1.0; }
};

// what the legacy force of the springs of a coupling is taken from
struct CouplingMotion
{
	double newDistance; // between the couplers after the step, negative with the buffers pressed in [m]
	double distDelta; // McZapkie-191103: poprawka na histereze
	double dirF; // DirF() of the end
	double dV; // CouplerVelocityDifference() of the end
	CouplingDamping damping;
	CouplingShare share;
};

// potentially generate sounds on clash or stretch
void couplerSounds(TCoupling &coupler, double const newDistance, double const dV, double const velocity)
{
	auto const absdV{std::abs(dV)};
	if (newDistance < 0.0 && coupler.Dist > newDistance && dV < -0.1 && false == coupler.has_adapter())
	{ // HACK: with adapter present we presume buffers won't clash
		// 090503: dzwieki pracy zderzakow
		SetFlag(coupler.sounds, absdV > 5.0 ? sound::bufferclash | sound::loud : sound::bufferclash);
	}
	else if (coupler.CouplingFlag != Coupling::none && newDistance > 0.001 && coupler.Dist <= 0.001 && absdV > 0.005 && velocity > 1.0)
	{
		// 090503: dzwieki pracy sprzegu
		SetFlag(coupler.sounds, absdV > 0.035 ? sound::couplerstretch | sound::loud : sound::couplerstretch);
	}
}

CouplingDamping couplingDamping(TCoupling const &coupler, TCoupling const &other)
{
	if (coupler.CouplingFlag == Coupling::none)
	{
		return {coupler.beta, (coupler.FmaxC + coupler.FmaxB) * CouplerTune};
	}
	// usrednij bo wspolny sprzeg
	return {0.5 * (coupler.beta + other.beta), 0.5 * (coupler.FmaxC + coupler.FmaxB + other.FmaxC + other.FmaxB) * CouplerTune};
}

// the mass of the vehicle that answers to one of its couplings: a vehicle coupled at both ends shares it between them
double massOnCoupling(physics::Vehicle const &vehicle)
{
	auto const coupled{std::ranges::count_if(vehicle.Couplers, [](auto const &coupler) { return coupler.CouplingFlag != Coupling::none; })};
	return vehicle.TotalMass() / static_cast<double>(std::max<std::ptrdiff_t>(1, coupled));
}

// the mass the relative motion of the two answers with
double reducedMass(physics::Vehicle const &vehicle, physics::Vehicle const &other)
{
	auto const mass{massOnCoupling(vehicle)};
	auto const othermass{massOnCoupling(other)};
	return mass * othermass / (mass + othermass);
}

// the share of the relative motion of a pair the damping may stop in a step
constexpr double dampingLimit{0.5};

// the springs and the damping come from the .fiz of the heavier vehicle as well. next to a vehicle of a few hundred kilograms,
// a hand cart on a locomotive, they are so stiff that the force of one step turns the motion of the pair around faster than it
// was, and the speeds grow without an end with every step. the force is kept to what a step of dt can follow. a pair of
// ordinary rail vehicles stays below that and gets all of its force
CouplingShare couplingShare(physics::Vehicle const &vehicle, TCoupling const &coupler, physics::Vehicle const &other, TCoupling const &otherCoupler, double const dt)
{
	// the share of the relative motion of the pair the springs may stop in a step
	constexpr double springLimit{0.25};

	if (false == TestFlag(vehicle.CategoryFlag, 1) || false == TestFlag(other.CategoryFlag, 1))
	{
		return {};
	}
	auto const reducedmass{reducedMass(vehicle, other)};
	auto const damping{couplingDamping(coupler, otherCoupler)};
	auto const share = [reducedmass](double const stopped, double const limit) { return stopped > limit * reducedmass ? limit * reducedmass / stopped : 1.0; };
	return {share((coupler.SpringKC + otherCoupler.SpringKC) / 2.0 * damping.beta * dt * dt, springLimit),
	        share((coupler.SpringKB + otherCoupler.SpringKB) / 2.0 * damping.beta * dt * dt, springLimit),
	        share(damping.fmax * damping.beta * dt, dampingLimit)};
}

// how far a coupling gives [m], and its damping
struct CouplingGive
{
	double buffers;
	double drawGear;
	CouplingDamping damping;
};

// what two road vehicles touching with no coupling between them share: the travel of the shorter of their two ends, and the
// damping of the softer one. with each end by its own data the pair pulled itself along, a van behind a small car from 50 to
// 75 km/h in 2 s. an end of CType=None has no damping: the mean of the two then, as in a coupled pair. the damping of a truck
// is kept to what a step of dt can follow on a car of a few hundred kilograms
CouplingGive roadContactGive(TCoupling const &ownEnd, TCoupling const &otherEnd, double const reducedmass, double const dt)
{
	auto const own{couplingDamping(ownEnd, otherEnd)};
	auto const others{couplingDamping(otherEnd, ownEnd)};
	auto const strength{own.fmax * own.beta};
	auto const otherstrength{others.fmax * others.beta};
	auto damping{otherstrength < strength ? others : own};
	if (strength <= 0.0 || otherstrength <= 0.0)
	{
		damping = {0.5 * (own.beta + others.beta), 0.5 * (own.fmax + others.fmax)};
	}
	if (auto const stopped{damping.fmax * damping.beta * dt}; stopped > dampingLimit * reducedmass)
	{
		damping.fmax *= dampingLimit * reducedmass / stopped;
	}
	return {std::min(ownEnd.DmaxB, otherEnd.DmaxB), std::min(ownEnd.DmaxC, otherEnd.DmaxC), damping};
}

// what the force on the end of the vehicle goes by
CouplingGive couplingGive(physics::Vehicle const &vehicle, TCoupling const &coupler, physics::Vehicle const &other, TCoupling const &otherCoupler, double const dt)
{
	if (coupler.CouplingFlag == Coupling::none && false == TestFlag(vehicle.CategoryFlag, 1) && false == TestFlag(other.CategoryFlag, 1))
	{
		return roadContactGive(coupler, otherCoupler, reducedMass(vehicle, other), dt);
	}
	return {coupler.DmaxB, coupler.DmaxC, couplingDamping(coupler, otherCoupler)};
}

// the force of the springs of both ends (springK, the sum of their stiffness, and the share of it) at the distance dist, damped
double springForce(double const springK, double const share, double const dist, CouplingMotion const &motion)
{
	auto const damped{motion.damping.fmax * motion.dV * motion.damping.beta * motion.share.damping};
	if (motion.distDelta > 0)
	{
		return -springK * dist / 2.0 * motion.dirF * share - damped;
	}
	return -springK * dist / 2.0 * motion.dirF * motion.damping.beta * share - damped;
}

// the coupler stretched: its force, and the collision check once it is stretched past the travel of both couplers
double draftForce(TCoupling &coupler, TCoupling const &other, CouplingMotion const &motion)
{
	auto const force{springForce(coupler.SpringKC + other.SpringKC, motion.share.drawGear, coupler.Dist, motion)};
	// liczenie sily ze sprezystosci sprzegu
	if (motion.newDistance > coupler.DmaxC + other.DmaxC)
	{
		// zderzenie
		coupler.CheckCollision = true;
	}
	return force;
}

// how far the buffers of the pair can be pressed in
double bufferTravel(TCoupling const &coupler, TCoupling const &other)
{
	return (coupler.has_adapter() || other.has_adapter() ? std::min(coupler.DmaxB, other.DmaxB) : // HACK: only take into account buffering ability of automatic coupler
	            coupler.DmaxB + other.DmaxB);
}

// the buffers pressed in: their force, and the collision check once they are pressed in past their travel
double bufferForce(TCoupling &coupler, TCoupling const &other, CouplingMotion const &motion, double const collisionDistance)
{
	auto const force{springForce(coupler.SpringKB + other.SpringKB, motion.share.buffers, coupler.Dist, motion)};
	// liczenie sily ze sprezystosci zderzaka
	if (-motion.newDistance > collisionDistance)
	{
		// zderzenie
		coupler.CheckCollision = true;
	}
	return force;
}

} // namespace

// *************************************************************************************************
// Q: 20160713
// Obliczanie sił dzialających na sprzęgach
// *************************************************************************************************
double physics::Vehicle::CouplerForce(VehicleEnd const End, double dt)
{
	if (coupler_physics_at(End))
	{
		return coupler_force_physical(End, dt);
	}

	auto &thiscoupler{Couplers[End]};
	auto *othervehicle{Neighbours[End].vehicle->physics};
	auto const otherend{Neighbours[End].FacingEnd()};
	auto const &othercoupler{othervehicle->Couplers[otherend]};

	auto const othervehiclemove{(othervehicle->moveLength * DirPatch(End, otherend))};
	auto const initialdistance{Neighbours[End].distance}; // odległość od sprzęgu sąsiada
	auto const distancedelta{(End == VehicleEnd::front ? othervehiclemove - moveLength : moveLength - othervehiclemove)};

	// the ends crushed for good (physics.collisions new, see collision.h) let the buffers meet that much closer
	auto const crushed{thiscoupler.crush + othercoupler.crush};
	// the moves within a frame count ten times, but for a pair too light for its springs, which they throw about
	auto const share{couplingShare(*this, thiscoupler, *othervehicle, othercoupler, dt)};
	auto const rawdistance{initialdistance + (share.all() ? 10.0 : 1.0) * distancedelta};
	auto const newdistance{rawdistance < 0.0 ? std::min(0.0, rawdistance + crushed) : rawdistance};

	auto const dV{CouplerVelocityDifference(End, *othervehicle, otherend)};
	couplerSounds(thiscoupler, newdistance, dV, Vel);

	thiscoupler.CheckCollision = false;
	thiscoupler.Dist = 0.0;

	double CF{0.0};

	if (thiscoupler.CouplingFlag == Coupling::none && initialdistance > 0.05)
	{ // arbitrary distance
		// potentially reset auto coupling lock
		thiscoupler.AutomaticCouplingAllowed = true;
	}

	if (thiscoupler.CouplingFlag != Coupling::none || initialdistance < 0)
	{

		auto const give{couplingGive(*this, thiscoupler, *othervehicle, othercoupler, dt)};
		thiscoupler.Dist = safe_clamp(newdistance, thiscoupler.has_adapter() ? 0 : -give.buffers, give.drawGear);

		CouplingMotion const motion{newdistance, std::abs(newdistance) - std::abs(thiscoupler.Dist), static_cast<double>(DirF(End)), dV, give.damping, share};

		if (newdistance > 0)
		{
			CF = draftForce(thiscoupler, othercoupler, motion);
			CouplerStretchCheck(End, CF, dt);
		}
		if (newdistance < 0)
		{
			auto const collisiondistance{bufferTravel(thiscoupler, othercoupler)};
			CF = bufferForce(thiscoupler, othercoupler, motion, collisiondistance);
			if (-newdistance >= std::min(collisiondistance, dEpsilon))
			{
				automatic_coupling(End, *othervehicle, otherend);
			}
		}
	}

	if (thiscoupler.CouplingFlag != Coupling::none)
	{
		// uzgadnianie prawa Newtona, on the coupler of the other vehicle this one is coupled with, along that vehicle's
		// axis: turned around once more when the vehicles face each other
		othervehicle->Couplers[otherend].CForce = -CF * DirPatch(End, otherend);
	}

	return CF;
}

// a coupler stretched with more than its strength for over a second breaks, the more likely the longer, with crash damage on
void physics::Vehicle::CouplerStretchCheck(VehicleEnd const End, double const CF, double dt)
{
	auto &thiscoupler{Couplers[End]};
	if (std::abs(CF) > thiscoupler.FmaxC)
	{
		// coupler is stretched with excessive force, may break
		thiscoupler.stretch_duration += static_cast<float>(dt);
		// give coupler 1 sec of leeway to account for simulation glitches, before checking whether it breaks
		// (arbitrary) chance to break grows from 10-100% over 10 sec period
		if (Global.crash_damage && thiscoupler.stretch_duration > 1.f && Random() < thiscoupler.stretch_duration * 0.1f * dt)
		{
			damage_coupler(End);
		}
	}
	else
	{
		thiscoupler.stretch_duration = 0.f;
	}
}

bool physics::Vehicle::coupler_physics_at(VehicleEnd const End) const
{
	if (false == Global.coupler_physics)
	{
		return false;
	}
	if (Global.coupler_physics_all || couplerPhysics)
	{
		return true;
	}
	// either vehicle of the pair covered takes the pair in, so both of them compute it the same way
	auto const *other{Neighbours[End].vehicle};
	return other != nullptr && other->physics->couplerPhysics;
}

void physics::Vehicle::automatic_coupling(VehicleEnd const End, physics::Vehicle &Other, VehicleEnd const OtherEnd)
{
	auto &thiscoupler{Couplers[End]};
	auto &othercoupler{Other.Couplers[OtherEnd]};

	if (thiscoupler.type() != TCouplerType::Automatic || thiscoupler.type() != othercoupler.type() || thiscoupler.CouplingFlag != Coupling::none || false == thiscoupler.AutomaticCouplingAllowed ||
	    false == othercoupler.AutomaticCouplingAllowed)
	{
		return;
	}
	// a coupler torn off by the crush of its end (physics.collisions new) doesn't catch
	if (Global.collisions == GlobalSimulation::collision_model::physical && (thiscoupler.broken || othercoupler.broken))
	{
		return;
	}
	// sprzeganie wagonow z samoczynnymi sprzegami
	auto couplingtype{thiscoupler.AutomaticCouplingFlag & othercoupler.AutomaticCouplingFlag};
	// potentially exclude incompatible control coupling
	if (thiscoupler.control_type != othercoupler.control_type)
	{
		couplingtype = couplingtype.Without(Coupling::control);
	}
	couplingtype = CompatibleCoupling(End, Other, OtherEnd, couplingtype);

	// too fast for the couplers to catch, the vehicles collide instead (and may derail, see CollisionDetect())
	auto const safe{AutomaticCouplingSafe(End, Other, OtherEnd)};
	auto const caught{safe && Attach(End, OtherEnd, &Other, couplingtype)};
	// HACK: we're reusing sound enum to mark whether vehicle was connected to another
	aiFlag |= (caught ? sound::attachcoupler : 0);
	// coupled, or locked until the vehicles part, so they don't couple as soon as the collision slows them down
	thiscoupler.AutomaticCouplingAllowed = safe && false == caught;
	othercoupler.AutomaticCouplingAllowed = safe && false == caught;
}
namespace
{


// the gap between the ends of a coupled pair, taking up the play of the coupling, opens up enough to jerk the train
constexpr double coupler_stretch_threshold{0.001};

// the sounds of the buffers hitting each other, and of the coupling taking up its play
struct coupler_sound_input
{
	double gap{0.0}; // between the ends [m]
	double previous_gap{0.0};
	double gap_rate{0.0}; // [m/s]
	double draw_gear{0.0}; // deflection [m]
	double previous_draw_gear{0.0};
	bool coupled{false};
	bool adapter{false};
	bool moving{false};
};

int coupler_sounds(coupler_sound_input const &Input)
{
	if (Input.gap < 0.0 && Input.gap < Input.previous_gap && Input.gap_rate < -0.1 && false == Input.adapter)
	{
		// 090503: dzwieki pracy zderzakow
		return std::abs(Input.gap_rate) > 5.0 ? sound::bufferclash | sound::loud : sound::bufferclash;
	}
	if (Input.coupled && Input.moving && Input.draw_gear > coupler_stretch_threshold && Input.previous_draw_gear <= coupler_stretch_threshold && std::abs(Input.gap_rate) > 0.005)
	{
		// 090503: dzwieki pracy sprzegu
		return std::abs(Input.gap_rate) > 0.035 ? sound::couplerstretch | sound::loud : sound::couplerstretch;
	}
	return sound::none;
}

} // namespace

double physics::Vehicle::coupler_gap_change(VehicleEnd const End, double const Own, double const Other) const
{
	auto const &neighbour{Neighbours[End]};
	if (neighbour.off_track)
	{
		return neighbour.own_share * Own + neighbour.other_share * Other;
	}
	// the gap opens up when the front end falls behind the vehicle ahead of it, or the rear end runs ahead of the one
	// behind; the other vehicle's move turned around when the vehicles face each other
	auto const other{Other * DirPatch(End, neighbour.FacingEnd())};
	return End == VehicleEnd::front ? other - Own : Own - other;
}

double physics::Vehicle::coupler_force_physical(VehicleEnd const End, double const dt)
{
	auto &thiscoupler{Couplers[End]};
	auto *othervehicle{Neighbours[End].vehicle->physics};
	auto const otherend{Neighbours[End].FacingEnd()};
	auto &othercoupler{othervehicle->Couplers[otherend]};
	auto &state{thiscoupler.physics_state};

	// the gap as it is now: the distance found at the start of the frame, and the movement of both vehicles since.
	// off the track the ends of a pair may have gone past each other, where a move along the track that would close
	// them on it opens the gap; taken as along the track, the draw gear unloaded while the gap grew far past its travel,
	// and the coupling neither held nor broke
	auto const gap{Neighbours[End].distance + coupler_gap_change(End, moveLength, othervehicle->moveLength)};
	auto const gaprate{coupler_gap_change(End, travelSpeed, othervehicle->travelSpeed)};
	auto const coupled{thiscoupler.CouplingFlag != Coupling::none};
	auto const adapter{thiscoupler.has_adapter() || othercoupler.has_adapter()};

	if (false == coupled && Neighbours[End].distance > 0.05)
	{ // arbitrary distance
		// potentially reset auto coupling lock
		thiscoupler.AutomaticCouplingAllowed = true;
	}

	auto const previousgap{state.gap};
	auto const previousdrawgear{state.draw_gear.deflection};
	auto const result{coupler_physics::update_pair(thiscoupler.physics, othercoupler.physics, state, {gap, gaprate, coupled, adapter, Global.crash_damage, thiscoupler.crush + othercoupler.crush})};

	SetFlag(thiscoupler.sounds, coupler_sounds({gap, previousgap, gaprate, state.draw_gear.deflection, previousdrawgear, coupled, adapter, Vel > 1.0}));

	thiscoupler.CheckCollision = state.stop != 0;
	// for the buffers drawn pressed in, see TDynamicObject: twice the deflection of the buffers of this end
	thiscoupler.Dist = result.compression > 0.0 ? -2.0 * result.buffers_deflection : std::max(gap, 0.0);
	// the link pulled past its yield force, which the AI drivers ease off on
	thiscoupler.stretch_duration = result.overloaded ? thiscoupler.stretch_duration + static_cast<float>(dt) : 0.f;

	if (result.broken)
	{
		damage_coupler(End);
	}
	if (false == coupled && gap < 0.0)
	{
		auto const collisiondistance{adapter ? std::min(thiscoupler.DmaxB, othercoupler.DmaxB) : thiscoupler.DmaxB + othercoupler.DmaxB};
		if (-gap >= std::min(collisiondistance, dEpsilon))
		{
			automatic_coupling(End, *othervehicle, otherend);
		}
	}

	// tension pulls this vehicle towards the other one
	auto const force{result.force * -DirF(End)};
	if (thiscoupler.CouplingFlag != Coupling::none)
	{
		// uzgadnianie prawa Newtona, as in CouplerForce()
		othercoupler.CForce = -force * DirPatch(End, otherend);
	}
	return force;
}

bool physics::Vehicle::coupler_stop_hit(VehicleEnd const End, physics::Vehicle &Other, VehicleEnd const OtherEnd)
{
	auto &thiscoupler{Couplers[End]};
	auto &othercoupler{Other.Couplers[OtherEnd]};
	auto &state{thiscoupler.physics_state};

	// the draw gear went solid with the gap opening up, the buffers with it closing
	auto const gaprate{coupler_gap_change(End, travelSpeed, Other.travelSpeed)};
	auto const closing{state.stop > 0 ? gaprate : -gaprate};
	if (state.stop == 0 || closing <= 0.0)
	{
		// parting from the stop already, after the hit on the other vehicle's end
		return false;
	}
	if (false == Global.crash_damage)
	{
		return true;
	}
	auto const hit{coupler_physics::impact(thiscoupler.physics, othercoupler.physics, state, closing, totalMass, Other.totalMass)};
	// the other vehicle keeps the state of the pair alike
	othercoupler.physics_state.elongation = state.elongation;
	// with physics.collisions new the crush of the ends past the buffers is crush_hit()'s
	if (hit.broken || (hit.crushed && Global.collisions != GlobalSimulation::collision_model::physical))
	{
		damage_coupler(End);
	}
	// a broken coupling lets the vehicles part
	return false == hit.broken;
}
