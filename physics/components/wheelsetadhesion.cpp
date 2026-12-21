/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/components/wheelsetadhesion.h"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <numeric>

double physics::polach::Coefficient(Parameters const &Rail, double const Creep, double const SlipVelocity, double const ReferenceCreep)
{
	auto const mu{Rail.mu0 * ((1.0 - Rail.A) * std::exp(-Rail.B * std::abs(SlipVelocity)) + Rail.A)};
	auto const epsilon{std::abs(Creep) / ReferenceCreep};
	auto const adhesion{Rail.kA * epsilon / (1.0 + (Rail.kA * epsilon) * (Rail.kA * epsilon))};
	auto const f{2.0 / std::numbers::pi * (adhesion + std::atan(Rail.kS * epsilon))};
	return Creep >= 0.0 ? mu * f : -mu * f;
}

namespace
{

// the creep of a slip velocity at the speed of the vehicle
double creep_of(double const SlipVelocity, double const Speed)
{
	return SlipVelocity / std::max(std::abs(Speed), physics::WheelsetAdhesion::minCreepSpeed);
}

// a step of a wheelset: what its implicit equation goes by
struct WheelsetStep
{
	physics::WheelsetAdhesion::Inputs const &in;
	double load{0.0}; // [N]
	double moment{0.0}; // of its motor [N m]
	double brakeMoment{0.0}; // of its brake [N m], against the turning
	double slip{0.0}; // the slip velocity before the step [m/s]
	double brakeSign{1.0}; // the way the brake acts against

	physics::polach::Parameters const *rail{&in.rail}; // of the wheelset

	double force(double const Slip) const
	{
		return physics::polach::Coefficient(*rail, creep_of(Slip, in.speed), Slip, referenceCreep) * load;
	}
	// the residual of the implicit Euler step of the slip velocity: J/r (w - wk)/dt - M + r T(w) + Mb
	double residual(double const Slip) const
	{
		return in.inertia / (in.radius * in.dt) * (Slip - slip) - moment + in.radius * force(Slip) + brakeMoment * brakeSign;
	}

	double referenceCreep{0.004};
};

// the root of the residual nearest to the slip velocity before the step: bracketed going away from it, then halved
double nearest_root(WheelsetStep const &Step)
{
	auto const start{Step.residual(Step.slip)};
	if (start == 0.0)
	{
		return Step.slip;
	}
	auto const direction{start > 0.0 ? -1.0 : 1.0};
	auto width{1e-4 + 1e-4 * std::abs(Step.slip)};
	auto low{Step.slip};
	auto high{Step.slip + direction * width};
	while (Step.residual(high) * start > 0.0 && width < 1e3)
	{
		low = high;
		width *= 2.0;
		high = Step.slip + direction * width;
	}
	for (int i = 0; i < 60; ++i)
	{
		auto const middle{0.5 * (low + high)};
		if (Step.residual(middle) * start > 0.0)
		{
			low = middle;
		}
		else
		{
			high = middle;
		}
	}
	return 0.5 * (low + high);
}

} // namespace

physics::polach::Parameters const &physics::WheelsetAdhesion::railOf(Inputs const &In, std::size_t const Wheelset)
{
	return Wheelset < 32 && (In.leading & (1u << Wheelset)) != 0 ? In.leadingRail : In.rail;
}

unsigned physics::WheelsetAdhesion::LeadingWheelsets(int const Wheelsets, bool const Forward)
{
	auto const perBogie{std::max(Wheelsets / 2, 1)};
	unsigned leading{0};
	for (auto bogie = 0; bogie * perBogie < Wheelsets && bogie < 2; ++bogie)
	{
		auto const k{bogie * perBogie + (Forward ? 0 : perBogie - 1)};
		if (k < 32)
		{
			leading |= 1u << k;
		}
	}
	return leading;
}

physics::polach::Parameters physics::WheelsetAdhesion::Rail(double const Friction, bool const Sand, double const Gain) const
{
	auto const condition{std::max(Friction, 0.0) / dryFriction};
	auto const wetCondition{config.dry.mu0 > 0.0 ? config.wet.mu0 / config.dry.mu0 : 0.0};
	auto const share{wetCondition < 1.0 ? std::clamp((condition - wetCondition) / (1.0 - wetCondition), 0.0, 1.0) : 1.0};
	polach::Parameters rail{
	    .mu0 = config.dry.mu0 * condition,
	    .kA = std::lerp(config.wet.kA, config.dry.kA, share),
	    .kS = std::lerp(config.wet.kS, config.dry.kS, share),
	    .A = std::lerp(config.wet.A, config.dry.A, share),
	    .B = std::lerp(config.wet.B, config.dry.B, share),
	};
	if (Sand)
	{
		auto const without{rail.mu0};
		// the sand helps a slippery rail up to a dry one, not a dry one further
		rail.mu0 = std::max(rail.mu0, std::min(rail.mu0 + config.sandMu0Add, config.dry.mu0));
		if (Gain > 1.0)
		{
			// unless SandMu0Gain says by how much it helps any rail
			rail.mu0 = std::max(rail.mu0, without * Gain);
		}
	}
	return rail;
}

void physics::WheelsetAdhesion::Reset()
{
	std::ranges::fill(slip, 0.0);
}

bool physics::WheelsetAdhesion::IsSlipping() const
{
	return std::ranges::any_of(slip, [](double const Slip) { return std::abs(Slip) > slipVelocity; });
}

double physics::WheelsetAdhesion::RimSpeed(double const Speed) const
{
	if (slip.empty())
	{
		return Speed;
	}
	return Speed + std::accumulate(slip.begin(), slip.end(), 0.0) / static_cast<double>(slip.size());
}

void physics::WheelsetAdhesion::updateLoads(Inputs const &In)
{
	auto const count{static_cast<std::size_t>(In.wheelsets)};
	auto const share{In.weight / In.wheelsets};
	loads.assign(count, share);
	auto const pivotBase{config.pivotBase > 0.0 ? config.pivotBase : In.pivotBase};
	auto const bogieBase{config.bogieBase > 0.0 ? config.bogieBase : In.bogieBase};
	if (pivotBase <= 0.0 || In.wheelsets < 2 || In.wheelsets % 2 != 0)
	{
		return;
	}
	auto const pivotHeight{config.pivotHeight > 0.0 ? config.pivotHeight : In.radius};
	auto const perBogie{count / 2};
	// between the bogies: the tractive force at the couplers against the pivots unloads the bogie it pulls towards
	auto const bogieTransfer{In.tractiveForce * (config.couplerHeight - pivotHeight) / pivotBase / static_cast<double>(perBogie)};
	// within a bogie: its tractive force at the rails against its pivot unloads the wheelset it pulls towards
	auto spread{0.0};
	for (std::size_t j = 0; j < perBogie; ++j)
	{
		auto const x{perBogie > 1 ? bogieBase * (0.5 - static_cast<double>(j) / static_cast<double>(perBogie - 1)) : 0.0};
		spread += x * x;
	}
	for (std::size_t k = 0; k < count; ++k)
	{
		auto const bogie{k / perBogie};
		auto const j{k % perBogie};
		auto load{share + (bogie == 0 ? -bogieTransfer : bogieTransfer)};
		if (spread > 0.0)
		{
			std::size_t poweredInBogie{0};
			for (std::size_t q = bogie * perBogie; q < (bogie + 1) * perBogie; ++q)
			{
				poweredInBogie += q < static_cast<std::size_t>(In.powered) ? 1 : 0;
			}
			auto const bogieForce{In.powered > 0 ? In.tractiveForce * static_cast<double>(poweredInBogie) / In.powered : 0.0};
			auto const x{bogieBase * (0.5 - static_cast<double>(j) / static_cast<double>(perBogie - 1))};
			load -= bogieForce * pivotHeight * x / spread;
		}
		loads[k] = std::max(load, 0.05 * share);
	}
}

double physics::WheelsetAdhesion::solveWheelset(Inputs const &In, std::size_t const Wheelset, double const Moment, double const BrakeMoment) const
{
	auto const before{slip[Wheelset]};
	WheelsetStep step{.in = In, .load = loads[Wheelset], .moment = Moment, .brakeMoment = BrakeMoment, .slip = before, .rail = &railOf(In, Wheelset), .referenceCreep = config.referenceCreep};
	auto const rim{In.speed + before};
	auto const driving{Moment - In.radius * step.force(before)};
	if (BrakeMoment > 0.0 && std::abs(rim) < lockSpeed && std::abs(driving) <= BrakeMoment)
	{
		// held by its brake
		return -In.speed;
	}
	if (rim > 0.0 || (rim == 0.0 && driving > 0.0))
	{
		step.brakeSign = 1.0;
	}
	else
	{
		step.brakeSign = -1.0;
	}
	auto const after{nearest_root(step)};
	if (BrakeMoment > 0.0 && rim != 0.0 && (In.speed + after) * rim < 0.0)
	{
		// the brake doesn't turn it the other way
		return -In.speed;
	}
	return after;
}

double physics::WheelsetAdhesion::Update(Inputs const &In)
{
	if (In.wheelsets <= 0 || In.dt <= 0.0 || In.inertia <= 0.0)
	{
		return In.tractiveForce;
	}
	auto const count{static_cast<std::size_t>(In.wheelsets)};
	if (slip.size() != count)
	{
		slip.assign(count, 0.0);
	}
	forces.assign(count, 0.0);
	updateLoads(In);
	auto const brakeMoment{In.brakeForce / In.wheelsets * In.radius};
	auto total{0.0};
	for (std::size_t k = 0; k < count; ++k)
	{
		auto moment{k < static_cast<std::size_t>(In.powered) && In.powered > 0 ? In.tractiveForce / In.powered * In.radius : 0.0};
		if (In.forceShares.size() == count)
		{
			moment = In.tractiveForce * In.forceShares[k] / In.forceDivisor * In.radius;
		}
		slip[k] = solveWheelset(In, k, moment, brakeMoment);
		forces[k] = polach::Coefficient(railOf(In, k), creep_of(slip[k], In.speed), slip[k], config.referenceCreep) * loads[k];
		total += forces[k];
	}
	return total;
}
