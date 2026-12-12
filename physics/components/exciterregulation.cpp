/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "physics/components/exciterregulation.h"

#include <algorithm>
#include <cmath>

namespace
{

// the resistance of an open circuit [ohm]
constexpr double openCircuit{1e9};
// how near the current of the tachogenerator is looked for [A]
constexpr int tachoBisections{50};
constexpr double leastTachoCurrent{1e-4};

// a measured curve at X: linear between its points and past its ends
double curve(std::vector<physics::ExciterRegulation::CurvePoint> const &Points, double const X)
{
	auto upper{std::size_t{1}};
	while (upper + 1 < Points.size() && Points[upper].x < X)
	{
		++upper;
	}
	auto const &from{Points[upper - 1]};
	auto const &to{Points[upper]};
	return from.y + (to.y - from.y) / (to.x - from.x) * (X - from.x);
}

// two resistances in parallel [ohm]
double parallel(double const First, double const Second)
{
	return First * Second / (First + Second);
}

} // namespace

physics::ExciterRegulation::Step const &physics::ExciterRegulation::StepOf(int const position) const
{
	static Step const none{};
	if (config.steps.empty())
	{
		return none;
	}
	return config.steps[static_cast<std::size_t>(std::clamp(position, 0, static_cast<int>(config.steps.size()) - 1))];
}

int physics::ExciterRegulation::ContactorsPosition() const
{
	auto const first{std::ranges::find_if(config.steps, [](Step const &Each) { return Each.contactors; })};
	return first == config.steps.end() ? 1 : static_cast<int>(first - config.steps.begin());
}

void physics::ExciterRegulation::Restore(State const &saved)
{
	stroke = saved.stroke;
	effectiveStroke = saved.stroke;
	excitation = saved.excitation;
	shuntCurrent = saved.shuntCurrent;
	feedbackVoltage = saved.feedbackVoltage;
	voltage = saved.voltage;
	shuntBranchCurrent = saved.shuntBranchCurrent;
}

double physics::ExciterRegulation::pileResistance(double const at) const
{
	return config.pileMinResistance * std::pow(config.pileMaxResistance / config.pileMinResistance, std::clamp(at, 0.0, 1.0));
}

double physics::ExciterRegulation::TachoCurrent(double const engineRpm) const
{
	// a series generator on its own circuit: the current at which its electromotive force is the drop on the circuit
	auto const rpm{engineRpm * config.gearRatio};
	auto const surplus{[this, rpm](double const Current) { return curve(config.tachoFlux, Current) * rpm - Current * config.tachoResistance; }};
	if (surplus(leastTachoCurrent) <= 0.0)
	{
		return 0.0;
	}
	if (surplus(mostTachoCurrent) > 0.0)
	{
		return mostTachoCurrent;
	}
	auto low{leastTachoCurrent};
	auto high{mostTachoCurrent};
	for (int i = 0; i < tachoBisections; ++i)
	{
		auto const middle{0.5 * (low + high)};
		(surplus(middle) > 0.0 ? low : high) = middle;
	}
	return 0.5 * (low + high);
}

void physics::ExciterRegulation::updateRegulator(Inputs const &in)
{
	if (false == in.excited || in.regulatorOut)
	{
		// no current in the coil; the core stays where the damper left it
		coilCurrent = 0.0;
		return;
	}
	coilCurrent = TachoCurrent(in.engineRpm) + StepOf(in.position).biasCurrent * in.batteryVoltage / config.batteryVoltage;
	auto const offBalance{coilCurrent - config.balanceCurrent};
	stroke = std::clamp(stroke + offBalance / std::max(config.travelTime, 1e-3) * in.dt, 0.0, 1.0);
	effectiveStroke = std::clamp(stroke + config.compliance * offBalance, 0.0, 1.0);
}

double physics::ExciterRegulation::Update(Inputs const &in)
{
	if (false == IsDefined() || in.dt <= 0.0)
	{
		return voltage;
	}
	updateRegulator(in);
	auto const regulating{in.excited && false == in.regulatorOut};
	auto const pile{regulating ? pileResistance(effectiveStroke) : openCircuit};

	// the shunt winding with its pile across it, behind its two resistors
	auto const shuntWinding{config.shuntResistance + (in.excited ? 0.0 : config.shuntOpenResistor)};
	auto const shuntBranch{parallel(shuntWinding, pile) + config.shuntSeriesResistor + config.feedbackResistor};

	// the separate winding with its pile across it: on the tap of the potentiometer, or on the drop of FeedbackRes through
	// its rectifier where that is the higher
	auto const &step{StepOf(in.position)};
	auto const tap{std::clamp(step.tapResistance, 0.0, config.potentiometer)};
	auto const tapVoltage{in.excited ? in.batteryVoltage * tap / config.potentiometer : 0.0};
	auto const tapSource{tap * (config.potentiometer - tap) / config.potentiometer};
	auto const feed{config.separateSeriesResistor + (in.slipResistor ? config.slipResistor : 0.0)};
	auto const separateBranch{parallel(config.separateResistance, pile)};
	auto feedCurrent{tapVoltage / (tapSource + feed + separateBranch)};
	if (in.excited && feedbackVoltage - config.rectifierDrop > tapVoltage - feedCurrent * tapSource)
	{
		feedCurrent = (feedbackVoltage - config.rectifierDrop) / (feed + separateBranch);
	}
	separateCurrent = feedCurrent * pile / (pile + config.separateResistance);
	seriesExcitation = std::max(in.generatorCurrent * in.seriesWindingResistance - config.rectifierDrop, 0.0) * config.seriesConductance;

	auto const target{separateCurrent + config.shuntTurns * shuntCurrent - seriesExcitation};
	excitation += (target - excitation) * std::min(in.dt / std::max(config.fieldTime, 1e-6), 1.0);
	auto const ratedEmf{excitation >= 0.0 ? curve(config.magnetisation, excitation) : std::max(config.magnetisation.front().y + reversalSlope * excitation, 0.0)};
	auto const emf{ratedEmf * in.engineRpm * config.gearRatio / config.ratedSpeed};
	// the armature carries the separate winding of the main generator and its own shunt branch
	voltage = std::max((emf - config.armatureResistance * in.generatorFieldCurrent) / (1.0 + config.armatureResistance / shuntBranch), 0.0);
	shuntBranchCurrent = voltage / shuntBranch;
	shuntCurrent = shuntBranchCurrent * pile / (pile + shuntWinding);
	feedbackVoltage = shuntBranchCurrent * config.feedbackResistor;
	return voltage;
}
