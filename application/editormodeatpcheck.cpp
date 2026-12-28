/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the ATP tool of the editor (application/editormodeatp.h): what is wrong with the points of the train protection, what a train
// reads at a balise group of the ETCS, and the stretches the content of the group covers drawn along the route ahead of it

#include "stdafx.h"
#include "application/editormodeatp.h"
#include "application/editormodeatpetcs.h"
#include "application/editormodeshared.h"
#include "application/editorprojection.h"
#include "application/uistyle.h"
#include "editor/editorFormat.hpp"
#include "simulation/simulation.h"
#include "utilities/Logs.h"
#include "vehicle/etcstrackside.h"
#include "world/Event.h"
#include "world/MemCell.h"
#include "world/Track.h"
#include "world/TrackPoint.h"

#include "imgui/imgui.h"
#include "utilities/translation.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <optional>
#include <string>
#include <vector>

namespace
{

using physics::EtcsTrackConditionKind;

double constexpr kSpanReach{10000.0}; // [m] ahead of a group, the farthest its content is looked at
double constexpr kSpanStep{2.0}; // [m] between the points of a stretch drawn
double constexpr kSpanLift{0.35}; // [m] above the axis of the track a stretch is drawn at
ImVec4 constexpr kErrorText{1.0f, 0.45f, 0.35f, 1.0f};
ImVec4 constexpr kWarningText{1.0f, 0.7f, 0.3f, 1.0f};
ImVec4 constexpr kFineText{0.45f, 0.85f, 0.45f, 1.0f};
ImU32 constexpr kRestriction{IM_COL32(190, 110, 255, 255)};
ImU32 constexpr kModeArea{IM_COL32(90, 220, 120, 255)};
ImU32 constexpr kBorder{IM_COL32(80, 170, 255, 255)};
ImU32 constexpr kEnd{IM_COL32(255, 70, 60, 255)};
ImU32 constexpr kPicked{IM_COL32(255, 170, 40, 255)};

// the way the trains a point faces run along its track: those running towards its start for a point facing against it
int wayOf(TrackPointDefinition const &Definition)
{
	return Definition.facing == TrackPointFacing::against ? -1 : 1;
}

etcstrackside::RoutePlace placeOf(TrackPoint const &Point, TrackPointDefinition const &Definition)
{
	return {Point.Track(), -1, Point.Offset(), wayOf(Definition)};
}

// the route the content of the variant lies along: over the track of a variant of the route, the route set for the others; none
// where no route reaches the track
std::optional<std::vector<etcstrackside::RouteStretch>> routeFor(TrackPoint const &Point, TrackPointDefinition const &Definition, std::string_view const Variant)
{
	auto const place{placeOf(Point, Definition)};
	if (auto const track{EtcsRouteVariantTrack(Variant)}; false == track.empty())
		return etcstrackside::RouteVia(place, track, kSpanReach);
	return etcstrackside::RouteStretches(place, kSpanReach);
}

// a stretch of the content of a group, [m] ahead of it, with what it is
struct Span
{
	double from{0.0};
	double to{0.0};
	std::string label;
	ImU32 colour{kBorder};
	bool point{false}; // a place, not a stretch: the border of a level, a change of the traction system
};

ImU32 conditionColour(EtcsTrackConditionKind const Kind)
{
	using enum physics::EtcsTrackConditionKind;
	switch (Kind)
	{
	case mainSwitchOff: return IM_COL32(255, 80, 80, 255);
	case lowerPantograph: return IM_COL32(255, 150, 60, 255);
	case soundHorn: return IM_COL32(255, 230, 60, 255);
	case tractionSystem: return IM_COL32(80, 170, 255, 255);
	default: return IM_COL32(60, 220, 230, 255);
	}
}

std::vector<Span> spansOf(EtcsBaliseContent const &Content)
{
	std::vector<Span> spans;
	if (Content.levelOrder.has_value())
	{
		// in the order of physics::EtcsLevel
		std::array const levels{"L0", "SHP", "L1", "L2"};
		auto const level{static_cast<std::size_t>(Content.levelOrder->level)};
		auto const name{level < levels.size() ? levels[level] : "?"};
		spans.emplace_back(Content.levelOrder->distance, Content.levelOrder->distance, std::string{name}, kBorder, true);
	}
	for (auto const &condition : Content.conditions)
	{
		auto const place{condition.kind == EtcsTrackConditionKind::tractionSystem || condition.kind == EtcsTrackConditionKind::currentLimit};
		spans.emplace_back(condition.start, condition.start + condition.length, std::string{EtcsTrackConditionLabel(condition.kind)}, conditionColour(condition.kind), place);
	}
	for (auto const &restriction : Content.restrictions)
		spans.emplace_back(restriction.start, restriction.start + restriction.length, std::format("TSR {:.0f}", restriction.speed), kRestriction, false);
	for (auto const &crossing : Content.levelCrossings)
		if (false == crossing.isProtected)
			spans.emplace_back(crossing.start, crossing.start + crossing.length, std::format("LX {:.0f}", crossing.speed), kRestriction, false);
	if (Content.crossingDisc && Content.crossingStart >= 0.0)
		spans.emplace_back(Content.crossingStart, Content.crossingStart + Content.crossingLength, std::string{"LX Osp"}, kRestriction, false);
	for (auto const &area : Content.modeAreas)
	{
		auto const shunting{area.mode == physics::EtcsMode::shunting};
		spans.emplace_back(area.start, shunting ? area.start : area.start + area.length, std::format("{} {:.0f}", physics::EtcsModeName(area.mode), area.speed), kModeArea, shunting);
	}
	return spans;
}

// what the group sends: with no variant selected, or with the variant given
EtcsBaliseContent contentOf(TrackPointDefinition const &Definition, std::string const &Variant)
{
	return Variant.empty() ? ReadEtcsBalise(Definition) : ReadEtcsBaliseVariant(Definition, Variant);
}

bool sendsAnything(EtcsBaliseContent const &Content)
{
	return Content.authority || Content.levelOrder.has_value() || false == Content.conditions.empty() || false == Content.restrictions.empty() || false == Content.modeAreas.empty() ||
	       false == Content.revokedRestrictions.empty() || false == Content.levelCrossings.empty() || false == Content.text.text.empty() ||
	       Content.shunting != EtcsBaliseShunting::none || Content.crossingDisc;
}

// two conditions of a kind over the same track
bool overlapping(std::vector<physics::EtcsTrackCondition> const &Conditions, EtcsTrackConditionKind &Kind)
{
	for (std::size_t i = 0; i < Conditions.size(); ++i)
	{
		auto const &first{Conditions[i]};
		auto const other = [&first](physics::EtcsTrackCondition const &Second) {
			return Second.kind == first.kind && Second.start < first.start + first.length && first.start < Second.start + Second.length;
		};
		if (std::any_of(Conditions.begin() + static_cast<std::ptrdiff_t>(i) + 1, Conditions.end(), other))
		{
			Kind = first.kind;
			return true;
		}
	}
	return false;
}

// [m] the braking distance of the line at the speed, as Ie-4 § 8 takes it
double brakingDistance(double const Speed)
{
	if (Speed <= 60.0)
		return 400.0;
	if (Speed <= 100.0)
		return 700.0;
	return Speed <= 140.0 ? 1000.0 : 1300.0;
}

double constexpr kOverlapFast{100.0}; // [m] the overlap of a route entered faster than 60 km/h, Ie-4 § 13
double constexpr kInfillLeast{600.0}; // [m] an infill group tells of its signal from so far before it at least, Ie-4 § 59
double constexpr kGroupLeast{10.0}; // [m] a group at its signal stands so far before it at least: the antenna is some 5 m behind the head

void problemsOfContent(EtcsBaliseContent const &Content, std::string const &Variant, double const Route, std::vector<AtpProblem> &Problems)
{
	auto const where{Variant.empty() ? std::string{} : format(STR_C(" (the variant %s)"), AtpTool::VariantLabel(Variant).c_str())};
	for (auto const &span : spansOf(Content))
	{
		if (span.to <= Route + 1.0)
			continue;
		Problems.emplace_back(false, format(STR_C("%s ends %.0f m ahead, past the end of the route ahead (%.0f m)%s"), span.label.c_str(), span.to, Route, where.c_str()));
	}
	if (EtcsTrackConditionKind kind{}; overlapping(Content.conditions, kind))
		Problems.emplace_back(false, format(STR_C("Two conditions \"%s\" overlap%s"), EtcsTrackConditionLabel(kind), where.c_str()));
}

void problemRow(AtpProblem const &Problem)
{
	ImGui::PushStyleColor(ImGuiCol_Text, Problem.error ? kErrorText : kWarningText);
	ImGui::TextWrapped("%s %s", Problem.error ? "x" : "!", Problem.text.c_str());
	ImGui::PopStyleColor();
}

// the speeds of the profile in a line: "120 km/h from 0 m, 80 km/h from 640 m"
std::string speedsLine(std::vector<physics::EtcsSpeedStep> const &Speeds)
{
	std::string line;
	for (auto const &step : Speeds)
	{
		if (false == line.empty())
			line += ", ";
		line += step.speed >= 500.0 ? format(STR_C("no limit from %.0f m"), step.start) : format(STR_C("%.0f km/h from %.0f m"), step.speed, step.start);
	}
	return line;
}

std::string gradientsLine(std::vector<physics::EtcsGradientStep> const &Gradients)
{
	std::string line;
	for (auto const &step : Gradients)
	{
		if (step.gradient == 0.0)
			continue;
		if (false == line.empty())
			line += ", ";
		line += format(STR_C("%+.0f per mille from %.0f m"), step.gradient, step.start);
	}
	return line;
}

void previewAnnouncements(physics::EtcsMessage const &Message)
{
	for (auto const &condition : Message.conditions)
		ImGui::BulletText("%s: %.0f - %.0f m", EtcsTrackConditionLabel(condition.kind), condition.start, condition.start + condition.length);
	for (auto const &restriction : Message.restrictions)
		ImGui::BulletText("%s", format(STR_C("TSR %.0f km/h: %.0f - %.0f m"), restriction.speed, restriction.start, restriction.start + restriction.length).c_str());
	for (auto const &area : Message.modeAreas)
		ImGui::BulletText("%s %.0f km/h: %.0f - %.0f m", physics::EtcsModeName(area.mode).data(), area.speed, area.start, area.start + area.length);
	for (auto const &crossing : Message.levelCrossings)
	{
		if (crossing.isProtected)
			ImGui::BulletText("%s", format(STR_C("Level crossing %d protected"), crossing.id).c_str());
		else
			ImGui::BulletText("%s", format(STR_C("Level crossing %d not protected, %.0f km/h: %.0f - %.0f m"), crossing.id, crossing.speed, crossing.start, crossing.start + crossing.length).c_str());
	}
	for (auto const id : Message.revokedRestrictions)
		ImGui::BulletText("%s", format(STR_C("TSR %d revoked"), id).c_str());
	if (Message.stopIfInStaffResponsible)
		ImGui::BulletText("%s", STR_C("Stop if in staff responsible"));
	if (false == Message.text.text.empty())
		ImGui::BulletText("%s", format(STR_C("Text: %s"), Message.text.text.c_str()).c_str());
}

// a label with a shadow, so it reads over any background
void spanLabel(ImDrawList *Drawlist, ImVec2 const &At, ImU32 const Colour, std::string const &Text)
{
	Drawlist->AddText(ImVec2(At.x + 5.0f, At.y - 15.0f), IM_COL32(0, 0, 0, 200), Text.c_str());
	Drawlist->AddText(ImVec2(At.x + 4.0f, At.y - 16.0f), Colour, Text.c_str());
}

// a place of the route marked by a post and a label
void drawPost(screen_projection const &Projection, ImDrawList *Drawlist, std::vector<etcstrackside::RouteStretch> const &Route, double const Distance, ImU32 const Colour,
              std::string const &Label)
{
	auto const place{etcstrackside::RoutePoint(Route, Distance)};
	ImVec2 top;
	if (false == place.has_value() || false == Projection.project(*place + glm::dvec3{0.0, 2.5, 0.0}, top))
		return;
	Projection.line(Drawlist, *place, *place + glm::dvec3{0.0, 2.5, 0.0}, Colour, 3.0f);
	spanLabel(Drawlist, top, Colour, Label);
}

void drawSpan(screen_projection const &Projection, ImDrawList *Drawlist, std::vector<etcstrackside::RouteStretch> const &Route, Span const &Span)
{
	if (Span.point)
	{
		drawPost(Projection, Drawlist, Route, Span.from, Span.colour, Span.label);
		return;
	}
	auto const lift{glm::dvec3{0.0, kSpanLift, 0.0}};
	std::optional<glm::dvec3> previous;
	auto const steps{std::max(1, static_cast<int>(std::ceil((Span.to - Span.from) / kSpanStep)))};
	for (int i = 0; i <= steps; ++i)
	{
		auto const place{etcstrackside::RoutePoint(Route, Span.from + (Span.to - Span.from) * i / steps)};
		if (false == place.has_value())
			break;
		if (previous.has_value())
			Projection.line(Drawlist, *previous + lift, *place + lift, Span.colour, 5.0f);
		previous = place;
	}
	drawPost(Projection, Drawlist, Route, Span.from, Span.colour, Span.label);
	drawPost(Projection, Drawlist, Route, Span.to, Span.colour, "");
}

} // namespace

std::vector<AtpProblem> AtpTool::problemsOf(TrackPoint const &Point, TrackPointDefinition const &Definition) const
{
	std::vector<AtpProblem> problems;
	if (Point.Track() == nullptr)
	{
		problems.emplace_back(true, STR("It lies on no track"));
		return problems;
	}
	referenceProblems(Point, Definition, problems);
	if (Definition.system == physics::AtpSystem::etcs)
		etcsProblems(Point, Definition, problems);
	return problems;
}

void AtpTool::referenceProblems(TrackPoint const &Point, TrackPointDefinition const &Definition, std::vector<AtpProblem> &Problems) const
{
	if (false == Definition.memcell.empty() && simulation::Memory.find(Definition.memcell) == nullptr)
		Problems.emplace_back(true, format(STR_C("The memory cell %s isn't in the scenery"), Definition.memcell.c_str()));
	for (auto const *name : {&Definition.event, &Definition.eventAlong, &Definition.eventAgainst})
		if (false == name->empty() && simulation::Events.FindEvent(*name) == nullptr)
			Problems.emplace_back(true, format(STR_C("The event %s isn't in the scenery"), name->c_str()));
	if (Definition.signal.empty())
		return;
	auto const *signal{signalNamed(Definition.signal)};
	if (signal == nullptr)
		Problems.emplace_back(false, format(STR_C("The signal %s it belongs to isn't found among the signals of the scenery: the point won't move with it"), Definition.signal.c_str()));
	else if (false == distanceToSignal(Point, *signal).has_value())
		Problems.emplace_back(false, format(STR_C("The signal %s it belongs to isn't ahead of it on the tracks"), Definition.signal.c_str()));
}

void AtpTool::etcsProblems(TrackPoint const &Point, TrackPointDefinition const &Definition, std::vector<AtpProblem> &Problems) const
{
	// a stop marker sends nothing: it's a sign
	if (Definition.kind == kEtcsMarkerKind)
		return;
	auto const variants{EtcsBaliseVariants(Definition)};
	if (auto const byCell{std::ranges::any_of(variants, [](std::string const &Variant) { return EtcsRouteVariantTrack(Variant).empty(); })}; byCell && Definition.memcell.empty())
		Problems.emplace_back(false, STR("It has variants but no memory cell: it sends only what it always sends"));
	// a track condition of a kind the trains don't know is dropped as the group is read
	for (auto const &[key, value] : Definition.data)
		if ((key == "condition" || key.starts_with("condition@")) && false == EtcsTrackConditionNamed(std::string_view(value).substr(0, value.find(':'))).has_value())
			Problems.emplace_back(true, format(STR_C("The track condition %s is of a kind the trains don't know: they don't get it"), value.c_str()));
	auto const always{ReadEtcsBalise(Definition)};
	auto sends{sendsAnything(always)};
	problemsOfContent(always, {}, etcstrackside::RouteLength(etcstrackside::RouteStretches(placeOf(Point, Definition), kSpanReach)), Problems);
	for (auto const &variant : variants)
	{
		auto const content{ReadEtcsBaliseVariant(Definition, variant)};
		sends = sends || sendsAnything(content);
		auto const route{routeFor(Point, Definition, variant)};
		if (false == route.has_value())
		{
			auto const track{std::string{EtcsRouteVariantTrack(variant)}};
			Problems.emplace_back(true, format(STR_C("No route from the group runs over the track %s of its variant"), track.c_str()));
			continue;
		}
		problemsOfContent(content, variant, etcstrackside::RouteLength(*route), Problems);
	}
	if (false == sends)
		Problems.emplace_back(false, STR("It sends nothing: no authority, no level transition, no announcements"));
	else if (Definition.facing == TrackPointFacing::both)
		Problems.emplace_back(false, STR("It's read both ways: a train running against it takes what it sends for its own way ahead. Make it face the trains it is for"));
	if (auto const level1{always.levelOrder.has_value() && always.levelOrder->Orders(physics::EtcsLevel::level1)}; always.authority && Definition.signal.empty() && false == level1)
		Problems.emplace_back(false, STR("It gives the authority of the route ahead but belongs to no signal: bind it to the signal it stands at"));
	plkProblems(Point, Definition, always, Problems);
}

void AtpTool::plkProblems(TrackPoint const &Point, TrackPointDefinition const &Definition, EtcsBaliseContent const &Content, std::vector<AtpProblem> &Problems) const
{
	auto const velocity{Point.Track()->velocity_limit()};
	auto const speed{velocity > 0.0 ? velocity : 160.0};
	if (Content.authority && speed > 60.0 && Content.overlap < kOverlapFast)
		Problems.emplace_back(false, format(STR_C("The overlap of %.0f m is short for a route entered faster than 60 km/h: 100 m, Ie-4 § 13"), Content.overlap));
	// a temporary restriction told from no farther than twice the braking distance and no nearer than once, Ie-30 § 6
	auto const braking{brakingDistance(speed)};
	for (auto const &restriction : Content.restrictions)
	{
		if (restriction.start > 2.0 * braking)
			Problems.emplace_back(false, format(STR_C("The restriction %.0f km/h starts %.0f m ahead, more than twice the braking distance of %.0f m, Ie-30 § 6"), restriction.speed, restriction.start, braking));
		else if (restriction.start < braking)
			Problems.emplace_back(false, format(STR_C("The restriction %.0f km/h starts %.0f m ahead, within the braking distance of %.0f m: the group of Ie-30 § 6 is to be that far before it at least"), restriction.speed, restriction.start, braking));
	}
	if (false == Content.authority || Definition.signal.empty())
		return;
	auto const *signal{signalNamed(Definition.signal)};
	auto const distance{signal != nullptr ? distanceToSignal(Point, *signal) : std::nullopt};
	if (false == distance.has_value())
		return;
	if (*distance > etcstrackside::kSignalNear)
	{
		if (*distance < kInfillLeast)
			Problems.emplace_back(false, format(STR_C("An infill group %.0f m before its signal: it tells of it from 600 m at least, Ie-4 § 59"), *distance));
		return;
	}
	if (*distance < kGroupLeast)
		Problems.emplace_back(false, format(STR_C("The group %.0f m before its signal: a train reads it with its head past the signal, and at stop it trips there. 10 m at least"), *distance));
	// the group at the signal: one before it tells the train the signal cleared, or it learns only here, braking to it
	auto const infill = [this, &Definition, &Point](TrackPoint const *Other) {
		if (Other == nullptr || Other == &Point || Other->m_editorremoved || Other->Definition().signal != Definition.signal)
			return false;
		auto const *standing{signalNamed(Definition.signal)};
		auto const away{standing != nullptr ? distanceToSignal(*Other, *standing) : std::nullopt};
		return away.has_value() && *away > etcstrackside::kSignalNear;
	};
	if (std::ranges::none_of(simulation::TrackPoints.sequence(), infill))
		Problems.emplace_back(false, format(STR_C("No infill group before the signal %s: a train learns it cleared only at this group, braking to it (Ie-4 § 59)"), Definition.signal.c_str()));
}

void AtpTool::renderProblems() const
{
	if (selected == nullptr)
		return;
	auto const problems{problemsOf(*selected, draft)};
	if (problems.empty())
	{
		ImGui::TextColored(ui_style::Ink(kFineText), "%s", STR_C("No problems found"));
		return;
	}
	for (auto const &problem : problems)
		problemRow(problem);
}

void AtpTool::selftestMessage() const
{
	if (selected == nullptr || selected->Track() == nullptr)
	{
		WriteLog("SELFTEST atpmessage: none");
		return;
	}
	etcstrackside::RouteRequest request;
	request.place = placeOf(*selected, selected->Definition());
	auto const message{etcstrackside::BaliseMessage(selected->Definition(), request, selected->Variant())};
	auto text{message.authority.has_value() ? std::format("authority {:.0f} m", message.authority->endOfAuthority) : std::string{"no authority"}};
	for (auto const &crossing : message.levelCrossings)
	{
		if (crossing.isProtected)
			text += std::format(", crossing {} protected", crossing.id);
		else
			text += std::format(", crossing {} not protected {:.0f} km/h at {:.0f} m", crossing.id, crossing.speed, crossing.start);
	}
	if (message.stopIfInShunting)
		text += ", stop if in shunting";
	WriteLog("SELFTEST atpmessage: " + text);
}

void AtpTool::renderPreview()
{
	previewEnd.reset();
	previewStop.reset();
	if (selected == nullptr || selected->Track() == nullptr)
		return;
	etcstrackside::RouteRequest request;
	request.place = placeOf(*selected, draft);
	// the variant of the cell edited as if the cell selected it; those of the route as the switches are set now
	auto const cellVariant{EtcsRouteVariantTrack(etcsVariant).empty() ? std::string_view{etcsVariant} : std::string_view{}};
	auto const message{etcstrackside::BaliseMessage(draft, request, cellVariant)};
	// at a signal at stop the end of the authority is the signal itself, shown by the post of the stop
	if (message.authority.has_value() && false == message.stopIfInStaffResponsible)
		previewEnd = message.authority->endOfAuthority;
	if (message.stopIfInStaffResponsible)
		previewStop = etcstrackside::GroupSignalAtStop(request.place);
	ImGui::SetNextItemOpen(true, ImGuiCond_Once);
	if (false == ImGui::TreeNode(STR_C("What a train reads here")))
		return;
	item_tooltip("What a train running over the group gets from it now: the route ahead as its switches are set and its signals show in the editor, and what the group adds, of the variant edited");
	if (message.authority.has_value())
	{
		auto const toSignal{message.authority->dangerPoint > 0.0};
		ImGui::TextWrapped("%s", format(toSignal ? STR_C("Authority: %.0f m, to a signal at stop") : STR_C("Authority: %.0f m, to the end of the route looked at"), message.authority->endOfAuthority).c_str());
		ImGui::TextWrapped("%s", format(STR_C("Speeds: %s"), speedsLine(message.speedProfile).c_str()).c_str());
		if (auto const gradients{gradientsLine(message.gradients)}; false == gradients.empty())
			ImGui::TextWrapped("%s", format(STR_C("Gradients: %s"), gradients.c_str()).c_str());
	}
	else
		ImGui::TextDisabled("%s", STR_C("No authority"));
	if (message.levelTransition.has_value())
	{
		// in the order of physics::EtcsLevel
		std::array const levels{"0", "NTC (SHP)", "1", "2", "?"};
		auto const level{std::min(static_cast<std::size_t>(message.levelTransition->level), levels.size() - 1)};
		auto const rbc{message.levelTransition->rbc.empty() ? std::string{} : format(STR_C(", RBC %s"), message.levelTransition->rbc.c_str())};
		ImGui::TextWrapped("%s", format(STR_C("Level %s from %.0f m%s"), levels[level], message.levelTransition->at, rbc.c_str()).c_str());
	}
	previewAnnouncements(message);
	auto const route{etcstrackside::RouteStretches(request.place, request.reach)};
	std::string routes;
	for (auto const &variant : EtcsBaliseVariants(draft))
		if (auto const track{EtcsRouteVariantTrack(variant)}; false == track.empty() && etcstrackside::RouteRunsOver(route, track))
			routes += (routes.empty() ? "" : ", ") + std::string{track};
	if (false == routes.empty())
		ImGui::TextWrapped("%s", format(STR_C("Variants of the route sent now: %s"), routes.c_str()).c_str());
	ImGui::TreePop();
}

void AtpTool::checkAll()
{
	refreshSignals(true);
	checked.clear();
	for (auto *point : simulation::TrackPoints.sequence())
	{
		if (point == nullptr || point->m_editorremoved)
			continue;
		if (auto problems{problemsOf(*point, point->Definition())}; false == problems.empty())
			checked.emplace_back(point, std::move(problems));
	}
	checkedAll = true;
}

void AtpTool::checkChanged(TrackPoint &Point)
{
	if (false == checkedAll)
		return;
	auto problems{problemsOf(Point, Point.Definition())};
	auto const found{std::ranges::find(checked, &Point, [](auto const &Entry) { return Entry.first; })};
	if (found == checked.end())
	{
		if (false == problems.empty())
			checked.emplace_back(&Point, std::move(problems));
	}
	else if (problems.empty())
		checked.erase(found);
	else
		found->second = std::move(problems);
}

void AtpTool::selftestCheck()
{
	checkAll();
	WriteLog(std::format("SELFTEST atpcheck: {} points with problems", checked.size()));
	for (auto const &[point, problems] : checked)
		for (auto const &problem : problems)
			WriteLog(std::format("SELFTEST atpcheck: {} {}: {}", point->name(), problem.error ? "error" : "warning", problem.text));
}

void AtpTool::renderCheckAll()
{
	if (ImGui::Button(STR_C("Check all the points")))
		checkAll();
	item_tooltip("Each point of the scenery checked: its cell, events and signal there, and of a balise group what it sends against the tracks ahead of it");
	if (false == checkedAll)
		return;
	if (checked.empty())
	{
		ImGui::TextColored(ui_style::Ink(kFineText), "%s", STR_C("No problems found"));
		return;
	}
	auto const errors{std::ranges::count_if(checked, [](auto const &Entry) { return std::ranges::any_of(Entry.second, &AtpProblem::error); })};
	ImGui::TextWrapped("%s", format(STR_C("Points with errors: %d, with warnings only: %d"), static_cast<int>(errors), static_cast<int>(checked.size()) - static_cast<int>(errors)).c_str());
	for (auto const &[point, problems] : checked)
	{
		ImGui::PushID(point);
		auto const error{std::ranges::any_of(problems, &AtpProblem::error)};
		ImGui::PushStyleColor(ImGuiCol_Text, error ? kErrorText : kWarningText);
		auto const expanded{ImGui::TreeNode(format("%s (%d)", point->name().c_str(), static_cast<int>(problems.size())).c_str())};
		ImGui::PopStyleColor();
		if (ImGui::IsItemClicked(ImGuiMouseButton_Right))
			SelectPoint(point);
		item_tooltip("RMB: select the point and show it");
		if (expanded)
		{
			for (auto const &problem : problems)
				problemRow(problem);
			ImGui::TreePop();
		}
		ImGui::PopID();
	}
}

void AtpTool::drawSpans(ImDrawList *Drawlist) const
{
	if (selected == nullptr || selected->Track() == nullptr || draft.system != physics::AtpSystem::etcs)
		return;
	screen_projection const projection;
	auto const found{routeFor(*selected, draft, etcsVariant)};
	if (false == found.has_value())
		return;
	auto const &route{*found};
	for (auto const &span : spansOf(ReadEtcsBalise(draft, etcsVariant)))
		drawSpan(projection, Drawlist, route, span);
	if (previewEnd.has_value())
		drawPost(projection, Drawlist, route, *previewEnd, kEnd, STR("EoA"));
	if (previewStop.has_value())
		drawPost(projection, Drawlist, route, *previewStop, kEnd, STR("Stop: stop if in SR"));
	if (pick.has_value() && pickAt.has_value())
		drawPost(projection, Drawlist, route, *pickAt, kPicked, format("%.0f m", *pickAt));
}

std::optional<double> AtpTool::pickDistance(TTrack const *Track, glm::dvec3 const &Point) const
{
	if (selected == nullptr || selected->Track() == nullptr)
		return std::nullopt;
	auto const route{routeFor(*selected, draft, etcsVariant)};
	if (false == route.has_value())
		return std::nullopt;
	return etcstrackside::RouteDistance(*route, Track, Point);
}

bool AtpTool::reachableVia(TTrack const &Track) const
{
	return selected != nullptr && selected->Track() != nullptr && etcstrackside::RouteVia(placeOf(*selected, draft), Track.name(), kSpanReach).has_value();
}

std::string AtpTool::VariantLabel(std::string const &Variant)
{
	auto const track{EtcsRouteVariantTrack(Variant)};
	return track.empty() ? Variant : format(STR_C("Route over %s"), std::string{track}.c_str());
}
