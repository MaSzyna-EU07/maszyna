/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/editormodespeed.h"
#include "application/editorprojection.h"
#include "application/editormodeshared.h"
#include "application/uistyle.h"
#include "editor/editorFormat.hpp"
#include "editor/editorGeometry.hpp"

#include "scene/scenelayers.h"
#include "simulation/simulation.h"
#include "utilities/Logs.h"
#include "world/Track.h"

#include "imgui/imgui.h"
#include "utilities/translation.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <format>
#include <array>

namespace
{

double const kSpeedLineReach{5000.0}; // m each way, for the line through the selected path
double const kSpeedOverlayRange{3000.0};

bool rail(TTrack const &Track)
{
	return (Track.iCategoryFlag & 15) == 1 && false == Track.m_editorremoved && Track.m_road == nullptr && editor_track::is_supported(Track);
}

std::string speed_text(double const Speed)
{
	return Speed > 0.0 ? format("%.0f", Speed) : std::string{STR_C("(none)")};
}

} // namespace

void speed_tool::take_norms(speed_state &State) const
{
	// the norms of the line, with the limits typed in by hand kept as they were typed
	auto const typed{State.options.norms};
	State.options.norms = m_design.route_norms();
	if (false == State.norms_typed)
		return;
	State.options.norms.unbalanced = typed.unbalanced;
	State.options.norms.cant_rate = typed.cant_rate;
	State.options.norms.ramp_factor = typed.ramp_factor;
	State.options.norms.jerk = typed.jerk;
}

void speed_tool::queue_track(TTrack *Track)
{
	for (int i = 0; i < static_cast<int>(Track->m_paths.size()); ++i)
		m_speed.queue.emplace_back(Track, i);
}

// the switches at the ends of the line too
void speed_tool::queue_switches(editor_track::chain const &line)
{
	auto const &state{m_speed};
	for (auto const *end : {line.tracks.front(), line.tracks.back()})
		for (auto *neighbour : editor_track::neighbours(*end))
			if (neighbour->eType == tt_Switch && rail(*neighbour) && std::ranges::none_of(state.queue, [&neighbour](auto const &Entry) { return Entry.first == neighbour; }))
				queue_track(neighbour);
}

void speed_tool::queue_line(TTrack *track)
{
	editor_track::chain line;
	std::string error;
	if (track->eType == tt_Normal && editor_track::find_run(*track, kSpeedLineReach, line, error))
	{
		for (auto *member : line.tracks)
			queue_track(member);
		queue_switches(line);
	}
	else
	{
		queue_track(track);
	}
}

void speed_tool::speed_start()
{
	auto &state{m_speed};
	state.queue.clear();
	state.next = 0;
	state.results.clear();
	state.selected = -1;
	state.status.clear();
	take_norms(state);
	if (state.scope == 0)
	{
		auto *track{m_selection.selected_track()};
		if (track == nullptr || false == rail(*track))
		{
			state.status = STR_C("Select a track first");
			return;
		}
		queue_line(track);
	}
	else
	{
		for (auto *track : simulation::Paths.sequence())
			if (track != nullptr && rail(*track))
				queue_track(track);
	}
	state.history = m_history.history_revision();
}

void speed_tool::update()
{
	auto &state{m_speed};
	if (state.next >= state.queue.size())
		return;
	auto const deadline{std::chrono::steady_clock::now() + std::chrono::milliseconds(15)};
	while (state.next < state.queue.size() && std::chrono::steady_clock::now() < deadline)
	{
		auto const &[track, path]{state.queue[state.next++]};
		if (track->m_editorremoved)
			continue;
		state.results.push_back(speed_check::check(*track, path, state.options));
	}
	if (state.next < state.queue.size())
		return;
	// the worst first: the violations, then the warnings, each by the largest excess of the speed set over the safe one
	auto const excess = [&](speed_check::verdict const &Verdict) { return Verdict.set > 0.0 ? Verdict.set - Verdict.safe : state.options.top - Verdict.safe; };
	auto const rank = [&state](speed_check::verdict const &Verdict) {
		if (Verdict.violated(state.options))
			return 0;
		return Verdict.warned(state.options) ? 1 : 2;
	};
	std::ranges::stable_sort(state.results, [&](auto const &A, auto const &B) {
		auto const a{rank(A)};
		if (auto const b{rank(B)}; a != b)
			return a < b;
		return a < 2 ? excess(A) > excess(B) : A.safe < B.safe;
	});
	auto const count{std::ranges::count_if(state.results, [&](auto const &Verdict) { return Verdict.violated(state.options); })};
	auto const warnings{std::ranges::count_if(state.results, [&](auto const &Verdict) { return Verdict.warned(state.options); })};
	state.status = format(STR_C("%zu paths checked, %d with the speed above what the geometry allows, %d switch branch warnings"), state.results.size(), static_cast<int>(count), static_cast<int>(warnings));
	WriteLog("Editor: speed check - " + state.status, logtype::generic);
}

std::vector<int> speed_tool::speed_listed() const
{
	std::vector<int> listed;
	for (int i = 0; i < static_cast<int>(m_speed.results.size()); ++i)
	{
		auto const &verdict{m_speed.results[i]};
		if ((m_speed.limits == 1 && verdict.set <= 0.0) || (m_speed.limits == 2 && verdict.set > 0.0))
			continue;
		if (m_speed.show_all || verdict.violated(m_speed.options) || verdict.warned(m_speed.options))
			listed.push_back(i);
	}
	return listed;
}

void speed_tool::speed_focus(int const Index)
{
	auto &state{m_speed};
	if (Index < 0 || Index >= static_cast<int>(state.results.size()))
		return;
	state.selected = Index;
	auto const &verdict{state.results[Index]};
	if (auto const &paths{simulation::Paths.sequence()}; std::ranges::find(paths, verdict.track) == paths.end() || verdict.track->m_editorremoved)
		return;
	m_selection.set_current_node(verdict.track);
	m_view.focus_track(*verdict.track, verdict.path, verdict.position);
}

void speed_tool::speed_apply(std::vector<int> const &Indices, bool const Branches)
{
	auto &state{m_speed};
	struct change
	{
		TTrack *track;
		std::array<double, 2> limits; // km/h for the path, and the diverging track of a switch, -1: none
	};
	std::vector<std::pair<TTrack *, editor_track::state>> states;
	std::vector<change> changes;
	std::size_t locked{0};
	for (auto const index : Indices)
	{
		auto const &verdict{state.results[index]};
		auto const safe{Branches ? verdict.safe : verdict.hard};
		if (safe >= state.options.top || verdict.track->m_editorremoved)
			continue;
		if (false == scene::Layers.editable(verdict.track))
		{
			++locked;
			continue;
		}
		auto existing{std::ranges::find_if(changes, [&](change const &Change) { return Change.track == verdict.track; })};
		if (existing == changes.end())
		{
			changes.push_back({verdict.track, {speed_check::path_velocity(*verdict.track, 0), speed_check::path_velocity(*verdict.track, 1)}});
			states.emplace_back(verdict.track, editor_track::capture(*verdict.track));
			existing = std::prev(changes.end());
		}
		auto &limit{existing->limits[verdict.track->eType == tt_Switch ? std::clamp(verdict.path, 0, 1) : 0]};
		auto const speed{speed_check::suggested(safe)};
		limit = limit > 0.0 ? std::min(limit, speed) : speed;
	}
	auto const skipped{locked > 0 ? format(STR_C(", %zu in the files which can't be changed are left as they are"), locked) : std::string{}};
	if (changes.empty())
	{
		if (locked > 0)
			state.status = STR_C("Nothing changed") + skipped;
		return;
	}
	m_history.push_track_snapshot(std::move(states));
	for (auto const &entry : changes)
	{
		auto const velocity{entry.track->eType == tt_Switch ? speed_check::switch_velocity(entry.limits[0], entry.limits[1]) : entry.limits[0]};
		editor_track::velocity(*entry.track, velocity);
		entry.track->mark_dirty();
	}
	for (auto &verdict : state.results)
		verdict.set = speed_check::path_velocity(*verdict.track, verdict.path);
	state.history = m_history.history_revision();
	state.status = format(STR_C("Speed limits of %zu paths lowered to the safe ones, Ctrl+Z brings them back"), changes.size()) + skipped;
	WriteLog("Editor: speed check - " + state.status, logtype::generic);
}

void speed_tool::render_check()
{
	auto &state{m_speed};
	bool const running{state.next < state.queue.size()};
	if (running)
	{
		auto const progress{static_cast<float>(state.next) / static_cast<float>(state.queue.size())};
		ImGui::ProgressBar(progress, ImVec2(-70.0f, 0.0f), format(STR_C("Checking %zu / %zu"), state.next, state.queue.size()).c_str());
		ImGui::SameLine();
		if (ImGui::SmallButton(STR_C("Cancel")))
			state.queue.resize(state.next);
		item_tooltip("Stops the check; the paths checked so far stay listed");
	}
	else
	{
		ImGui::PushStyleColor(ImGuiCol_Button, ImGui::ColorConvertU32ToFloat4(family_colour(2, 0.55f)));
		ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImGui::ColorConvertU32ToFloat4(family_colour(2, 0.75f)));
		if (ImGui::Button(STR_C("Check"), ImVec2(-1.0f, tall_button_height())))
			speed_start();
		ImGui::PopStyleColor(2);
		item_tooltip("Looks at the radius and the cant, the cant ramps, the curves without the transitions and the switch branches");
	}
}

void speed_tool::render_threshold_fields()
{
	auto &state{m_speed};
	auto &options{state.options};
	auto const limit = [](char const *Label, char const *Id, double &Value, char const *Format) {
		field_row(Label);
		return ImGui::InputDouble(Id, &Value, 0.0, 0.0, Format);
	};
	if (limit("Unbalanced acceleration (m/s2)", "##speedunbalanced", options.norms.unbalanced, "%.2f"))
		state.norms_typed = true;
	item_tooltip("The sideways acceleration a passenger may feel in a curve, beyond what the cant takes up, in m/s2");
	limit("Switch branches (m/s2)", "##speedbranch", options.branch_unbalanced, "%.2f");
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", STR_C("Unbalanced acceleration allowed on the diverging tracks of the switches, which have no cant.\n0.65 m/s2 gives 40 km/h for R 190 m and 100 km/h for R 1200 m"));
	if (limit("Cant change rate (mm/s)", "##speedcantrate", options.norms.cant_rate, "%.0f"))
		state.norms_typed = true;
	item_tooltip("How fast the cant may change under a running train, in mm/s");
	if (limit("Cant ramp 1:(k*V), k", "##speedramp", options.norms.ramp_factor, "%.1f"))
		state.norms_typed = true;
	item_tooltip("The steepest cant ramp allowed at a speed V in km/h is 1:(k*V); a larger k asks for a gentler ramp");
	if (limit("Unbalanced acc. change rate (m/s3)", "##speedjerk", options.norms.jerk, "%.2f"))
		state.norms_typed = true;
	item_tooltip("How fast the unbalanced acceleration may change, in m/s3; it limits the speed on the curves without the transitions");
	limit("Reference length (m)", "##speedreference", options.reference_length, "%.0f");
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", STR_C("Length over which an abrupt change of the curvature or the cant is felt,\nabout the length of a car. Shorter: stricter for the curves without the transitions"));
}

void speed_tool::render_thresholds()
{
	auto &state{m_speed};
	auto const thresholds{ImGui::TreeNode(STR_C("Thresholds"))};
	item_tooltip("The limits the speed is checked against: the unbalanced acceleration, the cant ramps and how fast the cant and the curvature may change");
	if (thresholds)
	{
		auto &options{state.options};
		// until one is typed in, the limits shown are those of the norms of the line
		take_norms(state);
		if (begin_fields("##speedlimits", 0.6f))
		{
			render_threshold_fields();
			ImGui::EndTable();
		}
		options.norms.unbalanced = std::max(0.05, options.norms.unbalanced);
		options.branch_unbalanced = std::max(0.05, options.branch_unbalanced);
		options.norms.cant_rate = std::max(1.0, options.norms.cant_rate);
		options.norms.ramp_factor = std::max(1.0, options.norms.ramp_factor);
		options.norms.jerk = std::max(0.01, options.norms.jerk);
		options.reference_length = std::clamp(options.reference_length, 2.0, 200.0);
		ImGui::TextDisabled("%s", STR_C("Change the thresholds, then Check again"));
		if (state.norms_typed)
		{
			if (ImGui::Button(STR_C("Back to the norms of the line")))
				state.norms_typed = false;
			item_tooltip("The limits typed in give way to those of the norms chosen for the line, which they follow again");
		}
		ImGui::TreePop();
	}
}

std::vector<int> speed_tool::render_filter()
{
	auto &state{m_speed};
	auto const *const within{STR_C("Within their limits too")};
	auto const checkbox{ImGui::GetFrameHeight() + ImGui::GetStyle().ItemInnerSpacing.x + ImGui::CalcTextSize(within).x};
	ImGui::SetNextItemWidth(std::max(120.0f, ImGui::GetContentRegionAvail().x - checkbox - ImGui::GetStyle().ItemSpacing.x));
	std::array const limits{STR_C("All the paths"), STR_C("With a speed limit set"), STR_C("Without a speed limit")};
	ImGui::Combo("##speedlimits", &state.limits, limits.data(), static_cast<int>(limits.size()));
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", STR_C("Paths without a speed limit of their own run at the line speed,\nthose are listed whenever the geometry limits the speed at all"));
	ImGui::SameLine();
	ImGui::Checkbox(within, &state.show_all);
	item_tooltip("Lists also the paths whose speed is within what their geometry allows");
	auto const listed{speed_listed()};
	std::vector<int> violated;
	for (auto const index : listed)
		if (state.results[index].violated(state.options))
			violated.push_back(index);
	if (false == violated.empty())
	{
		if (ImGui::Button(format(STR_P("Set the safe speed on %zu track", "Set the safe speed on %zu tracks", static_cast<long long>(violated.size())), violated.size()).c_str(), ImVec2(-FLT_MIN, 0.0f)))
			speed_apply(violated, false);
		if (ImGui::IsItemHovered())
			ImGui::SetTooltip("%s", STR_C("Lowers the speed limit of each listed path to its safe speed, rounded down to 10 km/h (5 km/h below 40).\n"
			                  "The limits of the switch branches are only warnings and aren't applied here, the button of a single path does.\n"
			                  "A switch has one velocity for both its tracks: negative limits only the diverging one, the main one keeping no limit.\n"
			                  "When the main track needs a limit of its own, the lower of the two applies to both"));
	}
	return listed;
}

namespace
{

void columns_header(float const namewidth)
{
	ImGui::Columns(6, "speedcolumns", false);
	ImGui::SetColumnWidth(0, namewidth + 8.0f);
	struct column_header
	{
		char const *label;
		char const *tooltip;
	};
	for (auto const &header : {column_header{"Path", "The track checked; of a switch, its main or its branch track"},
	                           column_header{"Limit", "The speed limit set on the path, in km/h"},
	                           column_header{"Safe", "The highest speed the geometry of the path allows, in km/h"},
	                           column_header{"Suggested", "The safe speed rounded down to 10 km/h (5 km/h below 40), as it would be set"},
	                           column_header{"Cause", "What limits the safe speed"},
	                           column_header{"R / cant", "The radius in m and the cant in mm where the speed is limited"}})
	{
		ImGui::TextDisabled("%s", STR_C(header.label));
		item_tooltip(header.tooltip);
		ImGui::NextColumn();
	}
	ImGui::Columns(1);
}

} // namespace

void speed_tool::render_result(int const index)
{
	auto const &state{m_speed};
	auto const &verdict{state.results[index]};
	bool const hasViolation{verdict.violated(state.options)};
	bool const bad{hasViolation || verdict.warned(state.options)};
	auto const colour{hasViolation ? ImVec4(1.0f, 0.45f, 0.4f, 1.0f) : ImVec4(1.0f, 0.75f, 0.3f, 1.0f)};
	auto name{name_of(*verdict.track)};
	if (verdict.track->eType == tt_Switch)
		name += verdict.path == 0 ? STR_C(" (main)") : STR_C(" (branch)");
	if (bad)
		ImGui::PushStyleColor(ImGuiCol_Text, colour);
	if (ImGui::Selectable(std::format("{}##speed{}", name, index).c_str(), state.selected == index, ImGuiSelectableFlags_SpanAllColumns))
		speed_focus(index);
	if (ImGui::IsItemHovered())
	{
		if (bad)
			ImGui::PopStyleColor();
		ImGui::SetTooltip("%s", speed_check::explain(verdict, state.options).c_str());
		if (bad)
			ImGui::PushStyleColor(ImGuiCol_Text, colour);
	}
	ImGui::NextColumn();
	ImGui::TextUnformatted(speed_text(verdict.set).c_str());
	ImGui::NextColumn();
	ImGui::TextUnformatted(verdict.safe >= state.options.top ? STR_C("any") : format("%.0f", verdict.safe).c_str());
	ImGui::NextColumn();
	ImGui::TextUnformatted(verdict.safe >= state.options.top ? "-" : format("%.0f", speed_check::suggested(verdict.safe)).c_str());
	ImGui::NextColumn();
	ImGui::TextUnformatted(STR_C(speed_check::describe(verdict.why)));
	ImGui::NextColumn();
	if (verdict.radius > 0.0)
		ImGui::Text(STR_C("%.0f m / %.0f mm"), verdict.radius, verdict.cant);
	else
		ImGui::TextUnformatted("-");
	ImGui::NextColumn();
	if (bad)
		ImGui::PopStyleColor();
}

void speed_tool::render_results(std::vector<int> const &listed, float const namewidth, float const details)
{
	ImGui::BeginChild("speedresults", ImVec2(0.0f, -details), true);
	ImGui::Columns(6, "speedrows", false);
	ImGui::SetColumnWidth(0, namewidth);
	ImGuiListClipper clipper;
	clipper.Begin(static_cast<int>(listed.size()));
	while (clipper.Step())
		for (int row = clipper.DisplayStart; row < clipper.DisplayEnd; ++row)
			render_result(listed[row]);
	ImGui::Columns(1);
	ImGui::EndChild();
}

void speed_tool::render_chosen()
{
	auto const &state{m_speed};
	auto const &verdict{state.results[state.selected]};
	ImGui::TextWrapped("%s", speed_check::explain(verdict, state.options).c_str());
	if (verdict.violated(state.options) || verdict.warned(state.options))
	{
		if (ImGui::Button(STR_C("Set the safe speed on this path")))
			speed_apply({state.selected}, true);
		item_tooltip("Lowers the speed limit of this path to its suggested speed; Ctrl+Z brings it back");
	}
}

void speed_tool::render_options()
{
	auto &state{m_speed};
	auto const *track{m_selection.selected_track()};
	if (track != nullptr && rail(*track))
		segmented("speedscope", state.scope,
		          {{0, STR_C("Line through the selected path"), "Checks the selected track and the line it is on, up to 5 km each way, with the switches at its ends"},
		           {1, STR_C("Whole scenery"), "Checks every track of the scenery"}});
	else
	{
		// nothing to run the line through: the whole scenery is what there is to check
		state.scope = 1;
		ImGui::TextDisabled("%s", STR_C("The whole scenery; for its line alone, select a track"));
	}
	render_check();
	render_thresholds();
	if (false == state.status.empty())
		ImGui::TextWrapped("%s", state.status.c_str());
	if (state.results.empty())
		return;
	if (state.history != m_history.history_revision())
		ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.75f, 0.3f, 1.0f)), "%s", STR_C("The scenery changed since the check"));
	auto const listed{render_filter()};
	auto const namewidth{std::max(120.0f, ImGui::GetContentRegionAvail().x * 0.3f)};
	columns_header(namewidth);
	bool const chosen{state.selected >= 0 && state.selected < static_cast<int>(state.results.size())};
	auto const details{chosen ? ImGui::GetFrameHeightWithSpacing() + ImGui::GetTextLineHeightWithSpacing() * 5.0f : 0.0f};
	render_results(listed, namewidth, details);
	if (chosen)
		render_chosen();
}

void speed_tool::draw_overlay() const
{
	auto const &state{m_speed};
	if (false == state.open || state.results.empty())
		return;
	screen_projection const projection;
	auto *drawlist{ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())};
	glm::dvec3 const camera{Global.pCamera.Pos};
	for (int i = 0; i < static_cast<int>(state.results.size()); ++i)
	{
		auto const &verdict{state.results[i]};
		bool const violated{verdict.violated(state.options)};
		if ((false == violated && false == verdict.warned(state.options)) || glm::distance(verdict.position, camera) > kSpeedOverlayRange)
			continue;
		ImVec2 screen;
		if (false == projection.project(verdict.position, screen))
			continue;
		auto colour{violated ? IM_COL32(255, 70, 60, 230) : IM_COL32(255, 180, 60, 200)};
		if (i == state.selected)
			colour = IM_COL32(255, 255, 80, 255);
		drawlist->AddCircle(screen, 12.0f, colour, 16, 2.5f);
		auto const text{format("%s > %.0f", speed_text(verdict.set).c_str(), verdict.safe)};
		drawlist->AddText(ImVec2(screen.x + 14.0f, screen.y - 7.0f), colour, text.c_str());
	}
}

void speed_tool::check_line()
{
	m_speed.scope = 0;
	speed_start();
}

editor_selftest_result speed_tool::selftest(std::string const &Command, std::istringstream &Words)
{
	if (Command == "speedcheck")
	{
		int scope{0};
		Words >> scope;
		m_speed.scope = scope;
		speed_start();
		while (m_speed.next < m_speed.queue.size())
			update();
		WriteLog("SELFTEST speedcheck: " + m_speed.status);
		for (auto const index : speed_listed())
		{
			auto const &verdict{m_speed.results[index]};
			WriteLog(format("SELFTEST speedcheck %s path %d: set %.0f safe %.0f", verdict.track->name().c_str(), verdict.path, verdict.set, verdict.safe));
		}
		return editor_selftest_result::handled;
	}
	return editor_selftest_result::unhandled;
}
