/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/editormodemerge.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <limits>
#include <utility>

#include "imgui/imgui.h"

#include "application/editoruilayer.h"
#include "editor/editorSettings.hpp"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/translation.h"
#include "utilities/utilities.h"
#include "world/worldsource.h"
#include "world/worldsourcerecord.h"

namespace
{

using scenery_merge::Match;

ImU32 constexpr kBaseColour{IM_COL32(150, 165, 185, 255)};
ImU32 constexpr kAddedColour{IM_COL32(255, 160, 60, 255)};
ImU32 constexpr kChosenColour{IM_COL32(60, 220, 120, 255)};
ImU32 constexpr kHeldColour{IM_COL32(255, 200, 120, 255)};
ImU32 constexpr kBaseLand{IM_COL32(110, 135, 165, 46)};
ImU32 constexpr kAddedLand{IM_COL32(255, 160, 60, 40)};
ImU32 constexpr kPaperColour{IM_COL32(24, 28, 34, 255)};
ImVec4 constexpr kWarning{1.0f, 0.7f, 0.3f, 1.0f};
char const *const kPopup{"##mergesceneries"};

template <typename... Values> std::string say(char const *Msgid, Values const &...Arguments)
{
	return std::vformat(STR(Msgid), std::make_format_args(Arguments...));
}

std::string onDisk(std::string const &path)
{
	return FileOnDisk(path);
}

std::string stemOf(std::string const &scenery)
{
	auto const from{scenery.find_last_of("/\\") + 1};
	return scenery.substr(from, scenery.size() - from - (scenery.ends_with(".scn") ? 4 : 0));
}

// the place the editor keeps for the zero of a scenery, set on the orthophoto, is more exact than the kilometres of its //$g line
void locate(scenery_merge::Scenery &scenery)
{
	double north{0.0};
	double east{0.0};
	if (std::as_const(EditorSettings).orthophoto_origin(stemOf(scenery.Name()), north, east))
		scenery.Locate({world_geometry::SceneryGrid::puwg1992, east, north});
}

// Low and high: the box around the lines, grown by them
void grow(glm::dvec2 const &from, glm::dvec2 const &to, glm::dvec2 &low, glm::dvec2 &high)
{
	low = glm::min(low, from);
	high = glm::max(high, to);
}

} // namespace

struct SceneryMergeWindow::Frame
{
	ImVec2 origin;
	ImVec2 corner;
	glm::dvec2 middle{0.0};
	glm::dvec2 centre{0.0};
	double scale{1.0};
	ImDrawList *drawlist{nullptr};

	// north up, east to the right: x of a scenery grows to the west
	ImVec2 Screen(glm::dvec2 const &world) const
	{
		return {static_cast<float>(middle.x - (world.x - centre.x) / scale), static_cast<float>(middle.y - (world.y - centre.y) / scale)};
	}
	glm::dvec2 World(ImVec2 const &screen) const
	{
		return {centre.x - (screen.x - middle.x) * scale, centre.y - (screen.y - middle.y) * scale};
	}
};

SceneryMergeWindow::~SceneryMergeWindow()
{
	if (m_work != nullptr)
		m_work->progress.stop = true;
}

void SceneryMergeWindow::Open()
{
	m_asked = true;
}

void SceneryMergeWindow::scan()
{
	m_list = world_source::StoredOnlyScenarios(Global.asCurrentSceneryPath, &onDisk);
	auto const open{m_host.scenery()};
	std::erase(m_list, open);
	m_search.fill('\0');
	if (open == m_baseName && m_made.empty() && m_haveBase)
		return;
	m_baseName = open;
	m_haveBase = false;
	m_haveAdded = false;
	m_chosen.clear();
	m_made.clear();
	m_failure.clear();
	m_report.reset();
	m_basePlan.clear();
	m_addedPlan.clear();
	m_baseNeeded = world_source::StoredOnly(Global.asCurrentSceneryPath, open, &onDisk);
	stopWork();
}

// take() goes on with what is needed next, once the thread has stopped
void SceneryMergeWindow::stopWork()
{
	if (m_work != nullptr)
		m_work->progress.stop = true;
}

void SceneryMergeWindow::start(Step const step, std::string const &name)
{
	if (m_work != nullptr)
	{
		// taken up again by take(), once the thread has stopped
		m_work->progress.stop = true;
		return;
	}
	m_work = std::make_unique<Work>();
	m_work->step = step;
	m_work->options = m_options;
	m_work->thread = std::jthread{[this, work = m_work.get(), folder = Global.asCurrentSceneryPath, name]() {
		try
		{
			if (work->step == Step::readBase || work->step == Step::readAdded)
				work->failure = work->scenery.Read(folder, name, &work->progress);
			else if (work->step == Step::check)
				work->failure = scenery_merge::Check(m_base, m_added, work->options, work->report, &work->progress);
			else
				work->failure = scenery_merge::Make(m_base, m_added, work->options, work->report, &work->progress);
		}
		catch (std::exception const &caught)
		{
			work->failure = caught.what();
		}
		work->done = true;
	}};
}

void SceneryMergeWindow::take()
{
	if (m_work != nullptr && m_work->done)
	{
		auto const work{std::move(m_work)};
		work->thread.join();
		auto const stopped{work->progress.stop && work->step != Step::make};
		if (false == stopped)
			m_failure = work->failure;
		if (false == work->failure.empty() && false == stopped)
			WriteLog(std::format("Merge: {}", work->failure));
		if (work->failure.empty() && false == stopped && work->step == Step::readBase)
		{
			m_base = std::move(work->scenery);
			locate(m_base);
			m_haveBase = true;
			m_baseLand = m_base.Land();
			m_basePlan.clear();
			fitPlan();
		}
		else if (work->failure.empty() && work->step == Step::readAdded && work->scenery.Name() == m_chosen)
		{
			m_added = std::move(work->scenery);
			locate(m_added);
			m_haveAdded = true;
			m_addedLand = m_added.Land();
			placeAdded();
		}
		else if (work->failure.empty() && false == stopped && work->step == Step::check)
			m_report = std::move(work->report);
		else if (work->failure.empty() && work->step == Step::make)
		{
			m_report = std::move(work->report);
			m_made = work->options.result;
		}
	}
	if (m_work != nullptr || false == m_failure.empty())
		return;
	if (m_baseNeeded)
	{
		m_baseNeeded = false;
		start(Step::readBase, m_baseName);
	}
	else if (m_haveBase && false == m_haveAdded && false == m_chosen.empty())
		start(Step::readAdded, m_chosen);
	else if (m_checkNeeded && ready() && m_drag == Drag::none)
	{
		m_checkNeeded = false;
		start(Step::check);
	}
}

bool SceneryMergeWindow::ready() const
{
	return m_haveBase && m_haveAdded && m_placed;
}

void SceneryMergeWindow::Choose(std::string const &name)
{
	m_chosen = name;
	m_haveAdded = false;
	m_placed = false;
	m_addedPlan.clear();
	m_baseEnd.reset();
	m_addedEnd.reset();
	m_undo.clear();
	m_drag = Drag::none;
	m_snapped.reset();
	m_joint.reset();
	m_overJoint = false;
	m_report.reset();
	m_failure.clear();
	m_made.clear();
	NameResult(world_source_record::Lowered(std::format("{}_{}", stemOf(m_baseName), stemOf(name))));
	if (m_work != nullptr && m_work->step != Step::readBase)
		m_work->progress.stop = true;
}

void SceneryMergeWindow::NameResult(std::string_view const name)
{
	m_name.fill('\0');
	name.copy(m_name.data(), m_name.size() - 1);
}

void SceneryMergeWindow::placeAdded()
{
	m_suggestion = scenery_merge::Suggest(m_base, m_added);
	m_way = Way::suggested;
	if (m_suggestion.match != Match::none)
	{
		placed(m_suggestion.placement);
		return;
	}
	// beside the other one until two ends are joined, so that both are seen
	auto const edge{[](scenery_merge::Scenery const &scenery, bool const east) {
		auto found{0.0};
		for (auto const &line : scenery.Lines())
		{
			for (auto const &point : line.points)
				found = east ? std::min(found, point.x) : std::max(found, point.x);
		}
		return found;
	}};
	placed({{edge(m_base, true) - edge(m_added, false) - 500.0, 0.0, 0.0}, 0.0});
	m_placed = false;
}

void SceneryMergeWindow::placed(scenery_merge::Placement const &placement)
{
	auto const first{m_addedPlan.empty()};
	m_options.placement = placement;
	m_joint = scenery_merge::Nearest(m_base, m_added, placement);
	m_placed = true;
	m_checkNeeded = true;
	m_report.reset();
	m_addedPlan.clear();
	if (m_work != nullptr && m_work->step == Step::check)
		m_work->progress.stop = true;
	auto const plan{[](scenery_merge::Scenery const &scenery, scenery_merge::Placement const &place) {
		std::vector<PlanLine> lines;
		for (auto const &line : scenery.Lines())
		{
			auto &drawn{lines.emplace_back()};
			drawn.low = glm::dvec2{std::numeric_limits<double>::max()};
			drawn.high = glm::dvec2{std::numeric_limits<double>::lowest()};
			for (auto const &point : line.points)
			{
				auto const world{scenery_merge::Placed(place, point)};
				drawn.points.emplace_back(world.x, world.z);
				grow(drawn.points.back(), drawn.points.back(), drawn.low, drawn.high);
			}
		}
		return lines;
	}};
	if (m_basePlan.empty())
		m_basePlan = plan(m_base, {});
	m_addedPlan = plan(m_added, placement);
	if (first)
		fitPlan();
}

void SceneryMergeWindow::fitPlan()
{
	if (m_basePlan.empty() && m_haveBase)
	{
		// the scenery open is on the plan before another one is chosen
		for (auto const &line : m_base.Lines())
		{
			auto &drawn{m_basePlan.emplace_back()};
			drawn.low = glm::dvec2{std::numeric_limits<double>::max()};
			drawn.high = glm::dvec2{std::numeric_limits<double>::lowest()};
			for (auto const &point : line.points)
			{
				drawn.points.emplace_back(point.x, point.z);
				grow(drawn.points.back(), drawn.points.back(), drawn.low, drawn.high);
			}
		}
	}
	m_fit = true;
}

void SceneryMergeWindow::Merge()
{
	m_options.result = std::string{m_name.data()} + ".scn";
	// its texts are in the translations
	auto const reason{scenery_merge::CheckResult(Global.asCurrentSceneryPath, m_options.result)};
	m_failure = reason.empty() ? reason : STR(reason);
	if (m_failure.empty() && ready())
		start(Step::make);
}

// ---- the window

void SceneryMergeWindow::Render()
{
	take();
	if (m_asked)
	{
		m_asked = false;
		scan();
		ImGui::OpenPopup(kPopup);
	}
	if (false == ImGui::IsPopupOpen(kPopup))
		return;
	// over the panels too: the plan is worked on with the mouse, and needs the room
	auto const *const screen{ImGui::GetMainViewport()};
	auto const low{screen->WorkPos};
	ImVec2 const high{low.x + screen->WorkSize.x, low.y + screen->WorkSize.y};
	ImGui::SetNextWindowPos(ImVec2((low.x + high.x) * 0.5f, (low.y + high.y) * 0.5f), ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
	ImGui::SetNextWindowSize(ImVec2((high.x - low.x) * 0.92f, (high.y - low.y) * 0.9f), ImGuiCond_Appearing);
	if (false == ImGui::BeginPopupModal(kPopup, nullptr, ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoTitleBar))
		return;
	auto const footer{ImGui::GetFrameHeightWithSpacing() * 2.0f + ImGui::GetStyle().ItemSpacing.y};
	auto const height{std::max(ImGui::GetTextLineHeightWithSpacing() * 8.0f, ImGui::GetContentRegionAvail().y - footer)};
	if (false == world_source::StoredOnly(Global.asCurrentSceneryPath, m_baseName, &onDisk))
	{
		ImGui::PushTextWrapPos(0.0f);
		ImGui::TextUnformatted(say("{} is a text scenery. Only sceneries of the binary format can be merged.", m_baseName).c_str());
		ImGui::PopTextWrapPos();
	}
	else
	{
		renderList(height);
		ImGui::SameLine();
		renderPlan(height);
		ImGui::SameLine();
		ImGui::BeginChild("##mergesettings", ImVec2(0.0f, height), true);
		if (false == m_made.empty())
			renderDone();
		else
			renderSettings();
		ImGui::EndChild();
	}
	renderButtons();
	if (ImGui::IsKeyPressed(ImGuiKey_Escape, false) && (m_work == nullptr || m_work->step != Step::make))
		ImGui::CloseCurrentPopup();
	ImGui::EndPopup();
}

void SceneryMergeWindow::renderList(float const height)
{
	ImGui::BeginChild("##mergelist", ImVec2(230.0f, height), true);
	ImGui::TextUnformatted(STR_C("Scenery to add"));
	ImGui::SetNextItemWidth(-1.0f);
	ImGui::InputTextWithHint("##mergesearch", STR_C("search"), m_search.data(), m_search.size());
	auto const search{world_source_record::Lowered(m_search.data())};
	auto const making{m_work != nullptr && m_work->step == Step::make};
	if (m_list.empty())
	{
		ImGui::PushTextWrapPos(0.0f);
		ImGui::TextDisabled("%s", STR_C("There is no other scenery of the binary format."));
		ImGui::PopTextWrapPos();
	}
	ImGui::BeginDisabled(making);
	for (auto const &name : m_list)
	{
		if (world_source_record::Lowered(name).find(search) != std::string::npos && ImGui::Selectable(name.c_str(), name == m_chosen) && name != m_chosen)
			Choose(name);
	}
	ImGui::EndDisabled();
	ImGui::EndChild();
}

void SceneryMergeWindow::drawLines(Frame const &frame, std::vector<PlanLine> const &lines, unsigned int const colour) const
{
	auto const first{frame.World(frame.corner)};
	auto const second{frame.World(frame.origin)};
	std::vector<ImVec2> points;
	for (auto const &line : lines)
	{
		if (line.high.x < first.x || line.low.x > second.x || line.high.y < first.y || line.low.y > second.y)
			continue;
		points.clear();
		for (auto const &point : line.points)
		{
			auto const screen{frame.Screen(point)};
			// the points nearer than a pixel add nothing
			if (points.empty() || std::abs(points.back().x - screen.x) + std::abs(points.back().y - screen.y) > 1.5f || &point == &line.points.back())
				points.push_back(screen);
		}
		frame.drawlist->AddPolyline(points.data(), static_cast<int>(points.size()), colour, 0, 2.0f);
	}
}

void SceneryMergeWindow::drawEnds(Frame const &frame, bool const ofBase, std::optional<std::size_t> &hovered) const
{
	constexpr float reach{9.0f};
	auto const &ends{ofBase ? m_base.Ends() : m_added.Ends()};
	auto const &chosen{ofBase ? m_baseEnd : m_addedEnd};
	auto const mouse{ImGui::GetIO().MousePos};
	auto nearest{reach};
	for (std::size_t index = 0; index < ends.size(); ++index)
	{
		auto const world{ofBase ? ends[index].point : scenery_merge::Placed(m_options.placement, ends[index].point)};
		auto const screen{frame.Screen({world.x, world.z})};
		if (screen.x < frame.origin.x || screen.y < frame.origin.y || screen.x > frame.corner.x || screen.y > frame.corner.y)
			continue;
		if (auto const distance{std::hypot(screen.x - mouse.x, screen.y - mouse.y)}; distance < nearest)
		{
			nearest = distance;
			hovered = index;
		}
		if (index == chosen)
			frame.drawlist->AddCircleFilled(screen, 7.0f, kChosenColour);
		// small where the whole of a scenery is seen, or a station is one blot
		frame.drawlist->AddCircleFilled(screen, frame.scale > 5.0 ? 2.0f : 4.0f, ofBase ? kBaseColour : kAddedColour);
	}
	if (hovered.has_value())
	{
		auto const world{ofBase ? ends[*hovered].point : scenery_merge::Placed(m_options.placement, ends[*hovered].point)};
		frame.drawlist->AddCircle(frame.Screen({world.x, world.z}), reach, IM_COL32_WHITE, 0, 2.0f);
	}
}

void SceneryMergeWindow::drawLand(Frame const &frame, std::vector<glm::dvec2> const &land, scenery_merge::Placement const &placement, unsigned int const colour) const
{
	constexpr auto half{scenery_merge::Scenery::landSquare * 0.5};
	for (auto const &middle : land)
	{
		std::array<ImVec2, 4> corners;
		std::size_t count{0};
		for (auto const &corner : {glm::dvec2{-half, -half}, glm::dvec2{half, -half}, glm::dvec2{half, half}, glm::dvec2{-half, half}})
		{
			auto const world{scenery_merge::Placed(placement, {middle.x + corner.x, 0.0, middle.y + corner.y})};
			corners[count++] = frame.Screen({world.x, world.z});
		}
		auto const [left, right]{std::ranges::minmax(corners, {}, &ImVec2::x)};
		auto const [top, bottom]{std::ranges::minmax(corners, {}, &ImVec2::y)};
		if (right.x > frame.origin.x && left.x < frame.corner.x && bottom.y > frame.origin.y && top.y < frame.corner.y)
			frame.drawlist->AddQuadFilled(corners[0], corners[1], corners[2], corners[3], colour);
	}
}

// the handle the added scenery is turned by, above the point it turns about: the middle of it, kept in the view
void SceneryMergeWindow::drawHandle(Frame const &frame)
{
	constexpr float reach{70.0f};
	constexpr float radius{8.0f};
	if (m_drag != Drag::turn)
	{
		glm::dvec2 low{std::numeric_limits<double>::max()};
		glm::dvec2 high{std::numeric_limits<double>::lowest()};
		for (auto const &line : m_addedPlan)
			grow(line.low, line.high, low, high);
		if (low.x > high.x)
			return;
		auto middle{frame.Screen((low + high) * 0.5)};
		middle.x = std::clamp(middle.x, frame.origin.x + reach, std::max(frame.origin.x + reach, frame.corner.x - reach));
		middle.y = std::clamp(middle.y, frame.origin.y + reach * 1.5f, std::max(frame.origin.y + reach * 1.5f, frame.corner.y - reach));
		m_pivot = frame.World(middle);
	}
	auto const pivot{frame.Screen(m_pivot)};
	auto const mouse{ImGui::GetIO().MousePos};
	ImVec2 handle{pivot.x, pivot.y - reach};
	if (m_drag == Drag::turn)
	{
		auto const distance{std::max(1.0f, std::hypot(mouse.x - pivot.x, mouse.y - pivot.y))};
		handle = {pivot.x + (mouse.x - pivot.x) * reach / distance, pivot.y + (mouse.y - pivot.y) * reach / distance};
		frame.drawlist->AddCircle(pivot, reach, kAddedColour, 0, 1.0f);
	}
	m_overHandle = std::hypot(handle.x - mouse.x, handle.y - mouse.y) < radius + 4.0f;
	auto const colour{m_overHandle || m_drag == Drag::turn ? kHeldColour : kAddedColour};
	frame.drawlist->AddLine(pivot, handle, colour, 2.0f);
	frame.drawlist->AddCircleFilled(pivot, 4.0f, colour);
	frame.drawlist->AddCircleFilled(handle, radius, colour);
	frame.drawlist->AddCircle(handle, radius, kPaperColour, 0, 2.0f);
}

// the rails of the tracks, for a view near enough to tell them
void SceneryMergeWindow::drawRails(Frame const &frame, std::vector<PlanLine> const &lines, unsigned int const colour) const
{
	constexpr double half{0.7175};
	auto const first{frame.World(frame.corner)};
	auto const second{frame.World(frame.origin)};
	for (auto const &line : lines)
	{
		if (line.high.x < first.x || line.low.x > second.x || line.high.y < first.y || line.low.y > second.y)
			continue;
		for (std::size_t index = 1; index < line.points.size(); ++index)
		{
			auto const &from{line.points[index - 1]};
			auto const &to{line.points[index]};
			auto const length{glm::distance(from, to)};
			if (length <= 0.0)
				continue;
			auto const aside{glm::dvec2{to.y - from.y, from.x - to.x} * (half / length)};
			frame.drawlist->AddLine(frame.Screen(from + aside), frame.Screen(to + aside), colour, 2.0f);
			frame.drawlist->AddLine(frame.Screen(from - aside), frame.Screen(to - aside), colour, 2.0f);
		}
	}
}

// the close-up of the place where the two meet, in the corner of the plan: from above, and from the side under it
void SceneryMergeWindow::drawJoint(Frame const &frame)
{
	m_overJoint = false;
	auto const size{std::min(280.0f, (frame.corner.x - frame.origin.x) * 0.4f)};
	if (false == m_joint.has_value() || false == m_haveAdded || false == m_made.empty() || size < 120.0f)
		return;
	auto const &[base, added]{*m_joint};
	auto const gap{std::hypot(base.point.x - added.point.x, base.point.z - added.point.z)};
	// farther apart they don't meet yet
	constexpr double farthest{1000.0};
	if (gap > farthest)
		return;
	auto const side{size * 0.32f};
	auto const text{ImGui::GetTextLineHeightWithSpacing() * 4.0f + 8.0f};
	Frame close;
	close.drawlist = frame.drawlist;
	close.origin = ImVec2(frame.corner.x - size - 10.0f, frame.corner.y - size - side - text - 10.0f);
	close.corner = ImVec2(close.origin.x + size, close.origin.y + size);
	close.middle = {close.origin.x + size * 0.5, close.origin.y + size * 0.5};
	close.centre = (glm::dvec2{base.point.x, base.point.z} + glm::dvec2{added.point.x, added.point.z}) * 0.5;
	close.scale = std::max(40.0, gap * 1.6) / size;
	ImVec2 const bottom{close.corner.x, close.corner.y + side + text};
	auto const mouse{ImGui::GetIO().MousePos};
	m_overJoint = mouse.x > close.origin.x && mouse.x < bottom.x && mouse.y > close.origin.y && mouse.y < bottom.y;
	auto *const drawlist{frame.drawlist};
	drawlist->AddRectFilled(close.origin, bottom, kPaperColour);
	drawlist->PushClipRect(close.origin, close.corner, true);
	drawRails(close, m_basePlan, kBaseColour);
	drawRails(close, m_addedPlan, kAddedColour);
	drawlist->AddCircle(close.Screen({base.point.x, base.point.z}), 6.0f, kBaseColour, 0, 2.0f);
	drawlist->AddCircle(close.Screen({added.point.x, added.point.z}), 9.0f, kAddedColour, 0, 2.0f);
	drawlist->PopClipRect();
	Frame under;
	under.drawlist = drawlist;
	under.origin = ImVec2(close.origin.x, close.corner.y);
	under.corner = ImVec2(close.corner.x, close.corner.y + side);
	drawJointSide(under);
	auto const height{added.point.y - base.point.y};
	auto const across{[](glm::dvec3 const &way) { return glm::normalize(glm::dvec2{way.x, way.z}); }};
	auto const bend{glm::degrees(std::acos(std::clamp(-glm::dot(across(base.outward), across(added.outward)), -1.0, 1.0)))};
	auto const grade{[](glm::dvec3 const &way) { return 1000.0 * way.y / std::max(0.001, std::hypot(way.x, way.z)); }};
	auto const even{gap < 0.05 && std::abs(height) < 0.05 && bend < 1.0};
	// rounded as shown, a zero without a sign
	auto const shown{[](double const value, double const parts) { return std::round(value * parts) / parts + 0.0; }};
	auto const gradeBase{shown(grade(base.outward), 10.0)};
	auto const gradeAdded{shown(-grade(added.outward), 10.0)};
	auto const heightShown{shown(height, 100.0)};
	auto const lines{say("Gap: {:.2f} m", gap) + "\n" + say("Height difference: {:.2f} m", heightShown) + "\n" + say("Bend: {:.1f} deg", bend) + "\n" + say("Gradient: {:.1f} to {:.1f} per mille", gradeBase, gradeAdded)};
	drawlist->AddText(ImVec2(under.origin.x + 8.0f, under.corner.y + 4.0f), even ? kChosenColour : kAddedColour, lines.c_str());
	drawlist->AddLine(under.origin, ImVec2(under.corner.x, under.origin.y), kBaseLand);
	drawlist->AddRect(close.origin, bottom, m_overJoint ? kHeldColour : kBaseColour);
}

// the two tracks from the side, the base on the left: their heights and gradients, ten times as steep as they are
void SceneryMergeWindow::drawJointSide(Frame const &frame) const
{
	constexpr double steeper{10.0};
	auto const &[base, added]{*m_joint};
	auto const gap{std::hypot(base.point.x - added.point.x, base.point.z - added.point.z)};
	auto const width{static_cast<double>(frame.corner.x - frame.origin.x)};
	auto const scale{std::max(40.0, gap * 1.6) / width};
	auto const middle{ImVec2((frame.origin.x + frame.corner.x) * 0.5f, (frame.origin.y + frame.corner.y) * 0.5f)};
	auto const half{(base.point.y + added.point.y) * 0.5};
	// the end of a track and where it comes from, 100 m back
	auto const draw{[&frame, &middle, scale, half](scenery_merge::TrackEnd const &end, double const at, double const back, unsigned int const colour) {
		constexpr double length{100.0};
		auto const rise{-length * end.outward.y / std::max(0.001, std::hypot(end.outward.x, end.outward.z))};
		auto const place{[&middle, scale, half](double const along, double const height) {
			return ImVec2(static_cast<float>(middle.x + along / scale), static_cast<float>(middle.y - (height - half) * steeper / scale)); // NOSONAR(cpp:S2259) middle is a local which outlives the lambda
		}};
		auto const from{place(at, end.point.y)};
		frame.drawlist->AddLine(from, place(at + back * length, end.point.y + rise), colour, 3.0f);
		frame.drawlist->AddCircleFilled(from, 4.0f, colour);
	}};
	frame.drawlist->PushClipRect(frame.origin, frame.corner, true);
	draw(base, -gap * 0.5, -1.0, kBaseColour);
	draw(added, gap * 0.5, 1.0, kAddedColour);
	frame.drawlist->PopClipRect();
}

bool SceneryMergeWindow::overAdded(Frame const &frame) const
{
	constexpr double reach{7.0};
	auto const mouse{frame.World(ImGui::GetIO().MousePos)};
	auto const margin{reach * frame.scale};
	auto const isNear{[&mouse, margin](PlanLine const &line) {
		if (mouse.x < line.low.x - margin || mouse.x > line.high.x + margin || mouse.y < line.low.y - margin || mouse.y > line.high.y + margin)
			return false;
		for (std::size_t index = 1; index < line.points.size(); ++index)
		{
			auto const along{line.points[index] - line.points[index - 1]};
			auto const length{glm::dot(along, along)};
			auto const at{length > 0.0 ? std::clamp(glm::dot(mouse - line.points[index - 1], along) / length, 0.0, 1.0) : 0.0};
			if (glm::distance(mouse, line.points[index - 1] + along * at) < margin)
				return true;
		}
		return false;
	}};
	return std::ranges::any_of(m_addedPlan, isNear);
}

bool SceneryMergeWindow::movable() const
{
	return m_haveBase && m_haveAdded && m_made.empty() && (m_work == nullptr || m_work->step == Step::check);
}

void SceneryMergeWindow::remember()
{
	m_undo.push_back({m_options.placement, m_way, m_placed});
}

void SceneryMergeWindow::undo()
{
	auto const before{m_undo.back()};
	m_undo.pop_back();
	m_snapped.reset();
	placed(before.placement);
	m_placed = before.placed;
	m_way = before.way;
}

// the button went down on the plan: what is under it is held
void SceneryMergeWindow::grab(Frame const &frame)
{
	m_dragged = false;
	m_drag = Drag::view;
	if (m_overJoint)
	{
		// a click on the close-up brings the plan there
		m_drag = Drag::none;
		m_centre = {m_joint->base.point.x, m_joint->base.point.z};
		m_scale = 0.5;
		return;
	}
	if (movable() && m_overHandle)
		m_drag = Drag::turn;
	else if (movable() && (m_overEnd.has_value() || m_overAdded))
		m_drag = Drag::added;
	m_grabPoint = frame.World(ImGui::GetIO().MousePos);
	m_grabPlacement = m_options.placement;
	m_grabEnd = m_overEnd;
}

void SceneryMergeWindow::dragAdded(Frame const &frame)
{
	constexpr double magnet{16.0};
	auto const &io{ImGui::GetIO()};
	auto const mouse{frame.World(io.MousePos)};
	auto placement{m_grabPlacement};
	m_snapped.reset();
	m_way = Way::hand;
	if (m_drag == Drag::turn)
	{
		auto const from{m_grabPoint - m_pivot};
		auto const to{mouse - m_pivot};
		auto angle{glm::degrees(std::atan2(to.x, to.y) - std::atan2(from.x, from.y))};
		if (io.KeyShift)
			angle = std::round(angle / 5.0) * 5.0;
		placement = scenery_merge::Turned(placement, m_pivot, angle);
	}
	else
	{
		// from where it was held, so that it comes off the ends it was drawn to as the mouse goes on
		placement.shift += glm::dvec3{mouse.x - m_grabPoint.x, 0.0, mouse.y - m_grabPoint.y};
		if (false == io.KeyAlt)
		{
			// sceneries laid on one grid both have the north where it is: only moved
			if (auto const snapped{scenery_merge::Snap(m_base, m_added, placement, magnet * frame.scale, m_suggestion.match == Match::none, m_grabEnd)}; snapped.has_value())
			{
				placement = snapped->placement;
				m_snapped = snapped->point;
				m_way = Way::ends;
			}
		}
	}
	if (levels() && m_way == Way::hand)
		placement.shift.y = scenery_merge::LevelWith(m_base, m_added, placement);
	placed(placement);
}

// sceneries laid on one grid have their heights above the sea
bool SceneryMergeWindow::levels() const
{
	return m_level && m_suggestion.match == Match::none;
}

void SceneryMergeWindow::movePlan(Frame const &frame, bool const hovered)
{
	auto const &io{ImGui::GetIO()};
	if (hovered && io.MouseWheel != 0.0f)
	{
		auto const under{frame.World(io.MousePos)};
		m_scale = std::clamp(m_scale * std::pow(0.8, static_cast<double>(io.MouseWheel)), 0.02, 2000.0);
		m_centre = {under.x + (io.MousePos.x - frame.middle.x) * m_scale, under.y + (io.MousePos.y - frame.middle.y) * m_scale};
	}
	if (ImGui::IsItemActivated())
		grab(frame);
	if (ImGui::IsItemActive() && m_drag != Drag::none && (m_dragged || ImGui::IsMouseDragging(ImGuiMouseButton_Left, 4.0f)))
	{
		if (m_drag != Drag::view && false == m_dragged)
			remember();
		m_dragged = true;
		if (m_drag == Drag::view)
			m_centre += glm::dvec2{io.MouseDelta.x, io.MouseDelta.y} * m_scale;
		else
			dragAdded(frame);
	}
	if (false == ImGui::IsItemActive())
	{
		m_drag = Drag::none;
		m_snapped.reset();
	}
	if (m_drag == Drag::added || (m_drag == Drag::none && hovered && movable() && (m_overAdded || m_overEnd.has_value())))
		ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeAll);
	else if (m_drag == Drag::turn || (m_drag == Drag::none && hovered && movable() && m_overHandle))
		ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
}

void SceneryMergeWindow::clickEnd(std::optional<std::size_t> const &base, std::optional<std::size_t> const &added)
{
	// where two lie on each other, the one still missing
	if (added.has_value() && (false == base.has_value() || m_baseEnd.has_value()))
		m_addedEnd = added;
	else if (base.has_value())
		m_baseEnd = base;
	if (false == m_baseEnd.has_value() || false == m_addedEnd.has_value())
		return;
	remember();
	// sceneries laid on one grid both have the north where it is: only moved
	placed(scenery_merge::Join(m_base.Ends()[*m_baseEnd], m_added.Ends()[*m_addedEnd], m_suggestion.match == Match::none));
	m_way = Way::ends;
	m_baseEnd.reset();
	m_addedEnd.reset();
}

void SceneryMergeWindow::renderPlan(float const height)
{
	auto const width{std::max(200.0f, ImGui::GetContentRegionAvail().x - 330.0f)};
	ImGui::BeginChild("##mergeplan", ImVec2(width, height), false, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	Frame frame;
	frame.origin = ImGui::GetCursorScreenPos();
	auto const size{ImGui::GetContentRegionAvail()};
	frame.corner = ImVec2(frame.origin.x + size.x, frame.origin.y + size.y);
	frame.middle = {(frame.origin.x + frame.corner.x) * 0.5, (frame.origin.y + frame.corner.y) * 0.5};
	if (m_fit)
	{
		m_fit = false;
		glm::dvec2 low{std::numeric_limits<double>::max()};
		glm::dvec2 high{std::numeric_limits<double>::lowest()};
		for (auto const *lines : {&m_basePlan, &m_addedPlan})
		{
			for (auto const &line : *lines)
				grow(line.low, line.high, low, high);
		}
		if (low.x <= high.x)
		{
			m_centre = (low + high) * 0.5;
			m_scale = std::max({(high.x - low.x) / std::max(1.0f, size.x * 0.9f), (high.y - low.y) / std::max(1.0f, size.y * 0.9f), 0.02});
		}
	}
	ImGui::InvisibleButton("##plan", size);
	auto const hovered{ImGui::IsItemHovered()};
	frame.centre = m_centre;
	frame.scale = m_scale;
	movePlan(frame, hovered);
	frame.centre = m_centre;
	frame.scale = m_scale;
	frame.drawlist = ImGui::GetWindowDrawList();
	frame.drawlist->AddRectFilled(frame.origin, frame.corner, kPaperColour);
	frame.drawlist->PushClipRect(frame.origin, frame.corner, true);
	drawLand(frame, m_baseLand, {}, kBaseLand);
	if (m_haveAdded)
		drawLand(frame, m_addedLand, m_options.placement, kAddedLand);
	m_overAdded = hovered && false == m_overJoint && movable() && overAdded(frame);
	drawLines(frame, m_basePlan, kBaseColour);
	drawLines(frame, m_addedPlan, m_overAdded || m_drag == Drag::added ? kHeldColour : kAddedColour);
	std::optional<std::size_t> base;
	std::optional<std::size_t> added;
	if (m_haveBase && m_haveAdded && m_made.empty())
	{
		drawEnds(frame, true, base);
		drawEnds(frame, false, added);
	}
	m_overEnd = hovered && false == m_overJoint ? added : std::nullopt;
	m_overHandle = false;
	if (movable())
		drawHandle(frame);
	if (m_snapped.has_value())
		frame.drawlist->AddCircle(frame.Screen({m_snapped->x, m_snapped->z}), 14.0f, kChosenColour, 0, 3.0f);
	if (m_report.has_value())
	{
		for (auto const *places : {&m_report->met, &m_report->joined})
		{
			for (auto const &place : *places)
				frame.drawlist->AddCircle(frame.Screen({place.point.x, place.point.z}), 11.0f, kChosenColour, 0, 2.0f);
		}
	}
	drawJoint(frame);
	frame.drawlist->PopClipRect();
	if (hovered && false == m_overJoint && ImGui::IsItemDeactivated() && false == m_dragged)
		clickEnd(base, added);
	renderPlanHint();
	ImGui::EndChild();
}

void SceneryMergeWindow::renderPlanHint() const
{
	if (false == m_haveAdded || false == m_made.empty())
		return;
	auto const *hint{STR_C("Drag the orange scenery by its tracks, turn it by the handle. Near ends of tracks join by themselves (Alt: they don't)")};
	if (m_baseEnd.has_value() || m_addedEnd.has_value())
		hint = STR_C("Now click the end of a track of the other scenery");
	else if (false == m_placed)
		hint = STR_C("Drag the orange scenery until the tracks meet, or click the end of a track in each");
	auto const low{ImGui::GetWindowPos()};
	ImVec2 const at{low.x + 12.0f, low.y + 10.0f};
	auto const wrap{std::max(100.0f, ImGui::GetWindowSize().x - 24.0f)};
	auto const size{ImGui::CalcTextSize(hint, nullptr, false, wrap)};
	auto *const drawlist{ImGui::GetWindowDrawList()};
	drawlist->AddRectFilled(ImVec2(at.x - 6.0f, at.y - 4.0f), ImVec2(at.x + size.x + 6.0f, at.y + size.y + 4.0f), IM_COL32(0, 0, 0, 190), 4.0f);
	drawlist->AddText(nullptr, 0.0f, at, kChosenColour, hint, nullptr, wrap);
}

void SceneryMergeWindow::renderPlacement()
{
	if (false == m_placed)
		ImGui::TextUnformatted(STR_C("These sceneries aren't on one map."));
	else if (m_way == Way::hand)
		ImGui::TextUnformatted(STR_C("Placed by hand"));
	else if (m_way == Way::ends)
		ImGui::TextUnformatted(STR_C("Joined at the ends of the tracks"));
	else if (m_suggestion.match == Match::grid)
		ImGui::TextUnformatted(STR_C("Placed by their coordinates on the map"));
	else
		ImGui::TextUnformatted(say("Placed by the tracks both have ({:.1f} m from the coordinates)", m_suggestion.corrected).c_str());
	ImGui::BeginDisabled(m_undo.empty());
	if (ImGui::Button(STR_C("Undo the move")))
		undo();
	ImGui::EndDisabled();
	if (m_suggestion.match != Match::none && m_way != Way::suggested)
	{
		ImGui::SameLine();
		if (ImGui::Button(STR_C("Back to the map")))
		{
			remember();
			m_way = Way::suggested;
			placed(m_suggestion.placement);
		}
	}
	if (m_suggestion.match == Match::none && ImGui::Checkbox(STR_C("Height of the nearest tracks"), &m_level) && levels() && m_placed)
	{
		remember();
		auto level{m_options.placement};
		level.shift.y = scenery_merge::LevelWith(m_base, m_added, level);
		placed(level);
	}
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", STR_C("The added scenery is raised or lowered so that its tracks nearest to the other one are as high as those"));
	if (false == ImGui::TreeNode(STR_C("Move by numbers")))
		return;
	auto placement{m_options.placement};
	// east and north, as on the plan
	auto east{-placement.shift.x};
	auto changed{ImGui::InputDouble(STR_C("east (m)"), &east, 1.0, 100.0, "%.2f")};
	changed = ImGui::InputDouble(STR_C("north (m)"), &placement.shift.z, 1.0, 100.0, "%.2f") || changed;
	if (ImGui::InputDouble(STR_C("height (m)"), &placement.shift.y, 0.1, 1.0, "%.2f"))
	{
		m_level = false;
		changed = true;
	}
	changed = ImGui::InputDouble(STR_C("turn (deg)"), &placement.turn, 1.0, 10.0, "%.3f") || changed;
	placement.shift.x = -east;
	if (changed && std::isfinite(placement.shift.x + placement.shift.y + placement.shift.z + placement.turn))
	{
		remember();
		m_way = Way::hand;
		placed(placement);
	}
	ImGui::TreePop();
}

void SceneryMergeWindow::renderSettings()
{
	ImGui::PushTextWrapPos(0.0f);
	if (false == m_haveBase || (false == m_haveAdded && false == m_chosen.empty()))
		ImGui::TextDisabled("%s", m_failure.empty() ? STR_C("Reading the scenery...") : "");
	else if (m_chosen.empty())
		ImGui::TextDisabled("%s", STR_C("Choose the scenery to add from the list."));
	else
	{
		ImGui::BeginDisabled(m_work != nullptr && m_work->step == Step::make);
		renderPlacement();
		ImGui::Separator();
		auto changed{ImGui::Checkbox(STR_C("One terrain where they overlap"), &m_options.divide)};
		if (ImGui::IsItemHovered())
			ImGui::SetTooltip("%s", STR_C("Where both have the same tracks, terrain and objects, only one of the two is left. Off, everything of both stays"));
		if (m_options.divide)
		{
			ImGui::TextUnformatted(STR_C("The shared tracks from:"));
			if (ImGui::RadioButton(m_baseName.c_str(), m_options.keepBase))
				changed = changed || false == std::exchange(m_options.keepBase, true);
			if (ImGui::RadioButton(m_chosen.c_str(), false == m_options.keepBase))
				changed = changed || std::exchange(m_options.keepBase, false);
		}
		changed = ImGui::Checkbox(STR_C("Join the ends of the tracks"), &m_options.joinTracks) || changed;
		changed = ImGui::Checkbox(STR_C("The trains of both"), &m_options.trains) || changed;
		if (changed)
			placed(m_options.placement);
		ImGui::Separator();
		ImGui::EndDisabled();
		renderReport();
	}
	ImGui::PopTextWrapPos();
}

void SceneryMergeWindow::renderPlaces(char const *title, std::vector<scenery_merge::Place> const &places)
{
	if (places.empty() || false == ImGui::TreeNode(title, "%s: %d", title, static_cast<int>(places.size())))
		return;
	int number{0};
	for (auto const &place : places)
	{
		ImGui::PushID(number++);
		if (ImGui::Selectable(place.text.c_str()))
		{
			m_centre = {place.point.x, place.point.z};
			m_scale = 0.5;
		}
		ImGui::PopID();
	}
	ImGui::TreePop();
}

void SceneryMergeWindow::renderReport()
{
	if (false == m_report.has_value())
	{
		if (m_placed && m_failure.empty())
			ImGui::TextDisabled("%s", STR_C("Working out the merge..."));
		return;
	}
	auto const &report{*m_report};
	auto const line{[](char const *text, std::size_t const count) {
		if (count > 0)
			ImGui::BulletText("%s: %zu", text, count);
	}};
	renderPlaces(STR_C("Tracks which meet"), report.met);
	renderPlaces(STR_C("Tracks joined"), report.joined);
	renderPlaces(STR_C("Ends left apart"), report.apart);
	line(STR_C("Shared tracks, left once"), report.sameTracks);
	line(STR_C("Tracks shortened to the seam"), report.cutTracks);
	line(STR_C("Objects doubled, left once"), report.objects);
	line(STR_C("Triangles of the terrain, left once"), report.triangles);
	line(STR_C("Events of what was left once"), report.logic);
	line(STR_C("Trains on the tracks left out"), report.trains);
	if (report.renamed > 0)
		ImGui::TextWrapped("%s", say("{} names both sceneries use got \"{}\" ahead in the added one", report.renamed, report.prefix).c_str());
	for (auto const &remark : report.warnings)
		ImGui::TextColored(kWarning, "%s", remark.Filled(STR(remark.text.c_str())).c_str());
}

void SceneryMergeWindow::renderDone()
{
	ImGui::PushTextWrapPos(0.0f);
	ImGui::TextUnformatted(say("{} is ready.", m_made).c_str());
	ImGui::TextDisabled("%s", STR_C("The two sceneries it was made of are as they were."));
	ImGui::Separator();
	renderReport();
	ImGui::PopTextWrapPos();
}

void SceneryMergeWindow::renderButtons()
{
	auto const making{m_work != nullptr && m_work->step == Step::make};
	if (false == m_failure.empty())
		ImGui::TextColored(kWarning, "%s", m_failure.c_str());
	else if (m_work != nullptr)
		ImGui::ProgressBar(static_cast<float>(m_work->progress.percent) / 100.0f, ImVec2(-1.0f, 0.0f), "");
	else if (m_host.unsaved() && m_made.empty())
	{
		ImGui::TextColored(kWarning, "%s", say("{} has changes that aren't saved: they won't be in the new scenery.", m_baseName).c_str());
		ImGui::SameLine();
		// read anew with what was saved
		if (ImGui::SmallButton(STR_C("Save")) && m_host.save())
		{
			m_haveBase = false;
			m_baseNeeded = true;
			m_failure.clear();
			stopWork();
			if (m_haveAdded)
				placed(m_options.placement);
		}
	}
	else
		ImGui::NewLine();
	if (m_made.empty())
	{
		ImGui::AlignTextToFramePadding();
		ImGui::TextUnformatted(STR_C("Name of the new scenery"));
		ImGui::SameLine();
		ImGui::SetNextItemWidth(300.0f);
		ImGui::BeginDisabled(making);
		if (ImGui::InputText("##mergename", m_name.data(), m_name.size(), ImGuiInputTextFlags_CharsNoBlank))
			m_failure.clear();
		ImGui::EndDisabled();
		ImGui::SameLine();
	}
	auto const *const action{m_made.empty() ? STR_C("Merge") : STR_C("Open the new scenery")};
	auto const &style{ImGui::GetStyle()};
	auto const width{[&style](char const *const label) { return ImGui::CalcTextSize(label).x + style.FramePadding.x * 2.0f; }};
	ImGui::SameLine(std::max(0.0f, ImGui::GetWindowContentRegionMax().x - width(action) - width(STR_C("Close")) - style.ItemSpacing.x));
	ImGui::BeginDisabled(making);
	if (ImGui::Button(STR_C("Close")))
		ImGui::CloseCurrentPopup();
	ImGui::EndDisabled();
	ImGui::SameLine();
	ImGui::BeginDisabled(making || (m_made.empty() && (false == ready() || m_name.front() == '\0' || m_work != nullptr || m_drag != Drag::none)));
	if (ImGui::Button(action))
	{
		if (m_made.empty())
			Merge();
		else if (false == m_host.open(m_made))
			m_failure = STR("The editor couldn't be started again");
	}
	ImGui::EndDisabled();
}
