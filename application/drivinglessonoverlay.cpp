/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/drivinglessonoverlay.h"

#include "application/uilayer.h"
#include "physics/vehicle.h"
#include "rendering/renderer.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/translation.h"
#include "utilities/utilities.h"
#include "vehicle/Driver.h"
#include "vehicle/DynObj.h"
#include "vehicle/Train.h"

#include "imgui/imgui.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <fstream>
#include <iterator>
#include <memory>

namespace
{

auto constexpr hintNames{std::to_array<std::string_view>({
#define DRIVER_HINT_DEF(a, b) #a,
#include "application/driverhints_def.h" // NOSONAR(cpp:S954) the list of the hints, expanded in place by DRIVER_HINT_DEF
#undef DRIVER_HINT_DEF
})};

std::optional<driver_hint> hint_named(std::string_view const Name)
{
	auto const found{std::ranges::find(hintNames, Name)};
	if (found == hintNames.end())
		return std::nullopt;
	return static_cast<driver_hint>(std::distance(hintNames.begin(), found));
}

// the values a step can wait for, in the units of the gauges: kV and bar
struct measured_value
{
	std::string_view name;
	float (*read)(physics::Vehicle const &);
};
auto constexpr measures{std::to_array<measured_value>({
    {"voltage", [](physics::Vehicle const &Vehicle) { return static_cast<float>(std::max<double>(Vehicle.pantographCircuit.SupplyVoltage(), Vehicle.GetTrainsetHighVoltage()) * 0.001); }},
    {"brakepipe", [](physics::Vehicle const &Vehicle) { return static_cast<float>(Vehicle.brakePipe.Pressure()); }},
    {"brakecylinder", [](physics::Vehicle const &Vehicle) { return static_cast<float>(Vehicle.brakes.cylinderPressure); }},
    {"mainreservoir", [](physics::Vehicle const &Vehicle) { return static_cast<float>(Vehicle.air.MainReservoirPressure()); }},
    {"pantographs", [](physics::Vehicle const &Vehicle) { return static_cast<float>(Vehicle.pantographAir.Pressure()); }},
})};

measured_value const *measure_named(std::string_view const Name)
{
	auto const found{std::ranges::find(measures, Name, &measured_value::name)};
	return found != measures.end() ? std::to_address(found) : nullptr;
}

// the names a lesson uses which the game doesn't know; empty if it knows them all
std::string unknown_name(driving_lesson::step const &Step)
{
	if (false == Step.command.empty() && false == simulation::commandMap.contains(Step.command))
		return std::format("unknown command \"{}\"", Step.command);
	if (false == Step.done.hint.empty() && false == hint_named(Step.done.hint).has_value())
		return std::format("unknown hint \"{}\"", Step.done.hint);
	if (false == Step.done.measure.empty() && measure_named(Step.done.measure) == nullptr)
		return std::format("unknown measure \"{}\"", Step.done.measure);
	return {};
}

double constexpr endTime{6.0}; // how long the end of the lesson is told [s]

// the name of a key as it is written on it
std::string key_name(std::string Key)
{
	std::ranges::transform(Key, Key.begin(), [](char const Character) {
		if (Character == '_')
			return ' ';
		return (Character >= 'a' && Character <= 'z') ? static_cast<char>(Character - 'a' + 'A') : Character;
	});
	return STR(Key);
}

ImU32 yellow(float const Alpha)
{
	return ImGui::GetColorU32(ImVec4(1.f, 0.82f, 0.12f, Alpha));
}

// soft rings around the element, which slowly grow and shrink. they are open in the middle: the element has to be seen
void draw_halo(ImVec2 const Centre, float const Radius)
{
	auto *drawlist{ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())};
	auto const pulse{0.5f + 0.5f * static_cast<float>(std::sin(ImGui::GetTime() * 3.5))};
	auto const radius{Radius * (1.f + 0.12f * pulse)};
	auto const width{std::max(2.f, Radius * 0.09f)};
	int constexpr rings{7};
	for (int ring{rings}; ring > 0; --ring)
	{
		auto const share{static_cast<float>(ring) / rings};
		drawlist->AddCircle(Centre, radius + width * static_cast<float>(ring), yellow((1.f - share) * (0.30f + 0.20f * pulse)), 0, width * 1.6f);
	}
	drawlist->AddCircle(Centre, radius, yellow(0.75f + 0.25f * pulse), 0, width);
}

// an arrow at the edge of the screen, swaying towards the element
void draw_arrow(ImVec2 const Tip, ImVec2 const Direction, float const Size)
{
	auto *drawlist{ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())};
	auto const pulse{0.5f + 0.5f * static_cast<float>(std::sin(ImGui::GetTime() * 3.5))};
	auto const at = [&](float const Along, float const Across) {
		auto const along{Along * Size - pulse * Size * 0.25f};
		return ImVec2{Tip.x + Direction.x * along - Direction.y * Across * Size, Tip.y + Direction.y * along + Direction.x * Across * Size};
	};
	// the outline first, for the light background of a window of the cab
	for (auto const &[colour, grow] : {std::pair{IM_COL32(0, 0, 0, 130), 0.12f}, std::pair{yellow(0.95f), 0.f}})
	{
		drawlist->AddTriangleFilled(at(0.f + grow * 1.6f, 0.f), at(-1.f - grow, 0.75f + grow * 1.6f), at(-1.f - grow, -0.75f - grow * 1.6f), colour);
		drawlist->AddQuadFilled(at(-1.f, 0.28f + grow), at(-1.f, -0.28f - grow), at(-1.8f - grow, -0.28f - grow), at(-1.8f - grow, 0.28f + grow), colour);
	}
}

// a tick in place of the key, the fonts may have none
void draw_tick(float const Size)
{
	auto const corner{ImGui::GetCursorScreenPos()};
	auto const points{std::to_array<ImVec2>({{corner.x + Size * 0.1f, corner.y + Size * 0.55f}, {corner.x + Size * 0.4f, corner.y + Size * 0.85f}, {corner.x + Size * 0.95f, corner.y + Size * 0.2f}})};
	ImGui::GetWindowDrawList()->AddPolyline(points.data(), static_cast<int>(points.size()), IM_COL32(90, 220, 110, 255), 0, std::max(2.f, Size * 0.14f));
	ImGui::Dummy(ImVec2(Size, Size));
}

// a key as a yellow plate
void draw_key(std::string const &Key)
{
	auto const size{ImGui::CalcTextSize(Key.c_str())};
	auto const gap{ImGui::GetFontSize() * 0.3f};
	auto const corner{ImGui::GetCursorScreenPos()};
	auto *drawlist{ImGui::GetWindowDrawList()};
	drawlist->AddRectFilled(corner, ImVec2(corner.x + size.x + 2.f * gap, corner.y + size.y), yellow(1.f), gap * 0.6f);
	drawlist->AddText(ImVec2(corner.x + gap, corner.y), IM_COL32(0, 0, 0, 255), Key.c_str());
	ImGui::Dummy(ImVec2(size.x + 2.f * gap, size.y));
}

} // namespace

void driving_lesson_overlay::load()
{
	auto const file{Global.SceneryFile.empty() ? std::string{} : driving_lesson::file_name(Global.asCurrentSceneryPath + Global.SceneryFile)};
	if (file == m_file)
		return;
	m_file = file;
	m_lesson = {};
	m_progress = {};
	m_finishedtime = 0.0;
	if (file.empty() || false == FileExists(file))
		return;

	std::ifstream stream(file, std::ios::binary);
	std::string const content{std::istreambuf_iterator<char>{stream}, std::istreambuf_iterator<char>{}};
	std::string error;
	auto lesson{driving_lesson::parse(content, error)};
	if (lesson.has_value())
	{
		for (std::size_t index{0}; index < lesson->steps.size() && error.empty(); ++index)
		{
			if (auto const unknown{unknown_name(lesson->steps[index])}; false == unknown.empty())
				error = std::format("step {}: {}", index + 1, unknown);
		}
	}
	if (false == error.empty())
	{
		ErrorLog(std::format("Bad lesson: {} in file \"{}\"", error, file));
		return;
	}
	m_lesson = std::move(*lesson);
	std::vector<bool> once;
	std::ranges::transform(m_lesson.steps, std::back_inserter(once), &driving_lesson::step::once);
	m_progress = driving_lesson::progress{std::move(once)};
	WriteLog(std::format("Lesson of {} steps: \"{}\"", m_lesson.steps.size(), file));
}

bool driving_lesson_overlay::is_met(driving_lesson::condition const &Condition, TTrain const &Train) const
{
	if (auto const *measure{measure_named(Condition.measure)}; measure != nullptr)
		return driving_lesson::in_range(Condition, measure->read(*Train.Dynamic()->physics));
	auto *const driver{Train.Dynamic()->Mechanik};
	auto const hint{hint_named(Condition.hint)};
	return driver != nullptr && hint.has_value() && driver->IsHintMet(*hint, Condition.parameter);
}

void driving_lesson_overlay::render()
{
	load();
	auto const *train{simulation::Train};
	if (m_lesson.steps.empty() || train == nullptr || train->Dynamic() == nullptr)
		return;

	auto const deltatime{static_cast<double>(ImGui::GetIO().DeltaTime)};
	std::vector<bool> met;
	std::ranges::transform(m_lesson.steps, std::back_inserter(met), [&](auto const &Step) { return is_met(Step.done, *train); });
	m_progress.update(met, deltatime);
	if (m_progress.finished())
	{
		m_finishedtime += deltatime;
		if (m_finishedtime > endTime)
		{
			m_lesson = {};
			return;
		}
	}
	else if (false == m_progress.ticked() && false == FreeFlyModeFlag)
	{
		render_pointer(*train);
	}
	render_command();
}

void driving_lesson_overlay::render_command()
{
	auto const finished{m_progress.finished()};
	auto const *viewport{ImGui::GetMainViewport()};
	ImGui::SetNextWindowPos(ImVec2(viewport->GetCenter().x, viewport->WorkPos.y + viewport->WorkSize.y * 0.06f), ImGuiCond_Always, ImVec2(0.5f, 0.f));
	ImGui::SetNextWindowViewport(viewport->ID);
	ImGui::SetNextWindowBgAlpha(0.95f);
	ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(ImGui::GetFontSize() * 1.2f, ImGui::GetFontSize() * 0.7f));
	ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, ImGui::GetFontSize() * 0.4f);
	auto stop{false};
	if (ImGui::Begin("driving lesson", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoDocking | ImGuiWindowFlags_NoNav | ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoMove))
	{
		auto *const font{ui_layer::font_bold != nullptr ? ui_layer::font_bold : ImGui::GetFont()};
		auto const scale{ImGui::GetFont()->FontSize / font->FontSize * 2.f}; // twice the text of the other windows
		ImGui::PushFont(font);
		ImGui::SetWindowFontScale(scale);
		auto const size{ImGui::GetFontSize()};
		if (finished)
		{
			ImGui::TextUnformatted(STR("Lesson completed").c_str());
			ImGui::SameLine();
			draw_tick(size);
		}
		else
		{
			auto const &step{m_lesson.steps[m_progress.current()]};
			ImGui::TextUnformatted(driving_lesson::text(step, Global.asLang).c_str());
			std::string key;
			if (false == step.command.empty() && m_keyhint)
				key = key_name(m_keyhint(simulation::commandMap.at(step.command)));
			if (m_progress.ticked())
			{
				ImGui::SameLine();
				draw_tick(size);
			}
			else if (false == key.empty())
			{
				ImGui::SameLine();
				draw_key(key);
			}
		}
		ImGui::PopFont();
		ImGui::SetWindowFontScale(1.f);
		if (false == finished)
		{
			auto const number{m_progress.current() + 1};
			auto const count{m_lesson.steps.size()};
			ImGui::AlignTextToFramePadding();
			ImGui::TextUnformatted(std::vformat(STR("Step {} of {}"), std::make_format_args(number, count)).c_str());
			ImGui::SameLine(0.f, ImGui::GetFontSize() * 2.f);
			stop = ImGui::SmallButton(STR_C("Stop the lesson"));
		}
	}
	ImGui::End();
	ImGui::PopStyleVar(2);
	if (stop)
	{
		WriteLog("Lesson stopped by the player");
		m_lesson = {};
	}
}

void driving_lesson_overlay::render_pointer(TTrain const &Train) const
{
	auto const &step{m_lesson.steps[m_progress.current()]};
	// the element under a flap can't be seen nor clicked: the flap comes first
	auto const cover{std::ranges::find(Train.Controls(), step.cover, &std::pair<std::string, TGauge const *>::first)};
	auto const covered{cover != Train.Controls().end() && cover->second->GetDesiredValue() < 0.5f};
	auto const offset{covered ? Train.ElementOffset(step.cover) : Train.ElementOffset(step.control, step.part)};
	if (false == offset.has_value())
		return;
	auto const *viewport{ImGui::GetMainViewport()};
	auto const relative{Train.Dynamic()->GetWorldPosition(*offset) - GfxRenderer->Camera_Position()};
	auto const point{glm::vec3{GfxRenderer->Camera_View_Matrix() * glm::vec4{glm::vec3{relative}, 1.f}}};
	auto const fov{glm::radians(Global.FieldOfView / std::max(Global.ZoomFactor, 0.01f))};
	auto const unit{ImGui::GetFontSize()};
	auto const pointer{driving_lesson::place(point, fov, {viewport->Size.x, viewport->Size.y}, unit * 2.f)};
	ImVec2 const position{viewport->Pos.x + pointer.position.x, viewport->Pos.y + pointer.position.y};
	if (pointer.visible)
		draw_halo(position, std::clamp(pointer.scale * step.size, unit * 0.9f, unit * 6.f));
	else
		draw_arrow(position, {pointer.direction.x, pointer.direction.y}, unit * 2.4f);
}
