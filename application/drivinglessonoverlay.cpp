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
#include "model/modelbox.h"
#include "model/Model3d.h"
#include "physics/vehicle.h"
#include "rendering/common/highlight.h"
#include "rendering/renderer.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/Timer.h"
#include "utilities/translation.h"
#include "utilities/utilities.h"
#include "vehicle/Driver.h"
#include "vehicle/DynObj.h"
#include "vehicle/Train.h"
#include "world/MemCell.h"

#include "imgui/imgui.h"

#include <algorithm>
#include <array>
#include <cfloat>
#include <cmath>
#include <format>
#include <fstream>
#include <iterator>
#include <memory>
#include <ranges>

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

// the values a step can wait for, in the units of the gauges: kV, bar and km/h; the master controller and the train brake by their positions,
// and 1 for a switch that is on, the line contactors closed or the relay of the converter that has tripped, else 0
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
    {"speed", [](physics::Vehicle const &Vehicle) { return static_cast<float>(Vehicle.Vel); }},
    {"mastercontroller", [](physics::Vehicle const &Vehicle) { return static_cast<float>(Vehicle.MainCtrlPos()); }},
    {"trainbrake", [](physics::Vehicle const &Vehicle) { return static_cast<float>(Vehicle.brakes.HandlePosition()); }},
    {"linecontactors", [](physics::Vehicle const &Vehicle) { return Vehicle.lineContactors.IsClosed() ? 1.0f : 0.0f; }},
    {"converter", [](physics::Vehicle const &Vehicle) { return Vehicle.converter.IsAllowed() ? 1.0f : 0.0f; }},
    {"converterrelay", [](physics::Vehicle const &Vehicle) { return Vehicle.converter.IsOverloaded() ? 1.0f : 0.0f; }},
    {"compressor", [](physics::Vehicle const &Vehicle) { return Vehicle.air.compressor.IsAllowed() ? 1.0f : 0.0f; }},
})};

measured_value const *measure_named(std::string_view const Name)
{
	auto const found{std::ranges::find(measures, Name, &measured_value::name)};
	return found != measures.end() ? std::to_address(found) : nullptr;
}

// the names a lesson uses which the game doesn't know; empty if it knows them all
std::string unknown_name(driving_lesson::conditions const &Conditions)
{
	for (auto const &condition : Conditions)
	{
		if (false == condition.hint.empty() && false == hint_named(condition.hint).has_value())
			return std::format("unknown hint \"{}\"", condition.hint);
		if (false == condition.measure.empty() && condition.measure != driving_lesson::distanceMeasure && measure_named(condition.measure) == nullptr)
			return std::format("unknown measure \"{}\"", condition.measure);
		// with the logic loaded by its regions the cell may come later: until then its condition doesn't hold
		if (false == condition.memcell.empty() && false == (Global.world_binary && Global.world_regions) && simulation::Memory.find(condition.memcell) == nullptr)
			return std::format("unknown memcell \"{}\"", condition.memcell);
	}
	return {};
}

std::string unknown_name(driving_lesson::instruction const &Instruction, driving_lesson::conditions const &Conditions)
{
	if (false == Instruction.command.empty() && false == simulation::commandMap.contains(Instruction.command))
		return std::format("unknown command \"{}\"", Instruction.command);
	return unknown_name(Conditions);
}

std::string unknown_name(driving_lesson::step const &Step)
{
	auto result{unknown_name(Step, Step.done)};
	for (auto correction{Step.corrections.begin()}; result.empty() && correction != Step.corrections.end(); ++correction)
		result = unknown_name(*correction, correction->when);
	return result;
}

// a command in a text to read which the game doesn't know; empty if it knows them all
std::string unknown_name(driving_lesson::texts const &Texts)
{
	std::string result;
	for (auto const &text : Texts | std::views::values)
	{
		driving_lesson::with_keys(text, [&result](std::string_view const Name) {
			if (std::string const command{Name}; false == simulation::commandMap.contains(command))
				result = std::format("unknown command \"{}\"", command);
			return std::string{};
		});
	}
	return result;
}

std::string unknown_name(driving_lesson::mistake const &Mistake)
{
	auto const result{unknown_name(Mistake.when)};
	return result.empty() ? unknown_name(Mistake.texts) : result;
}

// the first unknown name of a list, with the name and the number of its entry
template <typename Entry_> std::string unknown_name_of(std::vector<Entry_> const &List, std::string_view const Name)
{
	for (std::size_t index{0}; index < List.size(); ++index)
	{
		if (auto const unknown{unknown_name(List[index])}; false == unknown.empty())
			return std::format("{} {}: {}", Name, index + 1, unknown);
	}
	return {};
}

std::string unknown_name(driving_lesson::lesson const &Lesson)
{
	auto result{unknown_name_of(Lesson.steps, "step")};
	if (result.empty())
		result = unknown_name_of(Lesson.mistakes, "mistake");
	return result.empty() ? unknown_name(Lesson.ending) : result;
}

// whether the driver looks the way of the rear of the vehicle
bool looks_back(TDynamicObject const &Vehicle)
{
	return Vehicle.physics->CabOccupied() < 0 || (Vehicle.physics->CabOccupied() == 0 && Vehicle.physics->CabActive < 0);
}

// from the head of the vehicle. Back: the rear is its head
float distance_to(glm::vec3 const &Place, TDynamicObject const &Vehicle, bool const Back)
{
	auto const head{Vehicle.CouplerPosition(Back ? VehicleEnd::rear : VehicleEnd::front)};
	return driving_lesson::distance_ahead(head, Back ? -Vehicle.VectorFront() : Vehicle.VectorFront(), glm::dvec3{Place});
}

double constexpr preparationTime{180.0}; // the longest the AI driver may take to start the engine [s]
// how long it runs before the player gets it [s]: a compressor that starts within 1.5 s of the converter opens the line breaker,
// but only with the player at the controls
double constexpr settlingTime{3.0};
// the simulation starts from 0 s, and goes on from the time of the saving in a game loaded from a file [s]
double constexpr startTime{10.0};
float constexpr preparedPipe{4.5f}; // [bar] in the brake pipe; an empty one opens the line breaker again
double constexpr endTime{6.0}; // how long the end of the lesson is told [s]
double constexpr endingTime{20.0}; // the same with a text to read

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

// a short text on a dark plate, with its middle as near to the place as the screen lets it be
void draw_note(ImVec2 const Place, std::string const &Text, ImFont *Font, float const Size)
{
	auto const *viewport{ImGui::GetMainViewport()};
	auto const extent{Font->CalcTextSizeA(Size, FLT_MAX, 0.f, Text.c_str())};
	ImVec2 const half{extent.x * 0.5f + Size * 0.6f, extent.y * 0.5f + Size * 0.35f};
	auto const fit = [Size](float const At, float const Half, float const Least, float const Length) {
		return std::clamp(At, Least + Half + Size * 0.5f, std::max(Least + Half + Size * 0.5f, Least + Length - Half - Size * 0.5f));
	};
	ImVec2 const middle{fit(Place.x, half.x, viewport->Pos.x, viewport->Size.x), fit(Place.y, half.y, viewport->Pos.y, viewport->Size.y)};
	auto *drawlist{ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())};
	drawlist->AddRectFilled(ImVec2(middle.x - half.x, middle.y - half.y), ImVec2(middle.x + half.x, middle.y + half.y), IM_COL32(12, 14, 18, 235), Size * 0.3f);
	drawlist->AddText(Font, Size, ImVec2(middle.x - extent.x * 0.5f, middle.y - extent.y * 0.5f), IM_COL32(255, 255, 255, 255), Text.c_str());
}

// a tick in place of the key, the fonts may have none
void draw_tick(ImVec2 const Corner, float const Size)
{
	auto const points{std::to_array<ImVec2>({{Corner.x + Size * 0.05f, Corner.y + Size * 0.55f}, {Corner.x + Size * 0.35f, Corner.y + Size * 0.85f}, {Corner.x + Size * 0.95f, Corner.y + Size * 0.15f}})};
	ImGui::GetWindowDrawList()->AddPolyline(points.data(), static_cast<int>(points.size()), IM_COL32(90, 220, 110, 255), 0, std::max(2.f, Size * 0.16f));
}

float constexpr barHeight{0.075f}; // of the bar with the command, in the heights of the window

} // namespace

void driving_lesson_overlay::load()
{
	auto const file{Global.SceneryFile.empty() ? std::string{} : driving_lesson::file_name(Global.asCurrentSceneryPath + Global.SceneryFile)};
	if (file == m_file)
		return;
	m_file = file;
	m_lesson = {};
	m_progress = {};
	m_instruction = nullptr;
	m_mistake = {};
	m_preparation = preparation::none;
	m_preparationtime = 0.0;
	m_readytime = 0.0;
	m_finishedtime = 0.0;
	m_viewedsteps = 0;
	m_viewmoved = false;
	m_glide = {};
	m_back.reset();
	if (file.empty() || false == FileExists(file))
		return;

	std::ifstream stream(file, std::ios::binary);
	std::string const content{std::istreambuf_iterator<char>{stream}, std::istreambuf_iterator<char>{}};
	std::string error;
	auto lesson{driving_lesson::parse(content, error)};
	if (lesson.has_value())
		error = unknown_name(*lesson);
	if (false == error.empty())
	{
		ErrorLog(std::format("Bad lesson: {} in file \"{}\"", error, file));
		return;
	}
	// a saved game keeps nothing of the lesson: the engine would be taken from the player on the way, and the places passed count as mistakes
	if (Timer::GetTime() > startTime && (lesson->prepared || false == lesson->mistakes.empty()))
	{
		WriteLog(std::format("Lesson left out, the game goes on from a saved one: \"{}\"", file));
		return;
	}
	m_lesson = std::move(*lesson);
	std::vector<bool> once;
	std::ranges::transform(m_lesson.steps, std::back_inserter(once), &driving_lesson::step::once);
	m_progress = driving_lesson::progress{std::move(once)};
	m_preparation = m_lesson.prepared ? preparation::waiting : preparation::none;
	WriteLog(std::format("Lesson of {} steps: \"{}\"", m_lesson.steps.size(), file));
}

bool driving_lesson_overlay::is_met(driving_lesson::condition const &Condition, TTrain const &Train) const
{
	if (Condition.place.has_value())
		return driving_lesson::in_range(Condition, distance_to(*Condition.place, *Train.Dynamic(), m_back.value_or(looks_back(*Train.Dynamic()))));
	if (auto const *cell{Condition.memcell.empty() ? nullptr : simulation::Memory.find(Condition.memcell)}; cell != nullptr)
		return driving_lesson::in_range(Condition, static_cast<float>(cell->Value1()));
	if (auto const *measure{measure_named(Condition.measure)}; measure != nullptr)
		return driving_lesson::in_range(Condition, measure->read(*Train.Dynamic()->physics));
	auto *const driver{Train.Dynamic()->Mechanik};
	auto const hint{hint_named(Condition.hint)};
	return driver != nullptr && hint.has_value() && driver->IsHintMet(*hint, Condition.parameter);
}

bool driving_lesson_overlay::are_met(driving_lesson::conditions const &Conditions, TTrain const &Train) const
{
	return std::ranges::all_of(Conditions, [&](auto const &Condition) { return is_met(Condition, Train); });
}

bool driving_lesson_overlay::prepare(TTrain const &Train, double const Deltatime)
{
	using enum preparation;
	if (m_preparation == none)
		return false;
	auto *const driver{Train.Dynamic()->Mechanik};
	m_preparationtime += Deltatime;
	auto const late{m_preparationtime > preparationTime};
	auto const ready{driver != nullptr && driver->EngineActive() && Train.Dynamic()->physics->brakePipe.Pressure() >= preparedPipe};
	m_readytime = ready ? m_readytime + Deltatime : 0.0;
	if (m_readytime < settlingTime && false == late)
	{
		// each time: at the start the game itself gives the vehicle to the player, a moment after the lesson is there
		if (driver != nullptr)
		{
			driver->TakeControl(true);
			m_preparation = running;
		}
		return true;
	}
	if (late)
		ErrorLog(std::format("Lesson: the engine isn't ready after {} s", preparationTime));
	if (m_preparation == running && driver != nullptr)
		driver->TakeControl(false);
	m_preparation = none;
	return false;
}

void driving_lesson_overlay::choose_instruction(TTrain const &Train)
{
	m_instruction = nullptr;
	if (m_progress.finished())
		return;
	auto const &step{m_lesson.steps[m_progress.current()]};
	m_instruction = &step;
	if (m_progress.ticked())
		return;
	if (auto const correction{std::ranges::find_if(step.corrections, [&](auto const &Correction) { return are_met(Correction.when, Train); })}; correction != step.corrections.end())
		m_instruction = std::to_address(correction);
}

void driving_lesson_overlay::update_progress(TTrain const &Train, double const Deltatime)
{
	// the way of the lesson stays as it was when the player goes to the other cab
	if (false == m_back.has_value() && Train.Dynamic()->physics->CabOccupied() != 0)
		m_back = looks_back(*Train.Dynamic());
	std::vector<bool> met;
	std::ranges::transform(m_lesson.steps, std::back_inserter(met), [&](auto const &Step) { return are_met(Step.done, Train); });
	m_progress.update(met, Deltatime);
	auto const mistake{std::ranges::find_if(m_lesson.mistakes, [&](auto const &Mistake) { return are_met(Mistake.when, Train); })};
	m_progress.check(mistake != m_lesson.mistakes.end(), Deltatime);
	if (m_progress.failed() && m_mistake.empty() && mistake != m_lesson.mistakes.end())
		m_mistake = mistake->texts;
}

void driving_lesson_overlay::close()
{
	// the engine half started is given back as it is
	if (auto const *train{simulation::Train}; m_preparation == preparation::running && train != nullptr && train->Dynamic() != nullptr && train->Dynamic()->Mechanik != nullptr)
		train->Dynamic()->Mechanik->TakeControl(false);
	m_preparation = preparation::none;
	m_instruction = nullptr;
	m_lesson = {};
}

void driving_lesson_overlay::render()
{
	load();
	auto *train{simulation::Train};
	if (m_lesson.steps.empty() || train == nullptr || train->Dynamic() == nullptr)
		return;

	auto const deltatime{static_cast<double>(ImGui::GetIO().DeltaTime)};
	if (prepare(*train, Timer::GetDeltaTime())) // the time of the simulation: the engine doesn't start with the game paused
	{
		render_command();
		return;
	}
	update_progress(*train, deltatime);
	if (m_progress.failed())
	{
		render_command();
		render_note(m_mistake);
		return;
	}
	choose_instruction(*train);
	update_view(*train, std::min(deltatime, 0.05));
	if (m_progress.finished())
	{
		m_finishedtime += deltatime;
		if (m_finishedtime > (m_lesson.ending.empty() ? endTime : endingTime))
		{
			close();
			return;
		}
	}
	else if (false == m_progress.ticked() && false == FreeFlyModeFlag)
	{
		render_pointer(*train);
	}
	render_command();
	if (m_progress.finished())
		render_note(m_lesson.ending);
}

std::string driving_lesson_overlay::key_of(std::string const &Command) const
{
	return m_keyhint ? key_name(m_keyhint(simulation::commandMap.at(Command))) : std::string{};
}

void driving_lesson_overlay::render_note(driving_lesson::texts const &Texts) const
{
	if (Texts.empty())
		return;
	auto const *viewport{ImGui::GetMainViewport()};
	auto const text{driving_lesson::with_keys(driving_lesson::text(Texts, Global.asLang), [this](std::string_view const Name) { return key_of(std::string{Name}); })};
	draw_note(ImVec2(viewport->GetCenter().x, viewport->WorkPos.y + viewport->Size.y * (0.012f + barHeight + 0.035f)), text, ui_look::font_loading, viewport->Size.y * 0.032f);
}

driving_lesson_overlay::bar_texts driving_lesson_overlay::texts_of_bar() const
{
	if (m_preparation != preparation::none)
		return {.command = STR("The locomotive is being started, wait"), .stop = STR("Stop the lesson")};
	if (m_progress.failed())
		return {.command = STR("Lesson not completed"), .stop = STR("Close the lesson")};
	if (m_instruction == nullptr)
		return {.command = STR("Lesson completed"), .done = true};
	return {.number = driving_lesson::number_of(m_lesson.steps, m_progress.current()),
	        .command = driving_lesson::text(m_instruction->texts, Global.asLang),
	        .key = m_instruction->command.empty() ? std::string{} : key_of(m_instruction->command),
	        .stop = STR("Stop the lesson"),
	        .done = m_progress.ticked()};
}

void driving_lesson_overlay::render_command()
{
	auto const texts{texts_of_bar()};
	auto const &number{texts.number};
	auto const &command{texts.command};
	auto const &key{texts.key};
	auto const &stop{texts.stop};
	auto const done{texts.done};
	auto const *viewport{ImGui::GetMainViewport()};
	auto *const font{ui_look::font_loading};
	auto *const smallfont{ImGui::GetFont()};
	auto const smallsize{ImGui::GetFontSize()};

	// all of it in a row, as large as the window lets it be
	auto const height{viewport->Size.y * barHeight};
	auto size{height * 0.56f};
	auto const width = [font](float const Size, std::string const &Text) { return Text.empty() ? 0.f : font->CalcTextSizeA(Size, FLT_MAX, 0.f, Text.c_str()).x; };
	auto const stopwidth{stop.empty() ? 0.f : smallfont->CalcTextSizeA(smallsize, FLT_MAX, 0.f, stop.c_str()).x + smallsize * 1.2f};
	auto const row = [&](float const Size) {
		auto const mark{key.empty() && false == done ? 0.f : std::max(width(Size, key) + Size * 0.8f, Size) + Size * 0.6f};
		return width(Size, number) + (number.empty() ? 0.f : Size * 0.6f) + width(Size, command) + mark + (stop.empty() ? 0.f : stopwidth + Size) + Size * 1.4f;
	};
	auto const longest{viewport->Size.x * 0.97f};
	if (auto const length{row(size)}; length > longest)
		size *= std::max(0.4f, (longest - stopwidth) / std::max(length - stopwidth, 1.f));

	ImGui::SetNextWindowPos(ImVec2(viewport->GetCenter().x, viewport->WorkPos.y + viewport->Size.y * 0.012f), ImGuiCond_Always, ImVec2(0.5f, 0.f));
	ImGui::SetNextWindowSize(ImVec2(row(size), height));
	ImGui::SetNextWindowViewport(viewport->ID);
	ImGui::PushStyleColor(ImGuiCol_WindowBg, IM_COL32(12, 14, 18, 245));
	ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.f, 0.f));
	ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding, height * 0.16f);
	ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.f);
	auto stopped{false};
	if (ImGui::Begin("driving lesson", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoDocking | ImGuiWindowFlags_NoNav | ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoMove))
	{
		auto *drawlist{ImGui::GetWindowDrawList()};
		auto const corner{ImGui::GetWindowPos()};
		auto const top{corner.y + (height - size) * 0.5f};
		auto x{corner.x + size * 0.7f};
		if (false == number.empty())
		{
			drawlist->AddText(font, size, ImVec2(x, top), yellow(1.f), number.c_str());
			x += width(size, number) + size * 0.6f;
		}
		drawlist->AddText(font, size, ImVec2(x, top), IM_COL32(255, 255, 255, 255), command.c_str());
		x += width(size, command) + size * 0.6f;
		if (done)
		{
			draw_tick(ImVec2(x, top), size);
		}
		else if (false == key.empty())
		{
			auto const plate{width(size, key) + size * 0.8f};
			drawlist->AddRectFilled(ImVec2(x, top - size * 0.12f), ImVec2(x + plate, top + size * 1.12f), yellow(1.f), size * 0.18f);
			drawlist->AddText(font, size, ImVec2(x + size * 0.4f, top), IM_COL32(0, 0, 0, 255), key.c_str());
		}
		if (false == stop.empty())
		{
			auto const buttonheight{smallsize * 1.7f};
			ImGui::SetCursorPos(ImVec2(ImGui::GetWindowWidth() - stopwidth - size * 0.4f, (height - buttonheight) * 0.5f));
			stopped = ImGui::Button(stop.c_str(), ImVec2(stopwidth, buttonheight));
		}
	}
	ImGui::End();
	ImGui::PopStyleVar(3);
	ImGui::PopStyleColor();
	if (stopped)
	{
		WriteLog("Lesson stopped by the player");
		close();
	}
}

void driving_lesson_overlay::render_pointer(TTrain const &Train) const
{
	if (m_instruction == nullptr)
		return;
	auto const &instruction{*m_instruction};
	auto const *vehicle{Train.Dynamic()};
	std::vector<TSubModel *> parts;
	// the element under a flap can't be seen nor clicked: the flap comes first
	auto const cover{std::ranges::find(Train.Controls(), instruction.cover, &std::pair<std::string, TGauge const *>::first)};
	if (auto const covered{cover != Train.Controls().end() && cover->second->GetDesiredValue() < 0.5f}; covered)
	{
		parts.emplace_back(cover->second->SubModel);
	}
	else if (vehicle->mdKabina != nullptr)
	{
		std::ranges::transform(instruction.parts, std::back_inserter(parts), [vehicle](auto const &Name) { return vehicle->mdKabina->GetFromName(Name); });
	}
	std::erase(parts, nullptr);
	if (auto *const element{Train.Element(instruction.control)}; parts.empty() && element != nullptr)
		parts.emplace_back(element);
	auto const box{Train.ElementBox(parts)};
	auto const middle{box.middle()};
	if (false == middle.has_value())
		return;

	auto const *viewport{ImGui::GetMainViewport()};
	auto const relative{vehicle->GetWorldPosition(*middle) - GfxRenderer->Camera_Position()};
	auto const point{glm::vec3{GfxRenderer->Camera_View_Matrix() * glm::vec4{glm::vec3{relative}, 1.f}}};
	auto const fov{glm::radians(Global.FieldOfView / std::max(Global.ZoomFactor, 0.01f))};
	auto const size{viewport->Size.y * 0.055f};
	auto const pointer{driving_lesson::place(point, fov, {viewport->Size.x, viewport->Size.y}, size * 0.8f)};
	GfxRenderer->Highlight({.parts = std::move(parts), .vehicle = vehicle, .least = box.least(), .most = box.most(), .strength = gfx::highlight_pulse(ImGui::GetTime())});
	if (pointer.visible)
		return;
	ImVec2 const position{viewport->Pos.x + pointer.position.x, viewport->Pos.y + pointer.position.y};
	draw_arrow(position, {pointer.direction.x, pointer.direction.y}, size);
	// a mouse which picks the controls turns the view only with its right button held
	auto const &text{Global.ControlPicking ? STR("Hold the right mouse button to look around") : STR("Move the mouse to look around")};
	// above the arrow in the lower half of the screen and under it in the upper one, clear of the whole of it
	auto const side{pointer.position.y > viewport->Size.y * 0.5f ? -1.f : 1.f};
	auto const clear{2.05f * std::max(0.f, -pointer.direction.y * side) + 0.9f * std::abs(pointer.direction.x) + 0.65f};
	draw_note(ImVec2(position.x - pointer.direction.x * size, position.y + side * clear * size), text, ui_look::font_loading, viewport->Size.y * 0.028f);
}

void driving_lesson_overlay::update_view(TTrain &Train, double const Deltatime)
{
	if (FreeFlyModeFlag || Global.CabWindowOpen || Train.Dynamic()->physics->CabOccupied() == 0)
		return;
	auto const cab{Train.Dynamic()->physics->CabOccupied()};
	if (auto const current{m_progress.current()}; current >= m_viewedsteps)
	{
		m_viewedsteps = current + 1;
		if (m_viewmoved)
		{
			// back to where the player was. the way he has turned the head himself since stays
			auto const turned{glm::length(Train.pMechViewAngle - m_viewangle) > 0.15f};
			m_glide = {-m_viewway, turned ? glm::vec2{0.f} : -m_viewturn};
			m_viewmoved = false;
		}
		auto *const element{current < m_lesson.steps.size() ? Train.Element(m_lesson.steps[current].control) : nullptr};
		if (element != nullptr && m_lesson.steps[current].view.has_value())
		{
			if (auto const middle{Train.ElementBox({element}).middle()}; middle.has_value())
			{
				m_viewway = driving_lesson::vehicle_way(*m_lesson.steps[current].view, cab);
				m_viewangle = driving_lesson::view_angles(*middle - glm::vec3{Train.pMechOffset} - m_viewway, cab);
				m_viewturn = m_viewangle - Train.pMechViewAngle;
				m_glide = {m_viewway, m_viewturn};
				m_viewmoved = true;
			}
		}
	}
	auto const change{m_glide.update(Deltatime)};
	Train.pMechOffset += glm::dvec3{change.way};
	Train.pMechViewAngle += change.turn;
}
