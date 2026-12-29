/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// GeoTools, Green strips: the page of it, the preview over the view and the commands of the self-test. What it asks of the editor
// is in application/editormodevergeground.cpp

#include "stdafx.h"
#include "application/editormodeverge.h"
#include "application/editormodeshared.h"
#include "application/editorprojection.h"
#include "editor/editorKilometrage.hpp"
#include "editor/editorSettings.hpp"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/translation.h"
#include "utilities/utilities.h"
#include "imgui/imgui.h"

#include <algorithm>
#include <array>
#include <cfloat>
#include <cmath>
#include <format>
#include <iterator>
#include <utility>

namespace
{

double constexpr previewReach{120.0}; // m from the camera
double constexpr previewStep{1.0}; // m between the dots
double constexpr previewMoved{25.0}; // m the camera goes before the dots are made anew
double constexpr firstHalf{250.0}; // m each way from the camera, the section of a line just taken

std::array<ImU32, 6> constexpr zoneColours{IM_COL32(230, 160, 70, 255), IM_COL32(120, 220, 90, 255), IM_COL32(60, 150, 230, 255),
                                           IM_COL32(220, 90, 200, 255), IM_COL32(240, 230, 90, 255), IM_COL32(90, 230, 220, 255)};

VergeCover coverOf(double const width, double const feather, double const noise)
{
	VergeCover cover;
	cover.shape.width = width;
	cover.shape.feather = feather;
	cover.shape.noise = noise;
	return cover;
}

VergeCover grassed(VergeCover cover, char const *const material, char const *const kind, double const fullness, double const clumps)
{
	cover.material = material;
	cover.grass = *kind == '\0' ? VergeCover::Grass::away : VergeCover::Grass::grown;
	cover.grassKind = kind;
	cover.fullness = fullness;
	cover.shape.clumps = clumps;
	return cover;
}

// models of a group of the node bank as it comes with the game; without the group nothing is planted
VergeCover planted(VergeCover cover, char const *const group, double const density, double const spacing)
{
	cover.models.source = 2;
	cover.models.group = group;
	cover.shape.density = density;
	cover.shape.spacing = spacing;
	return cover;
}

// to start with, to be changed by the eye: the widths and the densities are no measure of a real line
std::vector<VergeRecipe> const &readyRecipes()
{
	static std::vector<VergeRecipe> const recipes{
	    {STRN("Main line, mown"),
	     {grassed(coverOf(1.5, 0.8, 0.4), "gravel02", "", 1.0, 0.0), grassed(coverOf(4.5, 2.0, 1.0), "grass", "lawn", 0.8, 0.0), grassed(coverOf(9.0, 3.0, 2.0), "grass2", "meadow", 0.9, 0.3)}},
	    {STRN("Side line, overgrown"),
	     {grassed(coverOf(1.0, 1.0, 0.8), "ground03", "weeds", 0.5, 0.7), grassed(coverOf(4.5, 2.5, 1.5), "grass_new2", "meadow", 0.8, 0.5),
	      planted(grassed(coverOf(12.0, 4.0, 3.0), "grassdarkgreen2", "tall grass", 1.0, 0.5), "Krzaki", 2.0, 2.5)}},
	    {STRN("Dry embankment"),
	     {grassed(coverOf(1.5, 1.0, 0.6), "ground062", "weeds", 0.3, 0.8), grassed(coverOf(5.0, 2.5, 1.5), "grassdead3", "dry grass", 0.9, 0.4),
	      planted(grassed(coverOf(9.0, 4.0, 2.5), "grass_new2", "tall grass", 0.7, 0.7), "Krzaki", 0.6, 3.0)}},
	    {STRN("Edge of a wood"),
	     {grassed(coverOf(1.5, 0.8, 0.5), "ground03", "weeds", 0.4, 0.7), grassed(coverOf(4.5, 2.0, 1.5), "grass2", "tall grass", 0.8, 0.4),
	      planted(grassed(coverOf(5.0, 2.5, 2.0), "ground02", "weeds", 0.5, 0.6), "Krzaki", 4.0, 1.8), planted(grassed(coverOf(10.0, 3.0, 2.0), "ground02", "", 1.0, 0.0), "Male drzewka", 3.0, 3.0)}},
	};
	return recipes;
}

bool sliderOf(char const *label, double &value, double const least, double const most, char const *format)
{
	auto shown{static_cast<float>(value)};
	ImGui::SetNextItemWidth(130.0f);
	if (false == ImGui::SliderFloat(label, &shown, static_cast<float>(least), static_cast<float>(most), format, ImGuiSliderFlags_AlwaysClamp))
		return false;
	value = shown;
	return true;
}

std::vector<verge::Zone> shapesOf(std::vector<VergeCover> const &covers)
{
	std::vector<verge::Zone> zones;
	std::ranges::transform(covers, std::back_inserter(zones), &VergeCover::shape);
	return zones;
}

} // namespace

VergeTool::VergeTool(Host Editor) : m_editor{std::move(Editor)}, m_covers{readyRecipes().front().covers} {}

glm::dvec2 VergeTool::placeAt(double const Station, double const Offset) const
{
	auto const &axis{m_line->axis};
	auto const after{static_cast<std::size_t>(std::ranges::lower_bound(axis.station, Station) - axis.station.begin())};
	return verge::PointAt(axis, Station) + axis.right[std::min(after, axis.Size() - 1)] * Offset;
}

double VergeTool::stationOf(glm::dvec2 const &Place) const
{
	return verge::StationOf(m_line->axis, Place);
}

bool VergeTool::onLine(glm::dvec2 const &Place) const
{
	return glm::distance(verge::PointAt(m_line->axis, stationOf(Place)), Place) < 1.0;
}

double VergeTool::cameraStation() const
{
	auto const camera{m_editor.cameraPosition()};
	return stationOf({camera.x, camera.z});
}

std::string VergeTool::stationText(double const Station) const
{
	auto const &axis{m_line->axis};
	auto const after{static_cast<std::size_t>(std::ranges::lower_bound(axis.station, Station) - axis.station.begin())};
	if (axis.km)
		if (auto const km{axis.km(std::min(after, axis.Size() - 1))}; std::isfinite(km))
			return "km " + kilometrage::text(km);
	return std::format("{:.0f} m", Station);
}

// a line taken in another scenery means nothing in this one
void VergeTool::forgetOther()
{
	if (m_of == Global.SceneryFile)
		return;
	m_of = Global.SceneryFile;
	m_line.reset();
	m_strip.clear();
	m_beds.clear();
	m_preview.dots.clear();
	m_status.clear();
}

void VergeTool::start(Line Of)
{
	m_line = std::move(Of);
	m_seed = static_cast<std::uint32_t>(LocalRandom(0.0, 4294967295.0));
	m_beds = m_editor.beds(*m_line);
	m_taken = m_editor.taken(*m_line);
	m_status.clear();
	m_preview.due = true;
	m_roomDue = true;
}

void VergeTool::takeLine()
{
	m_strip.clear();
	m_line.reset();
	m_preview.dots.clear();
	auto line{m_editor.lineBy(m_editor.cameraPosition())};
	if (false == line.has_value())
	{
		m_status = STR("No track near the camera");
		return;
	}
	start(std::move(*line));
	auto const middle{cameraStation()};
	// strips lie here already: laid beside them, another set would only double the models
	auto const book{m_editor.book()};
	auto const here = [this, middle](VergeStrip const &Strip) {
		auto const [from, to]{std::minmax({stationOf(Strip.from), stationOf(Strip.to)})};
		return onLine(Strip.from) && onLine(Strip.to) && middle >= from && middle <= to;
	};
	if (auto const known{std::ranges::find_if(book->strips, here)}; known != book->strips.end())
	{
		open(*known);
		return;
	}
	m_section.from = std::max(0.0, middle - firstHalf);
	m_section.to = std::min(m_line->axis.station.back(), middle + firstHalf);
}

void VergeTool::open(VergeStrip const &Strip)
{
	m_preview.dots.clear();
	auto line{m_editor.lineBy({Strip.at.x, 0.0, Strip.at.y})};
	if (false == line.has_value())
	{
		m_status = STR("The track of these strips isn't there any more");
		return;
	}
	start(std::move(*line));
	m_strip = Strip.id;
	m_covers = Strip.covers;
	m_room = Strip.room;
	m_seed = Strip.seed;
	m_section.from = stationOf(Strip.from);
	m_section.to = stationOf(Strip.to);
	m_section.sides = Strip.sides;
	m_section.across = Strip.across;
	// the line may be taken from its other end this time
	if (m_section.from > m_section.to)
	{
		std::swap(m_section.from, m_section.to);
		std::swap(m_section.sides[0], m_section.sides[1]);
	}
	if (false == onLine(Strip.from) || false == onLine(Strip.to))
		m_status = STR("The track was changed since the strips were laid: check the section before laying them again");
}

void VergeTool::lay()
{
	auto laid{m_editor.lay({*m_line, m_section, m_covers, m_room, m_seed, m_strip, m_keep})};
	if (false == laid.id.empty())
		m_strip = std::move(laid.id);
	m_status = std::move(laid.status);
	m_preview.due = true;
	WriteLog("Editor: green strips - " + m_status);
}

bool VergeTool::plants() const
{
	return std::ranges::any_of(m_covers, &VergeCover::Plants);
}

// reading the templates can take a minute from a cold disk, too long for the window to stand still
bool VergeTool::waitsForSignals() const
{
	return plants() && m_room.signals && false == m_editor.signalsRead();
}

void VergeTool::remove(std::string const &Id)
{
	m_status = m_editor.remove(Id, m_keep);
	if (m_strip == Id && m_editor.book()->Find(Id) == nullptr)
		m_strip.clear();
	WriteLog("Editor: green strips - " + m_status);
}

// the textures the game doesn't have are left out: the ground keeps the ones it has there
void VergeTool::apply(VergeRecipe const &Recipe)
{
	m_covers = Recipe.covers;
	m_room = Recipe.room;
	for (auto &cover : m_covers)
		if (false == cover.material.empty() && false == m_editor.textureThere(cover.material))
			cover.material.clear();
	m_preview.due = true;
	m_roomDue = true;
}

void VergeTool::keepRecipe()
{
	auto &kept{EditorSettings.verge_recipes()};
	std::erase_if(kept, [this](std::string const &Text) {
		auto const recipe{verge::ReadRecipe(Text)};
		return recipe.has_value() && recipe->name == m_recipeName;
	});
	kept.push_back(verge::WriteRecipe({m_recipeName, m_covers, m_room}));
	EditorSettings.save();
	m_status = format(STR_C("Recipe %s kept"), m_recipeName.c_str());
}

void VergeTool::RenderPage()
{
	forgetOther();
	// a strip taken back with Ctrl+Z is a new one again
	if (false == m_strip.empty() && m_editor.book()->Find(m_strip) == nullptr)
		m_strip.clear();
	ImGui::TextWrapped("%s", STR_C("The textures of the ground, the 3D grass and the bushes along a line, in zones side by side from the edge of the track bed. Fields, roads, water and other tracks are left as they are"));
	if (m_editor.broken())
		ImGui::TextWrapped("%s", STR_C("The green strips of this terrain couldn't be read whole, the log says what is wrong. Saving the scenery keeps the files as they are under other names"));
	if (ImGui::Button(STR_C("Take the line by the camera"), ImVec2(-FLT_MIN, 0.0f)))
		takeLine();
	renderStrips();
	if (m_line.has_value())
		renderSection();
	renderRecipes();
	renderZones();
	renderRoom();
	ImGui::Separator();
	if (ImGui::Checkbox(STR_C("Show the zones on the ground##verge"), &m_preview.shown))
		m_preview.due = true;
	ImGui::Checkbox(STR_C("Leave what was changed by hand##verge"), &m_keep);
	item_tooltip("Laid again or removed, the strips leave the ground painted by hand since, and the models moved or removed. Off, those go too");
	ImGui::BeginDisabled(false == m_line.has_value() || m_section.to <= m_section.from);
	if (main_button(m_strip.empty() ? STR_C("Lay the strips") : STR_C("Lay the strips again"), ImVec2(-FLT_MIN, tall_button_height())))
	{
		if (waitsForSignals())
			m_status = STR("The templates of the signals are being read: lay the strips again in a moment");
		else
			lay();
	}
	ImGui::EndDisabled();
	item_tooltip("Ctrl+Z takes it back in one step");
	if (false == m_status.empty())
		ImGui::TextWrapped("%s", m_status.c_str());
}

void VergeTool::renderStrips()
{
	auto const book{m_editor.book()};
	if (book->strips.empty() || false == ImGui::TreeNodeEx("##strips", ImGuiTreeNodeFlags_DefaultOpen, STR_C("Strips laid: %zu"), book->strips.size()))
		return;
	std::string gone;
	for (auto const &strip : book->strips)
	{
		ImGui::PushID(strip.id.c_str());
		if (ImGui::SmallButton(STR_C("Remove##verge")))
			gone = strip.id;
		item_tooltip("The ground goes back to what it was before the strips and their models are removed; what was changed by hand stays");
		ImGui::SameLine();
		if (auto const label{std::format("{} ({:.0f} m)", strip.label, glm::distance(strip.from, strip.to))}; ImGui::Selectable(label.c_str(), strip.id == m_strip))
			open(strip);
		ImGui::PopID();
	}
	ImGui::TreePop();
	if (false == gone.empty())
		remove(gone);
}

void VergeTool::renderRecipes()
{
	ImGui::SetNextItemWidth(-FLT_MIN);
	if (ImGui::BeginCombo("##vergerecipe", STR_C("Take the zones of a recipe...")))
	{
		for (auto const &recipe : readyRecipes())
			if (ImGui::Selectable(STR(recipe.name).c_str()))
				apply(recipe);
		ImGui::Separator();
		for (auto const &text : EditorSettings.verge_recipes())
			if (auto const recipe{verge::ReadRecipe(text)}; recipe.has_value() && ImGui::Selectable((recipe->name + "##kept").c_str()))
				apply(*recipe);
		ImGui::EndCombo();
	}
	item_tooltip("The ready ones are a start, to be fitted by the eye. A texture the game doesn't have is left out");
	std::array<char, 64> name{};
	*std::format_to_n(name.data(), std::ssize(name) - 1, "{}", m_recipeName).out = '\0';
	ImGui::SetNextItemWidth(150.0f);
	if (ImGui::InputTextWithHint("##vergename", STR_C("name of a recipe"), name.data(), name.size()))
		m_recipeName = name.data();
	ImGui::SameLine();
	ImGui::BeginDisabled(m_recipeName.empty());
	if (ImGui::Button(STR_C("Keep as a recipe")))
		keepRecipe();
	ImGui::EndDisabled();
	item_tooltip("The zones below under this name, for the other lines and sceneries");
}

void VergeTool::renderZones()
{
	ImGui::SeparatorText(STR_C("Zones, from the track outwards"));
	std::optional<std::size_t> gone;
	for (std::size_t i = 0; i < m_covers.size(); ++i)
	{
		ImGui::PushID(static_cast<int>(i));
		ImGui::PushStyleColor(ImGuiCol_Text, zoneColours[i % zoneColours.size()]);
		auto const open{ImGui::TreeNodeEx("##zone", i == 0 ? ImGuiTreeNodeFlags_DefaultOpen : ImGuiTreeNodeFlags_None, STR_C("Zone %d: %.1f m"), static_cast<int>(i) + 1, m_covers[i].shape.width)};
		ImGui::PopStyleColor();
		if (open)
		{
			renderZone(i);
			if (m_covers.size() > 1 && ImGui::SmallButton(STR_C("Delete the zone")))
				gone = i;
			ImGui::TreePop();
		}
		ImGui::PopID();
	}
	if (gone.has_value())
	{
		m_covers.erase(m_covers.begin() + static_cast<std::ptrdiff_t>(*gone));
		m_preview.due = true;
	}
	if (ImGui::Button(STR_C("Add a zone")))
	{
		m_covers.push_back(coverOf(3.0, 1.0, 0.5));
		m_preview.due = true;
	}
}

void VergeTool::renderRoom()
{
	if (false == ImGui::TreeNode(STR_C("Where no models stand")))
		return;
	auto changed{sliderOf(STR_C("From the outermost rail##verge"), m_room.rails, 0.0, 30.0, "%.1f m")};
	item_tooltip("The regulation of 7 August 2008 (Dz.U. 2020 item 1247), \xC2\xA7 1a: trees and bushes 6 m from the outermost rail at least; by an embankment, a cutting or ditches 6 m from their edge, which has to be added here. Lines left to themselves are often overgrown nearer");
	changed |= sliderOf(STR_C("From the edge of a road##verge"), m_room.roads, 0.0, 20.0, "%.1f m");
	changed |= ImGui::Checkbox(STR_C("Keep the signals in sight##verge"), &m_room.signals);
	item_tooltip("No model between a signal and a train coming up to it, from as far as WTB-E10 \xC2\xA7 9 asks at least: 400 m for semaphores, 200 m for block and warning signals, 50 m for shunting and stop signals. Only for the signals whose track is known");
	m_roomDue = m_roomDue || changed;
	m_preview.due = m_preview.due || changed;
	ImGui::TreePop();
}

void VergeTool::renderSection()
{
	auto const length{m_line->axis.station.back()};
	ImGui::Text("%s", m_line->name.c_str());
	auto changed{sliderOf(STR_C("From##verge"), m_section.from, 0.0, length, "%.0f m")};
	ImGui::SameLine();
	if (ImGui::SmallButton(STR_C("Here##vergefrom")))
	{
		m_section.from = cameraStation();
		changed = true;
	}
	item_tooltip("Where the camera is");
	changed |= sliderOf(STR_C("To##verge"), m_section.to, 0.0, length, "%.0f m");
	ImGui::SameLine();
	if (ImGui::SmallButton(STR_C("Here##vergeto")))
	{
		m_section.to = cameraStation();
		changed = true;
	}
	item_tooltip("Where the camera is");
	ImGui::TextDisabled("%s - %s", stationText(m_section.from).c_str(), stationText(m_section.to).c_str());
	changed |= ImGui::Checkbox(STR_C("Right side##verge"), &m_section.sides[0]);
	item_tooltip("Looking the way the metres rise");
	ImGui::SameLine();
	changed |= ImGui::Checkbox(STR_C("Left side##verge"), &m_section.sides[1]);
	changed |= sliderOf(STR_C("Farthest from the line##verge"), m_section.across, 5.0, 150.0, "%.0f m");
	item_tooltip("From the axis of the line, over the other tracks beside it: at a station the strips start past the outer tracks");
	m_preview.due = m_preview.due || changed;
}

void VergeTool::renderZone(std::size_t const Index)
{
	auto &cover{m_covers[Index]};
	auto &shape{cover.shape};
	auto changed{sliderOf(STR_C("Width##verge"), shape.width, 0.2, 40.0, "%.1f m")};
	changed |= sliderOf(STR_C("Transition##verge"), shape.feather, 0.0, 10.0, "%.1f m");
	item_tooltip("How gently the outer border of the zone goes over into the next one");
	changed |= sliderOf(STR_C("Uneven border##verge"), shape.noise, 0.0, 10.0, "%.1f m");
	if (shape.noise > 0.0)
		changed |= sliderOf(STR_C("Waves of the border##verge"), shape.noiseScale, 0.5, 50.0, "%.1f m");
	renderGround(cover);
	renderPlants(cover);
	renderModels(cover);
	// the grass which grows and the models stand in the same clumps
	if (cover.grass == VergeCover::Grass::grown || cover.Plants())
		changed |= renderClumps(cover);
	m_preview.due = m_preview.due || changed;
}

void VergeTool::renderGround(VergeCover &Cover) const
{
	ImGui::SetNextItemWidth(-FLT_MIN);
	if (auto const label{Cover.material.empty() ? STR("Texture: left as it is") : format(STR_C("Texture: %s"), Cover.material.c_str())}; false == ImGui::BeginCombo("##vergematerial", label.c_str()))
		return;
	if (ImGui::Selectable(STR_C("left as it is##verge"), Cover.material.empty()))
		Cover.material.clear();
	auto const materials{m_editor.materials()};
	for (auto const &material : materials)
		if (ImGui::Selectable(material.c_str(), material == Cover.material))
			Cover.material = material;
	ImGui::EndCombo();
}

void VergeTool::renderPlants(VergeCover &Cover) const
{
	using enum VergeCover::Grass;
	auto label{STR("3D grass: left as it grows")};
	if (Cover.grass == away)
		label = STR("3D grass: taken away");
	else if (Cover.grass == grown)
		label = format(STR_C("3D grass: %s"), STR(Cover.grassKind).c_str());
	ImGui::SetNextItemWidth(-FLT_MIN);
	if (ImGui::BeginCombo("##vergegrass", label.c_str()))
	{
		if (ImGui::Selectable(STR_C("left as it grows"), Cover.grass == left))
			Cover.grass = left;
		if (ImGui::Selectable(STR_C("taken away"), Cover.grass == away))
			Cover.grass = away;
		for (auto const &kind : m_editor.grassKinds())
			if (ImGui::Selectable(STR(kind).c_str(), Cover.grass == grown && kind == Cover.grassKind))
			{
				Cover.grass = grown;
				Cover.grassKind = kind;
			}
		ImGui::EndCombo();
	}
	if (Cover.grass != grown)
		return;
	if (auto percent{Cover.fullness * 100.0}; sliderOf(STR_C("Fullness##verge"), percent, 1.0, 100.0, "%.0f%%"))
		Cover.fullness = percent / 100.0;
}

bool VergeTool::renderClumps(VergeCover &Cover)
{
	auto changed{false};
	if (auto percent{Cover.shape.clumps * 100.0}; sliderOf(STR_C("Clumps##verge"), percent, 0.0, 100.0, "%.0f%%"))
	{
		Cover.shape.clumps = percent / 100.0;
		changed = true;
	}
	item_tooltip("0%: the grass and the models stand evenly, 100%: down to nothing between the clumps");
	if (Cover.shape.clumps > 0.0)
		changed |= sliderOf(STR_C("Size of the clumps##verge"), Cover.shape.clumpScale, 0.5, 30.0, "%.1f m");
	return changed;
}

void VergeTool::renderModels(VergeCover &Cover)
{
	ImGui::SetNextItemWidth(150.0f);
	auto changed{m_editor.chooseModels(STR_C("Models##verge"), Cover.models)};
	item_tooltip("Bushes, trees and other models planted in the zone: a set of models or a group of the node bank. Each is one of them picked at random");
	if (Cover.models.source != 0)
	{
		changed |= sliderOf(STR_C("On 100 m\xC2\xB2##verge"), Cover.shape.density, 0.0, std::min(50.0, verge::MostDensity(Cover.shape.spacing)), "%.1f");
		changed |= sliderOf(STR_C("Apart##verge"), Cover.shape.spacing, 0.5, 20.0, "%.1f m");
		ImGui::SetNextItemWidth(130.0f);
		ImGui::DragFloatRange2(STR_C("Scale##verge"), &Cover.models.scaleLeast, &Cover.models.scaleMost, 0.01f, 0.1f, 5.0f, "%.2f", "%.2f", ImGuiSliderFlags_AlwaysClamp);
	}
	m_preview.due = m_preview.due || changed;
}

void VergeTool::previewModels(verge::Strip const &Strip, glm::dvec2 const &Low)
{
	m_preview.modelsWait = waitsForSignals();
	if (m_preview.modelsWait)
		return;
	if (m_roomDue)
		m_tooNear = m_editor.tooNear(*m_line, m_room);
	m_roomDue = false;
	for (auto const &plant : Strip.Plants(Low, Low + 2.0 * previewReach))
	{
		if (m_editor.modelsOf(m_covers[plant.zone].models) == 0 || m_taken(plant.at) || m_tooNear(plant.at))
			continue;
		if (auto const height{m_editor.height(plant.at)}; height.has_value())
			m_preview.dots.emplace_back(glm::dvec3{plant.at.x, *height + 0.5, plant.at.y}, IM_COL32(255, 255, 255, 255));
	}
}

void VergeTool::makePreview()
{
	auto const camera{m_editor.cameraPosition()};
	m_preview.of = {camera.x, camera.z};
	m_preview.due = false;
	m_preview.dots.clear();
	verge::Strip const strip{m_line->axis, m_beds, m_section, shapesOf(m_covers), m_seed};
	auto const across{static_cast<int>(2.0 * previewReach / previewStep)};
	// on a grid of the world, so the dots stay where they are as the camera goes
	auto const low{glm::floor((m_preview.of - previewReach) / previewStep) * previewStep};
	for (int place = 0; place < across * across; ++place)
	{
		auto const at{low + previewStep * glm::dvec2{place % across, place / across}};
		auto const shares{strip.Shares(at)};
		if (shares.empty())
			continue;
		auto const most{std::ranges::max_element(shares)};
		if (*most < 0.05 || m_taken(at))
			continue;
		auto const height{m_editor.height(at)};
		if (false == height.has_value())
			continue;
		auto const colour{zoneColours[static_cast<std::size_t>(most - shares.begin()) % zoneColours.size()]};
		auto const alpha{static_cast<ImU32>(60.0 + 160.0 * *most)};
		m_preview.dots.emplace_back(glm::dvec3{at.x, *height + 0.05, at.y}, (colour & ~IM_COL32_A_MASK) | (alpha << IM_COL32_A_SHIFT));
	}
	if (plants())
		previewModels(strip, low);
}

void VergeTool::render_windows()
{
	if (m_open)
		forgetOther();
	if (false == m_open || false == m_preview.shown || false == m_line.has_value())
		return;
	auto const camera{m_editor.cameraPosition()};
	if (m_preview.modelsWait && false == waitsForSignals())
		m_preview.due = true;
	if (m_preview.due || glm::distance(m_preview.of, glm::dvec2{camera.x, camera.z}) > previewMoved)
		makePreview();
	screen_projection const projection;
	auto *draw{ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())};
	for (auto const &dot : m_preview.dots)
	{
		ImVec2 at;
		if (false == projection.project(dot.at, at))
			continue;
		auto const half{glm::distance(dot.at, camera) < 40.0 ? 2.0f : 1.0f};
		draw->AddRectFilled({at.x - half, at.y - half}, {at.x + half, at.y + half}, dot.colour);
	}
}

// verge zone <number> <width> <feather> <noise> <clumps> <material or -> <left, away or the kind of the grass, _ for a space>
void VergeTool::selftestZone(std::istringstream &Words)
{
	std::size_t index{0};
	auto cover{coverOf(1.0, 0.0, 0.0)};
	std::string material;
	std::string grass;
	if (false == static_cast<bool>(Words >> index >> cover.shape.width >> cover.shape.feather >> cover.shape.noise >> cover.shape.clumps >> material >> grass))
		return;
	if (material != "-")
		cover.material = material;
	if (grass == "away")
		cover.grass = VergeCover::Grass::away;
	else if (grass != "left")
	{
		cover.grass = VergeCover::Grass::grown;
		std::ranges::replace(grass, '_', ' ');
		cover.grassKind = grass;
	}
	m_covers.resize(std::max(m_covers.size(), index + 1));
	// and the models: <group of the node bank, _ for a space> <on 100 m2> <apart>
	if (std::string group; Words >> group >> cover.shape.density >> cover.shape.spacing)
	{
		std::ranges::replace(group, '_', ' ');
		cover.models.source = 2;
		cover.models.group = group;
	}
	m_covers[index] = cover;
	m_preview.due = true;
}

// the strips laid, the recipes and the room of the models
void VergeTool::selftestStrip(std::string_view const What, std::istringstream &Words)
{
	std::size_t number{0};
	auto const book{m_editor.book()};
	if (What == "keep")
		Words >> m_keep;
	else if (What == "room")
	{
		Words >> m_room.rails >> m_room.roads >> m_room.signals;
		m_roomDue = true;
	}
	else if (What == "recipe" && Words >> number && number < readyRecipes().size())
		apply(readyRecipes()[number]);
	else if (What == "open" && Words >> number && number < book->strips.size())
		open(book->strips[number]);
	else if (What == "remove")
		remove(m_strip);
	else if (What == "check")
		WriteLog("SELFTEST verge check: " + m_editor.check(m_strip));
}

editor_selftest_result VergeTool::selftest(std::string const &Command, std::istringstream &Words)
{
	if (Command != "verge")
		return editor_selftest_result::unhandled;
	forgetOther();
	std::string what;
	Words >> what;
	double station{0.0};
	double offset{0.0};
	if (what == "take")
		takeLine();
	else if (what == "zones")
		m_covers.clear();
	else if (what == "zone")
		selftestZone(Words);
	else if (glm::dvec2 at{0.0}; what == "at" && Words >> at.x >> at.y)
		WriteLog(std::format("SELFTEST verge at {:.2f} {:.2f}: {}", at.x, at.y, m_editor.describe(at)));
	else if (what == "preview")
		Words >> m_preview.shown;
	else if (what == "keep" || what == "room" || what == "recipe" || what == "open" || what == "remove" || what == "check")
		selftestStrip(what, Words);
	else if (false == m_line.has_value())
		WriteLog("SELFTEST verge: no line");
	else if (what == "section")
	{
		Words >> m_section.from >> m_section.to >> m_section.sides[0] >> m_section.sides[1];
		m_preview.due = true;
	}
	else if (what == "lay")
		lay();
	else if (what == "probe" && Words >> station >> offset)
	{
		auto const place{placeAt(station, offset)};
		WriteLog(std::format("SELFTEST verge probe {:.1f} {:.1f}: taken {} {}", station, offset, m_taken(place), m_editor.describe(place)));
	}
	WriteLog(std::format(R"(SELFTEST verge: line "{}" length {:.1f} section {:.1f} {:.1f} zones {} beds {} dots {} strips {} open "{}" status "{}")", m_line.has_value() ? m_line->name : "",
	                     m_line.has_value() ? m_line->axis.station.back() : 0.0, m_section.from, m_section.to, m_covers.size(), m_beds.size(), m_preview.dots.size(), m_editor.book()->strips.size(), m_strip, m_status));
	return editor_selftest_result::handled;
}
