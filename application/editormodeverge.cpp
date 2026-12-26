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
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/translation.h"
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

// a shoulder with no grass, a strip of the meadow and the tall grass in clumps: the ground keeps its textures until others are chosen
std::vector<VergeCover> firstRecipe()
{
	std::vector covers{coverOf(1.5, 0.8, 0.4), coverOf(4.5, 2.0, 1.0), coverOf(9.0, 3.0, 2.0)};
	covers[0].grass = VergeCover::Grass::away;
	covers[1].grass = VergeCover::Grass::grown;
	covers[1].grassKind = "meadow";
	covers[2].grass = VergeCover::Grass::grown;
	covers[2].grassKind = "tall grass";
	covers[2].shape.clumps = 0.6;
	return covers;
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

std::size_t nearestPoint(track_bed::Axis const &axis, double const station)
{
	auto const after{std::ranges::lower_bound(axis.station, station)};
	if (after == axis.station.end())
		return axis.Size() - 1;
	auto const index{static_cast<std::size_t>(after - axis.station.begin())};
	return index > 0 && station - axis.station[index - 1] < *after - station ? index - 1 : index;
}

std::vector<verge::Zone> shapesOf(std::vector<VergeCover> const &covers)
{
	std::vector<verge::Zone> zones;
	std::ranges::transform(covers, std::back_inserter(zones), &VergeCover::shape);
	return zones;
}

} // namespace

VergeTool::VergeTool(Host Editor) : m_editor{std::move(Editor)}, m_covers{firstRecipe()} {}

glm::dvec2 VergeTool::placeAt(double const Station, double const Offset) const
{
	auto const &axis{m_line->axis};
	auto const index{nearestPoint(axis, Station)};
	auto const &right{axis.right[index]};
	// the direction of the axis, whose right is (-dz, dx)
	return axis.points[index] + glm::dvec2{right.y, -right.x} * (Station - axis.station[index]) + right * Offset;
}

double VergeTool::cameraStation() const
{
	auto const camera{m_editor.cameraPosition()};
	auto const &axis{m_line->axis};
	auto const nearest{std::ranges::min_element(axis.points, {}, [&camera](glm::dvec2 const &point) { return glm::distance(point, glm::dvec2{camera.x, camera.z}); })};
	return axis.station[static_cast<std::size_t>(nearest - axis.points.begin())];
}

std::string VergeTool::stationText(double const Station) const
{
	auto const &axis{m_line->axis};
	if (axis.km)
		if (auto const km{axis.km(nearestPoint(axis, Station))}; std::isfinite(km))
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
	m_beds.clear();
	m_dots.clear();
	m_status.clear();
}

void VergeTool::takeLine()
{
	m_line = m_editor.lineByCamera();
	m_dots.clear();
	if (false == m_line.has_value())
	{
		m_status = STR("No track near the camera");
		return;
	}
	m_beds = m_editor.beds(*m_line);
	m_taken = m_editor.taken(*m_line);
	auto const middle{cameraStation()};
	auto const length{m_line->axis.station.back()};
	m_section.from = std::max(0.0, middle - firstHalf);
	m_section.to = std::min(length, middle + firstHalf);
	m_status.clear();
	m_previewDue = true;
}

void VergeTool::lay()
{
	m_status = m_editor.lay({*m_line, m_section, m_covers});
	WriteLog("Editor: green strips - " + m_status);
}

void VergeTool::RenderPage()
{
	forgetOther();
	ImGui::TextWrapped("%s", STR_C("The textures of the ground and the 3D grass along a line, in zones side by side from the edge of the track bed. Fields, roads, water and other tracks are left as they are"));
	if (ImGui::Button(STR_C("Take the line by the camera"), ImVec2(-FLT_MIN, 0.0f)))
		takeLine();
	if (m_line.has_value())
		renderSection();
	ImGui::SeparatorText(STR_C("Zones, from the track outwards"));
	std::optional<std::size_t> gone;
	for (std::size_t i = 0; i < m_covers.size(); ++i)
	{
		ImGui::PushID(static_cast<int>(i));
		ImGui::PushStyleColor(ImGuiCol_Text, zoneColours[i % zoneColours.size()]);
		auto const open{ImGui::TreeNodeEx("##zone", ImGuiTreeNodeFlags_DefaultOpen, STR_C("Zone %d: %.1f m"), static_cast<int>(i) + 1, m_covers[i].shape.width)};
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
		m_previewDue = true;
	}
	if (ImGui::Button(STR_C("Add a zone")))
	{
		m_covers.push_back(coverOf(3.0, 1.0, 0.5));
		m_previewDue = true;
	}
	ImGui::Separator();
	if (ImGui::Checkbox(STR_C("Show the zones on the ground##verge"), &m_preview))
		m_previewDue = true;
	ImGui::BeginDisabled(false == m_line.has_value() || m_section.to <= m_section.from);
	if (main_button(STR_C("Lay the strips"), ImVec2(-FLT_MIN, tall_button_height())))
		lay();
	ImGui::EndDisabled();
	item_tooltip("Ctrl+Z takes it back in one step. Laid again over the same place, the strips go over what was changed there by hand");
	if (false == m_status.empty())
		ImGui::TextWrapped("%s", m_status.c_str());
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
	m_previewDue = m_previewDue || changed;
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
	m_previewDue = m_previewDue || changed;
}

void VergeTool::renderGround(VergeCover &Cover) const
{
	ImGui::SetNextItemWidth(-FLT_MIN);
	auto const label{Cover.material.empty() ? STR("Texture: left as it is") : format(STR_C("Texture: %s"), Cover.material.c_str())};
	if (false == ImGui::BeginCombo("##vergematerial", label.c_str()))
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
	if (auto percent{Cover.shape.clumps * 100.0}; sliderOf(STR_C("Clumps##verge"), percent, 0.0, 100.0, "%.0f%%"))
		Cover.shape.clumps = percent / 100.0;
	item_tooltip("0%: the grass grows evenly, 100%: down to nothing between the clumps");
	if (Cover.shape.clumps > 0.0)
		sliderOf(STR_C("Size of the clumps##verge"), Cover.shape.clumpScale, 0.5, 30.0, "%.1f m");
}

void VergeTool::makePreview()
{
	auto const camera{m_editor.cameraPosition()};
	m_previewOf = {camera.x, camera.z};
	m_previewDue = false;
	m_dots.clear();
	verge::Strip const strip{m_line->axis, m_beds, m_section, shapesOf(m_covers), 0};
	auto const across{static_cast<int>(2.0 * previewReach / previewStep)};
	// on a grid of the world, so the dots stay where they are as the camera goes
	auto const low{glm::floor((m_previewOf - previewReach) / previewStep) * previewStep};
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
		m_dots.emplace_back(glm::dvec3{at.x, *height + 0.05, at.y}, (colour & ~IM_COL32_A_MASK) | (alpha << IM_COL32_A_SHIFT));
	}
}

void VergeTool::render_windows()
{
	if (m_open)
		forgetOther();
	if (false == m_open || false == m_preview || false == m_line.has_value())
		return;
	auto const camera{m_editor.cameraPosition()};
	if (m_previewDue || glm::distance(m_previewOf, glm::dvec2{camera.x, camera.z}) > previewMoved)
		makePreview();
	screen_projection const projection;
	auto *draw{ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())};
	for (auto const &dot : m_dots)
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
	m_covers[index] = cover;
	m_previewDue = true;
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
	else if (what == "preview")
		Words >> m_preview;
	else if (false == m_line.has_value())
		WriteLog("SELFTEST verge: no line");
	else if (what == "section")
	{
		Words >> m_section.from >> m_section.to >> m_section.sides[0] >> m_section.sides[1];
		m_previewDue = true;
	}
	else if (what == "lay")
		lay();
	else if (what == "probe" && Words >> station >> offset)
	{
		auto const at{placeAt(station, offset)};
		WriteLog(std::format("SELFTEST verge probe {:.1f} {:.1f}: taken {} {}", station, offset, m_taken(at), m_editor.describe(at)));
	}
	WriteLog(std::format("SELFTEST verge: line \"{}\" length {:.1f} section {:.1f} {:.1f} zones {} beds {} dots {} status \"{}\"", m_line.has_value() ? m_line->name : "",
	                     m_line.has_value() ? m_line->axis.station.back() : 0.0, m_section.from, m_section.to, m_covers.size(), m_beds.size(), m_dots.size(), m_status));
	return editor_selftest_result::handled;
}
