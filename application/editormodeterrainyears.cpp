/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// where the ground of the terrain model comes from: the model of the service, the sheets of a year, or those of a folder of the user's;
// its download for the area, and the terrain there is already made anew of the one chosen

#include "stdafx.h"
#include "application/editormodeterrainmodel.h"
#include "application/editormodeshared.h"
#include "application/editormodetrackground.h"
#include "editor/editorFormat.hpp"
#include "editor/editorOrthophoto.hpp"
#include "editor/editorSettings.hpp"
#include "utilities/Logs.h"
#include "utilities/translation.h"

#include "imgui/imgui.h"
#include <algorithm>
#include <cfloat>
#include <format>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

void TerrainModelTool::updateDownload()
{
	photos.area_download(EditorSettings.downloads().photos);
	updateYears();
	auto const wanted{EditorSettings.downloads().terrain ? photos.area() : std::vector<glm::dvec2>{}};
	if (wanted != prefetched)
	{
		// the sheets of the folder of the scenery known first: what they cover isn't downloaded
		Locate();
		prefetched = wanted;
		nmt.prefetch(wanted);
		// the terrain around the camera looked at again within the new area
		areaTerrain.listed = false;
		areaTerrain.empty.clear();
	}
	if (false == wanted.empty())
		nmt.prefetch_focus(photos.to_puwg({services.camera_position().x, services.camera_position().z}));
}

void TerrainModelTool::reloadArea()
{
	// taken up by the next update, of the model chosen now
	prefetched.clear();
	nmt.prefetch({});
}

editor_download::report TerrainModelTool::Download() const
{
	auto const progress{nmt.prefetched()};
	auto const &config{photos.settings()};
	editor_download::circumstances const around{editor_nmt::can_download(), EditorSettings.downloads().terrain, config.north != 0.0 || config.east != 0.0, false == photos.area().empty()};
	return {editor_download::condition_of(around, progress), progress};
}

void TerrainModelTool::updateYears()
{
	if (auto const scenery{sceneryName()}; scenery != years.scenery)
	{
		years.scenery = scenery;
		years.chosen = EditorSettings.terrain_survey(scenery);
		nmt.survey(YearInUse(), nullptr);
		years.area.clear();
	}
	using enum editor_sheets::index::state;
	if (false == years.chosen.empty() && years.taken && years.index.current() == failed && ImGui::GetTime() >= years.retry_at)
		years.area.clear();
	// the index is asked only when it's of use: a year is chosen, or the list is there to be looked at
	if (auto const &area{photos.area()}; area != years.area && (host.external_data_open() || false == years.chosen.empty()))
	{
		years.area = area;
		years.surveys.clear();
		years.taken = false;
		// no squares of the new area made of the sheets listed for the one before
		if (false == years.chosen.empty())
			nmt.survey(YearInUse(), nullptr);
		years.index.look(area);
	}
	if (years.taken || years.index.current() == looking)
		return;
	years.taken = true;
	years.retry_at = ImGui::GetTime() + 60.0;
	years.surveys = years.index.surveys();
	WriteLog(std::format("Editor: NMT - the index of the sheets: {} years for the area{}", years.surveys.size(), years.index.current() == failed ? ", error: " + years.index.error() : std::string{}), logtype::generic);
	if (false == years.chosen.empty())
		ChooseYear(years.chosen);
}

std::string TerrainModelTool::YearInUse() const
{
	return photos.area().empty() ? std::string{} : years.chosen;
}

void TerrainModelTool::ChooseYear(std::string const &Name)
{
	years.chosen = Name;
	auto const found{std::ranges::find_if(years.surveys, [&Name](editor_sheets::survey const &Survey) { return Survey.name() == Name; })};
	nmt.survey(YearInUse(), found == years.surveys.end() ? nullptr : std::make_shared<editor_sheets::survey const>(*found));
	reloadArea();
	WriteLog("Editor: NMT - the terrain model " + (Name.empty() ? std::string{"of the service"} : "of the year " + Name), logtype::generic);
}

void TerrainModelTool::keepSheets()
{
	EditorSettings.sheets(state.sheetscenery, {state.sheets, state.sheetfolder, static_cast<double>(state.correction)});
	EditorSettings.save();
	Locate();
	reloadArea();
}

void TerrainModelTool::pickYear(YearPick const &Pick)
{
	if (Pick.folder != state.sheets)
	{
		state.sheets = Pick.folder;
		keepSheets();
	}
	if (Pick.folder || Pick.name == years.chosen)
		return;
	ChooseYear(Pick.name);
	EditorSettings.terrain_survey(years.scenery, Pick.name);
	EditorSettings.save();
}

namespace
{

std::string yearText(editor_sheets::survey const &Survey)
{
	return format(STR_C("%d, grid %g m"), Survey.year, Survey.cell);
}

std::string sizeText(double const Megabytes)
{
	return Megabytes >= 1000.0 ? format("%.1f GB", Megabytes / 1000.0) : format("%.0f MB", std::max(1.0, Megabytes));
}

void colouredText(ImVec4 const &Colour, std::string const &Text)
{
	ImGui::PushStyleColor(ImGuiCol_Text, Colour);
	ImGui::TextWrapped("%s", Text.c_str());
	ImGui::PopStyleColor();
}

} // namespace

std::string TerrainModelTool::yearLabel() const
{
	if (state.sheets)
		return STR("My own files (.asc)");
	auto const year{YearInUse()};
	if (year.empty())
		return STR("Any year, the fastest");
	auto const used{std::ranges::find_if(years.surveys, [this](editor_sheets::survey const &Survey) { return Survey.name() == years.chosen; })};
	return used == years.surveys.end() ? year.substr(0, 4) : yearText(*used);
}

// the years of the index as rows of the list, the one picked put in
void TerrainModelTool::renderYearRows(std::optional<YearPick> &Picked)
{
	auto const best{std::ranges::min_element(years.surveys, {}, &editor_sheets::survey::error)};
	for (std::size_t i = 0; i < years.surveys.size(); ++i)
	{
		auto const &survey{years.surveys[i]};
		auto text{yearText(survey) + format(STR_C(", error %.0f cm"), survey.error * 100.0) + (survey.laser ? STR(", laser") : STR(", from photos"))};
		if (&survey == &*best)
			text += STR(" - the most exact");
		if (survey.covered < 0.995)
			text += format(STR_C(" (%.0f%% of the area)"), survey.covered * 100.0);
		if (ImGui::Selectable((text + "##" + survey.name()).c_str(), false == state.sheets && survey.name() == years.chosen))
			Picked = YearPick{survey.name(), false};
		if (false == ImGui::IsItemHovered())
			continue;
		// its sheets are shown on the view meanwhile
		years.pointed = static_cast<int>(i);
		ImGui::SetTooltip(STR_C("To download: %s"), sizeText(survey.megabytes()).c_str());
	}
}

// what the list says under the years; nothing when they are there
void TerrainModelTool::renderYearsMissing()
{
	using enum editor_sheets::index::state;
	auto const index{years.index.current()};
	if (index == failed)
	{
		// asked for again as the list is opened
		if (ImGui::IsWindowAppearing())
			years.area.clear();
		ImGui::TextDisabled("%s", STR_C("The other years can't be read now"));
	}
	else if (index == looking)
		ImGui::TextDisabled("%s", STR_C("Looking for other years..."));
	else if (years.surveys.empty())
		ImGui::TextDisabled("%s", photos.area().empty() ? STR_C("Other years: once the area is chosen") : STR_C("No other years here"));
}

void TerrainModelTool::RenderYears()
{
	// the sheets of the scenery are kept with it
	Locate();
	years.pointed = -1;
	if (false == ImGui::BeginCombo("##terrainyear", yearLabel().c_str(), ImGuiComboFlags_HeightLarge))
	{
		item_tooltip("The year the ground was measured in; for the terrain made from now on");
		return;
	}
	std::optional<YearPick> picked;
	if (ImGui::Selectable((std::string{STR_C("Any year, the fastest")} + format(STR_C(", grid %g m"), 1.0)).c_str(), false == state.sheets && YearInUse().empty()))
		picked = YearPick{};
	renderYearRows(picked);
	renderYearsMissing();
	ImGui::Separator();
	if (ImGui::Selectable(STR_C("My own files (.asc)"), state.sheets))
		picked = YearPick{years.chosen, true};
	ImGui::EndCombo();
	if (picked.has_value())
		pickYear(*picked);
}

// the older model, downloaded by hand: for the sceneries of what's gone since the newer one was scanned
void TerrainModelTool::renderSheets()
{
	ImGui::SetNextItemWidth(-FLT_MIN);
	ImGui::InputTextWithHint("##nmtsheets", STR_C("Folder with the sheets, e.g. G:\\NMT\\2011"), state.sheetfolder, sizeof(state.sheetfolder));
	auto changed{ImGui::IsItemDeactivatedAfterEdit()};
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", STR_C("The terrain model is taken from the sheets downloaded by hand from geoportal.gov.pl (ESRI ASCII grid, .asc), as the older ones of before the land was dug over;\n"
		                              "where they don't reach it's fetched from the service as usual. PUWG 1992 and PUWG 2000 are both read, told apart by themselves.\n"
		                              "Where sheets overlap, the one first by the name of the file is taken. Kept for this scenery.\n"
		                              "The terrain already made doesn't change until it's made anew"));
	ImGui::SetNextItemWidth(120.0f);
	ImGui::InputFloat(STR_C("Height correction (m)"), &state.correction, 0.0f, 0.0f, "%.2f");
	changed |= ImGui::IsItemDeactivatedAfterEdit();
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", STR_C("Added to the heights of the sheets, as between Kronsztadt 86 of the older ones and EVRF2007 of the service (some 0.1-0.2 m).\n"
		                              "Only the edges where the sheets meet the terrain from the service show it: the terrain is fitted to the tracks anyway"));
	if (auto const status{nmt.local_status()}; false == status.empty())
		ImGui::TextDisabled("%s", status.c_str());
	if (changed)
		keepSheets();
}

void TerrainModelTool::RenderYearState()
{
	if (false == EditorSettings.downloads().terrain)
		return;
	if (state.sheets)
	{
		renderSheets();
		return;
	}
	if (YearInUse().empty())
		return;
	using enum editor_sheets::index::state;
	auto const index{years.index.current()};
	if (index == failed)
		colouredText({1.0f, 0.5f, 0.35f, 1.0f}, download_fault_text(years.index.error()));
	// nothing would come: another year has to be chosen
	else if (index == ready && years.taken && nmt.sheets().empty())
		colouredText({1.0f, 0.8f, 0.35f, 1.0f}, STR("This year isn't there for this area, choose another one"));
}

// ---- the terrain there is already made anew

std::string TerrainModelTool::originOf(heightmap::chunk_key const &Key) const
{
	auto const low{heightmap::chunk_corner(Key)};
	if (nmt.from_folder(low, low + glm::dvec2{heightmap::chunk_size}))
		return heightmap::origin_folder;
	// of the model in use, not the one chosen for an area which isn't there
	auto const survey{nmt.survey_name()};
	return survey.empty() ? heightmap::origin_service : survey;
}

std::string TerrainModelTool::OriginText() const
{
	auto const *chunk{streamer.terrain_at(services.camera_position().x, services.camera_position().z)};
	if (chunk == nullptr)
		return {};
	auto const &data{chunk->data()};
	auto year{STR("not known")};
	if (data.origin == heightmap::origin_service)
		year = STR("no year chosen");
	else if (data.origin == heightmap::origin_folder)
		year = STR("from your own files");
	else if (false == data.origin.empty())
		year = data.origin.substr(0, 4);
	return format(STR_C("The terrain under the camera: %s"), year.c_str()) + (data.by_hand ? STR(", changed by hand") : std::string{});
}

void TerrainModelTool::BeginRemake()
{
	remake = {};
	glm::dvec2 low{std::numeric_limits<double>::max()};
	glm::dvec2 high{std::numeric_limits<double>::lowest()};
	for (auto const &point : photos.area())
	{
		auto const corner{photos.to_world(point)};
		low = glm::min(low, corner);
		high = glm::max(high, corner);
	}
	if (low.x > high.x)
		return;
	auto const [firstX, firstZ]{heightmap::chunk_at(low.x, low.y)};
	auto const [lastX, lastZ]{heightmap::chunk_at(high.x, high.y)};
	for (int z = firstZ; z <= lastZ; ++z)
		for (int x = firstX; x <= lastX; ++x)
			if (auto const corner{heightmap::chunk_corner({x, z})}; host.in_download_area(corner, corner + glm::dvec2{heightmap::chunk_size}))
				remake.keys.emplace_back(x, z);
}

// the chunk is as the model made it: nothing done to it by hand is lost with it
bool TerrainModelTool::isPlain(heightmap::chunk_data const &Chunk) const
{
	if (Chunk.by_hand || false == Chunk.adjust.empty())
		return false;
	if (false == Chunk.origin.empty())
		return true;
	// made before it was kept where the terrain is of: told by its heights, by hand where that can't be
	auto const &ground{Chunk.base.empty() ? Chunk.heights : Chunk.base};
	auto const low{Chunk.corner()};
	auto const step{std::max(1, Chunk.cells / 25)};
	std::vector<glm::dvec3> points;
	// without the edges, which are shared: they change with the chunk beside
	int z{step};
	while (z < Chunk.cells)
	{
		int x{step};
		while (x < Chunk.cells)
		{
			points.emplace_back(low.x + x * Chunk.spacing(), ground[static_cast<std::size_t>(z) * Chunk.side() + x], low.y + z * Chunk.spacing());
			x += step;
		}
		z += step;
	}
	return nmt.service_ground(points).value_or(false);
}

void TerrainModelTool::LookForRemake()
{
	Locate();
	for (int looked = 0; looked < 8 && remake.next < remake.keys.size(); ++looked, ++remake.next)
	{
		auto const &key{remake.keys[remake.next]};
		if (auto const *chunk{streamer.chunk(key, true)}; chunk != nullptr)
			(isPlain(chunk->data()) ? remake.plain : remake.by_hand).push_back(key);
	}
}

void TerrainModelTool::StartRemake()
{
	auto keys{remake.plain};
	if (remake.all)
		keys.insert(keys.end(), remake.by_hand.begin(), remake.by_hand.end());
	// what was done before it is a step of its own
	services.terrain_history_step();
	state.made = 0;
	state.empty = 0;
	state.foreign = 0;
	state.fetch_most = 0;
	state.error.clear();
	host.end_track_fit();
	state.grown = false;
	state.reshape = false;
	state.refill.insert(keys.begin(), keys.end());
	state.pending.insert(state.pending.end(), keys.begin(), keys.end());
	WriteLog(std::format("Editor: NMT - {} chunks to be made anew of the terrain model {}, {} changed by hand {}", keys.size(), years.chosen, remake.by_hand.size(), remake.all ? "with them" : "left"), logtype::generic);
}

void TerrainModelTool::renderRemakeQuestion()
{
	if (remake.next < remake.keys.size())
	{
		LookForRemake();
		ImGui::ProgressBar(static_cast<float>(remake.next) / static_cast<float>(remake.keys.size()), ImVec2(ImGui::GetFontSize() * 18.0f, 0.0f), STR_C("Looking at the terrain..."));
		return;
	}
	ImGui::Text(STR_C("Chunks to be made anew: %zu"), remake.plain.size() + (remake.all ? remake.by_hand.size() : 0));
	if (false == remake.by_hand.empty())
	{
		ImGui::Text(STR_C("Changed by hand: %zu"), remake.by_hand.size());
		ImGui::Checkbox(STR_C("These too, what was done by hand is lost"), &remake.all);
	}
	ImGui::BeginDisabled(remake.plain.empty() && false == remake.all);
	if (main_button(STR_C("Make anew"), ImVec2(0.0f, tall_button_height())))
	{
		StartRemake();
		ImGui::CloseCurrentPopup();
	}
	ImGui::EndDisabled();
	item_tooltip("Ctrl+Z takes it back");
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Cancel"), ImVec2(0.0f, tall_button_height())))
		ImGui::CloseCurrentPopup();
}

void TerrainModelTool::RenderRemake()
{
	if (auto const text{OriginText()}; false == text.empty())
		colouredText(ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled), text);
	// all of it on the disk first: it's done in a moment then, as one step to be taken back
	auto const ready{streamer.active() && false == IsBusy() && Download().condition == editor_download::condition::complete};
	ImGui::BeginDisabled(false == ready);
	if (ImGui::Button(STR_C("Make the terrain anew of this year...")))
	{
		BeginRemake();
		ImGui::OpenPopup("##terrainremake");
	}
	ImGui::EndDisabled();
	if (false == ready && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
		ImGui::SetTooltip("%s", STR_C("Once the terrain of this year is downloaded"));
	if (ImGui::BeginPopup("##terrainremake"))
	{
		renderRemakeQuestion();
		ImGui::EndPopup();
	}
}
