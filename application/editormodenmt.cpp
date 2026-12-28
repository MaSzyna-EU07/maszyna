/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the heightmap terrain made from the digital terrain model of GUGiK: the scenery placed as its orthophoto is, the heights
// of the model moved up or down to meet the tracks it has already, the chunks around the camera or along the tracks made as
// the model comes in, and the formation of each track with its slopes kept as a modifier of the terrain

#include "stdafx.h"
#include "application/editormodeterrainmodel.h"
#include "application/editormodetrackground.h"
#include "application/editormodeshared.h"
#include "application/editoruilayer.h"
#include "application/editorprojection.h"
#include "editor/editorBridgePlan.hpp"
#include "editor/editorFormat.hpp"
#include "editor/editorFormationNames.hpp"
#include "editor/editorGeometry.hpp"
#include "editor/editorSettings.hpp"
#include "editor/editorForeign.hpp"
#include "editor/editorOrthophoto.hpp"
#include "utilities/globalsession.h"
#include "simulation/simulation.h"
#include "scene/scene.h"
#include "utilities/Logs.h"
#include "utilities/translation.h"
#include "world/Track.h"

#include "imgui/imgui.h"
#include "utilities/transparenthash.h"
#include <algorithm>
#include <array>
#include <cfloat>
#include <chrono>
#include <cmath>
#include <format>
#include <limits>
#include <optional>
#include <set>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace
{

// how many places of the tracks the offset of the model is worked out from at most, each needing its square of the model
std::size_t constexpr fit_places{48};
// the terrain under the tracks: places along them every so many m, the squares they're kept in, how far from the tracks the
// difference at them draws the model; past that the offset of the whole scenery
double constexpr anchor_step{25.0};
double constexpr anchor_cell{100.0};
double constexpr anchor_reach{300.0};
double constexpr anchor_near{5.0};

std::pair<int, int> anchor_cell_of(double const X, double const Z)
{
	return {static_cast<int>(std::floor(X / anchor_cell)), static_cast<int>(std::floor(Z / anchor_cell))};
}

// a place of a track lying this much over or under the model, beyond the offset of the scenery, is an error of the scenery
// (a track left at height zero, a point typed wrong) or a structure the model doesn't know: the terrain neither follows it
// nor is dug or heaped to it, it stays as the model has it there (Jan 2026-10-31)
double constexpr off_model{10.0};

// a choice of the new scenery as a card: a sketch of the ground a track lies on, the name and what it means; true when clicked.
// the real terrain: hills under an aerial photo, the track along them; none: the flat plane at 0 drawn as a grid
bool ground_card(char const *Id, char const *Title, char const *Text, bool const Hills, bool const Enabled, float const Width)
{
	auto const font{ImGui::GetFontSize()};
	auto const pad{std::round(font * 0.6f)};
	auto const sketch{std::round(font * 4.0f)};
	auto const wrap{Width - 2.0f * pad};
	auto const title{ImGui::CalcTextSize(Title, nullptr, false, wrap)};
	auto const text{ImGui::CalcTextSize(Text, nullptr, false, wrap)};
	auto const height{pad + sketch + pad * 0.6f + title.y + pad * 0.3f + text.y + pad};
	auto const top{ImGui::GetCursorScreenPos()};
	ImGui::BeginDisabled(false == Enabled);
	auto const clicked{ImGui::InvisibleButton(Id, ImVec2(Width, height))};
	ImGui::EndDisabled();
	auto const hovered{Enabled && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)};
	auto *list{ImGui::GetWindowDrawList()};
	ImVec2 const bottom{top.x + Width, top.y + height};
	auto const rounding{std::round(font * 0.4f)};
	auto const accent{family_colour(0)};
	list->AddRectFilled(top, bottom, ImGui::GetColorU32(hovered ? ImGuiCol_FrameBgHovered : ImGuiCol_FrameBg), rounding);
	list->AddRect(top, bottom, hovered ? accent : ImGui::GetColorU32(ImGuiCol_Border), rounding, 0, hovered ? 2.0f : 1.0f);
	auto const alpha{Enabled ? 1.0f : 0.35f};
	auto const tint = [&](ImU32 const Colour) { return (Colour & ~IM_COL32_A_MASK) | (static_cast<ImU32>(((Colour >> IM_COL32_A_SHIFT) & 0xFF) * alpha) << IM_COL32_A_SHIFT); };
	ImVec2 const low{top.x + pad, top.y + pad};
	ImVec2 const high{top.x + Width - pad, top.y + pad + sketch};
	list->AddRectFilled(low, high, tint(IM_COL32(20, 26, 34, 255)), rounding * 0.6f);
	list->PushClipRect(low, high, true);
	int constexpr steps{48};
	auto const x_of = [&](float const Share) { return low.x + (high.x - low.x) * Share; };
	if (Hills)
	{
		auto const ground = [](float const Share) { return 0.45f + 0.18f * std::sin(Share * 7.0f + 0.4f) + 0.08f * std::sin(Share * 17.0f); };
		std::vector<ImVec2> line;
		for (int i = 0; i <= steps; ++i)
		{
			auto const share{static_cast<float>(i) / steps};
			line.emplace_back(x_of(share), low.y + (high.y - low.y) * ground(share));
		}
		// the strips under the line drawn without the soft edges, else seams show between them
		auto const flags{list->Flags};
		list->Flags &= ~ImDrawListFlags_AntiAliasedFill;
		for (int i = 0; i < steps; ++i)
			list->AddQuadFilled(line[i], line[i + 1], ImVec2(line[i + 1].x, high.y), ImVec2(line[i].x, high.y), tint(IM_COL32(70, 110, 55, 200)));
		list->Flags = flags;
		list->AddPolyline(line.data(), static_cast<int>(line.size()), tint(IM_COL32(150, 200, 110, 255)), 0, 1.5f);
		// the track goes along the ground, a little above it on embankments, below it in cuttings
		std::vector<ImVec2> track;
		for (int i = 0; i <= steps; ++i)
		{
			auto const share{static_cast<float>(i) / steps};
			auto const smooth{0.45f + 0.09f * std::sin(share * 7.0f + 0.4f)};
			track.emplace_back(x_of(share), low.y + (high.y - low.y) * smooth - 2.0f);
		}
		list->AddPolyline(track.data(), static_cast<int>(track.size()), tint(IM_COL32(235, 235, 235, 255)), 0, 2.5f);
	}
	else
	{
		auto const horizon{low.y + (high.y - low.y) * 0.35f};
		auto const grid{tint(IM_COL32(120, 130, 150, 120))};
		for (int i = 0; i <= 4; ++i)
		{
			auto const t{static_cast<float>(i) / 4.0f};
			auto const y{horizon + (high.y - horizon) * t * t};
			list->AddLine(ImVec2(low.x, y), ImVec2(high.x, y), grid);
		}
		auto const middle{(low.x + high.x) * 0.5f};
		for (int i = -6; i <= 6; ++i)
			list->AddLine(ImVec2(middle + static_cast<float>(i) * (high.x - low.x) * 0.06f, horizon), ImVec2(middle + static_cast<float>(i) * (high.x - low.x) * 0.22f, high.y), grid);
		auto const level{horizon + (high.y - horizon) * 0.45f};
		list->AddLine(ImVec2(low.x, level), ImVec2(high.x, level), tint(IM_COL32(235, 235, 235, 255)), 2.5f);
	}
	list->PopClipRect();
	auto y{high.y + pad * 0.6f};
	list->AddText(nullptr, 0.0f, ImVec2(low.x, y), tint(ImGui::GetColorU32(ImGuiCol_Text)), Title, nullptr, wrap);
	y += title.y + pad * 0.3f;
	list->AddText(nullptr, 0.0f, ImVec2(low.x, y), tint(ImGui::GetColorU32(ImGuiCol_TextDisabled)), Text, nullptr, wrap);
	return clicked && Enabled;
}

// the name the formation of a track is known by in the terrain, of a track with no name where it lies
std::string formation_name(TTrack const &Track)
{
	if (false == Track.name().empty() || Track.m_paths.empty())
		return Track.name();
	auto const &points{Track.m_paths.front().points};
	auto const &start{points[segment_data::point::start]};
	auto const &end{points[segment_data::point::end]};
	return formation_names::lying(start, end);
}

// the ballast drawn under the path: a switch has it of the plain track it goes on into, as the renderer lays it
TTrack const *ballast_source(TTrack const *track, std::size_t const path)
{
	auto const *source{track};
	if (track->eType == tt_Switch && track->SwitchExtension != nullptr && path < 2)
	{
		auto const *previous{track->SwitchExtension->pPrevs[path]};
		auto const *next{track->SwitchExtension->pNexts[path]};
		if (previous != nullptr && previous->eType != tt_Switch)
			source = previous;
		else if (next != nullptr && next->eType != tt_Switch)
			source = next;
	}
	return source;
}

double constexpr kCrossingCell{20.0}; // m, the squares the places are gathered in to find the tracks crossing below them

using place_cells = std::unordered_map<std::int64_t, std::vector<std::size_t>>;

std::int64_t crossing_key(double const X, double const Z)
{
	return (static_cast<std::int64_t>(std::floor(X / kCrossingCell)) << 32) ^ (static_cast<std::int64_t>(std::floor(Z / kCrossingCell)) & 0xffffffff);
}

// the place goes over one of those by more than the clearance, the slopes of its embankment reaching it
bool passes_over(nmt_place const &place, std::vector<nmt_place> const &result, std::vector<std::size_t> const &those, double const slope)
{
	double constexpr clearance{3.0};
	return std::ranges::any_of(those, [&](std::size_t const j) {
		auto const &other{result[j]};
		if (other.track == place.track)
			return false;
		auto const height{place.formation - other.crown};
		if (height < clearance)
			return false;
		auto const distance{glm::distance(glm::dvec2{place.position.x, place.position.z}, glm::dvec2{other.position.x, other.position.z})};
		return distance <= place.half_width + other.half_width + slope * height;
	});
}

// the same of any place within the squares around
char over_another(nmt_place const &place, std::vector<nmt_place> const &result, place_cells const &grid, int const span, double const slope)
{
	auto const cx{static_cast<std::int64_t>(std::floor(place.position.x / kCrossingCell))};
	auto const cz{static_cast<std::int64_t>(std::floor(place.position.z / kCrossingCell))};
	for (auto dz = -span; dz <= span; ++dz)
		for (auto dx = -span; dx <= span; ++dx)
			if (auto const found{grid.find(((cx + dx) << 32) ^ ((cz + dz) & 0xffffffff))}; found != grid.end() && passes_over(place, result, found->second, slope))
				return 1;
	return 0;
}

bool near_bridged(std::vector<glm::dvec3> const &points, nmt_place const &place)
{
	double constexpr bridged_near{1.0};
	double constexpr bridged_level{1.0};
	return std::ranges::any_of(points, [&](glm::dvec3 const &Point) {
		return glm::length(glm::dvec2{Point.x - place.position.x, Point.z - place.position.z}) <= bridged_near && std::abs(Point.y - place.position.y) <= bridged_level;
	});
}

// no formation at the place when a point of the lines over a bridge is by it
void mark_bridged(std::map<std::pair<int, int>, std::vector<glm::dvec3>> const &bridged, nmt_place &place)
{
	auto const cx{static_cast<int>(std::floor(place.position.x / kPlanCell))};
	auto const cz{static_cast<int>(std::floor(place.position.z / kPlanCell))};
	for (int dx = -1; dx <= 1 && place.shapes; ++dx)
		for (int dz = -1; dz <= 1 && place.shapes; ++dz)
			if (auto const cell{bridged.find({cx + dx, cz + dz})}; cell != bridged.end() && near_bridged(cell->second, place))
				place.shapes = false;
}

} // namespace

TerrainModelTool::TerrainModelTool(editor_services &Services, editor_terrain_host &Terrain, editor_terrain_model_host &Host, editor_orthophoto &Photos) : services{Services}, terrain{Terrain}, host{Host}, photos{Photos} {}

void TerrainModelTool::SetOffset(double const Metres, bool const ToTracks)
{
	state.offset = Metres;
	state.fitted = ToTracks;
}

void TerrainModelTool::BeginTrackFit()
{
	state.error.clear();
	state.under = false;
	state.fetch_most = 0;
}

void TerrainModelTool::GrowNow()
{
	state.grow_time = -10.0;
	growTerrain();
}

void TerrainModelTool::RenderFollowSwitch()
{
	toggle_chips("nmtfollow", {{STR_C("The terrain follows the tracks edited"), &state.follow, "A track with its formation moved or changed takes it along; off: the terrain stays as it is until it's drawn to the tracks again"}});
}

// how deep the bed of the tracks of the scenery is mostly
double TerrainModelTool::UsualBed() const
{
	std::vector<double> depths;
	for (auto const *track : simulation::Paths.sequence())
		if (track != nullptr && rail(*track) && host.own_bed(*track))
			depths.push_back(host.ballast_of(*track).first);
	std::ranges::nth_element(depths, depths.begin() + depths.size() / 2);
	return depths.empty() ? 0.0 : depths[depths.size() / 2];
}

// the places along a path of the track
void TerrainModelTool::PathPlaces(TTrack *track, std::size_t const path, double const Step, double const usual, double const shallower, double const shoulder, std::vector<nmt_place> &result) const
{
	auto const rails{static_cast<double>(track->rail_height())};
	auto const *source{ballast_source(track, path)};
	auto [depth, foot]{host.ballast_of(*source)};
	if (false == host.own_bed(*source))
		depth = usual;
	geometry::bezier const curve{track->m_paths[path]};
	auto const &points{track->m_paths[path].points};
	auto const chord{glm::distance(points[segment_data::point::start], points[segment_data::point::end])};
	auto const count{std::max(1, static_cast<int>(std::ceil(chord * 1.1 / Step)))};
	for (int i = 0; i <= count; ++i)
	{
		auto const at{curve.point(static_cast<double>(i) / count)};
		// the formation may be set shallower: the foot of the ballast whose texture doesn't reach down to it stays under the terrain
		auto const formation{std::min(at.y - depth + shallower, at.y - rails)};
		// the formation goes on past the foot of the ballast as a shoulder of a cell of the terrain at least: the foot falls
		// between the points of the grid, and with the slope starting right at it the point beyond is down the slope already
		// and the ground between them sinks under the foot by a few centimetres up to a dozen
		result.emplace_back(at, formation, at.y - rails, foot + shoulder, track, static_cast<int>(path), shapes_ground(*track));
	}
}

// the places whose track passes over another one on a bridge
void TerrainModelTool::markOver(std::vector<nmt_place> &result) const
{
	place_cells grid;
	double widest{0.0};
	double lowest{std::numeric_limits<double>::max()};
	double highest{std::numeric_limits<double>::lowest()};
	for (std::size_t i = 0; i < result.size(); ++i)
	{
		grid[crossing_key(result[i].position.x, result[i].position.z)].push_back(i);
		widest = std::max(widest, result[i].half_width);
		lowest = std::min(lowest, result[i].crown);
		highest = std::max(highest, result[i].formation);
	}
	// the farthest the slopes of an embankment over a track can reach
	auto const reach{2.0 * widest + state.slope * std::max(0.0, highest - lowest)};
	auto const span{static_cast<int>(std::ceil(std::min(reach, 60.0) / kCrossingCell))};
	std::vector<char> over(result.size(), 0);
	for (std::size_t i = 0; i < result.size(); ++i)
	{
		auto const &place{result[i]};
		if (false == place.shapes)
			continue;
		over[i] = over_another(place, result, grid, span, state.slope);
	}
	for (std::size_t i = 0; i < result.size(); ++i)
		if (over[i] != 0)
			result[i].shapes = false;
}

double TerrainModelTool::Shoulder() const
{
	return std::max(0.5, static_cast<double>(terrain.chunk_settings().spacing));
}

std::vector<nmt_place> TerrainModelTool::TrackPlaces(double const Step) const
{
	std::vector<nmt_place> result;
	// a track with no trackbed of its own, as the switches of the older sceneries whose bed is an include, lies in the bed of
	// the others
	auto const usual{UsualBed()};
	auto const shallower{std::max(0.0, EditorSettings.nmt_shallower())};
	auto const shoulder{Shoulder()};
	for (auto *track : simulation::Paths.sequence())
	{
		if (track == nullptr || false == rail(*track))
			continue;
		for (std::size_t path = 0; path < track->m_paths.size(); ++path)
			PathPlaces(track, path, Step, usual, shallower, shoulder, result);
	}
	// a track passing over another one by more than the clearance, as at a flyover whose bridge is a model: where the slopes of its
	// embankment would bury the track below, it stands on a bridge, and the ground there is the lower track's
	markOver(result);
	// nor where the grade lines went over the model falling away by the abutments of a bridge or a viaduct
	if (auto const &bridged{host.bridged()}; false == bridged.empty())
		for (auto &place : result)
		{
			if (false == place.shapes)
				continue;
			mark_bridged(bridged, place);
		}
	// nor over the bridges made from the map
	if (auto const decks{BridgeDecks()}; false == decks.All().empty())
		for (auto &place : result)
			place.shapes = place.shapes && false == decks.Carrying({place.position.x, place.formation, place.position.z});
	return result;
}

// the scenery file without its folder and extension, as the settings kept per scenery are named
static std::string sheets_scenery()
{
	std::string scenery{Global.SceneryFile};
	if (auto const slash{scenery.find_last_of("/\\")}; slash != std::string::npos)
		scenery = scenery.substr(slash + 1);
	if (auto const dot{scenery.find_last_of('.')}; dot != std::string::npos)
		scenery = scenery.substr(0, dot);
	return scenery.empty() ? "default" : scenery;
}

void TerrainModelTool::Locate()
{
	auto const &config{photos.settings()};
	nmt.place(config.north, config.east);
	// the sheets of the scenery
	if (auto const scenery{sheets_scenery()}; scenery != state.sheetscenery)
	{
		state.sheetscenery = scenery;
		auto const stored{EditorSettings.sheets(scenery)};
		state.sheets = stored.on;
		*std::format_to_n(state.sheetfolder, sizeof(state.sheetfolder) - 1, "{}", stored.folder).out = '\0';
		state.correction = static_cast<float>(stored.correction);
	}
	// as stored, not as being typed
	auto const applied{EditorSettings.sheets(state.sheetscenery)};
	nmt.local(applied.on ? applied.folder : std::string{}, applied.correction);
}

void TerrainModelTool::Fit()
{
	Locate();
	state.error.clear();
	state.under = false;
	state.fit.clear();
	auto const places{TrackPlaces(25.0)};
	std::vector<nmt_place> shaped;
	std::ranges::copy_if(places, std::back_inserter(shaped), [](nmt_place const &Place) { return Place.shapes; });
	if (shaped.empty())
	{
		state.offset = 0.0;
		state.fitted = true;
		state.status = STR("No tracks to fit the terrain model to: its heights are taken as they are");
		return;
	}
	// spread over the whole scenery, each place asking for its square of the model
	auto const every{std::max<std::size_t>(1, shaped.size() / fit_places)};
	for (std::size_t i = 0; i < shaped.size(); i += every)
		state.fit.push_back(shaped[i]);
	state.fitting = true;
	state.fetch_most = 0;
	state.status = STR("Fetching the terrain model under the tracks...");
}

void TerrainModelTool::StartUnder()
{
	Locate();
	state.error.clear();
	state.fit.clear();
	state.anchors.clear();
	state.anchor_cells.clear();
	for (auto const &place : TrackPlaces(anchor_step))
		if (place.shapes)
			state.fit.push_back(place);
	if (state.fit.empty())
	{
		state.status = STR("No tracks to make the terrain under");
		return;
	}
	state.under = true;
	state.fitting = true;
	state.fetch_most = 0;
	host.forget_track_fit();
	state.status = STR("Fetching the terrain model under the tracks...");
}

void TerrainModelTool::underAnchors()
{
	struct found
	{
		glm::dvec2 at;
		double difference;
		TTrack const *track;
		int path;
	};
	std::vector<found> places;
	std::size_t off{0};
	for (auto const &place : state.fit)
		if (double height; nmt.height(place.position.x, place.position.z, height))
		{
			if (std::abs(place.crown - height - state.offset) > off_model)
			{
				++off;
				continue;
			}
			places.emplace_back(found{{place.position.x, place.position.z}, place.crown - height, place.track, place.path});
		}
	if (off > 0)
		WriteLog(format("Editor: NMT - %zu places of the tracks lie more than %.0f m against the model, the terrain doesn't follow them", off, off_model), logtype::generic);
	state.anchors.clear();
	state.anchor_cells.clear();
	for (std::size_t i = 0; i < places.size(); ++i)
	{
		// a place where the model is off, as a bridge it doesn't know of or a cutting dug since, doesn't pull the terrain around
		// it: the median of the places around it along the same path
		std::vector<double> around;
		for (auto j{i >= 4 ? i - 4 : 0}; j < std::min(places.size(), i + 5); ++j)
			if (places[j].track == places[i].track && places[j].path == places[i].path)
				around.push_back(places[j].difference);
		std::ranges::nth_element(around, around.begin() + around.size() / 2);
		state.anchor_cells[anchor_cell_of(places[i].at.x, places[i].at.y)].push_back(state.anchors.size());
		state.anchors.emplace_back(places[i].at.x, places[i].at.y, around[around.size() / 2]);
	}
}

namespace
{

// the anchors of one square of the plan put into the sum and the weights of the offset at the place, those within the reach of it
void add_anchor_weights(std::vector<glm::dvec3> const &Anchors, std::vector<std::size_t> const &Square, glm::dvec2 const &At, double const Outermost, double &Sum, double &Weights)
{
	for (auto const index : Square)
	{
		auto const &anchor{Anchors[index]};
		auto const squared{(anchor.x - At.x) * (anchor.x - At.x) + (anchor.y - At.y) * (anchor.y - At.y)};
		if (squared >= anchor_reach * anchor_reach)
			continue;
		auto const weight{1.0 / (squared + anchor_near * anchor_near) - Outermost};
		Sum += anchor.z * weight;
		Weights += weight;
	}
}

} // namespace

double TerrainModelTool::offsetAt(double const X, double const Z) const
{
	if (false == state.under || state.anchors.empty())
		return state.offset;
	// the places near weigh the most, down to nothing at the reach; the offset of the scenery weighs as one place at the reach
	auto const [column, row]{anchor_cell_of(X, Z)};
	auto const span{static_cast<int>(std::ceil(anchor_reach / anchor_cell))};
	auto const outermost{1.0 / (anchor_reach * anchor_reach + anchor_near * anchor_near)};
	double sum{state.offset * outermost};
	double weights{outermost};
	for (int dz = -span; dz <= span; ++dz)
		for (int dx = -span; dx <= span; ++dx)
		{
			auto const found{state.anchor_cells.find({column + dx, row + dz})};
			if (found != state.anchor_cells.end())
				add_anchor_weights(state.anchors, found->second, {X, Z}, outermost, sum, weights);
		}
	return sum / weights;
}

void TerrainModelTool::finishFit()
{
	std::vector<double> differences;
	for (auto const &place : state.fit)
		if (double height; nmt.height(place.position.x, place.position.z, height))
			differences.push_back(place.crown - height);
	state.fitting = false;
	if (differences.empty())
	{
		state.status = STR("The terrain model has no data under the tracks: is the scenery placed where it is?");
		return;
	}
	std::ranges::sort(differences);
	state.offset = differences[differences.size() / 2];
	std::vector<double> deviations;
	for (auto const difference : differences)
		deviations.push_back(std::abs(difference - state.offset));
	std::ranges::sort(deviations);
	state.spread = deviations[deviations.size() / 2];
	state.fitted = true;
	state.samples = differences.size();
	state.status = format(STR_P("The tracks lie %+.2f m against the terrain model (%zu place, they differ by %.2f m around it)", "The tracks lie %+.2f m against the terrain model (%zu places, they differ by %.2f m around it)", state.samples), state.offset, state.samples, state.spread);
	if (state.spread > 10.0)
		state.status += STR(". That's far too much: the place of the scenery is likely wrong, check the orthophoto");
	WriteLog("Editor: NMT - " + state.status, logtype::generic);
	if (false == state.under)
		return;
	// the terrain under the tracks: drawn to them place by place, then made along them
	underAnchors();
	auto const status{state.status};
	auto const keys{state.local ? KeysAround() : KeysAlongTracks()};
	state.local = false;
	Make(keys, true);
	state.status = status + "\n" + state.status;
}

std::vector<heightmap::chunk_key> TerrainModelTool::KeysAround() const
{
	std::vector<heightmap::chunk_key> result;
	auto const [column, row]{heightmap::chunk_at(services.camera_position().x, services.camera_position().z)};
	auto const first{-(terrain.chunk_settings().around - 1) / 2};
	for (int dz = 0; dz < terrain.chunk_settings().around; ++dz)
		for (int dx = 0; dx < terrain.chunk_settings().around; ++dx)
		{
			heightmap::chunk_key const key{column + first + dx, row + first + dz};
			// none outside the download area
			if (auto const low{heightmap::chunk_corner(key)}; host.in_download_area(low, low + glm::dvec2{heightmap::chunk_size}))
				result.push_back(key);
		}
	return result;
}

namespace
{

// the chunks of the terrain which reach within the band of the place
std::vector<heightmap::chunk_key> keys_within(glm::dvec3 const &Place, double const Band)
{
	std::vector<heightmap::chunk_key> keys;
	auto const reach{static_cast<int>(std::ceil(Band / heightmap::chunk_size))};
	auto const [column, row]{heightmap::chunk_at(Place.x, Place.z)};
	for (int dz = -reach; dz <= reach; ++dz)
		for (int dx = -reach; dx <= reach; ++dx)
		{
			heightmap::chunk_key const key{column + dx, row + dz};
			auto const low{heightmap::chunk_corner(key)};
			glm::dvec2 const nearest{std::clamp(Place.x, low.x, low.x + heightmap::chunk_size), std::clamp(Place.z, low.y, low.y + heightmap::chunk_size)};
			if (glm::distance(nearest, glm::dvec2{Place.x, Place.z}) <= Band)
				keys.push_back(key);
		}
	return keys;
}

} // namespace

std::vector<heightmap::chunk_key> TerrainModelTool::KeysAlongTracks() const
{
	std::set<heightmap::chunk_key> keys;
	for (auto const &place : TrackPlaces(heightmap::chunk_size * 0.5))
		for (auto const &key : keys_within(place.position, state.band))
			if (auto const low{heightmap::chunk_corner(key)}; host.in_download_area(low, low + glm::dvec2{heightmap::chunk_size}))
				keys.insert(key);
	return {keys.begin(), keys.end()};
}

void TerrainModelTool::Make(std::vector<heightmap::chunk_key> const &Keys, bool const Reshape)
{
	if (false == terrain.ensure_terrain())
	{
		state.status = STR("The heightmap terrain can't be opened");
		return;
	}
	Locate();
	state.given_up.clear();
	std::size_t queued{0};
	for (auto const &key : Keys)
	{
		if (std::ranges::find(state.pending, key) != state.pending.end())
			continue;
		// a chunk of flat ground there, as made with no model or no ground under it, gets the ground of the model as a new one would
		if (streamer.exists(key))
		{
			if (false == flatChunk(key))
				continue;
			state.refill.insert(key);
		}
		state.pending.push_back(key);
		++queued;
	}
	state.made = 0;
	state.empty = 0;
	state.foreign = 0;
	state.fetch_most = 0;
	state.error.clear();
	// the chunks are the last step of the tracks put onto the terrain only after their grade lines
	if (false == Reshape || queued == 0)
		host.end_track_fit();
	if (queued > 0)
	{
		state.grown = false;
		state.reshape = Reshape;
	}
	// the terrain comes with its photos, unless the user turned them off
	if (queued > 0)
		host.show_photos();
	state.status = queued > 0 ? format(STR_P("%zu chunk to make from the terrain model", "%zu chunks to make from the terrain model", queued), queued) : STR("There's terrain there already");
	// with chunks to make the formations are laid once they're made
	if (Reshape && queued == 0 && state.shape)
	{
		ShapeTracks();
		state.status += format(STR_P("; the formation of %zu path shaped", "; the formation of %zu paths shaped", state.shaped), state.shaped);
	}
}

bool TerrainModelTool::IsReady(glm::dvec2 const &Min, glm::dvec2 const &Max)
{
	return nmt.request(Min, Max) && false == nmt.retrying(Min, Max);
}

std::optional<double> TerrainModelTool::terrainOffset(std::vector<glm::dvec2> const &Points, bool &Foreign) const
{
	Foreign = false;
	std::vector<double> differences;
	for (auto const &point : Points)
		if (double terrain, model; streamer.height_at(point.x, point.y, terrain) && nmt.height(point.x, point.y, model))
			differences.push_back(terrain - model);
	if (differences.size() < 5)
		return std::nullopt;
	std::ranges::nth_element(differences, differences.begin() + differences.size() / 2);
	auto const median{differences[differences.size() / 2]};
	// the formations of the tracks and the touch-ups of the brushes leave the terrain here and there, the rest keeps to the model
	if (auto const along{std::ranges::count_if(differences, [&](double const Difference) { return std::abs(Difference - median) <= 0.3; })}; static_cast<double>(along) < 0.7 * static_cast<double>(differences.size()))
	{
		Foreign = true;
		return std::nullopt;
	}
	return median;
}

std::optional<double> TerrainModelTool::chunkOffset(heightmap::chunk_key const &Key) const
{
	// the one rule for every chunk made from the model where there's no terrain, under the track laid, around the camera in the area or
	// by the buttons: beside terrain made from the model it goes on at its height over the model, so no step is left at the seam;
	// otherwise, beside terrain made by hand or none, at the offset of the scenery. no chunk is left out for what lies beside it
	// the terrain drawn to the tracks place by place (under the tracks) keeps to their heights near it: the height of the chunk beside
	// would carry one offset on along a run of chunks, metres off the tracks
	if (state.under && false == state.anchors.empty())
		return std::nullopt;
	bool foreign{false};
	auto const offset{seamOffset(Key, foreign)};
	return foreign ? std::nullopt : offset;
}

std::optional<double> TerrainModelTool::seamOffset(heightmap::chunk_key const &Key, bool &Foreign) const
{
	auto const low{heightmap::chunk_corner(Key)};
	auto const size{heightmap::chunk_size};
	int constexpr steps{16};
	struct side
	{
		int dx;
		int dz;
		glm::dvec2 from;
		glm::dvec2 to;
	};
	std::array<side, 4> const sides{{{-1, 0, low, {low.x, low.y + size}}, {1, 0, {low.x + size, low.y}, low + glm::dvec2{size}}, {0, -1, low, {low.x + size, low.y}}, {0, 1, {low.x, low.y + size}, low + glm::dvec2{size}}}};
	std::vector<glm::dvec2> points;
	for (auto const &edge : sides)
		if (streamer.exists({Key.first + edge.dx, Key.second + edge.dz}))
			for (int i = 0; i <= steps; ++i)
				points.push_back(edge.from + (edge.to - edge.from) * (static_cast<double>(i) / steps) + glm::dvec2{edge.dx, edge.dz} * 0.01);
	return terrainOffset(points, Foreign);
}

void TerrainModelTool::TracksChanged(std::vector<TTrack *> const &Tracks)
{
	if (Tracks.empty() || false == streamer.active())
		return;
	for (auto *track : Tracks)
		if (track != nullptr)
			state.changed.insert(track);
	state.changed_time = ImGui::GetTime();
}

void TerrainModelTool::TrackGone(TTrack const &Track)
{
	if (false == streamer.active())
		return;
	if (auto name{formationKept(Track)}; false == name.empty())
		state.gone.insert(std::move(name));
	state.formations_kept.erase(&Track);
	state.changed_time = ImGui::GetTime();
}

void TerrainModelTool::TrackCaptured(TTrack const &Track)
{
	// the name of the first change waiting: that's where the formation still lies
	if (false == Track.name().empty() || Track.m_paths.empty() || false == streamer.active())
		return;
	if (auto const found{state.formations_kept.find(&Track)}; found == state.formations_kept.end() || found->second.uuid != Track.uuid)
		state.formations_kept.insert_or_assign(&Track, State::FormationKept{formation_name(Track), Track.uuid});
}

std::string TerrainModelTool::formationKept(TTrack const &Track) const
{
	auto const &kept{state.formations_kept};
	auto const found{kept.find(&Track)};
	return found != kept.end() && found->second.uuid == Track.uuid ? found->second.name : formation_name(Track);
}

bool TerrainModelTool::HasFormation(TTrack const &Track) const
{
	return std::ranges::any_of(streamer.modifiers(), [name = formationKept(Track)](heightmap::modifier const &Modifier) { return formation_names::of(Modifier.name, name); });
}

// the formations of the tracks with no name (all of them, or Only these) take the names of where the tracks lie now
void TerrainModelTool::carryFormations(std::vector<TTrack *> const *Only)
{
	auto &kept{state.formations_kept};
	std::map<std::string, std::string, std::less<>> moved;
	std::unordered_set<TTrack const *> waiting;
	// by the tracks of the scenery: the ones kept may be deleted since, with a region let go of while driving (world.regions)
	for (auto const *track : simulation::Paths.sequence())
	{
		if (track == nullptr)
			continue;
		auto const found{kept.find(track)};
		if (found == kept.end() || found->second.uuid != track->uuid)
			continue;
		if (Only != nullptr && std::ranges::find(*Only, track) == Only->end())
			waiting.insert(track);
		else if (auto now{formation_name(*track)}; false == track->m_editorremoved && now != found->second.name)
			moved.try_emplace(found->second.name, std::move(now));
	}
	std::erase_if(kept, [&waiting](auto const &Entry) { return false == waiting.contains(Entry.first); });
	auto const carried{formation_names::carry(streamer.modifiers(), moved)};
	streamer.remove_modifiers(carried.gone);
	streamer.rename_modifiers(carried.renamed);
}

namespace
{

void add_formations_of(std::vector<heightmap::modifier> const &modifiers, std::string const &name, std::vector<std::string> &dropped)
{
	for (auto const &modifier : modifiers)
		if (formation_names::of(modifier.name, name))
			dropped.push_back(modifier.name);
}

// the places of the tracks with no name, as their formations are named
formation_names::name_set places_taken()
{
	formation_names::name_set places;
	for (auto const *track : simulation::Paths.sequence())
		if (track != nullptr && track->name().empty() && rail(*track))
			places.insert(formation_name(*track));
	return places;
}

} // namespace

// the names of the formations of the tracks gone
std::vector<std::string> TerrainModelTool::formationsGone() const
{
	auto const &modifiers{streamer.modifiers()};
	// a track may be laid anew right where one was removed: under its name, or with no name in the same place
	auto const places{std::ranges::any_of(state.gone, formation_names::is_lying) ? places_taken() : formation_names::name_set{}};
	std::vector<std::string> dropped;
	for (auto const &name : state.gone)
		if (formation_names::is_lying(name) ? false == places.contains(name) : simulation::Paths.find(name) == nullptr)
			add_formations_of(modifiers, name, dropped);
	return dropped;
}

// the tracks changed which have a formation, and those laid on one that goes (Dropped) or moves with its track: the pieces a track was
// split into, a switch put into it
std::vector<TTrack *> TerrainModelTool::changedShaped(std::vector<std::string> const &Dropped) const
{
	auto const &modifiers{streamer.modifiers()};
	std::vector<TTrack *> shaped;
	std::vector<TTrack *> bare;
	formation_names::name_set leaving(Dropped.begin(), Dropped.end());
	for (auto *track : simulation::Paths.sequence())
	{
		if (track == nullptr || false == state.changed.contains(track) || false == rail(*track))
			continue;
		std::vector<std::string> own;
		add_formations_of(modifiers, formationKept(*track), own);
		(own.empty() ? bare : shaped).push_back(track);
		leaving.insert(own.begin(), own.end());
	}
	if (bare.empty() || leaving.empty())
		return shaped;
	double constexpr kOnAxis{0.5}; // m
	for (auto *track : bare)
	{
		auto const middle{geometry::plan_of(geometry::bezier{track->m_paths.front()}.point(0.5))};
		if (std::ranges::any_of(modifiers, [&](heightmap::modifier const &Modifier) { return leaving.contains(Modifier.name) && formation_names::lies_on(Modifier, middle, kOnAxis); }))
			shaped.push_back(track);
	}
	return shaped;
}

void TerrainModelTool::followTracks()
{
	if (state.changed.empty() && state.gone.empty())
		return;
	if (false == state.follow)
	{
		state.changed.clear();
		state.gone.clear();
		return;
	}
	if (host.track_fit().stage != TrackFitStage::idle || state.fitting || ImGui::GetTime() - state.changed_time < 0.3 || ImGui::IsMouseDown(ImGuiMouseButton_Left) || ImGui::IsMouseDown(ImGuiMouseButton_Right))
		return;
	// laying on, from the end of the track laid or dragged from a free end, the terrain waits for the laying to end: shaping it
	// goes through every chunk under the tracks, a stall each click
	if (auto const laying{host.laying_cursor()}; laying && laying->begun)
		return;
	if (false == streamer.active())
	{
		state.changed.clear();
		state.gone.clear();
		return;
	}
	auto const dropped{formationsGone()};
	state.gone.clear();
	// the tracks with a formation take it along; one with none leaves the terrain as it is, until it's drawn to the track
	auto const shaped{changedShaped(dropped)};
	// the rest has no formation to be found by its old place
	for (auto const *track : state.changed)
		if (std::ranges::find(shaped, track) == shaped.end())
			state.formations_kept.erase(track);
	state.changed.clear();
	if (dropped.empty() && shaped.empty())
		return;
	// the terrain follows in the step of the history of the change of the tracks
	std::size_t laid{0};
	host.terrain_after_tracks([this, &dropped, &shaped, &laid]() {
		streamer.remove_modifiers(dropped);
		if (false == shaped.empty())
			laid = ShapeTracks(&shaped);
		if (false == dropped.empty())
			services.forget_ground();
	});
	WriteLog(format("Editor: NMT - the terrain followed the tracks: %zu formations laid, %zu taken away", laid, dropped.size()), logtype::generic);
}

bool TerrainModelTool::groundAhead(double const X, double const Z, double &Height) const
{
	if (false == state.grow || false == state.ahead.has_value() || false == nmt.placed() || false == nmt.height(X, Z, Height))
		return false;
	Height += *state.ahead;
	return true;
}

bool TerrainModelTool::Ground(double const X, double const Z, double &Height) const
{
	if (groundAhead(X, Z, Height))
		return true;
	if (false == nmt.placed() || false == nmt.height(X, Z, Height))
		return false;
	Height += offsetAt(X, Z);
	return true;
}

TerrainModelTool::ChunkResult TerrainModelTool::addChunk(heightmap::chunk_key const &Key, std::optional<double> const Offset)
{
	auto const low{heightmap::chunk_corner(Key)};
	auto const high{low + glm::dvec2{heightmap::chunk_size}};
	if (false == IsReady(low - glm::dvec2{2.0}, high + glm::dvec2{2.0}))
		return ChunkResult::waiting;
	auto const cells{heightmap::cells_for(terrain.chunk_settings().spacing)};
	auto const side{static_cast<std::size_t>(cells) + 1};
	auto const step{heightmap::chunk_size / cells};
	std::vector<double> heights(side * side, terrain.chunk_settings().baseheight);
	std::vector<char> found(side * side, 0);
	// the offset over the chunk, every sixteenth of its side and between them along straight lines: it changes slowly
	int constexpr coarse{16};
	std::array<double, (coarse + 1) * (coarse + 1)> offsets;
	for (int iz = 0; iz <= coarse; ++iz)
		for (int ix = 0; ix <= coarse; ++ix)
			offsets[iz * (coarse + 1) + ix] = Offset.has_value() ? *Offset : offsetAt(low.x + ix * heightmap::chunk_size / coarse, low.y + iz * heightmap::chunk_size / coarse);
	auto const offset_at = [&](double const X, double const Z) {
		auto const u{std::clamp((X - low.x) / heightmap::chunk_size * coarse, 0.0, static_cast<double>(coarse))};
		auto const v{std::clamp((Z - low.y) / heightmap::chunk_size * coarse, 0.0, static_cast<double>(coarse))};
		auto const i{std::min(static_cast<int>(u), coarse - 1)};
		auto const j{std::min(static_cast<int>(v), coarse - 1)};
		auto const fu{u - i};
		auto const fv{v - j};
		auto const at = [&](int const I, int const J) { return offsets[J * (coarse + 1) + I]; };
		return (at(i, j) * (1.0 - fu) + at(i + 1, j) * fu) * (1.0 - fv) + (at(i, j + 1) * (1.0 - fu) + at(i + 1, j + 1) * fu) * fv;
	};
	bool any{false};
	for (std::size_t iz = 0; iz < side; ++iz)
		for (std::size_t ix = 0; ix < side; ++ix)
		{
			auto const index{iz * side + ix};
			if (double height; nmt.height(low.x + static_cast<double>(ix) * step, low.y + static_cast<double>(iz) * step, height))
			{
				heights[index] = height + offset_at(low.x + static_cast<double>(ix) * step, low.y + static_cast<double>(iz) * step);
				found[index] = 1;
				any = true;
			}
		}
	if (false == any)
		return ChunkResult::empty;
	// where the model has no data the chunk goes on level with its nearest point
	fill_from_nearest(heights, found, side);
	auto const height = [&low, &step, &cells, &heights, &side](double const X, double const Z) {
		auto const ix{static_cast<std::size_t>(std::clamp<long>(std::lround((X - low.x) / step), 0, cells))};
		auto const iz{static_cast<std::size_t>(std::clamp<long>(std::lround((Z - low.y) / step), 0, cells))};
		return static_cast<float>(heights[iz * side + ix]);
	};
	if (false == streamer.exists(Key))
	{
		streamer.add_chunk(Key.first, Key.second, terrain.chunk_settings().spacing, height);
		return ChunkResult::made;
	}
	// a chunk of flat ground there already takes the heights of the model under the formations laid on it, which stay: the ground
	// under them shaped, not a touch-up over them
	auto const touchup{streamer.touch_up()};
	streamer.touch_up(false);
	streamer.reshape(low, high, [&height](double const X, double const Z, float &Height) {
		Height = height(X, Z);
		return true;
	});
	streamer.touch_up(touchup);
	return ChunkResult::made;
}

bool TerrainModelTool::flatChunk(heightmap::chunk_key const &Key) const
{
	auto const middle{heightmap::chunk_corner(Key) + glm::dvec2{0.5 * heightmap::chunk_size}};
	auto const *terrain{streamer.terrain_at(middle.x, middle.y)};
	if (terrain == nullptr || terrain->key() != Key)
		return false;
	auto const &data{terrain->data()};
	auto const &ground{data.base.empty() ? data.heights : data.base};
	if (ground.empty())
		return false;
	auto const [lowest, highest]{std::ranges::minmax_element(ground)};
	return *highest - *lowest < 0.01f;
}

namespace
{

double constexpr formation_step{5.0}; // m between the points of a formation

using track_formations = std::map<std::tuple<TTrack *, int, int>, heightmap::modifier>;

// the tracks with places far off the model told
void log_off_model(std::size_t const off, std::set<std::string, std::less<>> const &offnames)
{
	if (off > 0)
	{
		// the tracks to look at: likely left at height zero or typed wrong
		std::string names;
		std::size_t listed{0};
		for (auto const &name : offnames)
		{
			if (++listed > 30)
			{
				names += ", ...";
				break;
			}
			names += (names.empty() ? "" : ", ") + name;
		}
		WriteLog(format("Editor: NMT - %zu places of the tracks lie more than %.0f m against the model, no formation there; tracks: %s", off, off_model, names.c_str()), logtype::generic);
	}
}

// the formations of two points at least, their ends by a bridge or a tunnel walled; over: the places on the bridges
std::vector<heightmap::modifier> walled_formations(track_formations &modifiers, std::vector<nmt_place> const &over)
{
	// a formation which ends by a bridge or a tunnel ends square against its abutment, its portal, whichever path goes on over it
	auto const walled = [&over](heightmap::corridor_point const &End) {
		return std::ranges::any_of(over, [&](nmt_place const &Place) {
			return glm::distance(glm::dvec2{Place.position.x, Place.position.z}, End.position) <= formation_step * 1.5 && std::abs(Place.formation - End.formation) <= 1.0;
		});
	};
	std::vector<heightmap::modifier> laid;
	for (auto &[path, modifier] : modifiers)
		if (modifier.points.size() >= 2)
		{
			modifier.open_start = walled(modifier.points.front());
			modifier.open_end = walled(modifier.points.back());
			laid.push_back(std::move(modifier));
		}
	return laid;
}

bool same_formation(heightmap::modifier const &A, heightmap::modifier const &B)
{
	return A.slope == B.slope && A.reach == B.reach && A.rounding == B.rounding && A.open_start == B.open_start && A.open_end == B.open_end && A.points.size() == B.points.size() &&
	       std::equal(A.points.begin(), A.points.end(), B.points.begin(), [](heightmap::corridor_point const &P, heightmap::corridor_point const &Q) {
		       return glm::distance(P.position, Q.position) < 1e-6 && std::abs(P.formation - Q.formation) < 1e-6 && std::abs(P.half_width - Q.half_width) < 1e-6;
	       });
}

} // namespace

// the name and the slopes of a formation begun
void TerrainModelTool::beginFormation(heightmap::modifier &modifier, nmt_place const &place, int const piece) const
{
	if (modifier.name.empty())
	{
		modifier.name = std::format("nmt {}{}{}", formation_name(*place.track), place.track->m_paths.size() > 1 ? std::format(" {}", place.path) : std::string{}, piece > 0 ? std::format(" #{}", piece) : std::string{});
		modifier.slope = state.slope;
		modifier.reach = state.reach;
	}
}

// the formations of the paths of these tracks, or of all of them; over: the places with none
std::map<std::tuple<TTrack *, int, int>, heightmap::modifier> TerrainModelTool::formations(std::vector<TTrack *> const *Only, std::vector<nmt_place> &over) const
{
	auto const wanted = [Only](TTrack const *Track) { return Only == nullptr || std::ranges::find(*Only, Track) != Only->end(); };
	// one modifier per path: the formation under its axis and the slopes from its edges to the ground. laid over each other the
	// modifiers keep the highest of the slopes going down and the lowest of those going up, so tracks side by side share one
	// formation instead of a saw of their own ones
	// a path broken by a bridge, as over another track, gets a modifier for each piece on the ground
	std::map<std::tuple<TTrack *, int, int>, heightmap::modifier> modifiers;
	std::map<std::pair<TTrack *, int>, int> pieces;
	std::pair<TTrack *, int> previous{nullptr, -1};
	bool broken{false};
	std::size_t off{0};
	std::set<std::string, std::less<>> offnames;
	for (auto const &place : TrackPlaces(formation_step))
	{
		if (false == wanted(place.track))
			continue;
		std::pair const path{place.track, place.path};
		if (path != previous)
			broken = false;
		previous = path;
		if (false == place.shapes)
		{
			broken = true;
			over.push_back(place);
			continue;
		}
		// far over or under the model the track gets no formation: it would dig a pit or heap a mound of the whole difference
		if (double height; nmt.height(place.position.x, place.position.z, height) && std::abs(place.crown - height - offsetAt(place.position.x, place.position.z)) > off_model)
		{
			++off;
			offnames.insert(place.track->name().empty() ? std::string{"(no name)"} : place.track->name());
			broken = true;
			continue;
		}
		auto &piece{pieces[path]};
		if (broken)
		{
			++piece;
			broken = false;
		}
		auto &modifier{modifiers[{place.track, place.path, piece}]};
		beginFormation(modifier, place, piece);
		modifier.points.emplace_back(heightmap::corridor_point{{place.position.x, place.position.z}, place.formation, place.half_width});
	}
	log_off_model(off, offnames);
	return modifiers;
}

// of the formations of these tracks laid the ones as they are already left out, and the ones they have no more taken away
void TerrainModelTool::dropSame(std::vector<TTrack *> const &Only, std::vector<heightmap::modifier> &laid)
{
	// the formations as they are already aren't led into the terrain again
	auto const &existing{streamer.modifiers()};
	// the formations the tracks have, the ones as they are already too: those only aren't led again, nor taken out as gone
	std::unordered_set<std::string, transparent_string_hash, std::equal_to<>> kept;
	for (auto const &modifier : laid)
		kept.insert(modifier.name);
	std::erase_if(laid, [&existing](heightmap::modifier const &Modifier) {
		auto const found{std::ranges::find_if(existing, [&](heightmap::modifier const &Other) { return Other.name == Modifier.name; })};
		return found != existing.end() && same_formation(*found, Modifier);
	});
	for (auto *track : Only)
		state.changed.erase(track);
	// the modifiers the tracks don't have any more: of the pieces of a path gone, of the tracks removed
	std::vector<std::string> gone;
	for (auto const *track : Only)
	{
		if (track == nullptr)
			continue;
		auto const own{formation_name(*track)};
		for (auto const &modifier : streamer.modifiers())
			if (formation_names::of(modifier.name, own) && false == kept.contains(modifier.name))
				gone.push_back(modifier.name);
	}
	streamer.remove_modifiers(gone);
}

std::size_t TerrainModelTool::ShapeTracks(std::vector<TTrack *> const *Only)
{
	if (false == terrain.ensure_terrain())
		return 0;
	carryFormations(Only);
	std::vector<nmt_place> over;
	auto modifiers{formations(Only, over)};
	auto laid{walled_formations(modifiers, over)};
	if (Only != nullptr)
		dropSame(*Only, laid);
	if (Only == nullptr)
	{
		// the formations of the tracks there are no more, or are on bridges now, and of the tracks with no name laid over each
		// other under one name before
		std::vector<std::string> gone;
		for (auto const &modifier : streamer.modifiers())
			if (modifier.name.starts_with("nmt ") && std::ranges::none_of(laid, [&](heightmap::modifier const &Laid) { return Laid.name == modifier.name; }))
				gone.push_back(modifier.name);
		streamer.remove_modifiers(gone);
	}
	// the natural shape of the slopes made for a formation stays with it when it's laid again
	for (auto &modifier : laid)
		for (auto const &old : streamer.modifiers())
			if (old.name == modifier.name)
			{
				modifier.natural = old.natural;
				break;
			}
	auto const count{laid.size()};
	streamer.modifiers(std::move(laid));
	services.forget_ground();
	if (Only == nullptr)
	{
		state.shaped = modifiers.size();
		state.changed.clear();
		state.gone.clear();
	}
	return count;
}

// what holds the terrain of the download area; empty: nothing
char const *TerrainModelTool::areaReason() const
{
	auto const &area{areaTerrain};
	auto const &config{photos.settings()};
	if (false == area.run_only.value_or(EditorSettings.terrain_model().area))
		return "turned off";
	if (photos.area().empty())
		return "no area";
	if (host.downloads_paused())
		return "the area paused";
	if (config.north == 0.0 && config.east == 0.0)
		return "no origin of the scenery";
	// after the work with the model the user asked for
	if (host.track_fit().stage != TrackFitStage::idle || state.fitting || false == state.pending.empty())
		return "other work with the model";
	// a stroke of the terrain brush keeps its step of the history open to its end: closed around a chunk, its undo would lose the
	// part brushed before
	if (host.brushing_terrain())
		return "a stroke of the terrain brush";
	return "";
}

// what holds it, logged as it changes: nothing was made and nothing told why
void TerrainModelTool::areaHeld(char const *Reason)
{
	auto &area{areaTerrain};
	if (area.held != Reason)
	{
		area.held = Reason;
		WriteLog(std::string{"Editor: NMT - the terrain of the download area "} + (*Reason != '\0' ? std::string{"held: "} + Reason : std::string{"goes on"}), logtype::generic);
	}
}

// the chunks of the area in the square around the camera, the nearest first
void TerrainModelTool::areaList(heightmap::chunk_key const &centre)
{
	auto &area{areaTerrain};
	int constexpr reach{4};
	area.keys.clear();
	area.next = 0;
	area.centre = centre;
	area.listed = true;
	area.waiting = -1.0;
	area.square_made = 0;
	area.took = 0.0;
	area.took_most = 0.0;
	for (int dz = -reach; dz <= reach; ++dz)
		for (int dx = -reach; dx <= reach; ++dx)
		{
			heightmap::chunk_key const key{centre.first + dx, centre.second + dz};
			if (auto const low{heightmap::chunk_corner(key)}; false == area.empty.contains(key) && host.in_download_area(low, low + glm::dvec2{heightmap::chunk_size}))
				area.keys.push_back(key);
		}
	std::ranges::stable_sort(area.keys, [&](heightmap::chunk_key const &Left, heightmap::chunk_key const &Right) {
		auto const distance = [&centre](heightmap::chunk_key const &Key) { return sq(Key.first - centre.first) + sq(Key.second - centre.second); };
		return distance(Left) < distance(Right);
	});
	auto const missing{std::ranges::count_if(area.keys, [&](heightmap::chunk_key const &Key) { return false == streamer.active() || false == streamer.exists(Key); })};
	// told only where there's terrain to make: the camera crosses a chunk every few seconds
	if (missing > 0)
		WriteLog(format("Editor: NMT - the download area around the camera (chunk %d,%d): %zu chunks in it, %zu with no terrain yet", centre.first, centre.second, area.keys.size(),
		                static_cast<std::size_t>(missing)),
		         logtype::generic);
}

// the terrain of a chunk of the area made, when its model is in
void TerrainModelTool::areaChunk(heightmap::chunk_key const &key, double const now)
{
	auto &area{areaTerrain};
	if (false == terrain.ensure_terrain())
		return;
	Locate();
	auto const low{heightmap::chunk_corner(key)};
	auto const high{low + glm::dvec2{heightmap::chunk_size}};
	// the model under it and a little around, for the heights along the terrain beside: read from the cache or downloaded
	// meanwhile; one that doesn't come is left for the camera's next move
	if (false == IsReady(low - glm::dvec2{2.0}, high + glm::dvec2{2.0}))
	{
		if (area.waiting < 0.0)
			area.waiting = now;
		else if (now - area.waiting > 5.0)
		{
			area.waiting = -1.0;
			++area.next;
		}
		return;
	}
	area.waiting = -1.0;
	++area.next;
	auto const started{std::chrono::steady_clock::now()};
	// the editor keeps a step of the history of the terrain open all the time: the chunk isn't a step of it, as the terrain grown
	// under the track laid; the step there is closed before, and a new one opened after
	auto const recording{streamer.recording()};
	if (recording)
	{
		services.terrain_history_step();
		streamer.end_change();
	}
	auto const chunk{addChunk(key, chunkOffset(key))};
	if (recording)
		streamer.begin_change();
	auto const took{std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count()};
	// a chunk at most every 0.1 s, and the editor left at least three times as long for itself as the chunk took
	area.resume = now + std::max(0.1, 3.0 * took);
	area.took += took;
	area.took_most = std::max(area.took_most, took);
	// one outside the region of the scenery isn't added either
	if (chunk == ChunkResult::made && streamer.exists(key))
	{
		++area.made;
		++area.square_made;
		area.refit = true;
		terrain.forget_ground_in(low, high);
	}
	else
		area.empty.insert(key);
}

void TerrainModelTool::makeAreaTerrain()
{
	auto &area{areaTerrain};
	auto const *reason{areaReason()};
	areaHeld(reason);
	if (*reason != '\0')
		return;
	// light: the time after a chunk set by how long it took. not held by slow frames: a large scenery has them all the time, and
	// nothing was made there
	auto const now{ImGui::GetTime()};
	if (now < area.resume)
		return;
	if (auto const centre{heightmap::chunk_at(services.camera_position().x, services.camera_position().z)}; false == area.listed || centre != area.centre)
		areaList(centre);
	// those there already cost a lookup only, a few of them a frame; the terrain made by hand is left as it is
	for (int looked = 0; looked < 8 && area.next < area.keys.size(); ++looked)
	{
		auto const key{area.keys[area.next]};
		if (streamer.active() && streamer.exists(key))
		{
			++area.next;
			continue;
		}
		areaChunk(key, now);
		return;
	}
	// the square done: the photos laid onto the new ground once, not after each chunk
	if (area.next >= area.keys.size() && std::exchange(area.refit, false))
	{
		host.refit_photos();
		WriteLog(format("Editor: NMT - the download area: %zu chunks made around the camera in %.0f ms, the longest %.1f ms, %zu in all", area.square_made, area.took * 1000.0,
		                area.took_most * 1000.0, area.made),
		         logtype::generic);
	}
}

// a chunk waiting made, when its model is in; false when it waits on
bool TerrainModelTool::makePendingChunk(heightmap::chunk_key const key, bool const refilled, std::vector<heightmap::chunk_key> &changed)
{
	using enum ChunkResult;
	// a new chunk at the height chunkOffset() gives it; one of flat ground refilled keeps to the offset of the scenery
	auto const offset{refilled ? std::nullopt : chunkOffset(key)};
	auto const chunk{addChunk(key, offset)};
	if (chunk == waiting)
		return false;
	// the height the track laid goes on at, over the model: from the terrain grown under it only, not from the buttons' chunks
	if (state.grown && offset.has_value() && chunk == made)
		state.ahead = offset;
	if (chunk == made)
		changed.push_back(key);
	state.refill.erase(key);
	if (chunk == made)
		++state.made;
	else
		++state.empty;
	return true;
}

// the chunks waiting whose model is in made, a few a frame; the number of them
int TerrainModelTool::makePending(std::vector<heightmap::chunk_key> &changed)
{
	int made{0};
	// the region of the scenery reaches 250 km from its point (0,0,0) each way: there's no place for terrain beyond it
	double constexpr reach{scene::EU07_REGIONSIDESECTIONCOUNT * scene::EU07_SECTIONSIZE * 0.5 - heightmap::chunk_size};
	std::size_t outside{0};
	double farthest{0.0};
	for (auto it{state.pending.begin()}; it != state.pending.end() && made < 4;)
	{
		auto const refilled{state.refill.contains(*it)};
		if (false == refilled && streamer.exists(*it))
		{
			it = state.pending.erase(it);
			continue;
		}
		if (auto const centre{heightmap::chunk_corner(*it) + glm::dvec2{heightmap::chunk_size * 0.5}}; std::abs(centre.x) >= reach || std::abs(centre.y) >= reach)
		{
			farthest = std::max(farthest, std::max(std::abs(centre.x), std::abs(centre.y)));
			++outside;
			it = state.pending.erase(it);
			continue;
		}
		// the model under it and a little around first: the height along the terrain beside is read from it
		if (auto const low{heightmap::chunk_corner(*it)}; false == IsReady(low - glm::dvec2{2.0}, low + glm::dvec2{heightmap::chunk_size + 2.0}))
		{
			++it;
			continue;
		}
		if (false == makePendingChunk(*it, refilled, changed))
		{
			++it;
			continue;
		}
		it = state.pending.erase(it);
		++made;
	}
	if (outside > 0)
	{
		state.error = format(STR_C("The terrain there is %.0f km from the point (0,0,0) of the scenery, it can be at most %.0f km: set the origin of the scenery nearer (orthophoto window, PUWG 1992)"), farthest / 1000.0, reach / 1000.0);
		WriteLog("Editor: NMT - " + state.error, logtype::generic);
	}
	return made;
}

// what's to be done once chunks were made, or all of them are there
void TerrainModelTool::chunksMade(std::vector<heightmap::chunk_key> const &changed)
{
	// the ground gathered again only where the chunks were made: the rest of it is as it was, gathering all of it again frame after
	// frame as the terrain grows around the cursor was felt
	for (auto const &key : changed)
	{
		auto const low{heightmap::chunk_corner(key)};
		terrain.forget_ground_in(low, low + glm::dvec2{heightmap::chunk_size});
	}
	state.status = format(STR_C("Chunks made from the terrain model: %zu, waiting for it: %zu"), state.made, state.pending.size());
	if (state.empty > 0)
		state.status += format(STR_P("; %zu chunk not made, the model has no data there", "; %zu chunks not made, the model has no data there", state.empty), state.empty);
	if (state.foreign > 0)
		state.status += format(STR_P("; %zu chunk not made ahead, the terrain beside isn't the real one", "; %zu chunks not made ahead, the terrain beside isn't the real one", state.foreign), state.foreign);
	if (state.pending.empty())
	{
		host.end_track_fit();
		// not after the chunks grown around the cursor: the streamer leads the formations there are into a chunk as it's made, and
		// shaping all of them again took the whole scenery through the terrain, 12 s of a frame each time the laying went on
		if (state.shape && state.reshape && false == state.grown)
		{
			ShapeTracks();
			state.status += format(STR_P("; the formation of %zu path shaped", "; the formation of %zu paths shaped", state.shaped), state.shaped);
		}
		// the photos laid onto the new ground
		host.refit_photos();
		services.first_step_done(editor_first_step::nmt);
	}
}

void TerrainModelTool::Update()
{
	// the squares of the model in the download area to the disk cache, as the area promises the model with the photos: the area is in
	// PUWG 1992 already, so it needs neither the model placed (its panel opened) nor the terrain of the scenery begun
	if (auto const &wanted{photos.area()}; wanted != prefetched)
	{
		prefetched = wanted;
		nmt.prefetch(wanted);
		// the terrain around the camera looked at again within the new area
		areaTerrain.listed = false;
		areaTerrain.empty.clear();
	}
	offerTerrain();
	followTracks();
	// the terrain of the download area, when nothing else is done with the model: it tells what holds it
	makeAreaTerrain();
	if (host.step_track_fit())
		return;
	if (state.fitting)
	{
		bool all{true};
		for (auto const &place : state.fit)
			all = IsReady(glm::dvec2{place.position.x, place.position.z} - glm::dvec2{1.0}, glm::dvec2{place.position.x, place.position.z} + glm::dvec2{1.0}) && all;
		if (all)
			finishFit();
		return;
	}
	growTerrain();
	if (state.pending.empty())
	{
		if (std::exchange(state.camera_check, false) && false == Global.EditorOrtho)
			host.camera_above_ground();
		return;
	}
	state.camera_check = true;
	// the terrain of the scenery opened, or begun, for the chunks grown under the track laid as well: they don't need terrain there before
	if (false == terrain.ensure_terrain())
	{
		state.pending.clear();
		state.refill.clear();
		state.status = STR("The heightmap terrain can't be opened");
		return;
	}
	// a few chunks a frame, those whose model is in. the terrain made ahead of the track laid isn't a step of the history:
	// Ctrl+Z takes back the track, not the ground under it
	auto const unrecorded{state.grown && streamer.recording()};
	if (unrecorded)
	{
		services.terrain_history_step();
		streamer.end_change();
	}
	std::vector<heightmap::chunk_key> changed;
	// the last ones may have got here as chunks the streamer has read in meanwhile, nothing made: all waited for is there all the same,
	// the formations of the tracks led into it
	if (auto const made{makePending(changed)}; made > 0 || state.pending.empty())
		chunksMade(changed);
	if (unrecorded)
		streamer.begin_change();
}

void TerrainModelTool::growTerrain()
{
	auto const now{ImGui::GetTime()};
	if (false == state.grow || now - state.grow_time < 0.5)
		return;
	state.grow_time = now;
	// around the cursor of the tool laying the tracks, the terrain under them once they're laid: from the first point placed, or as a
	// track is dragged from a free end; not around the camera, nor with the tool merely chosen
	auto const laying{host.laying_cursor()};
	if (false == laying.has_value())
		return;
	// the model placed where the origin of the orthophoto puts the scenery: it was only once the terrain panel had been open, and
	// nothing grew under the track laid before that
	Locate();
	if (false == nmt.placed())
		return;
	auto const &at{laying->at};
	// nothing asked for outside the download area
	if (false == host.in_download_area({at.x - 100.0, at.z - 100.0}, {at.x + 100.0, at.z + 100.0}))
		return;
	// the model under it meanwhile, for the height of the first point laid where there's no terrain yet, as over the base map
	nmt.request({at.x - 100.0, at.z - 100.0}, {at.x + 100.0, at.z + 100.0});
	// also in a scenery with no terrain yet, and far from the terrain there is: the chunks are made where the track goes. a scenery
	// with no name yet can't have its terrain: nothing asked for, or it would be asked again and dropped every half a second
	if (false == laying->begun || (false == streamer.active() && false == host.scenery_named()))
		return;
	glm::dvec2 const cursor{at.x, at.z};
	double constexpr grow_reach{400.0}; // m around the cursor
	auto const reach{static_cast<int>(std::ceil(grow_reach / heightmap::chunk_size))};
	auto const [column, row]{heightmap::chunk_at(at.x, at.z)};
	std::vector<std::pair<double, heightmap::chunk_key>> missing;
	for (int dz = -reach; dz <= reach; ++dz)
		for (int dx = -reach; dx <= reach; ++dx)
		{
			heightmap::chunk_key const key{column + dx, row + dz};
			auto const low{heightmap::chunk_corner(key)};
			glm::dvec2 const nearest{std::clamp(cursor.x, low.x, low.x + heightmap::chunk_size), std::clamp(cursor.y, low.y, low.y + heightmap::chunk_size)};
			auto const distance{glm::distance(nearest, cursor)};
			if (distance <= grow_reach && false == streamer.exists(key) && false == state.given_up.contains(key) && std::ranges::find(state.pending, key) == state.pending.end() &&
			    host.in_download_area(low, low + glm::dvec2{heightmap::chunk_size}))
				missing.emplace_back(distance, key);
		}
	if (missing.empty())
		return;
	std::ranges::sort(missing);
	if (state.pending.empty())
	{
		state.grown = true;
		state.made = 0;
		state.empty = 0;
		state.foreign = 0;
	}
	for (auto const &[distance, key] : missing)
		state.pending.push_back(key);
	host.show_photos();
	WriteLog(format("Editor: NMT - %zu chunks around the cursor to make", missing.size()), logtype::generic);
}

bool TerrainModelTool::IsBusy() const
{
	return state.fitting || host.track_fit().stage != TrackFitStage::idle || (false == state.pending.empty() && false == state.grown);
}

void TerrainModelTool::stopWork()
{
	if (false == IsBusy())
		return;
	nmt.cancel();
	state.fitting = false;
	state.fit.clear();
	state.pending.clear();
	state.refill.clear();
	auto const lines{host.stop_track_fit()};
	state.status = format(STR_P("Stopped: %zu chunk made stays", "Stopped: %zu chunks made stay", state.made), state.made);
	if (lines)
		state.status += STR("; so do the grade lines fitted, Ctrl+Z takes them back");
	WriteLog("Editor: NMT - " + state.status, logtype::generic);
}

void TerrainModelTool::RenderProgress(bool const Compact)
{
	auto const fit{host.track_fit()};
	float fraction{0.0f};
	std::string text;
	// of the tracks put onto the terrain the step too: the model, the grade lines, the chunks
	int step{0};
	if (fit.stage == TrackFitStage::fetching || state.fitting)
	{
		auto const waiting{nmt.waiting()};
		// the squares asked for come in one by one: how many of the most waited for are in; none waited for, only read from the disk
		state.fetch_most = std::max(state.fetch_most, waiting);
		fraction = state.fetch_most > 0 ? 1.0f - static_cast<float>(waiting) / static_cast<float>(state.fetch_most) : -1.0f * static_cast<float>(ImGui::GetTime());
		text = format(STR_P("Terrain model: %zu square left", "Terrain model: %zu squares left", waiting), waiting);
		step = 1;
	}
	else if (fit.stage == TrackFitStage::grading && fit.tracks > 0)
	{
		fraction = 1.0f - static_cast<float>(fit.left) / static_cast<float>(std::max<std::size_t>(fit.tracks, fit.left));
		text = format(STR_P("Grade lines: %zu fitted, %zu track left", "Grade lines: %zu fitted, %zu tracks left", fit.left), fit.lines, fit.left);
		step = 2;
	}
	else if (false == state.pending.empty())
	{
		auto const total{state.made + state.empty + state.pending.size()};
		fraction = static_cast<float>(state.made + state.empty) / static_cast<float>(std::max<std::size_t>(1, total));
		text = format(STR_C("Chunks: %zu of %zu"), state.made + state.empty, total);
		step = 3;
	}
	else
		return;
	if (fit.run)
		text = format("%d/3  ", step) + text;
	auto const stoppable{IsBusy()};
	auto const stop{STR_C("Stop")};
	auto const button{ImGui::CalcTextSize(stop).x + ImGui::GetStyle().FramePadding.x * 2.0f};
	auto width{stoppable ? -(button + ImGui::GetStyle().ItemSpacing.x) : -FLT_MIN};
	if (Compact)
		width = std::round(ImGui::GetFontSize() * 16.0f);
	ImGui::ProgressBar(fraction, ImVec2(width, Compact ? 0.0f : tall_button_height()), text.c_str());
	if (false == stoppable)
		return;
	ImGui::SameLine();
	if (ImGui::Button(stop, ImVec2(0.0f, Compact ? 0.0f : tall_button_height())))
		stopWork();
	item_tooltip("Stops loading: the terrain made so far stays");
}

void TerrainModelTool::PullTerrain(std::vector<TTrack *> const &Tracks)
{
	std::vector<TTrack *> rails;
	for (auto *track : Tracks)
		if (track != nullptr && false == track->m_editorremoved && rail(*track))
			rails.push_back(track);
	if (rails.empty())
	{
		state.status = STR("No tracks to draw the terrain to");
		return;
	}
	if (false == terrain.ensure_terrain())
	{
		state.status = STR("The heightmap terrain can't be opened");
		return;
	}
	services.terrain_history_step();
	auto const laid{ShapeTracks(&rails)};
	services.terrain_history_step();
	state.status = format(STR_P("The terrain drawn to %zu track: %zu formations led into it, Ctrl+Z takes it back", "The terrain drawn to %zu tracks: %zu formations led into it, Ctrl+Z takes it back", rails.size()), rails.size(), laid);
	WriteLog("Editor: NMT - " + state.status, logtype::generic);
}

void TerrainModelTool::RestoreTerrain(std::span<TTrack *const> const Tracks)
{
	if (false == streamer.active())
		return;
	std::vector<std::string> gone;
	for (auto const *track : Tracks)
	{
		if (track == nullptr)
			continue;
		auto const own{formationKept(*track)};
		for (auto const &modifier : streamer.modifiers())
			if (formation_names::of(modifier.name, own) && std::ranges::find(gone, modifier.name) == gone.end())
				gone.push_back(modifier.name);
	}
	services.terrain_history_step();
	streamer.remove_modifiers(gone);
	if (false == gone.empty())
		services.forget_ground();
	services.terrain_history_step();
	state.status = format(STR_P("%zu formation taken out of the terrain, Ctrl+Z takes it back", "%zu formations taken out of the terrain, Ctrl+Z takes it back", gone.size()), gone.size());
	WriteLog("Editor: NMT - " + state.status, logtype::generic);
}

// what draw_overlay() draws with
struct TerrainModelTool::PendingSketch
{
	TerrainModelTool const &tool;
	double const fallback;
	screen_projection const projection{};
	ImDrawList *drawlist{ImGui::GetBackgroundDrawList()};
	double const time{ImGui::GetTime()};
	float const pulse{static_cast<float>(0.5 + 0.5 * std::sin(time * 4.0))};
	std::string const dots{std::string(static_cast<std::size_t>(time * 3.0) % 4, '.')};

	bool height(double const X, double const Z, double &Height) const;
	static glm::dvec2 edge_point(glm::dvec2 const &Low, glm::dvec2 const &High, int const side, double const along);
	void square(glm::dvec2 const &Low, glm::dvec2 const &High, int const Red, int const Green, int const Blue, std::string const &Label) const;
};

namespace
{

// the height of the nearest track
double nearest_track_level(glm::dvec2 const &camera)
{
	double fallback{0.0};
	auto nearest{std::numeric_limits<double>::max()};
	for (auto const *track : simulation::Paths.sequence())
		if (track != nullptr && false == track->m_paths.empty())
			if (auto const &point{track->m_paths.front().points[segment_data::point::start]}; glm::distance(geometry::plan_of(point), camera) < nearest)
			{
				nearest = glm::distance(geometry::plan_of(point), camera);
				fallback = point.y;
			}
	return fallback;
}

} // namespace

// level with the nearest chunk there is, or the nearest track
double TerrainModelTool::pendingLevel(glm::dvec2 const &camera) const
{
	double fallback{0.0};
	auto nearest{std::numeric_limits<double>::max()};
	std::vector<editor_terrain *> chunks;
	streamer.collect(chunks);
	for (auto const *chunk : chunks)
		if (auto const middle{chunk->centre()}; glm::distance(glm::dvec2{middle.x, middle.z}, camera) < nearest)
		{
			nearest = glm::distance(glm::dvec2{middle.x, middle.z}, camera);
			fallback = middle.y;
		}
	if (chunks.empty())
		fallback = nearest_track_level(camera);
	return fallback;
}

bool TerrainModelTool::PendingSketch::height(double const X, double const Z, double &Height) const
{
	if (tool.streamer.height_at(X, Z, Height) || tool.Ground(X, Z, Height))
		return true;
	Height = fallback;
	return true;
}

// a point of a side of the square, so far along it
glm::dvec2 TerrainModelTool::PendingSketch::edge_point(glm::dvec2 const &Low, glm::dvec2 const &High, int const side, double const along)
{
	auto const size{High - Low};
	switch (side)
	{
	case 0: return Low + glm::dvec2{size.x * along, 0.0};
	case 1: return Low + glm::dvec2{size.x, size.y * along};
	case 2: return High - glm::dvec2{size.x * along, 0.0};
	default: return High - glm::dvec2{size.x, size.y * along};
	}
}

void TerrainModelTool::PendingSketch::square(glm::dvec2 const &Low, glm::dvec2 const &High, int const Red, int const Green, int const Blue, std::string const &Label) const
{
	int constexpr steps{8}; // points along each edge, the outline following the ground
	std::vector<ImVec2> outline;
	for (int side = 0; side < 4; ++side)
		for (int i = 0; i < steps; ++i)
		{
			auto const along{static_cast<double>(i) / steps};
			auto const point{edge_point(Low, High, side, along)};
			double y;
			ImVec2 screen;
			if (false == height(point.x, point.y, y) || false == projection.project({point.x, y + 0.5, point.y}, screen))
				return;
			outline.push_back(screen);
		}
	auto const edge{IM_COL32(Red, Green, Blue, static_cast<int>(140.0f + 100.0f * pulse))};
	drawlist->AddConvexPolyFilled(outline.data(), static_cast<int>(outline.size()), IM_COL32(Red, Green, Blue, static_cast<int>(10.0f + 15.0f * pulse)));
	drawlist->AddPolyline(outline.data(), static_cast<int>(outline.size()), edge, ImDrawFlags_Closed, 2.0f);
	// named where the name fits in
	auto const middle{(Low + High) * 0.5};
	auto const text{Label + dots};
	auto const extent{ImGui::CalcTextSize(text.c_str())};
	auto const [left, right]{std::ranges::minmax_element(outline, [](ImVec2 const &A, ImVec2 const &B) { return A.x < B.x; })};
	double y;
	ImVec2 label;
	if (right->x - left->x > extent.x * 1.1f && height(middle.x, middle.y, y) && projection.project({middle.x, y + 0.5, middle.y}, label))
		drawlist->AddText({label.x - extent.x * 0.5f, label.y - extent.y * 0.5f}, edge, text.c_str());
}

namespace
{

// the nearest first, as many as can be drawn without the frame feeling it
std::vector<std::pair<glm::dvec2, glm::dvec2>> nearest_areas(std::vector<std::pair<glm::dvec2, glm::dvec2>> Areas, glm::dvec2 const &camera, std::size_t const Most)
{
	auto const away = [&camera](std::pair<glm::dvec2, glm::dvec2> const &Area) { return glm::distance((Area.first + Area.second) * 0.5, camera); };
	if (Areas.size() > Most)
	{
		std::ranges::nth_element(Areas, Areas.begin() + Most, [&](auto const &A, auto const &B) { return away(A) < away(B); });
		Areas.resize(Most);
	}
	return Areas;
}

} // namespace

void TerrainModelTool::draw_overlay() const
{
	auto const imagery{photos.waiting()};
	if (state.pending.empty() && imagery.empty())
		return;
	// where the ground will be: by the terrain there or beside it, else the model with the offset of the scenery, else level
	// with the nearest chunk there is, or the nearest track
	glm::dvec2 const camera{services.camera_position().x, services.camera_position().z};
	PendingSketch const sketch{*this, pendingLevel(camera)};
	for (auto const &[low, high] : nearest_areas(imagery, camera, 64))
		sketch.square(low, high, 255, 190, 70, STR("Orthophoto loading"));
	std::vector<std::pair<glm::dvec2, glm::dvec2>> chunks;
	for (auto const &key : state.pending)
		chunks.emplace_back(heightmap::chunk_corner(key), heightmap::chunk_corner(key) + glm::dvec2{heightmap::chunk_size});
	for (auto const &[low, high] : nearest_areas(chunks, camera, 64))
		sketch.square(low, high, 90, 170, 255, STR("Terrain model loading"));
}

void TerrainModelTool::RenderBanner()
{
	if (false == IsBusy() || state.shown >= ImGui::GetFrameCount() - 1)
		return;
	auto const low{editor_ui::view_min()};
	auto const high{editor_ui::view_max()};
	ImGui::SetNextWindowPos(ImVec2((low.x + high.x) * 0.5f, low.y + std::round(ImGui::GetFontSize() * 3.6f)), ImGuiCond_Always, ImVec2(0.5f, 0.0f));
	ImGui::SetNextWindowViewport(ImGui::GetMainViewport()->ID);
	ImGui::SetNextWindowBgAlpha(0.88f);
	if (ImGui::Begin("##nmtbanner", nullptr,
	                 ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoNav | ImGuiWindowFlags_NoDocking))
	{
		ImGui::AlignTextToFramePadding();
		ImGui::TextUnformatted(STR_C("Loading the real terrain"));
		ImGui::SameLine();
		RenderProgress(true);
		bool again{false};
		if (auto const error{nmt.error(&again)}; false == error.empty())
		{
			ImGui::TextColored(ImVec4(1.0f, 0.5f, 0.3f, 1.0f), "%s", STR(error).c_str());
			if (again)
			{
				ImGui::SameLine();
				if (ImGui::SmallButton(STR_C("Try again")))
					nmt.retry();
				item_tooltip("The squares of the model the service didn't give are asked for again; it happens by itself every 15 s too");
			}
		}
	}
	ImGui::End();
}

namespace
{

// m of the track, a piece of it at each of the places along it, which lie under the ground found there or this little over it
void add_buried(std::vector<glm::dvec3> const &Along, std::vector<double> const &Ground, std::vector<char> const &Found, double const Clearance, double const Piece, double &Hidden)
{
	for (std::size_t i = 0; i < Along.size(); ++i)
		if (Found[i] != 0 && Along[i].y < Ground[i] + Clearance)
			Hidden += Piece;
}

} // namespace

void TerrainModelTool::CheckBuried(std::vector<TTrack const *> const &Laid)
{
	state.buried.clear();
	state.buried_length = 0.0;
	if (false == EditorSettings.terrain_buried_ask() || false == streamer.active())
		return;
	// the top of the rails this near the ground leaves the sleepers and the ballast under it
	double constexpr clearance{0.1};
	double constexpr step{5.0};
	double constexpr noticed{1.0};
	std::vector<std::string> laid;
	std::unordered_set<TTrack const *> seen;
	double hidden{0.0};
	for (auto const *track : Laid)
	{
		if (track == nullptr || track->m_editorremoved || false == rail(*track) || false == seen.insert(track).second)
			continue;
		laid.push_back(track->name());
		auto const &path{track->m_paths.front()};
		geometry::bezier const curve{path};
		auto const length{geometry::chord_length(path)};
		auto const count{std::max(1, static_cast<int>(std::ceil(length / step)))};
		std::vector<glm::dvec3> along;
		std::vector<glm::dvec3> probes;
		for (int i = 0; i < count; ++i)
		{
			along.push_back(curve.point((i + 0.5) / count));
			probes.emplace_back(along.back().x, 5000.0, along.back().z);
		}
		std::vector<char> found;
		auto const ground{services.ground_heights(probes, true, &found)};
		add_buried(along, ground, found, clearance, length / count, hidden);
	}
	if (hidden < noticed)
		return;
	state.buried = std::move(laid);
	state.buried_length = hidden;
}

void TerrainModelTool::RenderBuried()
{
	if (state.buried.empty())
		return;
	// gone on to other work the message would only be in the way: the same is done by Terrain in the inspector
	if (false == host.laying_shown())
	{
		state.buried.clear();
		return;
	}
	// taken back with Ctrl+Z there's nothing to tell of
	std::vector<TTrack *> tracks;
	for (auto const &name : state.buried)
		if (auto *track{simulation::Paths.find(name)}; track != nullptr && false == track->m_editorremoved)
			tracks.push_back(track);
	if (tracks.empty())
	{
		state.buried.clear();
		return;
	}
	auto const low{editor_ui::view_min()};
	auto const high{editor_ui::view_max()};
	ImGui::SetNextWindowPos(ImVec2((low.x + high.x) * 0.5f, low.y + std::round(ImGui::GetFontSize() * (IsBusy() ? 7.0f : 3.6f))), ImGuiCond_Always, ImVec2(0.5f, 0.0f));
	ImGui::SetNextWindowViewport(ImGui::GetMainViewport()->ID);
	ImGui::SetNextWindowBgAlpha(0.94f);
	if (ImGui::Begin("##nmtburied", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoNav | ImGuiWindowFlags_NoDocking))
	{
		ImGui::Text(STR_C("%.0f m of the new track is hidden in the ground, you can't see it there"), state.buried_length);
		ImGui::TextDisabled("%s", STR_C("Only the ground along the track changes; Ctrl+Z takes it back"));
		ImGui::BeginDisabled(IsBusy());
		if (main_button(STR_C("Fit the ground to the track"), ImVec2(0.0f, tall_button_height())))
		{
			PullTerrain(tracks);
			services.ui()->set_status(state.status, false);
			state.buried.clear();
		}
		ImGui::EndDisabled();
		item_tooltip("The formation and the slopes of the new tracks led into the terrain, down or up to them; elsewhere the terrain stays as it is");
		ImGui::SameLine();
		if (ImGui::Button(STR_C("Leave it"), ImVec2(0.0f, tall_button_height())))
			state.buried.clear();
		item_tooltip("The tracks stay hidden in the ground and the message closes");
		ImGui::SameLine();
		ImGui::AlignTextToFramePadding();
		if (bool ask{EditorSettings.terrain_buried_ask()}; ImGui::Checkbox(STR_C("Tell me each time"), &ask))
		{
			EditorSettings.terrain_buried_ask(ask);
			EditorSettings.save();
		}
		item_tooltip("Off: a track laid hidden in the ground isn't told of any more; kept in the editor settings");
	}
	ImGui::End();
}

bool TerrainModelTool::renderPlacePicker(bool const Moving, bool const Button)
{
	auto &map{placeMap};
	auto const width{ImGui::GetContentRegionAvail().x};
	auto const height{std::round(std::min(width * 0.65f, ImGui::GetFontSize() * 16.0f))};
	ImGui::TextWrapped("%s", STR_C("Click the middle of the scenery on the map"));
	item_tooltip("The point 0,0,0 of the scenery. The wheel zooms the map, a drag moves it");
	ImGui::BeginChild("##nmtmap", ImVec2(width, height), false, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
	if (map.render({width, height}))
	{
		auto const degrees{editor_geo::to_degrees(map.point())};
		*std::format_to_n(state.place, sizeof(state.place) - 1, "{:.6f}, {:.6f}", degrees.x, degrees.y).out = '\0';
		state.chosen = true;
	}
	ImGui::EndChild();
	ImGui::SetNextItemWidth(-FLT_MIN);
	glm::dvec2 typed;
	auto const understood{editor_geo::parse_place(state.place, typed)};
	if (ImGui::InputTextWithHint("##nmtplace", STR_C("or type it: 52.2297, 21.0122"), state.place, sizeof(state.place)) && editor_geo::parse_place(state.place, typed))
	{
		map.pick(typed);
		map.show(typed, 8.0);
		state.chosen = true;
	}
	item_tooltip("Degrees as the online maps copy them (latitude, longitude), or the X and Y of PUWG 1992, the coordinates of the Polish maps of geoportal.gov.pl");
	if (state.place[0] != '\0' && false == understood)
		ImGui::TextColored(ImVec4(1.0f, 0.5f, 0.3f, 1.0f), "%s", STR_C("Not a place in Poland: two numbers, degrees or the X and Y of PUWG 1992"));
	else if (map.picked())
		ImGui::TextDisabled(STR_C("X %.0f, Y %.0f in PUWG 1992"), map.point().y, map.point().x);
	if (Moving && streamer.resident() > 0)
	{
		ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.95f, 0.75f, 0.3f, 1.0f));
		ImGui::TextWrapped("%s", STR_C("The terrain made already stays as it is"));
		ImGui::PopStyleColor();
	}
	if (false == Button)
		return false;
	auto const cancel{STR_C("Cancel")};
	auto const cancel_width{ImGui::CalcTextSize(cancel).x + ImGui::GetStyle().FramePadding.x * 2.0f};
	bool placed{false};
	ImGui::BeginDisabled(false == map.picked());
	if (main_button(STR_C("The scenery is here"), ImVec2(Moving ? -(cancel_width + ImGui::GetStyle().ItemSpacing.x) : -FLT_MIN, tall_button_height())))
	{
		PlaceScenery(map.point());
		placed = true;
	}
	ImGui::EndDisabled();
	item_tooltip("The place clicked on the map becomes the middle of the scenery, its point 0,0,0: the orthophoto and the terrain model are laid out from it");
	if (Moving)
	{
		ImGui::SameLine();
		if (ImGui::Button(cancel, ImVec2(0.0f, tall_button_height())))
			state.moving = false;
		item_tooltip("The scenery keeps the place it had");
	}
	// the other way round: the place clicked is where the camera stands now, the middle of the scenery follows from it. It puts
	// the scenery back where it belongs after "The scenery is here" moved it: fly the camera to a place known on the map (a
	// station, a crossing), click that place on the map, and assign. Not the place "Change..." shows at first: that's the middle
	// already set, and taking it for the camera's place would move the scenery by where the camera stands
	ImGui::BeginDisabled(false == map.picked() || false == state.chosen);
	if (ImGui::Button(STR_C("Assign from the camera"), ImVec2(-FLT_MIN, 0.0f)))
	{
		auto const point{map.point()};
		// E = E0 - x, N = N0 + z of the camera
		PlaceScenery({point.x + services.camera_position().x, point.y - services.camera_position().z});
		placed = true;
	}
	ImGui::EndDisabled();
	// shown while the button is still disabled too: that's when the how-to is needed, before a place is clicked on the map
	if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
		ImGui::SetTooltip("%s", STR_C("The place clicked on the map is where the camera stands now: the middle of the scenery is set from it, so the orthophoto, the terrain model "
		                              "and the map lie under the scenery again. Fly the camera to a place you know on the map (a station, a crossing), click that place and assign"));
	if (auto const middle{host.file_georeference()})
	{
		if (ImGui::Button(STR_C("The middle the scenery file gives"), ImVec2(-FLT_MIN, 0.0f)))
		{
			PlaceScenery({middle->origin.y, middle->origin.x});
			placed = true;
		}
		if (ImGui::IsItemHovered())
			ImGui::SetTooltip("%s", middle->line.c_str());
	}
	return placed;
}

// where the scenery lies, with the button to change it
void TerrainModelTool::renderPlaced(bool const busy)
{
	auto const &config{photos.settings()};
	auto const degrees{editor_geo::to_degrees({config.east, config.north})};
	ImGui::AlignTextToFramePadding();
	ImGui::Text(STR_C("%.5f N, %.5f E"), degrees.x, degrees.y);
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip(STR_C("X %.0f, Y %.0f in PUWG 1992, the coordinates of the Polish maps; the place is shared with the orthophoto"), config.north, config.east);
	ImGui::SameLine();
	ImGui::BeginDisabled(busy);
	if (ImGui::SmallButton(STR_C("Change...")))
	{
		glm::dvec2 const point{config.east, config.north};
		placeMap.pick(point);
		placeMap.show(point, 8.0);
		*std::format_to_n(state.place, sizeof(state.place) - 1, "{:.6f}, {:.6f}", degrees.x, degrees.y).out = '\0';
		state.chosen = false;
		state.moving = true;
	}
	ImGui::EndDisabled();
	item_tooltip("Shows the map to click another middle of the scenery on");
}

// a scenery with no tracks: the model loaded around the camera
void TerrainModelTool::renderLoad(bool const busy)
{
	// no tracks yet: the model as it is around the camera, a square of it
	step_heading(2, STR_C("Load"));
	if (busy)
		RenderProgress(false);
	else
	{
		if (main_button(STR_C("Load around the camera"), ImVec2(-FLT_MIN, tall_button_height())))
		{
			if (streamer.resident() == 0)
				state.offset = 0.0;
			Make(KeysAround());
		}
		item_tooltip("Loads the terrain model as it is around the camera, a square of the size of Area below; a chunk there is already stays as it is");
		if (begin_fields("##nmtload", 0.5f))
		{
			field_row("Area");
			segmented("nmtarea", terrain.chunk_settings().around, {{2, "0.5 km", "A square of 500 m around the camera"}, {4, "1 km", "A square of 1 km around the camera"}, {8, "2 km", "A square of 2 km around the camera"}});
			ImGui::EndTable();
		}
	}
	ImGui::PushTextWrapPos(0.0f);
	ImGui::TextDisabled("%s", STR_C("A chunk there is already is never made anew"));
	ImGui::PopTextWrapPos();
}

// the older model, downloaded by hand: for the sceneries of what's gone since the newer one was scanned
void TerrainModelTool::renderSheets()
{
	bool changed{ImGui::Checkbox(STR_C("Terrain from the sheets in a folder"), &state.sheets)};
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", STR_C("The terrain model is taken from the sheets downloaded by hand from geoportal.gov.pl (ESRI ASCII grid, .asc), as the older ones of before the land was dug over;\n"
		                              "where they don't reach it's fetched from the service as usual. PUWG 1992 and PUWG 2000 are both read, told apart by themselves.\n"
		                              "Where sheets overlap, the one first by the name of the file is taken. Kept for this scenery.\n"
		                              "The terrain already made doesn't change until it's made anew"));
	if (state.sheets)
	{
		ImGui::SetNextItemWidth(-1.0f);
		ImGui::InputTextWithHint("##nmtsheets", STR_C("Folder with the sheets, e.g. G:\\NMT\\2011"), state.sheetfolder, sizeof(state.sheetfolder));
		changed |= ImGui::IsItemDeactivatedAfterEdit();
		ImGui::SetNextItemWidth(120.0f);
		ImGui::InputFloat(STR_C("Height correction (m)"), &state.correction, 0.0f, 0.0f, "%.2f");
		changed |= ImGui::IsItemDeactivatedAfterEdit();
		if (ImGui::IsItemHovered())
			ImGui::SetTooltip("%s", STR_C("Added to the heights of the sheets, as between Kronsztadt 86 of the older ones and EVRF2007 of the service (some 0.1-0.2 m).\n"
			                              "Only the edges where the sheets meet the terrain from the service show it: the terrain is fitted to the tracks anyway"));
		if (auto const status{nmt.local_status()}; false == status.empty())
			ImGui::TextDisabled("%s", status.c_str());
	}
	if (changed)
	{
		EditorSettings.sheets(state.sheetscenery, {state.sheets, state.sheetfolder, static_cast<double>(state.correction)});
		EditorSettings.save();
		Locate();
	}
}

// how the model is loaded with tracks in the scenery
void TerrainModelTool::renderBand(bool const tracks, bool const busy)
{
	// with tracks the model as it is is a card of step 2, the band of it and the square around the camera are here
	if (tracks && begin_fields("##nmtoffset", 0.5f))
	{
		field_row("Band along the tracks (m)");
		ImGui::InputDouble("##nmtbandwidth", &state.band, 50.0, 250.0, "%.0f");
		item_tooltip("How far from the tracks, on both sides, the terrain model is loaded");
		field_row("Height offset of the model (m)");
		ImGui::InputDouble("##nmtheightoffset", &state.offset, 0.1, 1.0, "%.2f");
		item_tooltip("Added to the heights of the model, for a scenery built at heights of its own; the tracks put onto the terrain find it by themselves");
		ImGui::TableNextRow();
		ImGui::TableSetColumnIndex(1);
		ImGui::BeginDisabled(busy);
		if (ImGui::Button(STR_C("Fit to the tracks"), ImVec2(-FLT_MIN, 0.0f)))
			Fit();
		ImGui::EndDisabled();
		item_tooltip("Compares the formation of the tracks with the terrain model and moves the model up or down to meet them, as a scenery built at height 0 needs");
		ImGui::EndTable();
	}
	if (tracks)
	{
		ImGui::BeginDisabled(busy);
		if (ImGui::Button(STR_C("Load around the camera"), ImVec2(-FLT_MIN, 0.0f)))
			Make(KeysAround());
		item_tooltip("Loads the terrain model as it is around the camera, with the height offset above; the tracks stay where they are");
		ImGui::EndDisabled();
	}
}

// the terrain under the tracks and their formation
void TerrainModelTool::renderFormation(bool const tracks, bool const busy)
{
	if (tracks && streamer.resident() > 0)
	{
		ImGui::BeginDisabled(busy);
		if (ImGui::Button(STR_C("Make the terrain under the tracks anew around the camera"), ImVec2(-FLT_MIN, 0.0f)))
		{
			StartUnder();
			state.local = state.under;
		}
		ImGui::EndDisabled();
		if (ImGui::IsItemHovered())
			ImGui::SetTooltip("%s", format(STR_C("Only the chunks around the camera (%d along a side, as set on the Chunks page) are made anew from the model and drawn to the tracks, their painting too; the rest of the terrain stays as it is.\n"
			                                     "Places where a track lies more than 10 m over or under the model, as a track left at height zero, don't pull the terrain"), terrain.chunk_settings().around).c_str());
	}
	if (tracks && begin_fields("##nmtshallow", 0.5f))
	{
		field_row("Formation shallower by (m)");
		if (double shallower{EditorSettings.nmt_shallower()}; ImGui::InputDouble("##nmtshallower", &shallower, 0.05, 0.1, "%.2f"))
		{
			EditorSettings.nmt_shallower(std::clamp(shallower, 0.0, 2.0));
			EditorSettings.save();
		}
		item_tooltip("The terrain under the tracks is dug this much less deep than the foot of their ballast: where the texture of the ballast doesn't reach down to its foot, the terrain covers the part of it left bare");
		ImGui::EndTable();
	}
	if (tracks)
	{
		ImGui::BeginDisabled(busy || streamer.resident() == 0);
		if (ImGui::Button(STR_C("Shape the formation anew"), ImVec2(-FLT_MIN, 0.0f)))
		{
			// the modifiers aren't baked into the chunks: made anew they replace the old ones over the heights of the chunks
			streamer.drop_modifiers("nmt ");
			auto const shaped{ShapeTracks()};
			state.status = format(STR_P("The formation of %zu path shaped", "The formation of %zu paths shaped", shaped), shaped);
		}
		ImGui::EndDisabled();
		item_tooltip("The formation and the slopes of all the tracks made anew with the settings above, over the terrain there is; the chunks aren't made anew");
	}
}

void TerrainModelTool::renderSettings(bool const tracks, bool const busy)
{
	auto const settings{ImGui::TreeNode(STR_C("Settings"))};
	item_tooltip("The terrain model made while laying; with tracks in the scenery also the band along them and the height offset of the model");
	if (settings)
	{
		if (toggle_chips("nmtgrow", {{STR_C("Terrain of the model right away while laying"), &state.grow,
		                              "Where the terrain of the scenery ends, the terrain model is made under the tracks as they're laid, around the cursor from the first point placed; "
		                              "the chunks there are stay as they are. Off, it's made only when asked for"}}) >= 0)
		{
			EditorSettings.terrain_while_laying(state.grow);
			EditorSettings.save();
		}
		renderSheets();
		renderBand(tracks, busy);
		renderFormation(tracks, busy);
		ImGui::TreePop();
	}
}

void TerrainModelTool::renderMessages(bool const busy)
{
	// while the work goes on the bar above tells how far it got
	if (false == state.status.empty() && false == busy)
	{
		ImGui::PushTextWrapPos(0.0f);
		ImGui::TextDisabled("%s", state.status.c_str());
		ImGui::PopTextWrapPos();
	}
	if (false == state.error.empty())
	{
		ImGui::PushTextWrapPos(0.0f);
		ImGui::TextColored(ImVec4(1.0f, 0.5f, 0.3f, 1.0f), "%s", state.error.c_str());
		ImGui::PopTextWrapPos();
	}
	bool again{false};
	if (auto const error{nmt.error(&again)}; false == error.empty())
	{
		ImGui::PushTextWrapPos(0.0f);
		ImGui::TextColored(ImVec4(1.0f, 0.5f, 0.3f, 1.0f), "%s", STR(error).c_str());
		ImGui::PopTextWrapPos();
		if (again && ImGui::Button(STR_C("Try again")))
			nmt.retry();
		if (again)
			item_tooltip("The squares of the model the service didn't give are asked for again; it happens by itself every 15 s too");
	}
}

void TerrainModelTool::render_options()
{
	state.shown = ImGui::GetFrameCount();
	Locate();
	auto const busy{IsBusy()};
	step_heading(1, STR_C("Location"));
	if (false == nmt.placed() || state.moving)
	{
		if (renderPlacePicker(state.moving, true))
			state.moving = false;
		if (false == nmt.placed())
			return;
	}
	else
	{
		renderPlaced(busy);
	}

	auto const tracks{std::ranges::any_of(simulation::Paths.sequence(), [](TTrack const *Track) { return Track != nullptr && rail(*Track); })};
	// the progress shown at the step whose button began it
	auto const tracks_busy{host.track_fit().stage != TrackFitStage::idle || (state.fitting && state.under)};
	if (tracks)
	{
		step_heading(2, STR_C("Tracks and terrain"));
		if (tracks_busy)
			RenderProgress(false);
		else
			host.render_tracks_onto_terrain();
		ImGui::Spacing();
		if (busy && false == tracks_busy)
			RenderProgress(false);
	}
	else
	{
		renderLoad(busy);
	}
	renderSettings(tracks, busy);
	state.band = std::clamp(state.band, 50.0, 3000.0);
	ImGui::Spacing();
	renderMessages(busy);
	ImGui::TextDisabled("%s", STR_C("Terrain model: GUGiK, geoportal.gov.pl"));
	// outside Poland: the sources of editor/foreign_sources.txt the model came from
	if (auto const credits{editor_foreign::credits(editor_foreign::kind::terrain)}; false == credits.empty())
		ImGui::TextDisabled("%s %s", STR_C("Outside Poland:"), credits.c_str());
}

void TerrainModelTool::PlaceScenery(glm::dvec2 const &Point)
{
	host.place_photos(Point);
	Locate();
	// the heights fitted to the tracks at the place before mean nothing here
	state.offset = 0.0;
	state.fitted = false;
	state.under = false;
	state.anchors.clear();
	state.anchor_cells.clear();
}

void TerrainModelTool::offerTerrain()
{
	if (auto const laying{host.laying_cursor()}; state.offered || false == laying.has_value() || false == laying->tool || false == EditorSettings.terrain_offer())
		return;
	state.offered = true;
	if (streamer.resident() > 0 || std::ranges::any_of(simulation::Paths.sequence(), [](TTrack const *Track) { return Track != nullptr && rail(*Track); }))
		return;
	Locate();
	state.prompt = true;
}

void TerrainModelTool::AcceptOffer()
{
	if (false == nmt.placed() && placeMap.picked())
		PlaceScenery(placeMap.point());
	// no tracks to fit to: the heights of the model as they are
	state.offset = 0.0;
	Make(KeysAround());
	state.prompt = false;
}

void TerrainModelTool::RenderPrompt()
{
	if (false == state.prompt)
		return;
	char const *const title{STR_C("Terrain for the new scenery###nmtoffer")};
	if (false == ImGui::IsPopupOpen(title))
		ImGui::OpenPopup(title);
	ImGui::SetNextWindowSize(ImVec2(520.0f * Global.ui_scale, 0.0f));
	if (false == ImGui::BeginPopupModal(title, nullptr, ImGuiWindowFlags_NoResize))
		return;
	ImGui::TextWrapped("%s", STR_C("The scenery has no terrain yet. Load the terrain model and the aerial photos around here? The tracks laid then go along the real ground."));
	bool const placed{nmt.placed()};
	if (false == placed)
		renderPlacePicker(false, false);
	auto const known{placed || placeMap.picked()};
	ImGui::Spacing();
	auto const gap{std::round(ImGui::GetFontSize() * 0.6f)};
	auto const width{std::floor((ImGui::GetContentRegionAvail().x - gap) * 0.5f)};
	if (ground_card("##terrain", STR_C("Load the terrain"), STR_C("The terrain model and the aerial photos of geoportal.gov.pl around here; the tracks go along the real ground"), true, known, width))
	{
		AcceptOffer();
		ImGui::CloseCurrentPopup();
	}
	if (false == known)
		item_tooltip("Pick where the scenery lies first");
	ImGui::SameLine(0.0f, gap);
	if (ground_card("##flat", STR_C("Without terrain"), STR_C("The tracks lie on the flat plane at the height 0; the terrain can be loaded later in Terrain (F5)"), false, true, width))
	{
		state.prompt = false;
		ImGui::CloseCurrentPopup();
	}
	ImGui::Spacing();
	if (bool ask{EditorSettings.terrain_offer()}; ImGui::Checkbox(STR_C("Ask with every new scenery"), &ask))
	{
		EditorSettings.terrain_offer(ask);
		EditorSettings.save();
	}
	ImGui::EndPopup();
}
