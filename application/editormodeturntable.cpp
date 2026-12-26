/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/editormode.h"
#include "application/editorgestures.h"
#include "application/editormodeshared.h"
#include "application/editorprojection.h"
#include "application/editoruilayer.h"
#include "editor/editorFormat.hpp"
#include "editor/editorGeometry.hpp"
#include "editor/editorIncludeInfo.hpp"
#include "model/AnimModel.h"
#include "scene/scene.h"
#include "scene/layerstore.h"
#include "scene/scenelayers.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/parser.h"
#include "utilities/translation.h"
#include "utilities/utilities.h"
#include "world/Track.h"

#include "imgui/imgui.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <optional>
#include <regex>
#include <sstream>
#include <string_view>
#include <array>
#include <format>

namespace
{

// the content of a file of the scenery, of either format; none if it isn't there
std::optional<std::string> file_content(std::string const &Path)
{
	if (std::ifstream input{Path, std::ios_base::binary}; input.is_open())
		return std::string{std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
	std::string text;
	if (cParser::ReadStored(Path, text))
		return text;
	return std::nullopt;
}

} // namespace

bool made_file_there(std::string const &File)
{
	return file_content(Global.asCurrentSceneryPath + File).has_value();
}

void write_made_file(std::string const &File, std::string const &Content)
{
	auto const path{Global.asCurrentSceneryPath + File};
	if (file_content(path) == Content)
		return;
	if (auto *store{scene::Layers.Store()}; store != nullptr && false == store->Beside(File).empty())
	{
		if (auto const failure{store->WriteBeside(File, Content)}; false == failure.empty())
			ErrorLog("Editor: " + File + " can't be written: " + failure);
		return;
	}
	std::ofstream output{path, std::ios_base::binary | std::ios_base::trunc};
	output << Content;
}

std::string first_line_of(std::string const &Path)
{
	auto const content{file_content(Path).value_or(std::string{})};
	auto first{content.substr(0, content.find('\n'))};
	if (first.ends_with('\r'))
		first.pop_back();
	return first;
}

namespace
{

using geometry::arc_pieces;
using geometry::plan_distance;
using geometry::plan_of;
using geometry::signed_angle;

double constexpr kRimTolerance{0.05};
double constexpr kMinimumRadius{80.0};

glm::dvec2 heading_vector(double const Heading)
{
	return {std::sin(glm::radians(Heading)), std::cos(glm::radians(Heading))};
}

double heading_of(glm::dvec2 const &Direction)
{
	return glm::degrees(std::atan2(Direction.x, Direction.y));
}

double circular(double Angle)
{
	Angle = std::fmod(Angle, 360.0);
	if (Angle <= -180.0)
		Angle += 360.0;
	if (Angle > 180.0)
		Angle -= 360.0;
	return Angle;
}

double line_angle(double const Angle)
{
	auto result{circular(Angle)};
	if (result >= 90.0)
		result -= 180.0;
	if (result < -90.0)
		result += 180.0;
	return result;
}

std::vector<double> fixed_angles(std::string const &File)
{
	std::vector<double> result;
	std::ifstream input{Global.asCurrentSceneryPath + File, std::ios_base::binary};
	if (false == input.is_open())
		return result;
	std::string const content{std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
	static std::regex const pattern{R"(event\s+\S*tor(\d+)rot\s+animation\s+\S+\s+\S+\s+rotate\s+\S+\s+\S+\s+\S+\s+(\S+))", std::regex::icase};
	for (auto match{std::sregex_iterator(content.begin(), content.end(), pattern)}; match != std::sregex_iterator(); ++match)
	{
		double angle;
		if (numeric((*match)[2].str(), angle) && std::ranges::none_of(result, [&](double const Angle) { return std::abs(line_angle(Angle - angle)) < 0.01; }))
			result.push_back(angle);
	}
	return result;
}

glm::dvec3 centre_of(TTrack const &Table)
{
	auto const &path{Table.m_paths.front()};
	return glm::mix(path.points[segment_data::point::start], path.points[segment_data::point::end], 0.5);
}

double length_of(TTrack const &Table)
{
	auto const &path{Table.m_paths.front()};
	return plan_distance(path.points[segment_data::point::start], path.points[segment_data::point::end]);
}

struct rim_end
{
	double heading{0.0};
	TTrack *track{nullptr};
};

void addRimEnds(std::vector<rim_end> &result, TTrack const *Table, TTrack *other, glm::dvec3 const &Centre, double const Rim)
{
	if (other == Table || other->m_editorremoved || (other->iCategoryFlag & 15) != 1 || other->eType == tt_Table)
		return;
	for (auto const &path : other->m_paths)
		for (auto const &point : {path.points[segment_data::point::start], path.points[segment_data::point::end]})
		{
			if (std::abs(plan_distance(point, Centre) - Rim) > kRimTolerance || std::abs(point.y - Centre.y) > 0.5)
				continue;
			auto const heading{heading_of(plan_of(point - Centre))};
			if (std::ranges::none_of(result, [&](rim_end const &End) { return End.track == other && std::abs(circular(End.heading - heading)) < 0.01; }))
				result.push_back({heading, other});
		}
}

std::vector<rim_end> rim_ends(TTrack const *Table, glm::dvec3 const &Centre, double const Rim)
{
	std::vector<rim_end> result;
	for (auto const *section : simulation::Region->sections(Centre, static_cast<float>(Rim + 10.0)))
		for (auto const &cell : section->m_cells)
			for (auto *other : cell.m_directories.paths)
			{
				addRimEnds(result, Table, other, Centre, Rim);
			}
	return result;
}

void draw_circle(screen_projection const &Projection, ImDrawList *Drawlist, glm::dvec3 const &Centre, double const Radius, ImU32 const Colour, float const Thickness)
{
	int const count{48};
	glm::dvec3 previous{Centre.x, Centre.y, Centre.z + Radius};
	for (int i = 1; i <= count; ++i)
	{
		auto const angle{glm::two_pi<double>() * i / count};
		glm::dvec3 const next{Centre.x + Radius * std::sin(angle), Centre.y, Centre.z + Radius * std::cos(angle)};
		Projection.line(Drawlist, previous, next, Colour, Thickness);
		previous = next;
	}
}

void draw_pieces(screen_projection const &Projection, ImDrawList *Drawlist, std::vector<segment_data> const &Pieces, ImU32 const Colour, float const Thickness)
{
	for (auto const &piece : Pieces)
	{
		geometry::bezier const curve{piece};
		auto const count{std::clamp(static_cast<int>(curve.plan_length() / 2.0), 2, 48)};
		auto previous{curve.point(0.0)};
		for (int k = 1; k <= count; ++k)
		{
			auto const next{curve.point(static_cast<double>(k) / count)};
			Projection.line(Drawlist, previous, next, Colour, Thickness);
			previous = next;
		}
	}
}

void label(screen_projection const &Projection, glm::dvec3 const &Point, std::string const &Text)
{
	ImVec2 at;
	if (false == Projection.project(Point, at))
		return;
	auto *drawlist{ImGui::GetForegroundDrawList(ImGui::GetMainViewport())};
	auto const size{ImGui::CalcTextSize(Text.c_str())};
	// to the right of the point, or to its left where it would run over the windows by the 3d view
	auto const left{at.x + 16.f + size.x > editor_ui::view_max().x ? at.x - 16.f - size.x : at.x + 8.f};
	drawlist->AddRectFilled(ImVec2(left, at.y - 4.f), ImVec2(left + 8.f + size.x, at.y + size.y + 4.f), IM_COL32(0, 0, 0, 170), 4.f);
	drawlist->AddText(ImVec2(left + 4.f, at.y), IM_COL32(255, 255, 255, 235), Text.c_str());
}

// the first line of the file of the turntable controls, which tells it from the files of the scenery made by hand
char const *const kControlsHeader{"// made by the scenery editor on each save: T turns each turntable to its next position, Shift+T to the previous one"};

// true if the file is one of the turntable controls the editor writes
bool controls_file(std::string const &Path)
{
	return first_line_of(Path) == kControlsHeader;
}

template <typename Tool>
void readTurntableInclude(Tool &tool, TTrack const *Table, scene::instance_handle const handle)
{
	if (false == scene::Layers.tracked(handle))
		return;
	auto const &included{scene::Layers.instance(handle)};
	if (included.removed || included.dead || included.file == nullptr)
		return;
	auto const file{editor_includes::normalized(*included.file)};
	auto const kind{std::ranges::find_if(tool.templates, [&](auto const &Template) { return editor_includes::normalized(Template.file) == file; })};
	if (kind == tool.templates.end())
		return;
	std::string target;
	std::vector<std::string> values;
	if (false == editor_includes::parse_directive(scene::Layers.directive(handle), target, values) || kind->track > static_cast<int>(values.size()) || ToLower(values[kind->track - 1]) != Table->name())
		return;
	tool.include = handle;
	tool.kind = static_cast<int>(kind - tool.templates.begin());
	if (double yaw; kind->yaw <= static_cast<int>(values.size()) && numeric(values[kind->yaw - 1], yaw))
		tool.table_yaw = yaw;
	if (kind->angles > 0)
	{
		for (int i = 0; i < kind->positions && kind->angles - 1 + i < static_cast<int>(values.size()); ++i)
			if (double angle; numeric(values[kind->angles - 1 + i], angle) && std::ranges::none_of(tool.exits, [&](double const Exit) { return std::abs(line_angle(Exit - angle)) < 0.01; }))
				tool.exits.push_back(angle);
	}
	else
		tool.exits = kind->fixed;
}

template <typename Templates, typename Entry>
void collectTurntable(Templates &Out, Entry const &entry)
{
	if (entry.category != "turntable")
		return;
	include_info info;
	if (std::string error; false == editor_includes::load(entry.file, info, error) || info.turntable_length <= 0.0)
		return;
	typename Templates::value_type item;
	item.file = entry.file;
	item.name = info.name.empty() ? entry.file : info.name;
	item.length = info.turntable_length;
	item.track = editor_includes::parameter_with_role(info, "track");
	item.yaw = editor_includes::parameter_with_role(info, "rot.y");
	if (info.turntable_angles > 0 && info.turntable_positions > 0)
	{
		item.angles = info.turntable_angles;
		item.positions = info.turntable_positions;
	}
	else
		item.fixed = fixed_angles(entry.file);
	if (item.track == 0 || item.yaw == 0 || (item.angles == 0 && item.fixed.empty()))
		return;
	Out.push_back(std::move(item));
}

} // namespace

bool editor_mode::scan_turntables(bool const Wait)
{
	auto &tool{m_turntable};
	if (Wait)
		EditorIncludes.wait();
	else
		EditorIncludes.start();
	if (false == EditorIncludes.scanned() || tool.revision == EditorIncludes.revision())
		return false;
	tool.revision = EditorIncludes.revision();
	auto const chosen{tool.chosen >= 0 && tool.chosen < static_cast<int>(tool.templates.size()) ? tool.templates[tool.chosen].file : std::string{}};
	tool.templates.clear();
	for (auto const &entry : EditorIncludes.entries())
	{
		collectTurntable(tool.templates, entry);
	}
	std::ranges::stable_sort(tool.templates, [](turntable_template const &A, turntable_template const &B) { return (A.angles > 0) != (B.angles > 0) ? A.angles > 0 : A.name < B.name; });
	auto const kept{std::ranges::find_if(tool.templates, [&](turntable_template const &Template) { return Template.file == chosen; })};
	if (tool.templates.empty())
		tool.chosen = -1;
	else if (kept != tool.templates.end())
		tool.chosen = static_cast<int>(kept - tool.templates.begin());
	else
		tool.chosen = 0;
	// the turntable read before points at the templates of before
	tool.table = nullptr;
	return true;
}

std::string editor_mode::turntable_name_for_new() const
{
	if (m_turntable.name[0] != '\0')
		return ToLower(m_turntable.name.data());
	for (int i = 1;; ++i)
	{
		auto const name{std::format("obr{}", i)};
		if (simulation::Paths.find(name) == nullptr && simulation::Instances.find(name) == nullptr)
			return name;
	}
}

bool editor_mode::turntable_read(TTrack *Table)
{
	auto &tool{m_turntable};
	if (Table == nullptr || Table->eType != tt_Table || Table->m_editorremoved || Table->m_paths.empty())
	{
		tool.table = nullptr;
		tool.include = 0;
		tool.kind = -1;
		tool.exits.clear();
		tool.fits.clear();
		return false;
	}
	if (tool.table != Table)
	{
		tool.fits.clear();
		tool.hovered = -1;
		tool.status.clear();
		tool.error.clear();
	}
	scan_turntables(false);
	tool.table = Table;
	tool.length = length_of(*Table);
	auto const &path{Table->m_paths.front()};
	tool.table_yaw = heading_of(plan_of(path.points[segment_data::point::start] - centre_of(*Table)));
	tool.include = 0;
	tool.kind = -1;
	tool.exits.clear();
	for (scene::instance_handle handle = 1; handle <= scene::Layers.instance_count() && tool.include == 0; ++handle)
	{
		readTurntableInclude(tool, Table, handle);
	}
	return true;
}

glm::dvec3 editor_mode::turntable_centre() const
{
	return m_turntable.table != nullptr ? centre_of(*m_turntable.table) : glm::dvec3{0.0};
}

std::vector<double> editor_mode::turntable_lines() const
{
	std::vector<double> result;
	for (auto const angle : m_turntable.exits)
		result.push_back(m_turntable.table_yaw + angle);
	return result;
}

double editor_mode::turntable_snap(double const Heading) const
{
	auto const &tool{m_turntable};
	auto const fixed{tool.kind >= 0 && tool.templates[tool.kind].angles == 0};
	std::optional<double> nearest;
	for (auto const line : turntable_lines())
		for (auto const heading : {line, line + 180.0})
			if (false == nearest.has_value() || std::abs(circular(heading - Heading)) < std::abs(circular(*nearest - Heading)))
				nearest = heading;
	if (nearest.has_value() && (fixed || std::abs(circular(*nearest - Heading)) < 1.0))
		return circular(*nearest);
	auto const step{tool.step > 0.f ? static_cast<double>(tool.step) : 0.1};
	return circular(tool.table_yaw + std::round(circular(Heading - tool.table_yaw) / step) * step);
}

bool editor_mode::turntable_exit_at(glm::dvec3 const &Ground, double &Heading, double &Length) const
{
	auto const &tool{m_turntable};
	if (tool.table == nullptr)
		return false;
	auto const centre{turntable_centre()};
	auto const rim{tool.length * 0.5};
	auto const distance{plan_distance(Ground, centre)};
	if (distance < rim + 1.0 || distance > rim + tool.reach)
		return false;
	Heading = turntable_snap(heading_of(plan_of(Ground - centre)));
	Length = std::max(5.0, std::round((distance - rim) * 2.0) * 0.5);
	return std::ranges::all_of(rim_ends(tool.table, centre, rim), [&](auto const &End) { return false == (std::abs(circular(End.heading - Heading)) < 0.05); });
}

namespace
{

// a way from the rim of a turntable to a free end of a track: straight out, a turn and straight again
struct rim_way
{
	glm::dvec2 radial{0.0};
	double radius{0.0};
	double first{0.0};
	double turn{0.0};
	double second{0.0};
};

// looks for a way from the rim of a turntable to a free end
struct rim_search
{
	glm::dvec2 c{0.0}; // the centre of the turntable
	double rim{0.0}; // its radius
	glm::dvec2 e{0.0}; // the end led to
	glm::dvec2 t{0.0}; // the direction it goes on in, away from the turntable
	float radius{0.f}; // the largest one a curve is tried with
	double limit{0.0}; // how far from the end a curve is looked for
	std::vector<double> lines; // the positions of a turntable which has them fixed
	bool fixed{false};
	std::optional<rim_way> best;
	std::string issue;

	std::optional<rim_way> connect(glm::dvec2 const &Radial, double const Radius) const;
	// true if the way is a better one than the best so far
	bool better(rim_way const &Candidate) const;
	// the largest curve which leads to the end from the direction out of the turntable
	void try_heading(double const Heading);
	// how much of the line of the end is left past the curve which begins S metres from the end; below 0 if the curve doesn't fit
	double gap(double const S, double const Radius) const;
	// the way with a curve of the radius
	void try_radius(double const Radius);
	void solve();
};

std::optional<rim_way> rim_search::connect(glm::dvec2 const &Radial, double const Radius) const
{
	auto const rimpoint{c + Radial * rim};
	auto const delta{signed_angle(Radial, t)};
	auto const offset{e - rimpoint};
	if (std::abs(delta) < 1e-5)
	{
		auto const along{glm::dot(offset, Radial)};
		if (along < 0.5 || std::abs(geometry::cross(Radial, offset)) > 0.02)
			return std::nullopt;
		return rim_way{Radial, 0.0, along, 0.0, 0.0};
	}
	if (std::abs(delta) > glm::radians(90.0))
		return std::nullopt;
	auto const a{geometry::cross(t, offset) / geometry::cross(t, Radial)};
	auto const s{geometry::cross(Radial, offset) / geometry::cross(Radial, t)};
	auto const tangent{Radius * std::tan(std::abs(delta) * 0.5)};
	if (a - tangent < -1e-3 || s - tangent < -1e-3)
		return std::nullopt;
	return rim_way{Radial, Radius, std::max(0.0, a - tangent), delta, std::max(0.0, s - tangent)};
}

bool rim_search::better(rim_way const &Candidate) const
{
	if (false == best.has_value())
		return true;
	if (auto const straight = [](rim_way const &Way) { return Way.radius == 0.0; }; straight(Candidate) != straight(*best))
		return straight(Candidate);
	return Candidate.radius > best->radius + 1e-6;
}

void rim_search::try_heading(double const Heading)
{
	auto const radial{heading_vector(Heading)};
	for (int i = 0; radius * std::pow(0.9, i) >= kMinimumRadius; ++i)
		if (auto const candidate{connect(radial, radius * std::pow(0.9, i))})
		{
			if (better(*candidate))
				best = candidate;
			break;
		}
}

double rim_search::gap(double const S, double const Radius) const
{
	auto const vertex{e - t * S};
	auto const radial{vertex - c};
	if (glm::length(radial) < 1e-6)
		return -1.0;
	auto const delta{signed_angle(glm::normalize(radial), t)};
	return S - Radius * std::tan(std::abs(delta) * 0.5);
}

void rim_search::try_radius(double const Radius)
{
	double low{0.0};
	std::optional<double> high;
	for (int i = 1; i * 0.25 <= limit; ++i)
	{
		auto const s{i * 0.25};
		if (gap(s, Radius) >= 0.0)
		{
			high = s;
			break;
		}
		low = s;
	}
	if (false == high.has_value())
		return;
	auto upper{*high};
	for (int i = 0; i < 50; ++i)
	{
		auto const middle{(low + upper) * 0.5};
		(gap(middle, Radius) >= 0.0 ? upper : low) = middle;
	}
	auto const vertex{e - t * upper};
	if (glm::length(vertex - c) <= rim)
		return;
	best = connect(glm::normalize(vertex - c), Radius);
}

void rim_search::solve()
{
	if (fixed)
	{
		for (auto const line : lines)
			for (auto const heading : {line, line + 180.0})
				try_heading(heading);
		if (false == best.has_value())
			issue = STR("It doesn't line up with any position of the turntable");
	}
	else if (std::abs(geometry::cross(t, c - e)) < 0.02 && glm::dot(t, e - c) > rim + 0.5)
	{
		best = connect(t, 0.0);
	}
	else
	{
		for (int r = 0; radius * std::pow(0.9, r) >= kMinimumRadius && false == best.has_value(); ++r)
			try_radius(radius * std::pow(0.9, r));
		if (false == best.has_value())
			issue = format(STR_C("Too close to the turntable for a curve of %.0f m or more"), kMinimumRadius);
	}
}

// where the track of the free end begins, if it's a straight piece the way can take the place of; none otherwise
std::optional<glm::dvec3> replaced_from(editor_track::snap_target const &End, glm::dvec2 const &Direction)
{
	auto const *own{End.track};
	if (own == nullptr || own->eType != tt_Normal || own->m_paths.size() != 1 || false == own->Dynamics.empty())
		return std::nullopt;
	auto const &path{own->m_paths.front()};
	auto const opposite{End.point.kind == editor_track::point_kind::start ? path.points[segment_data::point::end] : path.points[segment_data::point::start]};
	auto const straight{std::abs(geometry::cross(Direction, plan_of(opposite - End.position))) < 0.01 && glm::dot(Direction, plan_of(opposite - End.position)) > 1.0};
	if (std::string reason; false == straight || false == editor_track::can_edit_geometry(*own, reason))
		return std::nullopt;
	return opposite;
}

}

bool editor_mode::turntable_fit_end(editor_track::snap_target const &End, turntable_fit &Fit) const
{
	auto const &tool{m_turntable};
	Fit = {};
	Fit.end = End;
	auto const centre{turntable_centre()};
	auto const rim{tool.length * 0.5};
	glm::dvec2 const c{plan_of(centre)};
	auto const into{plan_of(End.direction)};
	if (tool.table == nullptr || glm::length(into) < 1e-6)
		return false;
	glm::dvec2 const t{glm::normalize(into)};
	auto target{End.position};
	rim_search search;
	search.c = c;
	search.rim = rim;
	search.e = plan_of(target);
	search.t = t;
	search.radius = tool.radius;
	search.limit = plan_distance(End.position, centre) + 400.0;
	search.fixed = tool.kind >= 0 && tool.templates[tool.kind].angles == 0;
	if (search.fixed)
		search.lines = turntable_lines();
	search.solve();
	if (auto const opposite{search.best.has_value() ? std::nullopt : replaced_from(End, t)}; opposite.has_value())
	{
		auto const first{search.issue};
		search.e = plan_of(*opposite);
		search.solve();
		if (search.best.has_value())
		{
			target = *opposite;
			Fit.replaces = End.track;
		}
		else
			search.issue = first;
	}
	if (false == search.best.has_value())
	{
		Fit.issue = search.issue.empty() ? STR("It points away from the turntable") : search.issue;
		return false;
	}
	auto const &shape{*search.best};
	Fit.heading = heading_of(shape.radial);
	Fit.radius = shape.radius;
	Fit.length = shape.first + shape.radius * std::abs(shape.turn) + shape.second;
	auto const grade{Fit.length > 1e-6 ? (target.y - centre.y) / Fit.length : 0.0};
	glm::dvec3 point{c.x + shape.radial.x * rim, centre.y, c.y + shape.radial.y * rim};
	auto const straight = [&](glm::dvec2 const &Direction, double const Length) {
		segment_data piece;
		piece.points[segment_data::point::start] = point;
		point = {point.x + Direction.x * Length, point.y + grade * Length, point.z + Direction.y * Length};
		piece.points[segment_data::point::end] = point;
		Fit.pieces.push_back(piece);
	};
	if (shape.first > 0.05)
		straight(shape.radial, shape.first);
	if (shape.radius > 0.0)
	{
		auto const arc{arc_pieces(point, shape.radial, grade, shape.radius, std::abs(shape.turn), shape.turn > 0.0 ? 1 : -1)};
		Fit.pieces.insert(Fit.pieces.end(), arc.begin(), arc.end());
		point = arc.back().points[segment_data::point::end];
	}
	if (shape.second > 0.05)
		straight(t, shape.second);
	if (false == Fit.pieces.empty())
		Fit.pieces.back().points[segment_data::point::end] = target;
	return false == Fit.pieces.empty();
}

void editor_mode::turntable_find_fits()
{
	auto &tool{m_turntable};
	tool.fits.clear();
	tool.hovered = -1;
	tool.error.clear();
	if (tool.table == nullptr)
		return;
	auto const centre{turntable_centre()};
	auto const rim{tool.length * 0.5};
	for (auto const &end : editor_track::free_ends(nullptr, 1, centre, rim + tool.reach, std::array<TTrack const *, 1>{tool.table}))
	{
		if (std::abs(plan_distance(end.position, centre) - rim) <= kRimTolerance)
			continue;
		turntable_fit fit;
		turntable_fit_end(end, fit);
		fit.chosen = fit.issue.empty();
		tool.fits.push_back(std::move(fit));
	}
	std::ranges::sort(tool.fits, [](turntable_fit const &A, turntable_fit const &B) { return A.end.distance < B.end.distance; });
	tool.status = tool.fits.empty() ? format(STR_C("No free ends within %.0f m of the rim"), tool.reach) : std::string{};
}

std::vector<scene::instance_handle> editor_mode::turntable_includes(TTrack const &Table)
{
	scan_turntables();
	std::vector<scene::instance_handle> result;
	for (scene::instance_handle handle = 1; handle <= scene::Layers.instance_count(); ++handle)
	{
		if (false == scene::Layers.tracked(handle))
			continue;
		auto const &included{scene::Layers.instance(handle)};
		if (included.removed || included.dead || included.file == nullptr)
			continue;
		auto const kind{std::ranges::find_if(m_turntable.templates, [&](turntable_template const &Template) { return editor_includes::normalized(Template.file) == editor_includes::normalized(*included.file); })};
		std::string target;
		std::vector<std::string> values;
		if (kind != m_turntable.templates.end() && editor_includes::parse_directive(scene::Layers.directive(handle), target, values) && kind->track <= static_cast<int>(values.size()) && ToLower(values[kind->track - 1]) == Table.name())
			result.push_back(handle);
	}
	return result;
}

void editor_mode::turntable_build(std::vector<turntable_fit const *> const &Fits)
{
	auto &tool{m_turntable};
	if (tool.table == nullptr || Fits.empty())
		return;
	std::vector<TTrack *> created;
	std::vector<TTrack *> removed;
	for (auto const *fit : Fits)
	{
		if (false == fit->issue.empty() || fit->end.track == nullptr || fit->end.track->m_editorremoved)
			continue;
		for (auto const &piece : fit->pieces)
			created.push_back(editor_track::create_path(*fit->end.track, piece));
		if (fit->replaces != nullptr && false == fit->replaces->m_editorremoved)
		{
			editor_track::retire(*fit->replaces);
			removed.push_back(fit->replaces);
		}
	}
	if (created.empty())
		return;
	editor_track::commit(created);
	push_track_snapshot({}, created, removed);
	turntable_store_exits();
	tool.status = format(STR_C("%d track(s) led to the turntable"), static_cast<int>(Fits.size()));
}

void editor_mode::turntable_store_exits()
{
	auto &tool{m_turntable};
	if (tool.table == nullptr || tool.include == 0 || tool.kind < 0)
	{
		turntable_read(tool.table);
		return;
	}
	auto const &kind{tool.templates[tool.kind]};
	if (kind.angles == 0)
	{
		turntable_read(tool.table);
		return;
	}
	std::vector<double> lines;
	for (auto const &end : rim_ends(tool.table, turntable_centre(), tool.length * 0.5))
	{
		auto const angle{line_angle(end.heading - tool.table_yaw)};
		if (std::ranges::none_of(lines, [&](double const Line) { return std::abs(line_angle(Line - angle)) < 0.01; }))
			lines.push_back(angle);
	}
	std::ranges::sort(lines);
	if (static_cast<int>(lines.size()) > kind.positions)
		tool.error = format(STR_C("The turntable has %d positions, %d track lines lead to it: the rest won't be reached"), kind.positions, static_cast<int>(lines.size()));
	std::string target;
	std::vector<std::string> values;
	if (false == editor_includes::parse_directive(scene::Layers.directive(tool.include), target, values))
		return;
	for (int i = 0; i < kind.positions && kind.angles - 1 + i < static_cast<int>(values.size()); ++i)
	{
		double line{0.0};
		if (i < static_cast<int>(lines.size()))
			line = lines[i];
		else if (false == lines.empty())
			line = lines.front();
		values[kind.angles - 1 + i] = editor_includes::number(line);
	}
	auto const directive{editor_includes::compose_directive(target, values)};
	if (auto before{scene::Layers.directive(tool.include)}; directive != before)
	{
		EditorSnapshot snap;
		snap.node_name = target;
		snap.directives.emplace_back(tool.include, std::move(before));
		set_include_directive(tool.include, directive);
		trim_history();
		m_history.push_back(std::move(snap));
		g_redo.clear();
	}
	turntable_read(tool.table);
}

void editor_mode::turntable_place(glm::dvec3 const &Centre, double const Yaw)
{
	auto &tool{m_turntable};
	scan_turntables();
	tool.error.clear();
	if (tool.chosen < 0 || tool.chosen >= static_cast<int>(tool.templates.size()))
		return;
	auto const &kind{tool.templates[tool.chosen]};
	auto const name{turntable_name_for_new()};
	if (simulation::Paths.find(name) != nullptr)
	{
		tool.error = format(STR_C("The name %s is taken by another path"), name.c_str());
		return;
	}
	auto const rim{kind.length * 0.5};
	auto const direction{heading_vector(Yaw)};
	segment_data path;
	path.points[segment_data::point::start] = {Centre.x + direction.x * rim, Centre.y, Centre.z + direction.y * rim};
	path.points[segment_data::point::end] = {Centre.x - direction.x * rim, Centre.y, Centre.z - direction.y * rim};
	auto *table{editor_track::create_turntable(path, tool.snap.track, name)};
	editor_track::commit({table});
	push_track_snapshot({}, {table});
	template_item item;
	item.file = kind.file;
	item.location = Centre;
	item.yaw = Yaw;
	item.described = true;
	item.track = table->name();
	if (std::string error; place_templates({item}, error) == 0)
		tool.error = error;
	tool.name[0] = '\0';
	m_node = table;
	m_track_point = {};
	ui()->set_node(m_node);
	turntable_read(table);
	tool.status = format(STR_C("Turntable %s placed; it turns after the scenery is saved and loaded again"), table->name().c_str());
}

void editor_mode::turntable_press(track_intent const &Intent)
{
	using kind = track_intent::kind;
	auto &tool{m_turntable};
	auto const &io{ImGui::GetIO()};
	switch (Intent.what)
	{
	case kind::turntable_place:
		tool.placing = true;
		tool.pressed = {io.MousePos.x, io.MousePos.y};
		tool.snap = Intent.snap;
		tool.centre = Intent.position;
		return;
	case kind::turntable_exit:
	{
		if (tool.table == nullptr)
			return;
		auto const centre{turntable_centre()};
		auto const rim{tool.length * 0.5};
		auto const direction{heading_vector(tool.heading)};
		segment_data piece;
		piece.points[segment_data::point::start] = {centre.x + direction.x * rim, centre.y, centre.z + direction.y * rim};
		piece.points[segment_data::point::end] = {centre.x + direction.x * (rim + tool.exit_length), centre.y, centre.z + direction.y * (rim + tool.exit_length)};
		auto const ends{rim_ends(tool.table, centre, rim)};
		auto *track{ends.empty() ? editor_track::create_path(m_lay.style, piece) : editor_track::create_path(*ends.front().track, piece)};
		editor_track::commit({track});
		push_track_snapshot({}, {track});
		turntable_store_exits();
		tool.status = format(STR_C("Track out of the turntable at %.1f deg, %.1f m"), circular(tool.heading - tool.table_yaw), tool.exit_length);
		return;
	}
	case kind::turntable_fit:
	{
		if (turntable_fit fit; turntable_fit_end(Intent.snap, fit))
			turntable_build({&fit});
		else
			tool.error = fit.issue;
		return;
	}
	default: return;
	}
}

void editor_mode::turntable_finish_placement()
{
	auto &tool{m_turntable};
	if (false == tool.placing)
		return;
	tool.placing = false;
	scan_turntables();
	if (tool.chosen < 0)
		return;
	auto const rim{tool.templates[tool.chosen].length * 0.5};
	auto const &io{ImGui::GetIO()};
	auto const dragged{glm::length(glm::vec2{io.MousePos.x, io.MousePos.y} - tool.pressed) >= kDragPixels};
	if (tool.snap.track != nullptr && false == dragged)
	{
		auto const into{glm::normalize(plan_of(tool.snap.direction))};
		glm::dvec3 const centre{tool.snap.position.x - into.x * rim, tool.snap.position.y, tool.snap.position.z - into.y * rim};
		tool.yaw = heading_of(into);
		turntable_place(centre, tool.yaw);
		return;
	}
	tool.snap = {};
	if (dragged)
	{
		auto const cursor{cursor_level(tool.centre.y)};
		if (plan_distance(cursor, tool.centre) > 0.5)
			tool.yaw = std::round(heading_of(plan_of(cursor - tool.centre)) * 10.0) / 10.0;
	}
	turntable_place(tool.centre, tool.yaw);
}

editor_mode::track_intent editor_mode::turntable_intent(glm::dvec3 const &Ground, bool const Shift)
{
	using kind = track_intent::kind;
	auto &tool{m_turntable};
	track_intent intent;
	intent.position = Ground;
	auto const make = [&](kind const What, std::string_view const Action) {
		intent.what = What;
		intent.action = Action;
		return intent;
	};
	auto const &io{ImGui::GetIO()};
	glm::vec2 const mouse{io.MousePos.x, io.MousePos.y};
	if (tool.table != selected_track())
		turntable_read(selected_track());
	if (tool.table != nullptr)
	{
		auto const centre{turntable_centre()};
		auto const rim{tool.length * 0.5};
		if (auto const end{snap_free_end(Ground, mouse, nullptr, 1, {tool.table})}; end.track != nullptr && std::abs(plan_distance(end.position, centre) - rim) > kRimTolerance && plan_distance(end.position, centre) <= rim + tool.reach)
		{
			intent.snap = end;
			intent.track = end.track;
			intent.position = end.position;
			return make(kind::turntable_fit, STR("Click: lead this track to the turntable"));
		}
		double heading;
		double length;
		if (turntable_exit_at(cursor_level(centre.y), heading, length))
		{
			tool.heading = heading;
			tool.exit_length = length;
			auto const direction{heading_vector(heading)};
			intent.position = {centre.x + direction.x * rim, centre.y, centre.z + direction.y * rim};
			return make(kind::turntable_exit, format(STR_C("Click: a track out of the turntable, %.1f deg, %.1f m"), circular(heading - tool.table_yaw), length));
		}
	}
	for (auto *track : simulation::Paths.sequence())
	{
		if (track == nullptr || track->eType != tt_Table || track->m_editorremoved || track->m_paths.empty())
			continue;
		if (plan_distance(centre_of(*track), Ground) <= length_of(*track) * 0.5)
		{
			intent.track = track;
			return make(kind::select, track == tool.table ? std::string{} : STR("Click: this turntable"));
		}
	}
	scan_turntables(false);
	if (tool.chosen < 0)
		return intent;
	if (false == Shift)
	{
		auto const end{snap_free_end(Ground, mouse, nullptr, 1, {})};
		if (end.track != nullptr)
		{
			intent.snap = end;
			intent.position = end.position;
			return make(kind::turntable_place, STR("Click: a turntable at the end of this track"));
		}
	}
	return make(kind::turntable_place, STR("Press: the centre of a new turntable, drag: the direction of its bridge"));
}

namespace
{

ImVec4 const kWarnColour{1.f, 0.75f, 0.3f, 1.f};

// true if a track comes to the rim there
bool rim_taken(std::vector<rim_end> const &Ends, double const Heading)
{
	return std::ranges::any_of(Ends, [&](rim_end const &End) { return std::abs(circular(End.heading - Heading)) < 0.05; });
}

// draws the bridge and the numbers of its positions round the pit. Yaw: the direction the positions are counted from
void draw_dial(std::vector<double> const &Exits, double const Yaw, std::vector<rim_end> const &Ends)
{
	// the positions round the pit: a track out of the end of a position in green, a free end as a grey tick, the numbers
	// past them, the bridge at the first position
	auto const font{ImGui::GetFontSize()};
	auto const width{ImGui::GetContentRegionAvail().x};
	auto const height{std::round(font * 10.0f)};
	auto const top{ImGui::GetCursorScreenPos()};
	ImGui::Dummy(ImVec2(width, height));
	auto *list{ImGui::GetWindowDrawList()};
	list->AddRectFilled(top, ImVec2(top.x + width, top.y + height), ImGui::GetColorU32(ImGuiCol_FrameBg), std::round(font * 0.35f));
	ImVec2 const middle{std::round(top.x + width * 0.5f), std::round(top.y + height * 0.5f)};
	auto const rim{height * 0.22f};
	auto const point = [&](double const Heading, float const Distance) {
		auto const direction{heading_vector(Heading)};
		return ImVec2(middle.x + static_cast<float>(direction.x) * Distance, middle.y - static_cast<float>(direction.y) * Distance);
	};
	list->AddCircleFilled(middle, rim, IM_COL32(40, 44, 52, 255), 48);
	list->AddCircle(middle, rim, ImGui::GetColorU32(ImGuiCol_Text, 0.7f), 48, 2.0f);
	auto const bridge{Yaw + Exits.front()};
	list->AddLine(point(bridge, rim * 0.95f), point(bridge + 180.0, rim * 0.95f), IM_COL32(150, 160, 175, 255), std::round(font * 0.55f));
	list->AddLine(point(bridge, rim * 0.95f), point(bridge + 180.0, rim * 0.95f), ImGui::GetColorU32(ImGuiCol_Text), 1.5f);
	list->AddCircleFilled(middle, 3.0f, ImGui::GetColorU32(ImGuiCol_Text));
	for (std::size_t i = 0; i < Exits.size(); ++i)
		for (auto const back : {false, true})
		{
			auto const heading{Yaw + Exits[i] + (back ? 180.0 : 0.0)};
			auto const taken{rim_taken(Ends, heading)};
			if (taken)
				list->AddLine(point(heading, rim), point(heading, rim * 1.5f), IM_COL32(90, 230, 110, 255), 3.0f);
			else
				list->AddLine(point(heading, rim), point(heading, rim * 1.15f), ImGui::GetColorU32(ImGuiCol_TextDisabled), 1.5f);
			if (back)
				continue;
			auto const number{std::to_string(i + 1)};
			auto const size{ImGui::CalcTextSize(number.c_str())};
			auto const at{point(heading, rim * (taken ? 1.5f : 1.15f) + font * 0.75f)};
			list->AddText(ImVec2(std::round(at.x - size.x * 0.5f), std::round(at.y - size.y * 0.5f)), taken ? IM_COL32(150, 240, 160, 255) : ImGui::GetColorU32(ImGuiCol_TextDisabled), number.c_str());
		}
	ImGui::TextDisabled("%s", STR_C("green: a track out of the position"));
}

// lists the positions with the tracks at both ends of the bridge there
void list_positions(std::vector<double> const &Exits, double const Yaw, std::vector<rim_end> const &Ends)
{
	auto const positions{ImGui::TreeNodeEx(format(STR_C("Positions (%d)"), static_cast<int>(Exits.size())).c_str())};
	item_tooltip("The positions the bridge stops at, by their angle in degrees, and whether a track goes out of each end of the bridge there");
	if (false == positions)
		return;
	for (std::size_t i = 0; i < Exits.size(); ++i)
	{
		auto const heading{Yaw + Exits[i]};
		auto const front{rim_taken(Ends, heading)};
		auto const back{rim_taken(Ends, heading + 180.0)};
		ImGui::Text("%2d  %7.2f°", static_cast<int>(i + 1), Exits[i]);
		ImGui::SameLine();
		if (front || back)
			ImGui::TextColored(ui_style::Ink(ImVec4(0.5f, 0.9f, 0.5f, 1.f)), "%s%s%s", front ? STR_C("track") : "", front && back ? " + " : "", back ? STR_C("track on the other end") : "");
		else
			ImGui::TextDisabled("%s", STR_C("no track"));
	}
	ImGui::TreePop();
}

}

// how the tracks around are led to the turntable
void editor_mode::render_turntable_settings()
{
	auto &tool{m_turntable};
	if (begin_fields("##turntablefields", 0.5f))
	{
		field_row("Reach from the rim, m");
		ImGui::InputFloat("##turntablereach", &tool.reach, 10.f, 50.f, "%.0f");
		item_tooltip("How far from the rim, in m, a click makes a track out of the turntable and the free ends are looked for; 5 to 500");
		tool.reach = std::clamp(tool.reach, 5.f, 500.f);
		field_row("Radius of the curves, m");
		ImGui::InputFloat("##turntableradius", &tool.radius, 10.f, 50.f, "%.0f");
		item_tooltip("The largest radius in m of the curve a free end is led to the rim with; where it doesn't fit, the radius goes down by a tenth at a time to 80 m. 80 to 2000");
		tool.radius = std::clamp(tool.radius, static_cast<float>(kMinimumRadius), 2000.f);
		if (tool.kind < 0 || tool.templates[tool.kind].angles > 0)
		{
			field_row("Angle step of a new track, deg (0: free)");
			ImGui::InputFloat("##turntablestep", &tool.step, 0.5f, 2.5f, "%.2f");
			item_tooltip("A new track out of the turntable turns by whole steps of this many degrees from the bridge; 0: any angle");
			tool.step = std::clamp(tool.step, 0.f, 45.f);
		}
		ImGui::EndTable();
	}
}

// draws a free end found around the turntable. Index: of it among those found
void editor_mode::render_turntable_fit(int const Index)
{
	auto &tool{m_turntable};
	auto &fit{tool.fits[Index]};
	ImGui::PushID(Index);
	if (fit.issue.empty())
	{
		ImGui::Checkbox("##chosen", &fit.chosen);
		item_tooltip("Ticked, this free end is led to the turntable with the others");
	}
	else
		ImGui::TextDisabled("  -  ");
	ImGui::SameLine();
	if (auto const name{name_of(*fit.end.track)}; ImGui::Selectable(name.c_str(), false, ImGuiSelectableFlags_None, ImVec2(ImGui::CalcTextSize(name.c_str()).x, 0.f)))
		focus_track(*fit.end.track, fit.end.point.path, fit.end.position);
	if (ImGui::IsItemHovered())
	{
		tool.hovered = Index;
		ImGui::SetTooltip("%s", STR_C("Takes the camera to this free end; the way it would be led is lit in the view"));
	}
	ImGui::SameLine();
	if (false == fit.issue.empty())
		ImGui::TextColored(ui_style::Ink(kWarnColour), "%s", fit.issue.c_str());
	else if (fit.radius > 0.0)
		ImGui::TextDisabled(STR_C("%.1f deg, curve R %.0f m, %.1f m"), circular(fit.heading - tool.table_yaw), fit.radius, fit.length);
	else
		ImGui::TextDisabled(STR_C("%.1f deg, straight %.1f m"), circular(fit.heading - tool.table_yaw), fit.length);
	if (fit.replaces != nullptr)
	{
		ImGui::SameLine();
		ImGui::TextDisabled(STR_C("in place of its last straight %s"), fit.replaces->name().c_str());
	}
	ImGui::PopID();
}

// lists the free ends found around the turntable, to lead the chosen ones to it
void editor_mode::render_turntable_fits()
{
	auto &tool{m_turntable};
	if (tool.fits.empty())
		return;
	int chosen{0};
	for (auto const &fit : tool.fits)
		chosen += fit.chosen && fit.issue.empty() ? 1 : 0;
	ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.18f, 0.42f, 0.24f, 1.0f));
	ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.22f, 0.52f, 0.30f, 1.0f));
	ImGui::BeginDisabled(chosen == 0);
	auto const lead{ImGui::Button(format(STR_C("Lead the chosen to the turntable (%d)"), chosen).c_str(), ImVec2(-FLT_MIN, 0.f))};
	if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
		ImGui::SetTooltip("%s", STR_C("Leads the free ends ticked in the list to the rim, straight or with a curve, as each line says"));
	ImGui::EndDisabled();
	ImGui::PopStyleColor(2);
	if (lead)
	{
		std::vector<turntable_fit const *> fits;
		for (auto const &fit : tool.fits)
			if (fit.chosen && fit.issue.empty())
				fits.push_back(&fit);
		turntable_build(fits);
		turntable_find_fits();
	}
	tool.hovered = -1;
	ImGui::BeginChild("##turntablefits", ImVec2(0.f, 180.f), true);
	for (int i = 0; i < static_cast<int>(tool.fits.size()); ++i)
		render_turntable_fit(i);
	ImGui::EndChild();
}

// draws controls for the turntable selected
void editor_mode::render_turntable_selected(TTrack &Table)
{
	auto &tool{m_turntable};
	ImGui::Text(STR_C("Turntable %s, bridge %.1f m"), Table.name().c_str(), tool.length);
	if (tool.kind >= 0)
	{
		auto const &kind{tool.templates[tool.kind]};
		ImGui::TextDisabled("%s", kind.name.c_str());
		if (kind.angles > 0)
			ImGui::TextDisabled(STR_C("(positions set by the tracks around, up to %d)"), kind.positions);
		else
			ImGui::TextDisabled(STR_C("(%d positions fixed by the template)"), static_cast<int>(kind.fixed.size()));
	}
	else
		ImGui::TextColored(ui_style::Ink(kWarnColour), "%s", STR_C("No turntable template takes this path as its track: the positions aren't known"));
	render_track_name(Table);

	auto const centre{turntable_centre()};
	auto const ends{rim_ends(&Table, centre, tool.length * 0.5)};
	if (false == tool.exits.empty())
	{
		draw_dial(tool.exits, tool.table_yaw, ends);
		list_positions(tool.exits, tool.table_yaw, ends);
	}

	ImGui::SeparatorText(STR_C("Tracks around"));
	ImGui::PushID("turntablemore");
	auto const more{ImGui::TreeNode(STR_C("More settings"))};
	item_tooltip("How far from the rim the tracks are led in and found, the radius of their curves and the angle step of a new track");
	if (more)
	{
		render_turntable_settings();
		ImGui::TreePop();
	}
	ImGui::PopID();
	gesture_rows({{"LMB around the turntable", "a track out of it, as long as the cursor is far"}, {"LMB on a free end near it", "that track is led to the rim, straight or with a curve"}});
	if (ImGui::Button(STR_C("Find the free ends around"), ImVec2(-FLT_MIN, 0.f)))
		turntable_find_fits();
	item_tooltip("Lists the free ends of the tracks within the reach of the rim, with how each would be led to the turntable");
	render_turntable_fits();
}

// draws the kinds of the turntables there are to choose from
void editor_mode::render_turntable_templates()
{
	auto &tool{m_turntable};
	if (tool.templates.empty() && EditorIncludes.searching())
		ImGui::TextDisabled("%s", STR_C("Looking for the templates..."));
	else if (tool.templates.empty())
		ImGui::TextColored(ui_style::Ink(kWarnColour), "%s", STR_C("No turntables: no template is described with category: turntable and its turntable: {length}"));
	for (int i = 0; i < static_cast<int>(tool.templates.size()); ++i)
	{
		auto const &kind{tool.templates[i]};
		// the name, and under it the size and the positions
		auto const details{kind.angles > 0 ? format(STR_C("%.0f m, up to %d positions set by the tracks"), kind.length, kind.positions)
		                                   : format(STR_C("%.0f m, %d fixed positions"), kind.length, static_cast<int>(kind.fixed.size()))};
		auto const line{ImGui::GetTextLineHeight()};
		auto const at{ImGui::GetCursorScreenPos()};
		if (ImGui::Selectable(std::format("##turntable{}", i).c_str(), tool.chosen == i, ImGuiSelectableFlags_None, ImVec2(0.0f, line * 2.0f + 2.0f)))
			tool.chosen = i;
		auto *list{ImGui::GetWindowDrawList()};
		list->AddText(ImVec2(at.x + 4.0f, at.y), ImGui::GetColorU32(ImGuiCol_Text), kind.name.c_str());
		list->AddText(ImVec2(at.x + 4.0f, at.y + line + 1.0f), ImGui::GetColorU32(ImGuiCol_TextDisabled), details.c_str());
		if (ImGui::IsItemHovered())
			ImGui::SetTooltip("%s\n%s", STR_C("The template of the new turntable: its length and its positions under its name, its file below"), kind.file.c_str());
	}
}

// draws controls for a turntable about to be placed. Selected: the track selected, nullptr if there's none
void editor_mode::render_turntable_new(TTrack const *Selected)
{
	auto &tool{m_turntable};
	if (Selected != nullptr && Selected->eType == tt_Table)
		ImGui::TextColored(ui_style::Ink(kWarnColour), "%s", STR_C("This turntable can't be read"));
	ImGui::TextUnformatted(STR_C("New turntable"));
	render_turntable_templates();
	if (begin_fields("##turntablenamefields", 0.3f))
	{
		field_row("Name##turntablename");
		// the name of the bridge track: plain ASCII as every name the editor gives (editor_track::name_valid)
		bool dropped{false};
		ImGui::InputTextWithHint("##turntablename", turntable_name_for_new().c_str(), tool.name.data(), tool.name.size(), ImGuiInputTextFlags_CharsNoBlank | ImGuiInputTextFlags_CallbackCharFilter, ascii_only_filter, &dropped);
		item_tooltip("Name of the bridge track of the new turntable, ASCII only; empty: the next free obr1, obr2...");
		if (dropped)
			tool.status = refused(STR("The name can hold ASCII only: no Polish letters or other characters outside of it"));
		ImGui::EndTable();
	}
	gesture_rows({{"Drag", "from where the centre goes, turning the bridge"}, {"LMB on a free end", "the turntable lines up with it, at its end"}, {"Shift+LMB", "no lining up"}});
}

void editor_mode::render_turntable_ui()
{
	auto &tool{m_turntable};
	scan_turntables(false);
	auto *selected{selected_track()};
	if (tool.table != selected)
		turntable_read(selected);
	if (tool.table != nullptr)
		render_turntable_selected(*tool.table);
	else
		render_turntable_new(selected);
	if (false == tool.error.empty())
		ImGui::TextColored(ui_style::Ink(ImVec4(1.f, 0.45f, 0.35f, 1.f)), "%s", tool.error.c_str());
	else if (false == tool.status.empty())
		ImGui::TextWrapped("%s", tool.status.c_str());
}

// what the turntable tool draws over the view
struct editor_mode::turntable_overlay
{
	explicit turntable_overlay(editor_mode const &Editor) : editor{Editor} {}

	void draw_bridge(glm::dvec3 const &Centre, double const Rim, double const Yaw, ImU32 const Colour, float const Thickness) const;
	// a turntable lined up with a free end of a track, at its end
	static void line_up(editor_track::snap_target const &End, double const Rim, glm::dvec3 &Centre, double &Yaw);
	// the other turntables around
	void draw_others() const;
	// the turntable selected, with its positions and the free ends found around it
	void draw_selected() const;
	void draw_fits() const;
	// what a click would make
	void draw_exit() const;
	void draw_fit() const;
	void draw_place() const;
	void draw_intent() const;
	// the turntable being placed
	void draw_placing() const;

	editor_mode const &editor;
	turntable_tool const &tool{editor.m_turntable};
	screen_projection const projection;
	ImDrawList *drawlist{ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())};
};

void editor_mode::turntable_overlay::draw_bridge(glm::dvec3 const &Centre, double const Rim, double const Yaw, ImU32 const Colour, float const Thickness) const
{
	auto const direction{heading_vector(Yaw)};
	projection.line(drawlist, {Centre.x + direction.x * Rim, Centre.y, Centre.z + direction.y * Rim}, {Centre.x - direction.x * Rim, Centre.y, Centre.z - direction.y * Rim}, Colour, Thickness);
}

void editor_mode::turntable_overlay::line_up(editor_track::snap_target const &End, double const Rim, glm::dvec3 &Centre, double &Yaw)
{
	auto const into{glm::normalize(plan_of(End.direction))};
	Centre = {End.position.x - into.x * Rim, End.position.y, End.position.z - into.y * Rim};
	Yaw = heading_of(into);
}

void editor_mode::turntable_overlay::draw_others() const
{
	auto const camera{glm::dvec3{Global.pCamera.Pos}};
	for (auto const *track : simulation::Paths.sequence())
	{
		if (track == nullptr || track->eType != tt_Table || track->m_editorremoved || track->m_paths.empty() || track == tool.table)
			continue;
		auto const centre{centre_of(*track)};
		if (glm::distance(centre, camera) < 1500.0)
			draw_circle(projection, drawlist, centre, length_of(*track) * 0.5, IM_COL32(255, 255, 255, 90), 1.5f);
	}
}

void editor_mode::turntable_overlay::draw_selected() const
{
	auto const centre{editor.turntable_centre()};
	auto const rim{tool.length * 0.5};
	draw_circle(projection, drawlist, centre, rim, overlay_color::selected, 2.5f);
	auto const ends{rim_ends(tool.table, centre, rim)};
	for (auto const line : editor.turntable_lines())
		for (auto const heading : {line, line + 180.0})
		{
			auto const direction{heading_vector(heading)};
			auto const occupied{rim_taken(ends, heading)};
			glm::dvec3 const from{centre.x + direction.x * rim, centre.y, centre.z + direction.y * rim};
			glm::dvec3 const to{centre.x + direction.x * (rim + 6.0), centre.y, centre.z + direction.y * (rim + 6.0)};
			projection.line(drawlist, from, to, occupied ? IM_COL32(90, 230, 110, 230) : IM_COL32(255, 255, 255, 150), occupied ? 2.5f : 1.5f);
		}
	draw_fits();
}

void editor_mode::turntable_overlay::draw_fits() const
{
	for (int i = 0; i < static_cast<int>(tool.fits.size()); ++i)
	{
		auto const &fit{tool.fits[i]};
		auto colour{IM_COL32(200, 200, 200, 140)};
		if (false == fit.issue.empty())
			colour = IM_COL32(255, 150, 60, 200);
		else if (fit.chosen)
			colour = IM_COL32(90, 230, 110, 230);
		draw_pieces(projection, drawlist, fit.pieces, colour, i == tool.hovered ? 4.f : 2.f);
		ImVec2 at;
		if (projection.project(fit.end.position, at))
			drawlist->AddCircle(at, i == tool.hovered ? 10.f : 6.f, colour, 16, 2.f);
	}
}

void editor_mode::turntable_overlay::draw_exit() const
{
	auto const centre{editor.turntable_centre()};
	auto const direction{heading_vector(tool.heading)};
	auto const rim{tool.length * 0.5};
	glm::dvec3 const to{centre.x + direction.x * (rim + tool.exit_length), centre.y, centre.z + direction.y * (rim + tool.exit_length)};
	projection.line(drawlist, editor.m_intent.position, to, overlay_color::grip, 3.f);
}

void editor_mode::turntable_overlay::draw_fit() const
{
	auto const &intent{editor.m_intent};
	turntable_fit fit;
	auto const fits{editor.turntable_fit_end(intent.snap, fit)};
	draw_pieces(projection, drawlist, fit.pieces, fits ? overlay_color::grip : overlay_color::invalid, 3.f);
	if (false == fits)
		label(projection, intent.position, fit.issue);
}

void editor_mode::turntable_overlay::draw_place() const
{
	auto const &intent{editor.m_intent};
	if (tool.chosen < 0 || tool.chosen >= static_cast<int>(tool.templates.size()))
		return;
	auto const rim{tool.templates[tool.chosen].length * 0.5};
	auto centre{intent.position};
	auto yaw{tool.yaw};
	if (intent.snap.track != nullptr)
		line_up(intent.snap, rim, centre, yaw);
	draw_circle(projection, drawlist, centre, rim, IM_COL32(255, 255, 255, 170), 1.5f);
	draw_bridge(centre, rim, yaw, IM_COL32(255, 255, 255, 170), 2.f);
}

void editor_mode::turntable_overlay::draw_intent() const
{
	using kind = track_intent::kind;
	switch (editor.m_intent.what)
	{
	case kind::turntable_exit: draw_exit(); break;
	case kind::turntable_fit: draw_fit(); break;
	case kind::turntable_place: draw_place(); break;
	default: break;
	}
}

void editor_mode::turntable_overlay::draw_placing() const
{
	auto const rim{tool.templates[tool.chosen].length * 0.5};
	auto const cursor{editor.cursor_level(tool.centre.y)};
	auto const &io{ImGui::GetIO()};
	auto const dragged{glm::length(glm::vec2{io.MousePos.x, io.MousePos.y} - tool.pressed) >= kDragPixels};
	auto centre{tool.centre};
	auto yaw{tool.yaw};
	if (tool.snap.track != nullptr && false == dragged)
		line_up(tool.snap, rim, centre, yaw);
	else if (dragged && plan_distance(cursor, centre) > 0.5)
		yaw = std::round(heading_of(plan_of(cursor - centre)) * 10.0) / 10.0;
	draw_circle(projection, drawlist, centre, rim, overlay_color::marked, 2.5f);
	draw_bridge(centre, rim, yaw, overlay_color::marked, 3.f);
	if (dragged)
		label(projection, cursor, format("%.1f°", yaw));
}

void editor_mode::draw_turntable_overlay() const
{
	turntable_overlay const overlay{*this};
	auto const &tool{m_turntable};
	overlay.draw_others();
	if (tool.table != nullptr)
		overlay.draw_selected();
	overlay.draw_intent();
	if (tool.placing && tool.chosen >= 0 && tool.chosen < static_cast<int>(tool.templates.size()))
		overlay.draw_placing();
}

namespace
{

// name of the file of the turntable controls of the scenery being edited; empty if it isn't known
std::string controls_name()
{
	if (scene::Layers.empty())
		return {};
	std::string root{scene::Layers.layer(scene::layer_handle{1}).name};
	if (auto const slash{root.find_last_of("/\\")}; slash != std::string::npos)
		root.erase(0, slash + 1);
	if (auto const dot{root.rfind('.')}; dot != std::string::npos)
		root.erase(dot);
	if (root.empty())
		return {};
	return root + "_obrotnice.scm";
}

// true if the track is a turntable which can be turned with a key
bool controllable(TTrack const *Table)
{
	return Table != nullptr && Table->eType == tt_Table && false == Table->m_editorremoved && false == Table->m_paths.empty() && false == Table->name().empty();
}

// the text of the template of a turntable with the name of its track put in, in small letters and with spaces for all the blanks.
// Track: the number of the parameter with the name
std::string template_text(std::string const &File, int const Track, std::string_view const Name)
{
	std::ifstream input{Global.asCurrentSceneryPath + File, std::ios_base::binary};
	std::string events;
	events.assign(std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>());
	events = ToLower(events);
	std::ranges::replace_if(events, [](char const Character) { return Character == '\t' || Character == '\r' || Character == '\n'; }, ' ');
	auto const parameter{std::format("(p{})", Track)};
	auto at{events.find(parameter)};
	while (at != std::string::npos)
	{
		events.replace(at, parameter.size(), Name);
		at = events.find(parameter, at + Name.size());
	}
	return events;
}

// the positions of a turntable set by the angles its include gives, each angle once. First: the index of the first of the Count angles
std::vector<int> set_positions(std::vector<std::string> const &Values, int const First, int const Count)
{
	std::vector<int> slots;
	std::vector<double> seen;
	for (int i = 0; i < Count; ++i)
	{
		if (First + i >= static_cast<int>(Values.size()))
			break;
		if (double angle; numeric(Values[First + i], angle) && std::ranges::none_of(seen, [&](double const Other) { return std::abs(circular(Other - angle)) < 0.01; }))
		{
			seen.push_back(angle);
			slots.push_back(i + 1);
		}
	}
	return slots;
}

// the positions of a turntable which have an event. Slots: those it can have, all there may be with none given; Events: the text of its template
std::vector<int> turned_positions(std::string const &Name, std::vector<int> Slots, std::string_view const Events)
{
	if (Slots.empty())
		for (int position = 1; position <= 64; ++position)
			Slots.push_back(position);
	std::vector<int> positions;
	for (auto const position : Slots)
	{
		// the events of a turntable placed in this session get loaded only with the scenery loaded again
		auto const event{std::format("{}_tor{}", Name, position)};
		if (Events.find(" " + event + " ") != std::string::npos || simulation::Events.FindEvent(event) != nullptr)
			positions.push_back(position);
	}
	return positions;
}

// writes the events which turn a turntable to its next position, or to the previous one
void write_steps(std::ostringstream &Text, std::string const &Name, std::vector<int> const &Positions, bool const Forward)
{
	auto const count{Positions.size()};
	auto const step{std::string{Forward ? "_next" : "_prev"}};
	Text << "event " << Name << step << " multiple 0 " << Name << "_keylock " << Name << "_lock " << Name << "_unlock " << Name << step << '0';
	for (auto const position : Positions)
		Text << ' ' << Name << step << position;
	Text << " condition memcompare * 0 * endevent\r\n";
	// the turntable starts with no position set, the first step takes it to the first one
	Text << "event " << Name << step << "0 multiple 0 " << Name << ' ' << Name << "_tor" << Positions.front() << " condition memcompare * 0 * endevent\r\n";
	for (std::size_t i = 0; i < count; ++i)
	{
		auto const target{Positions[Forward ? (i + 1) % count : (i + count - 1) % count]};
		Text << "event " << Name << step << Positions[i] << " multiple 0 " << Name << ' ' << Name << "_tor" << target << " condition memcompare * " << Positions[i] << " * endevent\r\n";
	}
}

// writes the controls of a turntable. Centres: of all the turntables
void write_controls(std::ostringstream &Text, TTrack const &Table, std::vector<int> const &Positions, std::vector<glm::dvec3> const &Centres)
{
	auto const &name{Table.name()};
	auto const centre{centre_of(Table)};
	auto const at{format("%.3f %.3f %.3f", centre.x, centre.y, centre.z)};
	Text << "node -1 0 " << name << "_keylock memcell " << at << " none 0 0 none endmemcell\r\n";
	Text << "event " << name << "_lock updatevalues 0 " << name << "_keylock * 1 * endevent\r\n";
	Text << "event " << name << "_unlock updatevalues 1.5 " << name << "_keylock * 0 * endevent\r\n";
	for (auto const forward : {true, false})
		write_steps(Text, name, Positions, forward);
	auto reach{150.0};
	for (auto const &other : Centres)
		if (auto const distance{glm::distance(other, centre)}; distance > 0.5)
			reach = std::min(reach, distance * 0.5);
	Text << "node -1 0 " << name << "_key eventlauncher " << at << ' ' << format("%.1f", reach) << " t 0 " << name << "_next " << name << "_prev end\r\n";
}

// the controls written for this scenery under another name, the file it was copied from, give way to these: with both
// included each turntable would have its events twice. their files stay on the disk, for the scenery they were made for
void drop_other_controls(std::string const &File)
{
	for (std::size_t handle = 1; handle <= scene::Layers.size(); ++handle)
	{
		auto const layer{static_cast<scene::layer_handle>(handle)};
		if (false == scene::Layers.listed(layer) || scene::Layers.layer(layer).removed)
			continue;
		auto name{scene::Layers.layer(layer).name};
		std::ranges::replace(name, '\\', '/');
		if (auto const lower{ToLower(name)}; lower == ToLower(File) || lower.ends_with("/" + ToLower(File)) || false == lower.ends_with("_obrotnice.scm"))
			continue;
		if (controls_file(Global.asCurrentSceneryPath + scene::Layers.layer(layer).name) && scene::Layers.remove(layer))
			WriteLog("Editor: " + name + " left out of the scenery, the turntable controls are in " + File + " now");
	}
}

// true if the scenery includes the file
bool controls_included(std::string const &File)
{
	for (std::size_t handle = 1; handle <= scene::Layers.size(); ++handle)
	{
		auto name{scene::Layers.layer(static_cast<scene::layer_handle>(handle)).name};
		std::ranges::replace(name, '\\', '/');
		if (ToLower(name) == ToLower(File) || ToLower(name).ends_with("/" + ToLower(File)))
			return true;
	}
	return false;
}

}

// the positions of the turntable its include sets; empty if they're set by its template. Events: the text of the template, if it was found
std::vector<int> editor_mode::turntable_slots(TTrack const &Table, std::string &Events)
{
	auto const &name{Table.name()};
	std::vector<int> slots;
	scan_turntables();
	for (scene::instance_handle handle = 1; handle <= scene::Layers.instance_count(); ++handle)
	{
		if (false == slots.empty())
			break;
		if (false == scene::Layers.tracked(handle))
			continue;
		auto const &included{scene::Layers.instance(handle)};
		if (included.removed || included.dead || included.file == nullptr)
			continue;
		auto const kind{std::ranges::find_if(m_turntable.templates, [&](turntable_template const &Template) { return editor_includes::normalized(Template.file) == editor_includes::normalized(*included.file); })};
		if (kind == m_turntable.templates.end() || kind->angles == 0)
			continue;
		std::string target;
		std::vector<std::string> values;
		if (false == editor_includes::parse_directive(scene::Layers.directive(handle), target, values) || kind->track > static_cast<int>(values.size()) || ToLower(values[kind->track - 1]) != name)
			continue;
		Events = template_text(kind->file, kind->track, name);
		slots = set_positions(values, kind->angles - 1, kind->positions);
	}
	return slots;
}

bool editor_mode::turntable_controls(std::vector<std::string> &Rootstatements)
{
	auto const file{controls_name()};
	if (file.empty())
		return false;
	std::ostringstream text;
	auto tables{0};
	std::vector<glm::dvec3> centres;
	for (auto const *table : simulation::Paths.sequence())
		if (controllable(table))
			centres.push_back(centre_of(*table));
	for (auto const *table : simulation::Paths.sequence())
	{
		if (false == controllable(table))
			continue;
		std::string events;
		auto const slots{turntable_slots(*table, events)};
		auto const positions{turned_positions(table->name(), slots, events)};
		if (positions.size() < 2)
			continue;
		++tables;
		write_controls(text, *table, positions, centres);
	}
	if (tables == 0 && false == made_file_there(file))
		return false;
	write_made_file(file, std::string{kControlsHeader} + "\r\n" + text.str());
	drop_other_controls(file);
	if (m_turntable_included || controls_included(file))
		return false;
	Rootstatements.push_back("include " + file + " end");
	return true;
}
