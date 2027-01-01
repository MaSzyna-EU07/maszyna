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
#include "application/editoruilayer.h"
#include "application/editorprojection.h"
#include "application/editormodeshared.h"
#include "application/editormodetrackshared.h"
#include "editor/editorContextClick.hpp"
#include "editor/editorFormat.hpp"
#include "editor/editorGeometry.hpp"
#include "editor/editorSettings.hpp"
#include "editor/editorSwitchStore.hpp"

#include "utilities/Globals.h"
#include "rendering/renderer.h"
#include "world/Track.h"
#include "utilities/utilities.h"
#include "scene/scene.h"
#include "scene/scenelayers.h"
#include "simulation/simulation.h"
#include "utilities/translation.h"

#include "imgui/imgui.h"
#include "imgui/ImGuizmo.h"
#include <algorithm>
#include <unordered_set>
#include <unordered_map>
#include <queue>
#include <deque>
#include <array>
#include <functional>
#include <cctype>
#include <chrono>
#include <cmath>
#include <limits>

namespace
{

using geometry::bezier;
using geometry::plan_of;

float const kHoverPixels{12.0f};
float const kFarHoverPixels{16.0f};
double const kLinesFrom{0.5};
double const kCatenaryHoverRange{1500.0}; // m from the camera: the paths the catenary looks at under the cursor
double const kHoverLabelDelay{0.35}; // s the cursor rests on a path before its data shows up
double const kFocusDistance{25.0};
std::size_t const kSearchLimit{200};
int const kRailCategory{1};

bool viewport_click()
{
	return false == ImGui::GetIO().MouseDownOwned[0];
}

bool rail(TTrack const &Track)
{
	return (Track.iCategoryFlag & 15) == kRailCategory && false == Track.m_editorremoved && Track.visible();
}

double ortho_metres_per_pixel()
{
	auto const height{ImGui::GetIO().DisplaySize.y};
	return Global.EditorOrtho && height > 0.0f ? 2.0 * static_cast<double>(Global.EditorOrthoExtent) / static_cast<double>(height) : 0.0;
}

// the bands of the colouring of the tracks: up to the value, the colour and its label in the legend
struct colour_band
{
	double below;
	ImU32 colour;
	char const *label;
};
double constexpr kBeyond{std::numeric_limits<double>::max()};
ImU32 const kUncoloured{IM_COL32(200, 200, 200, 170)};
double const kColouredReach{1500.0}; // m around the camera in the 3D view
double const kLabelsTo{1.0}; // m a pixel of the top view, farther out the labels of the tracks are left out
std::vector<colour_band> const kRadiusBands{{300.0, IM_COL32(235, 60, 60, 235), "R < 300 m"}, {600.0, IM_COL32(245, 140, 50, 235), "R 300-600 m"}, {1200.0, IM_COL32(240, 220, 60, 235), "R 600-1200 m"},
                                            {3000.0, IM_COL32(110, 210, 80, 235), "R 1200-3000 m"}, {kBeyond, IM_COL32(70, 190, 235, 235), "R > 3000 m"}};
std::vector<colour_band> const kSpeedBands{{40.5, IM_COL32(235, 60, 60, 235), "<= 40 km/h"}, {60.5, IM_COL32(245, 140, 50, 235), "50-60 km/h"}, {80.5, IM_COL32(240, 220, 60, 235), "70-80 km/h"},
                                           {100.5, IM_COL32(110, 210, 80, 235), "90-100 km/h"}, {120.5, IM_COL32(70, 190, 235, 235), "110-120 km/h"}, {kBeyond, IM_COL32(170, 120, 255, 235), "> 120 km/h"}};
std::vector<colour_band> const kGradeBands{{2.0, kUncoloured, "0-2 \xe2\x80\xb0"}, {5.0, IM_COL32(110, 210, 80, 235), "2-5 \xe2\x80\xb0"}, {10.0, IM_COL32(240, 220, 60, 235), "5-10 \xe2\x80\xb0"},
                                           {20.0, IM_COL32(245, 140, 50, 235), "10-20 \xe2\x80\xb0"}, {kBeyond, IM_COL32(235, 60, 60, 235), "> 20 \xe2\x80\xb0"}};

ImU32 band_colour(std::vector<colour_band> const &Bands, double const Value)
{
	for (auto const &band : Bands)
		if (Value < band.below)
			return band.colour;
	return kUncoloured;
}

bool plan_near(bezier const &Curve, glm::dvec2 const &Point, double const Reach)
{
	auto const centre{(plan_of(Curve.p0) + plan_of(Curve.p1) + plan_of(Curve.p2) + plan_of(Curve.p3)) * 0.25};
	auto const radius{std::max({glm::distance(centre, plan_of(Curve.p0)), glm::distance(centre, plan_of(Curve.p1)), glm::distance(centre, plan_of(Curve.p2)), glm::distance(centre, plan_of(Curve.p3))})};
	return glm::distance(centre, Point) <= radius + Reach;
}

// whether the picture of a path on the screen can come nearer to the point than the reach [px]. the path lies in the hull of its four
// control points, and so does its picture while all of them are in front of the camera; with all of them behind it the whole path is
// behind it and not seen, with some of them behind its picture can be anywhere
bool screen_near(screen_projection const &Projection, bezier const &Curve, glm::vec2 const &Point, double const Reach)
{
	glm::vec2 low{std::numeric_limits<float>::max()};
	glm::vec2 high{std::numeric_limits<float>::lowest()};
	auto behind{0};
	for (auto const &corner : {Curve.p0, Curve.p1, Curve.p2, Curve.p3})
	{
		ImVec2 screen;
		if (false == Projection.project(corner, screen))
		{
			++behind;
			continue;
		}
		low = glm::min(low, glm::vec2{screen.x, screen.y});
		high = glm::max(high, glm::vec2{screen.x, screen.y});
	}
	if (behind > 0)
		return behind < 4;
	auto const outside{glm::max(glm::max(low - Point, Point - high), glm::vec2{0.0f})};
	auto const reach{Reach + 1.0}; // a pixel more for the rounding of the projections
	return static_cast<double>(glm::dot(outside, outside)) <= reach * reach;
}

double segment_distance2(glm::vec2 const &Point, glm::vec2 const &A, glm::vec2 const &B, double &T)
{
	auto const ab{B - A};
	auto const length2{glm::dot(ab, ab)};
	T = length2 > 1e-6f ? std::clamp(static_cast<double>(glm::dot(Point - A, ab) / length2), 0.0, 1.0) : 0.0;
	auto const closest{A + ab * static_cast<float>(T)};
	return glm::dot(Point - closest, Point - closest);
}

} // namespace

// the type of a track in words, a tributary kept as a river told by its own name
char const *track_type_name(TTrack const &Track)
{
	switch (Track.eType)
	{
	case tt_Normal: return Track.m_tributary ? "tributary" : "normal";
	case tt_Switch: return "switch";
	case tt_Cross: return "cross";
	case tt_Table: return "turntable";
	case tt_Tributary: return "tributary";
	default: return "unknown type";
	}
}

namespace
{
// how near to the cursor a path has to come [px2]: as told, any distance for the one track asked for
double reach_at_first(TTrack const *Only, float const Pixels, float const hover)
{
	if (Pixels > 0.0f)
		return Pixels * Pixels;
	return Only != nullptr ? std::numeric_limits<double>::max() : hover * hover;
}

// the point of the path nearest to the mouse on the screen; true once it is nearer than the best so far [px2], which it then replaces
bool nearest_on_path(screen_projection const &projection, bezier const &curve, glm::vec2 const &mouse, double &best, glm::dvec3 &nearest)
{
	// most paths of a big scenery are far from the cursor on the screen: told by the four control points, not dozens of points
	if (false == screen_near(projection, curve, mouse, std::sqrt(best)))
		return false;
	bool found{false};
	auto const count{std::clamp(static_cast<int>(curve.plan_length() / 3.0), 6, 64)};
	auto previous{curve.point(0.0)};
	ImVec2 from;
	bool visible{projection.project(previous, from)};
	for (int k = 1; k <= count; ++k)
	{
		auto const next{curve.point(static_cast<double>(k) / count)};
		ImVec2 to;
		bool const shown{projection.project(next, to)};
		if (visible && shown)
		{
			double t;
			auto const distance{segment_distance2(mouse, {from.x, from.y}, {to.x, to.y}, t)};
			if (distance < best)
			{
				best = distance;
				found = true;
				nearest = glm::mix(previous, next, t);
			}
		}
		previous = next;
		from = to;
		visible = shown;
	}
	return found;
}
} // namespace

track_hover editor_mode::track_under_cursor(TTrack const *Only, float const Pixels) const
{
	track_hover result;
	auto const &io{ImGui::GetIO()};
	screen_projection const projection;
	glm::vec2 const mouse{io.MousePos.x, io.MousePos.y};
	auto const metres{ortho_metres_per_pixel()};
	auto const hover{metres >= kLinesFrom ? kFarHoverPixels : kHoverPixels};
	double best{reach_at_first(Only, Pixels, hover)};
	glm::dvec3 origin;
	glm::dvec3 direction;
	projection.ray(io.MousePos, origin, direction);
	bool const cull{metres > 0.0 && Only == nullptr};
	auto const reach{cull ? std::sqrt(best) * metres : 0.0};
	for (auto *track : simulation::Paths.sequence())
	{
		if (track == nullptr || false == rail(*track) || track->m_editorremoved || (Only != nullptr && track != Only))
			continue;
		for (int i = 0; i < static_cast<int>(track->m_paths.size()); ++i)
		{
			bezier const curve{track->m_paths[i]};
			// the catenary works close to the camera: the paths far away aren't looked at (in a big scenery they cost a lot)
			if ((cull && false == plan_near(curve, plan_of(origin), reach)) ||
			    (m_track_tab == track_tab::catenary && glm::distance(curve.point(0.5), glm::dvec3{Global.pCamera.Pos}) > curve.plan_length() * 0.5 + kCatenaryHoverRange))
				continue;
			if (nearest_on_path(projection, curve, mouse, best, result.point))
			{
				result.track = track;
				result.path = i;
			}
		}
	}
	return result;
}

void editor_mode::update_track_hover()
{
	if (typed_meaning() == nullptr)
		m_typed.clear();
	if (bool const blocked{ImGui::GetIO().WantCaptureMouse || mouseHold || m_track_set_using || m_track_box.active || m_input.mouse.button(GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS || m_track_gizmo_using || m_route_dragging || m_extend.active || m_switch.placing ||
	                       m_straights.dragging || m_lay.active};
	    blocked)
	{
		m_hover = {};
		return;
	}
	auto found{track_under_cursor()};
	found.since = found.track == m_hover.track ? m_hover.since : ImGui::GetTime();
	m_hover = found;
}

// the lines of the tracks as they are drawn over the view, all of one kind
struct editor_mode::track_pen
{
	screen_projection const &projection;
	ImDrawList *drawlist;
	double metres;
	track_colouring colouring;
	bool rails;
	ImU32 plain;
	float width;
	std::vector<glm::dvec3> points;

	ImU32 colour_of(segment_data const &path, double const velocity) const
	{
		if (colouring == track_colouring::radius)
		{
			auto const radius{::track_mode::piece_plan_radius(path)};
			return radius >= 0.5 ? band_colour(kRadiusBands, radius) : kUncoloured;
		}
		if (colouring == track_colouring::speed)
			return velocity > 0.0 ? band_colour(kSpeedBands, velocity) : kUncoloured;
		return plain;
	}
	int steps(bezier const &curve) const
	{
		auto const length{curve.plan_length(4)};
		auto const fewest{colouring == track_colouring::grade ? std::clamp(static_cast<int>(length / 10.0), 1, 8) : 1};
		return std::clamp(static_cast<int>(length / std::max(metres, 0.5) / 8.0), fewest, rails ? 128 : 32);
	}
	// both rails of the path
	void draw_rails(bezier const &curve, int const count, double const gauge, ImU32 const colour)
	{
		points.clear();
		for (int k = 0; k <= count; ++k)
			points.push_back(curve.point(static_cast<double>(k) / count));
		auto const half{(gauge + 0.07) * 0.5};
		auto const across = [this, half](std::size_t const K) {
			auto const along{points[std::min(K + 1, points.size() - 1)] - points[K > 0 ? K - 1 : 0]};
			auto const normal{glm::dvec3{-along.z, 0.0, along.x}};
			auto const size{glm::length(normal)};
			return size > 1e-9 ? normal * (half / size) : glm::dvec3{0.0};
		};
		for (auto const side : {-1.0, 1.0})
			for (std::size_t k = 1; k < points.size(); ++k)
				projection.line(drawlist, points[k - 1] + across(k - 1) * side, points[k] + across(k) * side, colour, width);
	}
	// the path as one line, its pieces in the colours of their grades where these are shown
	void draw_line(bezier const &curve, int const count, ImU32 colour) const
	{
		auto previous{curve.point(0.0)};
		for (int k = 1; k <= count; ++k)
		{
			auto const next{curve.point(static_cast<double>(k) / count)};
			if (colouring == track_colouring::grade)
			{
				auto const run{geometry::plan_distance(previous, next)};
				colour = run > 1e-3 ? band_colour(kGradeBands, std::abs(next.y - previous.y) / run * 1000.0) : kUncoloured;
			}
			projection.line(drawlist, previous, next, colour, width);
			previous = next;
		}
	}
	void draw(TTrack const &track, segment_data const &path, bezier const &curve, double const velocity)
	{
		auto const colour{colour_of(path, velocity)};
		auto const count{steps(curve)};
		if (rails && track.fTrackWidth / metres > 6.0)
			draw_rails(curve, count, track.fTrackWidth, colour);
		else
			draw_line(curve, count, colour);
	}
};

void editor_mode::draw_track_lines() const
{
	auto const metres{ortho_metres_per_pixel()};
	auto const colouring{ui()->mode() == nodebank_panel::TRACK ? m_track_colouring : track_colouring::plain};
	// the top view of the rails alone draws them in a colour of their own, as on a plan: both rails where they're apart on the screen.
	// Under the photo drawn over the view the tracks laid would be hidden or dimmed: they're drawn over it zoomed in as well, their
	// rails where they're apart, so the photo and the tracks are seen together
	auto const photo{metres > 0.0 && m_orthophoto.enabled() && false == m_orthophoto.settings().in_scene && m_orthophoto.settings().opacity > 0.0f};
	auto const rails{metres > 0.0 && colouring == track_colouring::plain && (Global.EditorOrthoTracks > 1 || (photo && metres < kLinesFrom))};
	m_track_lines_drawn = 0;
	if (metres < kLinesFrom && colouring == track_colouring::plain && false == rails)
		return;
	auto const &io{ImGui::GetIO()};
	screen_projection const projection;
	glm::dvec2 const centre{Global.pCamera.Pos.x, Global.pCamera.Pos.z};
	auto const reach{Global.EditorOrtho ? 0.5 * metres * std::hypot(static_cast<double>(io.DisplaySize.x), static_cast<double>(io.DisplaySize.y)) : kColouredReach};
	auto width{rails ? std::max(2.0f, static_cast<float>(0.07 / metres)) : 1.5f};
	if (colouring != track_colouring::plain)
		width = 3.0f;
	track_pen pen{projection, ImGui::GetBackgroundDrawList(ImGui::GetMainViewport()), metres, colouring, rails, rails ? EditorSettings.top_rails() : IM_COL32(235, 235, 235, 150), width, {}};
	for (auto const *track : simulation::Paths.sequence())
	{
		if (track == nullptr || false == rail(*track))
			continue;
		auto const velocity{editor_track::velocity(*track)};
		for (auto const &path : track->m_paths)
		{
			bezier const curve{path};
			if (false == plan_near(curve, centre, reach))
				continue;
			++m_track_lines_drawn;
			pen.draw(*track, path, curve, velocity);
		}
	}
}

namespace
{
struct track_label
{
	int rank;
	double order;
	glm::dvec3 point;
	std::string text;
	ImU32 colour;
};

// the screen in cells, the ones the tracks are drawn over marked: a label keeps off them when it can
struct label_grid
{
	static constexpr float cell{8.0f};
	glm::vec2 low;
	glm::vec2 high;
	int columns;
	int rows;
	std::vector<char> covered;

	label_grid(glm::vec2 const &Low, glm::vec2 const &High)
	    : low{Low}, high{High}, columns{std::max(1, static_cast<int>((High.x - Low.x) / cell) + 1)}, rows{std::max(1, static_cast<int>((High.y - Low.y) / cell) + 1)},
	      covered(static_cast<std::size_t>(columns) * rows, 0)
	{
	}
	bool cell_of(float const X, float const Y, int &Column, int &Row) const
	{
		Column = static_cast<int>((X - low.x) / cell);
		Row = static_cast<int>((Y - low.y) / cell);
		return Column >= 0 && Row >= 0 && Column < columns && Row < rows;
	}
	// the cells under a line of the screen marked
	void cover_line(ImVec2 const &previous, ImVec2 const &at)
	{
		auto const steps{std::max(1, static_cast<int>(std::max(std::abs(at.x - previous.x), std::abs(at.y - previous.y)) / cell * 2.0f))};
		for (int step = 0; step <= steps; ++step)
		{
			auto const t{static_cast<float>(step) / steps};
			int column;
			int row;
			if (cell_of(previous.x + (at.x - previous.x) * t, previous.y + (at.y - previous.y) * t, column, row))
				covered[static_cast<std::size_t>(row) * columns + column] = 1;
		}
	}
	int tracks_under(ImVec2 const &From, ImVec2 const &To) const
	{
		int count{0};
		for (int down = 0; From.y + cell * static_cast<float>(down) <= To.y + cell * 0.5f; ++down)
			for (int across = 0; From.x + cell * static_cast<float>(across) <= To.x + cell * 0.5f; ++across)
			{
				auto const y{From.y + cell * static_cast<float>(down)};
				auto const x{From.x + cell * static_cast<float>(across)};
				int column;
				int row;
				if (cell_of(std::min(x, To.x), std::min(y, To.y), column, row))
					count += covered[static_cast<std::size_t>(row) * columns + column];
			}
		return count;
	}
};

// the cells the paths of the track are drawn over marked
void cover_track(label_grid &grid, screen_projection const &projection, TTrack const &track, double const metres)
{
	for (auto const &path : track.m_paths)
	{
		bezier const curve{path};
		auto const count{std::clamp(static_cast<int>(curve.plan_length() / (metres * label_grid::cell)), 2, 256)};
		ImVec2 previous;
		bool known{false};
		for (int k = 0; k <= count; ++k)
		{
			ImVec2 at;
			if (false == projection.project(curve.point(static_cast<double>(k) / count), at))
			{
				known = false;
				continue;
			}
			if (known)
				grid.cover_line(previous, at);
			previous = at;
			known = true;
		}
	}
}

using track_run = std::vector<std::pair<TTrack *, bool>>; // the tracks of a row, each with the flag of being gone along from its start

bool plain_track(TTrack const *Other)
{
	return Other != nullptr && Other->eType == tt_Normal && rail(*Other) && false == Other->m_paths.empty();
}

glm::dvec2 chord_of(TTrack const &Other)
{
	return plan_of(Other.m_paths.front().points[segment_data::point::end] - Other.m_paths.front().points[segment_data::point::start]);
}

double own_turn(TTrack const &Other, bool const Forward)
{
	bezier const curve{Other.m_paths.front()};
	auto const begin{plan_of(curve.first(0.0))};
	auto const finish{plan_of(curve.first(1.0))};
	if (glm::length(begin) < 1e-9 || glm::length(finish) < 1e-9)
		return 0.0;
	auto const turn{geometry::signed_angle(glm::normalize(begin), glm::normalize(finish))};
	return Forward ? turn : -turn;
}

// the radius of the arc, of each arc of a compound one
std::string curve_radii_text(editor_track::curve const &Curve)
{
	std::string text;
	if (Curve.compound && Curve.arcs.size() >= 2)
		for (std::size_t i = 0; i < Curve.arcs.size(); ++i)
			text += format(i == 0 ? "%.0f" : "/%.0f", Curve.arcs[i].radius);
	else
		text += format("%.0f", Curve.radius);
	return text;
}

std::string curve_cants_text(editor_track::curve const &Curve)
{
	std::string text;
	// the arcs of a compound curve kept with its design have each a cant of their own: all shown where they aren't the same
	if (auto const cants{Curve.designed.has_value() && Curve.compound ? alignment::compound_cants(*Curve.designed) : std::vector<double>{}}; std::ranges::any_of(cants, [&cants](double const Cant) { return std::abs(Cant - cants.front()) >= 0.5; }))
		for (std::size_t i = 0; i < cants.size(); ++i)
			text += format(i == 0 ? "  h %.0f" : "/%.0f", cants[i]);
	else if (Curve.cant >= 0.5)
		text += format("  h %.0f", Curve.cant);
	return text;
}

// the curve as the plan reads it: the radius of the arc, of each arc of a compound one, the transition curves and the cant
std::string curve_text(editor_track::curve const &Curve)
{
	if (Curve.designed.has_value() && Curve.designed->spirals)
		return format("2xL %.0f  R %.0f", Curve.transition_in, Curve.radius);
	std::string text{"R "};
	text += curve_radii_text(Curve);
	if (Curve.transition_in >= 0.5 || Curve.transition_out >= 0.5)
		text += std::abs(Curve.transition_in - Curve.transition_out) < 0.5 ? format("  L %.0f", Curve.transition_in) : format("  L %.0f/%.0f", Curve.transition_in, Curve.transition_out);
	text += curve_cants_text(Curve);
	return text;
}

// the point of the row so far along it; the one given for a row of no paths
glm::dvec3 along_row(track_run const &run, glm::dvec3 point, double const Distance)
{
	auto left{Distance};
	for (auto const &[member, forward] : run)
	{
		bezier const piece{member->m_paths.front()};
		auto const span{piece.plan_length()};
		if (left <= span || &member == &run.back().first)
		{
			auto const share{std::clamp(span > 1e-6 ? left / span : 0.5, 0.0, 1.0)};
			point = piece.point(forward ? share : 1.0 - share);
			break;
		}
		left -= span;
	}
	return point;
}

// the labels of the tracks gathered
struct track_labeller
{
	editor_track::straight_tolerance const &tolerance;
	double gauge;
	std::vector<track_label> labels;
	// one label for a curve, from its first transition curve to its last, and one for a row of straights in line, not one for each
	// of their paths: the paths of a curve are pieces of it, a piece of a transition curve has no radius of its own to name
	std::unordered_set<TTrack const *> labelled;

	// the row made longer past one end of the track, as long as each next one belongs with it
	template <typename Belonging> void extend_row(std::deque<std::pair<TTrack *, bool>> &run, TTrack &Track, bool const throughend, Belonging const &Belongs) const
	{
		auto const known = [&run](TTrack const *Other) { return std::ranges::any_of(run, [&](auto const &Member) { return Member.first == Other; }); };
		TTrack const *previous{&Track};
		TTrack *current{throughend ? Track.trNext : Track.trPrev};
		while (plain_track(current) && false == known(current) && false == labelled.contains(current))
		{
			auto const entersatstart{current->trPrev == previous};
			if ((false == entersatstart && current->trNext != previous) || false == Belongs(*current, throughend == entersatstart))
				break;
			if (throughend)
				run.emplace_back(current, entersatstart);
			else
				run.emplace_front(current, false == entersatstart);
			previous = current;
			current = entersatstart ? current->trNext : current->trPrev;
		}
	}
	// the paths joined in a row with the one given, both ways, as long as each next one belongs with it; each with the flag of being
	// gone along from its start
	template <typename Belonging> track_run row(TTrack &Track, Belonging const &Belongs) const
	{
		std::deque<std::pair<TTrack *, bool>> run{{&Track, true}};
		for (auto const throughend : {true, false})
			extend_row(run, Track, throughend, Belongs);
		return {run.begin(), run.end()};
	}
	track_run row_of(TTrack &track, bool const straight) const
	{
		if (straight)
		{
			// the straights in line: the next one parallel to this one, a bend between them is the end of the row
			auto const along{chord_of(track)};
			return row(track, [this, &along](TTrack const &Other, bool) {
				auto const other{chord_of(Other)};
				return editor_track::is_straight(Other, tolerance) && glm::length(along) > 1e-6 && glm::length(other) > 1e-6 &&
				       std::abs(geometry::cross(glm::normalize(along), glm::normalize(other))) < 0.002;
			});
		}
		// the pieces of a curve turning the same way: one turning the other way starts a curve of its own
		auto const side{own_turn(track, true)};
		return row(track, [this, side](TTrack const &Other, bool const Forward) { return false == editor_track::is_straight(Other, tolerance) && own_turn(Other, Forward) * side >= 0.0; });
	}
	void label_switch(TTrack const &track)
	{
		auto text{name_of(track)};
		if (auto const record{switch_store::of(track)})
			text += "  " + switch_store::label(*record);
		labels.emplace_back(0, 0.0, bezier{track.m_paths.front()}.point(0.0), text, IM_COL32(255, 220, 120, 255));
	}
	void label_curve(track_run const &run, glm::dvec3 const &halfway, double const length)
	{
		auto const middle{along_row(run, halfway, length * 0.5)};
		// a track bent by hand, as an S between two points dragged, has no radius to read: its length alone
		editor_track::curve shape;
		if (editor_track::analyse_curve(run, gauge, shape) && shape.radius >= 0.5 && shape.radius <= 50000.0)
		{
			labels.emplace_back(1, shape.radius, middle, curve_text(shape), IM_COL32(235, 235, 235, 240));
			// the tracks of the transition curves told apart from the arc, each transition by a label of its own in its middle; two
			// meeting at the radius are both of the curve
			for (auto const &[transition, at] : {std::pair{shape.transition_in, shape.transition_in * 0.5}, std::pair{shape.transition_out, length - shape.transition_out * 0.5}})
				if (transition >= 0.5 && transition < length)
					labels.emplace_back(2, -transition, along_row(run, halfway, at), format(STR_C("transition L %.0f m"), transition), IM_COL32(150, 205, 255, 235));
		}
		else
			labels.emplace_back(2, -length, middle, format("L %.0f m", length), IM_COL32(235, 235, 235, 240));
	}
	// the label of the straight or of the curve the track belongs to
	void label_row(TTrack &track)
	{
		auto const straight{editor_track::is_straight(track, tolerance)};
		auto const run{row_of(track, straight)};
		double length{0.0};
		for (auto const &[member, forward] : run)
		{
			labelled.insert(member);
			length += bezier{member->m_paths.front()}.plan_length();
		}
		if (length < 0.5)
			return;
		auto const halfway{bezier{track.m_paths.front()}.point(0.5)};
		if (straight)
			labels.emplace_back(2, -length, along_row(run, halfway, length * 0.5), format(STR_C("straight %.0f m"), length), IM_COL32(200, 215, 230, 225));
		else
			label_curve(run, halfway, length);
	}
};

// where the labels go, each where it reads best: beside its track if it's free there, else moved out to the nearest room
struct label_placer
{
	label_grid const &grid;
	std::vector<std::pair<ImVec2, ImVec2>> taken;

	// room for a label of that size in the view, the nearest of it to the point given; false: none
	bool place(ImVec2 const &nearest, float const width, float const height, ImVec2 &from, ImVec2 &to)
	{
		auto const &low{grid.low};
		auto const &high{grid.high};
		constexpr std::array kRings{0.0f, 26.0f, 42.0f, 62.0f, 86.0f, 116.0f, 150.0f};
		int constexpr kDirections{16};
		auto best{std::numeric_limits<float>::max()};
		for (auto const ring : kRings)
			for (int k = 0; k < (ring > 0.0f ? kDirections : 1); ++k)
			{
				auto const angle{static_cast<float>(k) * 2.0f * std::numbers::pi_v<float> / kDirections};
				ImVec2 const middle{nearest.x + std::cos(angle) * ring * 1.6f, nearest.y + std::sin(angle) * ring};
				ImVec2 const a{middle.x - width * 0.5f, middle.y - height * 0.5f};
				ImVec2 const b{middle.x + width * 0.5f, middle.y + height * 0.5f};
				if (a.x < low.x || a.y < low.y || b.x > high.x || b.y > high.y)
					continue;
				if (std::ranges::any_of(taken, [&a, &b](auto const &Rect) { return a.x < Rect.second.x + 4.0f && b.x > Rect.first.x - 4.0f && a.y < Rect.second.y + 2.0f && b.y > Rect.first.y - 2.0f; }))
					continue;
				auto const cost{ring + 5.0f * static_cast<float>(grid.tracks_under(a, b))};
				if (cost < best)
				{
					best = cost;
					from = a;
					to = b;
				}
			}
		if (best == std::numeric_limits<float>::max())
			return false;
		taken.emplace_back(from, to);
		return true;
	}
};

// the label in its place, a line leading back to its track from one moved out
void draw_placed_label(ImDrawList *drawlist, track_label const &label, ImVec2 const &at, ImVec2 const &nearest, ImVec2 const &from, ImVec2 const &to)
{
	if (ImVec2 const middle{(from.x + to.x) * 0.5f, (from.y + to.y) * 0.5f}; std::hypot(middle.x - nearest.x, middle.y - nearest.y) > 1.0f)
	{
		ImVec2 const end{std::clamp(at.x, from.x, to.x), std::clamp(at.y, from.y, to.y)};
		auto const lead{(label.colour & 0x00ffffffu) | (170u << 24)};
		drawlist->AddLine(at, end, lead, 1.0f);
		drawlist->AddCircleFilled(at, 2.5f, lead);
	}
	drawlist->AddRectFilled(from, to, IM_COL32(0, 0, 0, 165), 3.0f);
	drawlist->AddText(ImVec2(from.x + 4.0f, from.y + 2.0f), label.colour, label.text.c_str());
}
} // namespace

void editor_mode::draw_track_labels() const
{
	auto const metres{ortho_metres_per_pixel()};
	if (false == m_track_labels || metres <= 0.0 || metres > kLabelsTo)
		return;
	auto const &io{ImGui::GetIO()};
	screen_projection const projection;
	glm::dvec2 const centre{Global.pCamera.Pos.x, Global.pCamera.Pos.z};
	auto const reach{0.5 * metres * std::hypot(static_cast<double>(io.DisplaySize.x), static_cast<double>(io.DisplaySize.y))};
	auto *drawlist{ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())};
	auto const low{editor_ui::view_min()};
	auto const high{editor_ui::view_max()};
	label_grid grid{low, high};
	track_labeller labeller{m_straights.tolerance, m_route.design.norms.gauge, {}, {}};
	for (auto *track : simulation::Paths.sequence())
	{
		if (track == nullptr || false == rail(*track) || track->m_paths.empty())
			continue;
		if (bezier const first{track->m_paths.front()}; false == plan_near(first, centre, reach))
			continue;
		cover_track(grid, projection, *track, metres);
		if (track->eType == tt_Switch)
			labeller.label_switch(*track);
		else if (false == labeller.labelled.contains(track) && plain_track(track))
			labeller.label_row(*track);
	}
	auto &labels{labeller.labels};
	std::ranges::sort(labels, [](track_label const &A, track_label const &B) { return A.rank != B.rank ? A.rank < B.rank : A.order < B.order; });
	label_placer placer{grid, {}};
	for (auto const &label : labels)
	{
		ImVec2 at;
		if (false == projection.project(label.point, at) || at.x < low.x || at.y < low.y || at.x > high.x || at.y > high.y)
			continue;
		auto const size{ImGui::CalcTextSize(label.text.c_str())};
		auto const width{size.x + 8.0f};
		auto const height{size.y + 4.0f};
		ImVec2 const nearest{at.x, at.y - 10.0f - height * 0.5f};
		ImVec2 from;
		ImVec2 to;
		if (placer.place(nearest, width, height, from, to))
			draw_placed_label(drawlist, label, at, nearest, from, to);
	}
}

void editor_mode::draw_track_legend() const
{
	if (m_track_colouring == track_colouring::plain)
		return;
	auto const *bands{&kGradeBands};
	if (m_track_colouring == track_colouring::radius)
		bands = &kRadiusBands;
	else if (m_track_colouring == track_colouring::speed)
		bands = &kSpeedBands;
	std::vector<std::pair<ImU32, std::string>> rows;
	for (auto const &band : *bands)
		rows.emplace_back(band.colour, band.label);
	if (m_track_colouring == track_colouring::radius)
		rows.emplace_back(kUncoloured, STR("straight"));
	else if (m_track_colouring == track_colouring::speed)
		rows.emplace_back(kUncoloured, STR("no limit"));
	std::array const titles{"", "By the radius", "By the speed", "By the grade"};
	std::string const title{STR_C(titles[static_cast<int>(m_track_colouring)])};
	auto const line{ImGui::GetTextLineHeightWithSpacing()};
	auto const swatch{ImGui::GetTextLineHeight()};
	float width{ImGui::CalcTextSize(title.c_str()).x};
	for (auto const &[colour, label] : rows)
		width = std::max(width, swatch + 6.0f + ImGui::CalcTextSize(label.c_str()).x);
	auto const pad{8.0f};
	// in the bottom right corner, over the profile strip when it's open
	auto const bottom{m_profile.strip_top > editor_ui::view_min().y + 4.0f * line ? std::min(editor_ui::view_max().y, m_profile.strip_top) : editor_ui::view_max().y};
	ImVec2 const to{editor_ui::view_max().x - 12.0f, bottom - 12.0f};
	ImVec2 const from{to.x - width - pad * 2.0f, to.y - pad * 2.0f - line * static_cast<float>(rows.size() + 1)};
	auto *drawlist{ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())};
	drawlist->AddRectFilled(from, to, IM_COL32(0, 0, 0, 170), 4.0f);
	ImVec2 at{from.x + pad, from.y + pad};
	drawlist->AddText(at, IM_COL32(255, 255, 255, 235), title.c_str());
	for (auto const &[rowFirst, rowSecond] : rows)
	{
		at.y += line;
		drawlist->AddRectFilled(ImVec2(at.x, at.y + 2.0f), ImVec2(at.x + swatch, at.y + swatch - 2.0f), rowFirst, 2.0f);
		drawlist->AddText(ImVec2(at.x + swatch + 6.0f, at.y), IM_COL32(235, 235, 235, 235), rowSecond.c_str());
	}
}

void editor_mode::draw_track_hover() const
{
	using kind = track_intent::kind;
	auto const *track{m_hover.track};
	if (track == nullptr || (m_intent.what != kind::select && m_intent.what != kind::box && m_intent.what != kind::straight_set && m_intent.what != kind::pick_style) || m_intent.track != track)
		return;
	screen_projection const projection;
	if (track != selected_track())
	{
		auto *drawlist{ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())};
		for (int i = 0; i < static_cast<int>(track->m_paths.size()); ++i)
		{
			bezier const curve{track->m_paths[i]};
			auto const count{std::clamp(static_cast<int>(curve.plan_length() / 3.0), 6, 64)};
			auto const colour{i == m_hover.path ? IM_COL32(255, 255, 255, 200) : IM_COL32(255, 255, 255, 110)};
			auto previous{curve.point(0.0)};
			for (int k = 1; k <= count; ++k)
			{
				auto const next{curve.point(static_cast<double>(k) / count)};
				projection.line(drawlist, previous, next, colour, i == m_hover.path ? 3.5f : 2.0f);
				previous = next;
			}
		}
	}
}

bool editor_mode::track_gesture_on() const
{
	return mouseHold || m_track_set_using || m_track_box.active || m_input.mouse.button(GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS || m_track_gizmo_using || m_route_dragging || m_extend.active || m_switch.placing || m_straights.dragging || m_straights.tool_mouse ||
	       m_point_drag.active || m_handle_drag.active || m_sweep.dragging || m_turntable.placing || m_signal.placing || m_signal.moving || m_switch.slide.active || catenary_dragging() || m_atp.Grabbing() || ImGuizmo::IsUsing();
}

// what a click would do and the text which tells it; true, for the helpers below to end with
bool editor_mode::offer_click(track_intent &intent, track_intent::kind const What, char const *Action)
{
	intent.what = What;
	intent.action = Action != nullptr ? STR(Action) : std::string{};
	return true;
}

// the same with the key of a command of the table in place of the %s of the text
bool editor_mode::offer_click_keyed(track_intent &intent, track_intent::kind const What, char const *Action, editor_commands::command const Key)
{
	intent.what = What;
	intent.action = format(STR_C(Action), editor_commands::key_text(Key));
	return true;
}

// the helpers of track_intent_at() below: true once a click is known to belong to them
bool editor_mode::tape_intent(track_intent &intent) const
{
	using kind = track_intent::kind;
	intent.position = m_tape.mouse;
	if (m_tape.points.size() == 1)
		return offer_click(intent, kind::measure, "Click: the end of the measure");
	return offer_click_keyed(intent, kind::measure, "Click: the start of the measure. %s or Esc: done", editor_commands::command::tracks_tape);
}

bool editor_mode::lay_intent(track_intent &intent, bool const shift) const
{
	using kind = track_intent::kind;
	auto const &lay{m_lay};
	if (lay.mouse_snap.track != nullptr && (lay.points.empty() || glm::distance(lay.mouse_snap.position, lay.points.front()) > 1.0))
	{
		intent.snap = lay.mouse_snap;
		intent.track = lay.mouse_snap.track;
		intent.position = lay.mouse_snap.position;
		if (auto const diverging{lay.mouse_snap.track->eType == tt_Switch && lay.mouse_snap.point == editor_track::point_ref{1, editor_track::point_kind::end}}; lay.points.empty() && diverging && m_track_layout != track_layout::straight)
			return offer_click(intent, kind::lay_end, "Click: start from this free end, drag: the curve of the switch goes on");
		return offer_click(intent, kind::lay_end, lay.points.empty() ? "Click: start from this free end, drag: lead a track out of it" : "Click: join this end and lay");
	}
	intent.position = lay.mouse;
	if (lay.points.empty())
		if (auto const under{track_under_cursor()}; under.track != nullptr)
		{
			intent.track = under.track;
			intent.path = under.path;
			if (shift)
				return offer_click_keyed(intent, kind::select, "Click: the Parallel tool (%s) with this track", editor_commands::command::tracks_parallel);
			return offer_click_keyed(intent, kind::lay, "Click: start on the ground beside this track. Shift+click: a parallel track to it, %s: a switch into it", editor_commands::command::tracks_switch);
		}
	return offer_click(intent, kind::lay, lay.points.empty() ? "Click: start of the new track" : "Click: lay the track to here");
}

// the tools which take every click while they are on
bool editor_mode::tool_intent(track_intent &intent, glm::dvec3 const &ground, bool const shift)
{
	if (m_tape.active)
		return tape_intent(intent);
	if (m_lay.active)
		return lay_intent(intent, shift);
	if (m_track_tab == track_tab::turntable)
	{
		intent = turntable_intent(ground, shift);
		return true;
	}
	if (m_track_tab == track_tab::catenary)
	{
		catenary_intent(intent);
		return true;
	}
	return false;
}

// the tabs of the station and of the line block
bool editor_mode::srk_intent(track_intent &intent, glm::dvec3 const &ground)
{
	using kind = track_intent::kind;
	if (m_track_tab == track_tab::line_block && m_srk.drawing())
	{
		bool valid{false};
		intent.track = m_hover.track;
		intent.path = m_hover.path;
		intent.position = m_hover.track != nullptr ? m_hover.point : ground;
		intent.action = m_srk.boundary_hover(intent.position, valid);
		intent.what = kind::srk_boundary;
		return true;
	}
	if (m_track_tab == track_tab::station && m_srk.editing_joints())
	{
		bool valid{false};
		intent.track = m_hover.track;
		intent.path = m_hover.path;
		intent.position = m_hover.track != nullptr ? m_hover.point : ground;
		intent.action = m_srk.joint_hover(intent.position, valid);
		intent.what = kind::srk_joint;
		return true;
	}
	// a tool of the station: a track selected opens its station
	if (srk_tab() && m_hover.track != nullptr)
	{
		intent.track = m_hover.track;
		intent.path = m_hover.path;
		intent.position = m_hover.point;
		return offer_click(intent, kind::select, m_hover.track->eType != tt_Normal ? "Click: the station of this switch" : "Click: the station of the switch nearest along this track");
	}
	return false;
}

// the path to read the selected signal picked
bool editor_mode::signal_read_intent(track_intent &intent, bool const shift)
{
	using kind = track_intent::kind;
	if (signal_standing_of(m_signal.selected) == nullptr)
	{
		m_signal.picking_read = false;
		return false;
	}
	intent.track = m_hover.track;
	intent.path = m_hover.path;
	intent.index = shift ? 1 : 0;
	if (m_hover.track == nullptr)
		return offer_click(intent, kind::signal_read, "Click a track to read the signal, Esc: done");
	intent.position = m_hover.point;
	intent.action = signal_read_label(*m_hover.track, m_hover.path, shift);
	intent.what = kind::signal_read;
	return true;
}

bool editor_mode::signals_intent(track_intent &intent, bool const shift)
{
	using kind = track_intent::kind;
	if (m_track_tab != track_tab::signals)
		return false;
	if (m_signal.picking_read && signal_read_intent(intent, shift))
		return true;
	if (auto const hit{signal_hit()}; hit >= 0)
	{
		auto const &standing{m_signal.standing[hit]};
		intent.index = hit;
		intent.position = standing.include.location;
		intent.action = format(STR_C("Click: select the signal %s, drag: move it along the track"), standing.name.c_str());
		intent.what = kind::signal_move;
		return true;
	}
	if (auto const *armed{signal_armed()}; armed != nullptr)
	{
		if (signal_spot spot; m_hover.track != nullptr && signal_spot_at(*m_hover.track, m_hover.path, m_hover.point, cursor_level(m_hover.point.y), 0, 0, *armed, spot))
		{
			signal_snap(spot, *armed);
			intent.track = m_hover.track;
			intent.path = m_hover.path;
			intent.position = spot.position;
			intent.action = signal_intent_label(*armed, spot);
			intent.what = kind::signal_place;
		}
		return true;
	}
	if (m_hover.track != nullptr)
	{
		intent.track = m_hover.track;
		intent.path = m_hover.path;
		intent.position = m_hover.point;
		return offer_click(intent, kind::select, "Click: select");
	}
	return true;
}

// the clicks which mark a point of a path or take the properties of a track: the ATP, the kilometrage, the style
bool editor_mode::marking_intent(track_intent &intent, glm::dvec3 const &ground)
{
	using kind = track_intent::kind;
	if (m_track_tab == track_tab::atp)
	{
		bool valid{false};
		intent.track = m_hover.track;
		intent.path = m_hover.path;
		intent.position = m_hover.track != nullptr ? m_hover.point : ground;
		intent.action = m_atp.Hover(m_hover.track, intent.position, valid);
		intent.what = valid ? kind::atp : kind::none;
		return true;
	}
	if (m_track_tab == track_tab::kilometrage && m_hover.track != nullptr)
	{
		intent.track = m_hover.track;
		intent.path = m_hover.path;
		intent.position = m_hover.point;
		offer_click(intent, kind::kilometrage, "Click: a point of the km here");
		if (auto const km{m_km.readout(m_hover.point)}; false == km.empty())
			intent.action = km + "\n" + intent.action;
		return true;
	}
	if (m_track_style.picking && (m_track_tab == track_tab::path || m_track_tab == track_tab::turnout))
	{
		intent.track = m_hover.track;
		if (m_hover.track != nullptr)
			intent.position = m_hover.point;
		return offer_click(intent, kind::pick_style, m_hover.track != nullptr ? "Click: take the properties of this track" : "Click a track to take its properties, Esc: cancel");
	}
	return false;
}

// a point of the selected track under the cursor: dragged, or a new track led out of a free end
bool editor_mode::point_intent(track_intent &intent, TTrack *selected, editor_track::point_ref const &hit, bool const control) const
{
	using kind = track_intent::kind;
	if (std::string reason; false == editor_track::can_edit_geometry(*selected, reason))
		return false;
	intent.track = selected;
	intent.point = hit;
	intent.position = editor_track::point_position(*selected, hit);
	if (false == editor_track::is_end(hit.kind))
		return offer_click(intent, kind::track_point, "Drag: the control vector, the curve follows");
	if (editor_track::is_connected(*selected, hit))
		return offer_click(intent, kind::track_point, "Drag: the joint, the neighbours follow");
	if (control)
		return offer_click(intent, kind::track_point, "Drag: the end, dropped on a free end it joins it");
	intent.snap.track = selected;
	intent.snap.point = hit;
	intent.snap.position = intent.position;
	auto const diverging{selected->eType == tt_Switch && hit == editor_track::point_ref{1, editor_track::point_kind::end} && m_track_layout != track_layout::straight};
	return offer_click(intent, kind::extend_end, diverging ? "Drag: the curve of the switch goes on; Ctrl+drag: move the end" : "Drag: a new track out of this end, as in laying; Ctrl+drag: move the end");
}

bool editor_mode::path_intent(track_intent &intent, TTrack *selected, bool const shift, bool const control, bool const alt) const
{
	using kind = track_intent::kind;
	if (m_track_tab != track_tab::path)
		return false;
	if (shift && control && m_hover.track != nullptr && rail(*m_hover.track))
	{
		intent.track = m_hover.track;
		intent.position = m_hover.point;
		auto const &preview{track_spread_preview(*m_hover.track)};
		intent.action = format(in_track_set(m_hover.track) ? STR_C("Click: take out the %zu joined paths, %.0f m") : STR_C("Click: add the %zu joined paths, %.0f m"), preview.size(), m_spread.length);
		intent.what = kind::spread;
		return true;
	}
	if (shift && false == gizmo_frame::over())
	{
		intent.track = m_hover.track;
		if (m_hover.track == nullptr)
			return offer_click(intent, kind::box, "Drag: the tracks in a box join the selection");
		return offer_click(intent, kind::box, track_selected(m_hover.track) ? "Click: take out of the selection, drag: a box" : "Click: add to the selection, drag: a box");
	}
	if (auto const hit{track_handle_hit()}; hit.valid() && selected != nullptr && point_intent(intent, selected, hit, control))
		return true;
	if (control && false == alt && m_hover.track != nullptr && false == gizmo_frame::over())
	{
		intent.track = m_hover.track;
		return offer_click(intent, kind::box, track_selected(m_hover.track) ? "Click: take out of the selection" : "Click: add to the selection");
	}
	return false;
}

// a track, or its stretch, onto the common grade line of the route or off it
bool editor_mode::grade_line_intent(track_intent &intent, bool const shift)
{
	using kind = track_intent::kind;
	intent.track = m_hover.track;
	intent.index = shift ? 1 : 0;
	if (m_hover.track == nullptr)
		return offer_click(intent, kind::grade_line_pick, "Click a track: onto the common grade line of the route or off it; Esc: done");
	intent.position = m_hover.point;
	auto const number{route_grade_line()};
	auto const found{m_nmt_state.grade_lines.find(grade_line_key(*m_hover.track))};
	auto const on{number >= 0 && found != m_nmt_state.grade_lines.end() && found->second == number};
	if (shift)
		return offer_click(intent, kind::grade_line_pick, on ? "Click: this track off the common grade line" : "Click: this track onto the common grade line");
	return offer_click(intent, kind::grade_line_pick, on ? "Click: the stretch from switch to switch off the common grade line, Shift: the track only"
	                                                     : "Click: the stretch from switch to switch onto the common grade line, Shift: the track only");
}

bool editor_mode::profile_intent(track_intent &intent, bool const shift)
{
	using kind = track_intent::kind;
	if (m_track_tab == track_tab::profile && m_profile.picking && false == m_profile.route.spans.empty())
		return grade_line_intent(intent, shift);
	if (m_track_tab == track_tab::profile && shift && false == gizmo_frame::over())
	{
		// a box from the empty ground is the route by itself, a click on a track adds it to the route or takes it out
		intent.track = m_hover.track;
		intent.index = m_hover.track == nullptr ? 1 : 0;
		if (m_hover.track == nullptr)
			return offer_click(intent, kind::box, "Drag: the route over the tracks in a box");
		return offer_click(intent, kind::box, track_selected(m_hover.track) ? "Click: take it out of the route, drag: a box" : "Click: add it to the route, drag: a box");
	}
	return false;
}

// an end or the middle of the straight under the cursor, the hit one of the handles
bool editor_mode::straight_handle_intent(track_intent &intent, int const hit)
{
	using kind = track_intent::kind;
	auto const &line{current_straight()};
	std::array const handles = {line.start, line.end, (line.start + line.end) * 0.5};
	intent.index = hit;
	intent.position = handles[hit];
	if (hit == 2)
	{
		auto const offer{straight_parallel_offer(line, {})};
		if (offer.nearby)
		{
			intent.action = format(offer.snaps ? STR_C("Drag: shift the straight sideways — snaps parallel at %.2f m") : STR_C("Drag: shift the straight sideways — close: %.2f m  %.1f°"), offer.spacing, offer.angle);
			intent.what = kind::straight_handle;
			return true;
		}
	}
	return offer_click(intent, kind::straight_handle, hit == 2 ? "Drag: shift the straight sideways" : "Drag: move this end, the curves at it follow");
}

bool editor_mode::straights_intent(track_intent &intent, bool const shift, bool const control, bool const alt)
{
	using kind = track_intent::kind;
	if (m_track_tab != track_tab::straights)
		return false;
	auto const &line{current_straight()};
	if (alt)
	{
		intent.track = m_hover.track;
		if (m_hover.track != nullptr)
			offer_click(intent, kind::straight_set, "Click: move this straight together with the others");
		return true;
	}
	if (control && false == line.tracks.empty())
		return offer_click(intent, kind::straight_break, "Press: break the straight here, drag to turn the rest");
	if (shift && false == line.tracks.empty())
		return offer_click(intent, kind::detour, "Click: next point of the shift around an obstacle");
	if (m_straights.tool == 0)
		if (auto const hit{straight_handle_hit()}; hit >= 0)
			return straight_handle_intent(intent, hit);
	return false;
}

// the trace of the route on the photo, then its vertices and the grips of its curves
bool editor_mode::route_intent(track_intent &intent, bool const control) const
{
	using kind = track_intent::kind;
	if (m_route.trace.active && route_active())
	{
		intent.index = route_trace_hit();
		if (control && intent.index >= 0)
		{
			intent.position = m_route.trace.points[intent.index];
			return offer_click(intent, kind::route_trace, "Click: take this point out");
		}
		intent.index = -1;
		intent.position = route_trace_cursor();
		return offer_click(intent, kind::route_trace, m_route.trace.points.empty() ? "Click: a point in the middle of the track on the photo. Enter: apply, Esc: drop" : "Click: one more point, the curve follows. Ctrl+click: take a point out");
	}
	if (int vertex, grip; route_hit(vertex, grip))
	{
		intent.index = vertex >= 0 ? vertex : grip;
		intent.position = vertex >= 0 ? route_vertex_position(vertex) : alignment::evaluate(m_route.result, m_route.result.vertex_chainages[grip]).position;
		return offer_click(intent, vertex >= 0 ? kind::route_vertex : kind::route_grip, vertex >= 0 ? "Drag: move this vertex, the curve follows" : "Drag: the radius of this curve");
	}
	return false;
}

// a tool of the straights armed: the break of the straight or the start of the shift
bool editor_mode::straight_tool_intent(track_intent &intent, glm::dvec3 const &ground)
{
	using kind = track_intent::kind;
	if (m_track_tab == track_tab::straights)
	{
		auto const &line{current_straight()};
		if (m_straights.tool != 0 && false == line.tracks.empty())
		{
			intent.position = line.start + glm::dvec3{line.direction.x, line.grade, line.direction.y} * std::clamp(line.along(ground), 0.0, line.length);
			return offer_click(intent, kind::straight_tool, m_straights.tool == 1 ? "Press: break the straight here, drag to turn the rest" : "Click: start of the shift");
		}
	}
	return false;
}

// a switch under the cursor, slid along its track
bool editor_mode::switch_slide_intent(track_intent &intent) const
{
	using kind = track_intent::kind;
	using enum editor_track_tab;
	if ((m_track_tab == turnout || m_track_tab == path) && m_hover.track != nullptr && switch_slides(*m_hover.track))
	{
		intent.track = m_hover.track;
		intent.path = m_hover.path;
		intent.position = m_hover.point;
		// one bent into a curve slides along the curve
		if (auto const bent{m_hover.track->eType == tt_Switch && m_hover.track->m_paths.size() == 2 && geometry::has_controls(m_hover.track->m_paths.front())}; bent)
			return offer_click(intent, kind::switch_slide, m_track_tab == path ? "Click: select this switch, drag: slide it along the curve" : "Click: edit this switch, drag: slide it along the curve");
		return offer_click(intent, kind::switch_slide, m_track_tab == path ? "Click: select this switch, drag: slide it along the straight" : "Click: edit this switch, drag: slide it along the straight");
	}
	return false;
}

// a switch placed: going on from an end of another one, on a track or by a free end
bool editor_mode::switch_intent(track_intent &intent, glm::dvec3 const &ground, TTrack *selected)
{
	using kind = track_intent::kind;
	// a switch armed, at a free end of a switch, P4 of its diverging track or the end of its main one: the switch goes on from there at
	// once, as from the free end of a plain track
	if (m_track_tab == track_tab::turnout && m_hover.track != nullptr && m_hover.track->eType == tt_Switch && free_switch_offered())
		if (auto const end{free_switch_end(ground)}; end.track == m_hover.track && geometry::plan_distance(end.position, ground) <= 3.0)
		{
			intent.position = end.position;
			return offer_click(intent, kind::switch_free, "Press and drag: a switch going on from this end of the switch, sideways its side");
		}
	if (switch_slide_intent(intent))
		return true;
	if (selected != nullptr && false == selected->m_paths.empty())
	{
		glm::dvec3 point;
		if (switch_reach(cursor_level(selected->m_paths.front().points[segment_data::point::start].y), point))
		{
			intent.track = selected;
			intent.position = point;
			return offer_click(intent, kind::switch_at, "Press and drag: a switch here, along sets its direction, sideways its side");
		}
	}
	// a press on another plain track takes it for the switch at once, with no click to select it first; a click only selects it
	if (m_track_tab == track_tab::turnout && m_switch.armed >= 0 && m_hover.track != nullptr && m_hover.track != selected && m_hover.track->eType == tt_Normal &&
	    false == m_hover.track->m_paths.empty())
	{
		intent.track = m_hover.track;
		intent.path = m_hover.path;
		intent.position = m_hover.point;
		return offer_click(intent, kind::switch_at, "Press and drag: a switch on this track, along sets its direction, sideways its side. Click: select the track");
	}
	// a press on the ground by a free end within reach lays a switch going on from it; with no track near, none
	if (m_hover.track == nullptr && free_switch_offered())
		if (auto const end{free_switch_end(ground)}; end.track != nullptr)
		{
			intent.position = end.position;
			return offer_click(intent, kind::switch_free, "Press and drag: a switch going on from this free end, sideways its side");
		}
	return false;
}

bool editor_mode::fouling_intent(track_intent &intent)
{
	using kind = track_intent::kind;
	if (m_track_tab == track_tab::lineside && m_fouling.tab().open)
		if (auto const hit{m_fouling.hit()}; hit.has_value())
		{
			intent.index = hit->first;
			intent.path = hit->second ? 1 : 0;
			intent.position = m_fouling.position_of(*hit);
			return offer_click(intent, kind::fouling, hit->second ? "Click: move this W17 to its place" : "Click: put the W17 here");
		}
	return false;
}

// the track under the cursor selected for the tool of the tab
bool editor_mode::hover_intent(track_intent &intent) const
{
	using kind = track_intent::kind;
	if (m_hover.track == nullptr)
		return false;
	intent.track = m_hover.track;
	intent.path = m_hover.path;
	intent.position = m_hover.point;
	using enum editor_track_tab;
	switch (m_track_tab)
	{
	case straights:
	case route: return offer_click(intent, kind::select, m_hover.track->eType != tt_Switch && editor_track::is_straight(*m_hover.track, m_straights.tolerance) ? "Click: the whole straight through this track" : "Click: the curve of this track with its straights");
	case turnout:
		if (m_hover.track->eType == tt_Switch)
			return offer_click(intent, kind::select, "Click: edit this switch");
		return offer_click(intent, kind::select, m_switch.armed < 0 ? "Click: choose this track, then the type of the switch" : "Click: choose this track, then press and drag on it for the switch");
	case profile: return offer_click(intent, kind::select, "Click: the grade line of the whole line through this track; Shift: the route between the tracks");
	case lineside: return offer_click(intent, kind::select, "Click: the line the posts go along");
	case parallel: return offer_click(intent, kind::select, "Click: the straight the new track goes beside");
	default: return offer_click(intent, kind::select, "Click: select");
	}
}

editor_mode::track_intent editor_mode::track_intent_at(int const Mods)
{
	using kind = track_intent::kind;
	track_intent intent;
	// a switch being clicked off the view for the template editor takes the mouse: no tool offers anything meanwhile
	if (ImGui::GetIO().WantCaptureMouse || (m_switch_designer.open && m_switch_designer.picking))
		return intent;
	glm::dvec3 const ground{cursor_ground()};
	intent.position = ground;
	bool const shift{(Mods & GLFW_MOD_SHIFT) != 0};
	bool const control{(Mods & GLFW_MOD_CONTROL) != 0};
	bool const alt{(Mods & GLFW_MOD_ALT) != 0};
	auto *selected{selected_track()};

	// the first of them which the click belongs to
	if (tool_intent(intent, ground, shift) || srk_intent(intent, ground) || signals_intent(intent, shift) || marking_intent(intent, ground) ||
	    path_intent(intent, selected, shift, control, alt) || profile_intent(intent, shift) || straights_intent(intent, shift, control, alt) || route_intent(intent, control))
		return intent;
	if (gizmo_frame::over())
	{
		offer_click(intent, kind::gizmo, nullptr);
		return intent;
	}
	if (straight_tool_intent(intent, ground) || switch_intent(intent, ground, selected) || fouling_intent(intent) || hover_intent(intent))
		return intent;
	// a drag on the empty ground selects the tracks in a box, a click there clears the selection
	if (m_track_tab == track_tab::path && false == alt)
	{
		intent.index = 1;
		intent.what = kind::box;
	}
	return intent;
}

void editor_mode::update_track_intent()
{
	using kind = track_intent::kind;
	if (track_gesture_on())
	{
		m_intent = {};
		return;
	}
	auto const &io{ImGui::GetIO()};
	m_intent = track_intent_at((io.KeyShift ? GLFW_MOD_SHIFT : 0) | (io.KeyCtrl ? GLFW_MOD_CONTROL : 0) | (io.KeyAlt ? GLFW_MOD_ALT : 0));
	switch (m_intent.what)
	{
	case kind::none:
	case kind::gizmo: break;
	case kind::track_point:
	case kind::straight_handle:
	case kind::route_vertex:
	case kind::route_grip: ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeAll); break;
	case kind::box:
		if (m_intent.track != nullptr)
			ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
		break;
	default: ImGui::SetMouseCursor(ImGuiMouseCursor_Hand); break;
	}
}

void editor_mode::tape_update()
{
	auto &tape{m_tape};
	if (false == tape.active || ImGui::GetIO().WantCaptureMouse)
		return;
	glm::vec2 const cursor{ImGui::GetIO().MousePos.x, ImGui::GetIO().MousePos.y};
	auto const ground{cursor_ground()};
	if (auto const end{snap_free_end(ground, cursor, nullptr, kRailCategory, {})}; end.track != nullptr)
		tape.mouse = end.position;
	else if (auto const under{track_under_cursor()}; under.track != nullptr)
		tape.mouse = under.point;
	else
		tape.mouse = ground;
}

std::string editor_mode::tape_readout() const
{
	auto const &tape{m_tape};
	if (tape.points.empty())
		return {};
	auto const &from{tape.points.front()};
	auto const &to{tape.points.size() >= 2 ? tape.points[1] : tape.mouse};
	auto const plan{geometry::plan_distance(from, to)};
	auto const rise{to.y - from.y};
	auto azimuth{glm::degrees(std::atan2(to.x - from.x, to.z - from.z))};
	if (azimuth < 0.0)
		azimuth += 360.0;
	auto text{format(STR_C("%.2f m in plan, %.2f m in space"), plan, glm::distance(from, to))};
	text += "\n" + format(STR_C("height %+.2f m"), rise) + (plan > 0.01 ? format(STR_C("   grade %+.1f per mille"), rise / plan * 1000.0) : std::string{});
	text += "\n" + format(STR_C("azimuth %.1f deg"), azimuth);
	if (tape.points.size() >= 2)
		text += "\n" + format(STR_C("Click: a new measure. %s or Esc: done"), editor_commands::key_text(editor_commands::command::tracks_tape));
	return text;
}

void editor_mode::draw_tape() const
{
	auto const &tape{m_tape};
	if (false == tape.active)
		return;
	screen_projection const projection;
	auto *drawlist{ImGui::GetForegroundDrawList(ImGui::GetMainViewport())};
	auto const colour{IM_COL32(255, 230, 60, 255)};
	std::vector<glm::dvec3> points{tape.points};
	if (points.size() < 2)
		points.push_back(tape.mouse);
	for (std::size_t i = 0; i + 1 < points.size(); ++i)
		projection.line(drawlist, points[i], points[i + 1], colour, 2.0f);
	for (auto const &point : points)
	{
		ImVec2 screen;
		if (projection.project(point, screen))
		{
			drawlist->AddCircleFilled(screen, 4.0f, colour);
			drawlist->AddCircle(screen, 7.0f, IM_COL32(0, 0, 0, 200), 12, 1.5f);
		}
	}
}

// a point of the tape; the third one starts a new measurement
void editor_mode::press_measure()
{
	if (m_tape.points.size() >= 2)
		m_tape.points.clear();
	m_tape.points.push_back(m_tape.mouse);
}

// a point of the trace of the route taken away or added
void editor_mode::press_route_trace(track_intent const &Intent)
{
	if (Intent.index >= 0)
		m_route.trace.points.erase(m_route.trace.points.begin() + Intent.index);
	else
		m_route.trace.points.push_back(Intent.position);
	route_trace_fit();
}

// a point of the track being laid, once the press is known to have hit the view
void editor_mode::press_lay()
{
	GfxRenderer->Pick_Node_Callback([this](scene::basic_node * /*node*/) {
		if (viewport_click())
			lay_click();
	});
}

// the track in or out of the set of straights
void editor_mode::press_straight_set(TTrack *hovered)
{
	GfxRenderer->Pick_Node_Callback([this, hovered](scene::basic_node *node) {
		auto *track{hovered != nullptr ? hovered : dynamic_cast<TTrack *>(node)};
		if (viewport_click() && track != nullptr)
			toggle_straight_set(*track);
	});
}

// the drag which places a switch on the track
void editor_mode::press_switch_at(track_intent const &Intent)
{
	// the press took a track not selected for the switch: let go with no drag it only selects the track
	if (Intent.track != nullptr && Intent.track != selected_track())
		select_track(Intent.track);
	auto const &io{ImGui::GetIO()};
	m_switch.pressed_at = {io.MousePos.x, io.MousePos.y};
	start_switch_placement();
}

// the switch taken to be slid along its track
void editor_mode::press_switch_slide(track_intent const &Intent)
{
	if (Intent.track != nullptr)
	{
		if (m_track_tab == track_tab::path)
			m_track_set.clear();
		select_track(Intent.track);
		switch_slide_start(*Intent.track);
	}
}

// a marker of a fouling point standing wrong moved to its place, or one put where there is none
void editor_mode::press_fouling(track_intent const &Intent)
{
	if (Intent.path == 1)
		m_fouling.fix(Intent.index);
	else
		m_fouling.place(Intent.index);
}

void editor_mode::track_press(track_intent const &Intent)
{
	using kind = track_intent::kind;
	switch (Intent.what)
	{
	case kind::measure: press_measure(); return;
	case kind::route_trace: press_route_trace(Intent); return;
	case kind::lay_end:
		if (m_lay.points.empty() && start_extend(Intent.snap))
			return;
		[[fallthrough]];
	case kind::lay: press_lay(); return;
	case kind::sweep: sweep_press(); return;
	case kind::box: start_track_box(Intent.index == 1); return;
	case kind::pick_style:
		if (Intent.track != nullptr)
			copy_track_style(*Intent.track);
		return;
	case kind::grade_line_pick:
		if (Intent.track != nullptr)
			grade_line_pick(*Intent.track, Intent.index == 1);
		return;
	case kind::spread:
		if (Intent.track != nullptr)
			track_spread_apply(*Intent.track);
		return;
	case kind::track_point: point_drag_start(Intent.point); return;
	case kind::gizmo: return;
	case kind::straight_set: press_straight_set(Intent.track); return;
	case kind::straight_break: start_straight_gesture(1); return;
	case kind::detour: add_detour_point(); return;
	case kind::straight_tool:
		if (m_straights.tool == 1)
			start_straight_gesture(1);
		else
			place_straight_tool();
		return;
	case kind::straight_handle:
		m_straights.handle = Intent.index;
		handle_drag_start(Intent.position);
		return;
	case kind::route_vertex:
		m_route.vertex = Intent.index;
		m_route.grip = -1;
		handle_drag_start(Intent.position);
		return;
	case kind::route_grip:
		m_route.vertex = -1;
		m_route.grip = Intent.index;
		handle_drag_start(Intent.position);
		return;
	case kind::switch_at: press_switch_at(Intent); return;
	case kind::switch_free:
	{
		auto const &io{ImGui::GetIO()};
		m_switch.pressed_at = {io.MousePos.x, io.MousePos.y};
		start_free_switch(Intent.position);
		return;
	}
	case kind::kilometrage:
		if (Intent.track != nullptr)
			m_km.pick(*Intent.track, Intent.position);
		return;
	case kind::srk_boundary: m_srk.boundary_click(); return;
	case kind::srk_joint: m_srk.joint_click(); return;
	case kind::atp: m_atp.Click(); return;
	case kind::fouling: press_fouling(Intent); return;
	case kind::extend_end:
		if (false == start_extend(Intent.snap))
			point_drag_start(Intent.snap.point);
		return;
	case kind::turntable_place:
	case kind::turntable_exit:
	case kind::turntable_fit: turntable_press(Intent); return;
	case kind::signal_place:
	case kind::signal_move: signal_press(Intent); return;
	case kind::catenary: catenary_press(Intent); return;
	case kind::signal_read:
		if (Intent.track != nullptr)
			signal_read_pick(*Intent.track, Intent.path, Intent.index == 1);
		return;
	case kind::switch_slide: press_switch_slide(Intent); return;
	case kind::select:
	case kind::none: track_click_select(Intent.track); return;
	}
}

void editor_mode::track_click_select(TTrack *Hovered)
{
	GfxRenderer->Pick_Node_Callback([this, Hovered](scene::basic_node *node) {
		if (false == viewport_click())
			return;
		auto *track{Hovered != nullptr ? Hovered : dynamic_cast<TTrack *>(node)};
		if (m_track_tab == track_tab::path)
		{
			m_track_set.clear();
			if (track == nullptr)
			{
				m_node = nullptr;
				m_track_point = {};
				ui()->set_node(nullptr);
				return;
			}
		}
		select_track(track != nullptr ? track : node);
		if (lay_tab() && track != nullptr)
			show_track_tab(track_tab::parallel);
	});
}

// the mark in the view where the press would act
void editor_mode::draw_intent_mark(track_intent const &intent, ImDrawList *drawlist, ImVec2 const &at)
{
	using kind = track_intent::kind;
	switch (intent.what)
	{
	case kind::track_point:
	case kind::straight_handle:
	case kind::route_vertex:
	case kind::route_grip: drawlist->AddCircle(at, 13.0f, overlay_color::marked, 24, 2.5f); break;
	case kind::switch_at:
	case kind::switch_free:
	case kind::straight_tool:
		drawlist->AddCircleFilled(at, 4.0f, overlay_color::grip);
		drawlist->AddCircle(at, 11.0f, overlay_color::grip, 20, 2.0f);
		break;
	case kind::lay_end:
	case kind::extend_end:
	case kind::turntable_fit: drawlist->AddCircleFilled(at, 5.0f, IM_COL32(255, 60, 255, 255)); break;
	case kind::turntable_exit: drawlist->AddCircle(at, 11.0f, overlay_color::grip, 20, 2.0f); break;
	case kind::lay:
	case kind::route_trace: drawlist->AddCircle(at, 6.0f, IM_COL32(255, 255, 255, 200), 12, 1.5f); break;
	default: break;
	}
}

// the data of the track the cursor rests on: its name and type, and what its path is like at the cursor
std::string editor_mode::hover_details(TTrack const *track) const
{
	std::string details;
	auto const &path{track->m_paths[std::min<std::size_t>(m_hover.path, track->m_paths.size() - 1)]};
	// the horizontal profile tells of the shape alone, not of the track
	if (track_plan_tab())
	{
		auto const radius{::track_mode::piece_plan_radius(path)};
		return radius >= 0.5 ? format("R %.0f m", radius) : std::string{STR_C("straight")};
	}
	details = name_of(*track);
	details += "\n" + std::string{STR_C(track_type_name(*track))};
	if (track->eType == tt_Switch)
		details += m_hover.path == 0 ? STR(" (main)") : STR(" (branch)");
	bezier const curve{path};
	details += format("   L %.1f m", curve.plan_length());
	auto const radius{::track_mode::piece_plan_radius(path)};
	details += radius >= 0.5 ? format("   R %.0f m", radius) : std::string{"   "} + STR_C("straight");
	auto const velocity{editor_track::velocity(*track)};
	details += velocity > 0.0 ? format("   V %.0f km/h", velocity) : std::string{};
	double nearest{std::numeric_limits<double>::max()};
	double bestAt{0.0};
	for (int k = 0; k <= 64; ++k)
		if (auto const distance{geometry::plan_distance(curve.point(k / 64.0), m_hover.point)}; distance < nearest)
		{
			nearest = distance;
			bestAt = k / 64.0;
		}
	auto const tangent{curve.first(bestAt)};
	if (auto const run{glm::length(plan_of(tangent))}; run > 1e-9)
		details += "\n" + format(STR_C("grade %+.1f per mille"), tangent.y / run * 1000.0);
	if (auto const roll{std::max(std::abs(path.rolls[0]), std::abs(path.rolls[1]))}; roll > 1e-3f)
		details += format(STR_C("   cant %.0f mm"), 1500.0 * std::sin(glm::radians(static_cast<double>(roll))));
	return details;
}

void editor_mode::draw_track_intent() const
{
	using kind = track_intent::kind;
	auto const &intent{m_intent};
	auto const &io{ImGui::GetIO()};
	if (intent.what == kind::none || intent.what == kind::gizmo || io.WantCaptureMouse)
		return;
	screen_projection const projection;
	auto *drawlist{ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())};
	if (ImVec2 at; projection.project(intent.position, at))
		draw_intent_mark(intent, drawlist, at);
	if (intent.action.empty() || false == track_readout().empty())
		return;
	std::string details;
	if (auto const *track{m_hover.track}; intent.what == kind::select && track != nullptr && track == intent.track && ImGui::GetTime() - m_hover.since >= kHoverLabelDelay)
		details = hover_details(track);
	auto *foreground{ImGui::GetForegroundDrawList(ImGui::GetMainViewport())};
	auto const actionsize{ImGui::CalcTextSize(intent.action.c_str())};
	auto const detailsize{details.empty() ? ImVec2(0.0f, 0.0f) : ImGui::CalcTextSize(details.c_str())};
	ImVec2 const size{std::max(actionsize.x, detailsize.x), actionsize.y + (details.empty() ? 0.0f : detailsize.y + 4.0f)};
	// by the cursor in the 3d view: where it would run over the windows beside the view it goes to the other side of the cursor
	auto const low{editor_ui::view_min()};
	auto const high{editor_ui::view_max()};
	ImVec2 position{io.MousePos.x + 18.0f, io.MousePos.y + 18.0f};
	if (position.x + size.x + 10.0f > high.x)
		position.x = std::max(low.x + 10.0f, io.MousePos.x - 18.0f - size.x);
	if (position.y + size.y + 10.0f > high.y)
		position.y = std::max(low.y + 10.0f, io.MousePos.y - 18.0f - size.y);
	foreground->AddRectFilled(ImVec2(position.x - 6.0f, position.y - 4.0f), ImVec2(position.x + size.x + 6.0f, position.y + size.y + 4.0f), IM_COL32(0, 0, 0, 170), 4.0f);
	foreground->AddText(position, overlay_color::marked, intent.action.c_str());
	if (false == details.empty())
		foreground->AddText(ImVec2(position.x, position.y + actionsize.y + 4.0f), IM_COL32(255, 255, 255, 235), details.c_str());
}

void editor_mode::track_context_press()
{
	auto &context{m_track_context};
	auto const &io{ImGui::GetIO()};
	context.armed = m_hover.track != nullptr;
	context.target = m_hover;
	context.pressed = std::chrono::steady_clock::now();
	context.angle = Camera.Angle;
	context.mouse = {io.MousePos.x, io.MousePos.y};
}

void editor_mode::track_context_release()
{
	auto &context{m_track_context};
	if (false == context.armed)
		return;
	context.armed = false;
	// the menu of the tracks goes by the time and the turn of the camera alone, as it did before the card
	if (editor_context::IsClick({std::chrono::steady_clock::now() - context.pressed, glm::length(Camera.Angle - context.angle), 0.0}))
		context.pending = true;
}

void editor_mode::split_track_at(TTrack &Track, glm::dvec3 const &Point, bool const gradeBreak)
{
	auto const parameter{editor_track::nearest_parameter(Track, Point)};
	auto const before{editor_track::capture(Track)};
	auto *created{editor_track::split_path(Track, parameter)};
	if (created != nullptr && false == gradeBreak)
	{
		// the track split where it is, its plan and its heights as they were
		push_track_snapshot({{&Track, before}}, {created});
		straight_refresh();
	}
	else if (created != nullptr)
	{
		// a break of the grade, as a point of a road: the point between the two takes the height of the ground and the ballast
		// there, each of them an even grade from its other end up to it
		auto const &path{Track.m_paths.front()};
		auto const joint{path.points[segment_data::point::end]};
		auto const height{bed_height(joint, geometry::plan_of(geometry::bezier{path}.first(1.0)), &Track)};
		auto const none{std::numeric_limits<double>::quiet_NaN()};
		auto const unknown = [](std::vector<glm::dvec3> const &Points, std::vector<glm::dvec2> const &) { return std::vector<double>(Points.size(), std::numeric_limits<double>::quiet_NaN()); };
		for (auto *part : {&Track, created})
		{
			std::vector<segment_data> pieces{part->m_paths.front()};
			auto &points{pieces.front().points};
			points[part == &Track ? segment_data::point::end : segment_data::point::start].y = height;
			ground_follow::follow(pieces, {points[segment_data::point::start].y, none, points[segment_data::point::end].y, none}, unknown);
			part->m_paths.front() = pieces.front();
		}
		editor_track::commit({&Track, created});
		push_track_snapshot({{&Track, before}}, {created});
		straight_refresh();
	}
}

void editor_mode::focus_track(TTrack &Track, int const Path, glm::dvec3 const &Point)
{
	auto const &path{Track.m_paths[std::min<std::size_t>(std::max(Path, 0), Track.m_paths.size() - 1)]};
	bezier const curve{path};
	glm::dvec3 look{curve.first(std::clamp(editor_track::nearest_parameter(Track, Point), 0.0, 1.0))};
	look.y = 0.0;
	look = glm::length(look) > 1e-6 ? glm::normalize(look) : glm::dvec3(0.0, 0.0, 1.0);
	if (glm::dot(Camera.Pos - Point, look) > 0.0)
		look = -look;
	look = glm::normalize(look - glm::dvec3(0.0, 0.25, 0.0));
	fly_to(Point, look, kFocusDistance);
}

// the tracks of the scenery alike in one property selected
void editor_mode::render_context_alike(TTrack *track)
{
	auto const alike{ImGui::BeginMenu(STR_C("Select alike"))};
	item_tooltip("Selects all the tracks of the scenery which have one property the same as the track clicked");
	if (alike)
	{
		std::array const keys = {"rails", "trackbed", "speed", "environment", "circuits"};
		std::array const labels = {"The same rails", "The same trackbed", "The same speed", "The same environment", "The same track circuits"};
		for (std::size_t i = 0; i < std::size(keys); ++i)
		{
			if (ImGui::MenuItem(STR_C(labels[i])))
			{
				auto const found{similar_tracks(track_property_index(keys[i]), std::array{track})};
				select_tracks(found);
				ui()->set_status(format(STR_P("%s: %d track selected in the scenery", "%s: %d tracks selected in the scenery", static_cast<long long>(found.size())), STR_C(labels[i]), static_cast<int>(found.size())), false);
			}
			item_tooltip("Selects all the tracks of the scenery which have this the same as the track clicked; their number shows in the status bar");
		}
		ImGui::EndMenu();
	}
}

// the tools the menu opens at the point clicked
void editor_mode::render_context_tools(TTrack *track, glm::dvec3 const &point, bool const normal)
{
	if (ImGui::MenuItem(STR_C("Switch"), editor_commands::key_text(editor_commands::command::tracks_switch), false, normal || track->eType == tt_Switch))
	{
		select_track(track);
		show_track_tab(track_tab::turnout);
	}
	ui::command_tooltip(editor_commands::command::tracks_switch);
	if (track->eType == tt_Switch && track->SwitchExtension != nullptr)
	{
		if (ImGui::MenuItem(STR_C("Throw it over"), editor_commands::key_text(editor_commands::command::tracks_throw_switch)))
			throw_switch(*track);
		ui::command_tooltip(editor_commands::command::tracks_throw_switch);
	}
	if (ImGui::MenuItem(STR_C("Horizontal profile"), editor_commands::key_text(editor_commands::command::tracks_plan), false, normal))
	{
		select_track(track);
		show_track_tab(track_tab::straights);
	}
	ui::command_tooltip(editor_commands::command::tracks_plan);
	if (ImGui::MenuItem(STR_C("Parallel track"), editor_commands::key_text(editor_commands::command::tracks_parallel), false, normal))
	{
		select_track(track);
		show_track_tab(track_tab::parallel);
	}
	ui::command_tooltip(editor_commands::command::tracks_parallel);
	if (ImGui::MenuItem(STR_C("Place a vehicle here")))
	{
		show_track_tab(track_tab::lineside);
		m_vehicle.start(*track, point);
	}
	item_tooltip("Opens the lineside tools to place a vehicle on this track at the point clicked");
	if (ImGui::MenuItem(STR_C("Hectometre posts from here")))
	{
		show_track_tab(track_tab::lineside);
		m_hekto.start(*track, point);
	}
	item_tooltip("Opens the lineside tools to put the hectometre posts along the line, every 100 m from the point clicked");
	if (ImGui::MenuItem(STR_C("Fouling point markers"), nullptr, false, track->eType == tt_Switch))
	{
		select_track(track);
		show_track_tab(track_tab::lineside);
		m_fouling.check_selected_switch();
	}
	item_tooltip("Checks the W17 fouling point markers of this switch in the lineside tools; for a switch only");
	if (ImGui::MenuItem(STR_C("Vertical profile of the line"), editor_commands::key_text(editor_commands::command::tracks_profile)))
	{
		show_track_tab(track_tab::profile);
		profile_open_run(*track);
	}
	ui::command_tooltip(editor_commands::command::tracks_profile);
	if (ImGui::MenuItem(STR_C("Speed check of the line"), editor_commands::key_text(editor_commands::command::tracks_speed)))
	{
		select_track(track);
		show_track_tab(track_tab::speed);
		m_speed.check_line();
	}
	ui::command_tooltip(editor_commands::command::tracks_speed);
}

// what the menu does with the track itself; many: the tracks selected together deleted, not the one clicked
void editor_mode::render_context_track(TTrack *track, glm::dvec3 const &point, std::vector<TTrack *> const &tracks)
{
	auto const &context{m_track_context};
	auto const many{tracks.size() >= 2};
	if (ImGui::MenuItem(track_selected(track) ? STR_C("Take out of the selection") : STR_C("Add to the selection"), STR_C("Shift+LMB")))
		track_set_toggle(*track);
	item_tooltip("Adds this track to the tracks selected together, or takes it out of them");
	if (ImGui::MenuItem(STR_C("Look at it")))
		focus_track(*track, context.target.path, point);
	item_tooltip("Takes the camera to the track, at the point clicked");
	if (ImGui::MenuItem(STR_C("Ride along it"), editor_commands::key_text(editor_commands::command::ride_start)))
		m_ride.enter(track, context.target.path, point, camera_look(), true);
	ui::command_tooltip(editor_commands::command::ride_start);
	if (ImGui::MenuItem(STR_C("Copy the name"), nullptr, false, false == track->name().empty()))
		ImGui::SetClipboardText(track->name().c_str());
	item_tooltip("Copies the name of the track to the clipboard");
	ImGui::Separator();
	if (many)
	{
		if (ImGui::MenuItem(format(STR_P("Delete %d track", "Delete %d tracks", static_cast<long long>(tracks.size())), static_cast<int>(tracks.size())).c_str(), "Del"))
			track_set_delete();
	}
	else if (ImGui::MenuItem(STR_C("Delete"), "Del"))
	{
		select_track(track);
		delete_selected_track();
	}
	item_tooltip("Deletes the track, or all the tracks selected together; Ctrl+Z brings them back");
}

// the menu of the horizontal profile: it is of the whole line, what concerns one track is a click away
void editor_mode::render_context_plan(TTrack *track)
{
	if (ImGui::MenuItem(STR_C("Vertical profile of the line"), editor_commands::key_text(editor_commands::command::tracks_profile)))
	{
		show_track_tab(track_tab::profile);
		profile_open_run(*track);
	}
	ui::command_tooltip(editor_commands::command::tracks_profile);
	if (ImGui::MenuItem(STR_C("This track alone"), "Esc"))
	{
		show_track_tab(track_tab::path);
		select_track(track);
	}
	item_tooltip("Leaves the profile of the line for the one track clicked: its name, its speed, its rails, its deletion");
}

void editor_mode::render_track_context()
{
	auto &context{m_track_context};
	auto *track{context.target.track};
	if (context.pending)
	{
		context.pending = false;
		if (track != nullptr && false == track->m_editorremoved)
		{
			// a track of the set keeps the set, the menu acts on all of them
			if (false == (m_track_set.size() >= 2 && in_track_set(track)))
				select_track(track);
			ImGui::OpenPopup("##trackcontext");
			ImGui::SetNextWindowPos(ImVec2(context.mouse.x, context.mouse.y));
		}
	}
	if (false == ImGui::BeginPopup("##trackcontext"))
		return;
	if (track == nullptr || track->m_editorremoved)
	{
		ImGui::CloseCurrentPopup();
		ImGui::EndPopup();
		return;
	}
	if (track_plan_tab())
	{
		render_context_plan(track);
		ImGui::EndPopup();
		return;
	}
	auto const point{context.target.point};
	bool const normal{track->eType == tt_Normal && editor_track::is_supported(*track)};
	auto const tracks{selected_tracks()};
	auto const many{tracks.size() >= 2};
	ImGui::TextDisabled("%s  (%s, %.1f m)", name_of(*track).c_str(), STR_C(track_type_name(*track)), track->Length());
	if (many)
		ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.65f, 0.2f, 1.0f)), STR_P("one of %d selected tracks", "one of %d selected tracks", static_cast<long long>(tracks.size())), static_cast<int>(tracks.size()));
	ImGui::Separator();
	// the track clicked, not the selected one
	if (ui::command_menu_item(editor_commands::command::tracks_take_properties, true))
		copy_track_style(*track);
	if (ui::command_menu_item(editor_commands::command::tracks_paste_properties, false == m_track_style.values.empty()))
		paste_track_style(tracks);
	render_context_alike(track);
	ImGui::Separator();
	// the events of the clicked track, listed and added by name as in its window
	std::size_t events{0};
	for (int list = 0; list < 6; ++list)
		events += editor_track::events(*track, list).size();
	if (ImGui::BeginMenu(format("%s (%zu)###trackcontextevents", STR_C("Events"), events).c_str(), editor_track::is_supported(*track)))
	{
		ImGui::Dummy(ImVec2(360.0f, 0.0f)); // the width the fields of the list need
		render_path_events(*track, true);
		ImGui::EndMenu();
	}
	ImGui::Separator();
	if (ImGui::MenuItem(STR_C("Split here"), editor_commands::key_text(editor_commands::command::tracks_split), false, normal))
		split_track_at(*track, point, false);
	ui::command_tooltip(editor_commands::command::tracks_split);
	if (ImGui::MenuItem(STR_C("Split here, a break of the grade"), nullptr, false, normal))
		split_track_at(*track, point, true);
	item_tooltip("The track split at the spot under the cursor, the point between the two at the height of the ground and the ballast there, each of them an even grade from its other end up to it");
	ImGui::Separator();
	render_context_tools(track, point, normal);
	ImGui::Separator();
	render_context_track(track, point, tracks);
	ImGui::EndPopup();
}

void editor_mode::render_track_search()
{
	auto &search{m_track_search};
	if (search.focus)
	{
		ImGui::SetKeyboardFocusHere();
		search.focus = false;
	}
	ImGui::SetNextItemWidth(-1.0f);
	ImGui::InputTextWithHint("##findtrack", ui::with_key(STR_C("Find a track by its name"), editor_commands::command::find_track), search.text.data(), search.text.size());
	ui::command_tooltip(editor_commands::command::find_track);
	std::string const text{ToLower(search.text.data())};
	if (text.empty())
	{
		search.searched.clear();
		search.found.clear();
		return;
	}
	if (text != search.searched)
	{
		search.searched = text;
		search.found.clear();
		search.total = 0;
		for (auto *track : simulation::Paths.sequence())
		{
			if (track == nullptr || false == rail(*track) || ToLower(track->name()).find(text) == std::string::npos)
				continue;
			++search.total;
			if (search.found.size() < kSearchLimit)
				search.found.push_back(track);
		}
	}
	if (search.found.empty())
	{
		ImGui::TextDisabled("%s", STR_C("No track of that name"));
		return;
	}
	if (search.total > search.found.size())
		ImGui::TextDisabled(STR_C("%zu found, the first %zu listed"), search.total, search.found.size());
	auto const rows{std::min<std::size_t>(search.found.size(), 8)};
	ImGui::BeginChild("##foundtracks", ImVec2(0.0f, ImGui::GetTextLineHeightWithSpacing() * static_cast<float>(rows) + 6.0f), true);
	for (std::size_t i = 0; i < search.found.size(); ++i)
	{
		auto *track{search.found[i]};
		if (track->m_editorremoved)
			continue;
		if (auto const label{format("%s##found%zu", name_of(*track).c_str(), i)}; ImGui::Selectable(label.c_str(), track == selected_track()))
		{
			m_node = track;
			m_track_point = {};
			ui()->set_node(m_node);
			focus_track(*track, 0, bezier{track->m_paths.front()}.point(0.5));
		}
		item_tooltip("Selects this track and takes the camera to its middle");
		ImGui::SameLine(ImGui::GetWindowContentRegionMax().x * 0.6f);
		ImGui::TextDisabled("%s, %.1f m", STR_C(track_type_name(*track)), track->Length());
	}
	ImGui::EndChild();
}

char const *editor_mode::typed_meaning() const
{
	auto const &straights{m_straights};
	if (straights.dragging)
		return straights.handle == 2 ? "type the shift, + to the right" : "type the length";
	if (straights.tool == 1 && straights.tool_mouse)
		return "type the turn in degrees, + to the right";
	if (m_lay.active && false == m_lay.points.empty())
		return "type the length of the next leg, Enter adds the point";
	if (m_track_tab == track_tab::catenary && catenary_takes_typed())
		return "type the span from the last pole, LMB by the track places the pole there";
	if (m_extend.active && (m_track_layout == track_layout::arc_straight || m_track_layout == track_layout::straight_arc))
		return "type the radius of the curve";
	return nullptr;
}

std::vector<double> editor_mode::typed_values() const
{
	std::vector<double> values;
	std::string text{m_typed};
	std::ranges::replace(text, ',', '.');
	std::size_t at{0};
	while (at < text.size())
	{
		auto const end{text.find(' ', at)};
		if (auto const word{text.substr(at, end == std::string::npos ? std::string::npos : end - at)}; false == word.empty() && word != "-" && word != ".")
			values.push_back(std::strtod(word.c_str(), nullptr));
		if (end == std::string::npos)
			break;
		at = end + 1;
	}
	return values;
}

bool editor_mode::typed_key(int const Key)
{
	if (typed_meaning() == nullptr)
	{
		m_typed.clear();
		return false;
	}
	char character{'\0'};
	if (Key >= GLFW_KEY_0 && Key <= GLFW_KEY_9)
		character = static_cast<char>('0' + (Key - GLFW_KEY_0));
	else if (Key >= GLFW_KEY_KP_0 && Key <= GLFW_KEY_KP_9)
		character = static_cast<char>('0' + (Key - GLFW_KEY_KP_0));
	else if (Key == GLFW_KEY_PERIOD || Key == GLFW_KEY_COMMA || Key == GLFW_KEY_KP_DECIMAL)
		character = '.';
	else if (Key == GLFW_KEY_MINUS || Key == GLFW_KEY_KP_SUBTRACT)
		character = '-';
	else if (Key == GLFW_KEY_SPACE)
		character = ' ';
	else if (Key == GLFW_KEY_BACKSPACE && false == m_typed.empty())
	{
		m_typed.pop_back();
		return true;
	}
	else
		return false;
	if (auto const start{m_typed.empty() || m_typed.back() == ' '}; (character == '-' && false == start) || (character == ' ' && start) || (character == '.' && m_typed.substr(m_typed.rfind(' ') == std::string::npos ? 0 : m_typed.rfind(' ')).find('.') != std::string::npos))
		return true;
	if (m_typed.size() < 24)
		m_typed += character;
	return true;
}

glm::dvec3 editor_mode::typed_lay(glm::dvec3 const &Mouse) const
{
	auto const values{typed_values()};
	if (values.empty() || m_lay.points.empty() || false == (values[0] > 0.0 && values[0] <= 50000.0))
		return Mouse;
	auto const &last{m_lay.points.back()};
	glm::dvec2 heading{Mouse.x - last.x, Mouse.z - last.z};
	if (glm::length(heading) < 1e-6)
		return Mouse;
	heading = glm::normalize(heading) * values[0];
	return {last.x + heading.x, Mouse.y, last.z + heading.y};
}

void editor_mode::typed_turn()
{
	auto &state{m_straights};
	auto const values{typed_values()};
	if (values.empty() || state.tool != 1)
		return;
	auto const reach{std::max(1.0, glm::length(glm::dvec2{state.tool_handle.x - state.tool_point.x, state.tool_handle.z - state.tool_point.z}))};
	auto const heading{geometry::turned(state.tool_line.direction, glm::radians(values[0])) * reach};
	state.tool_handle = {state.tool_point.x + heading.x, state.tool_handle.y, state.tool_point.z + heading.y};
}

bool editor_mode::in_track_set(TTrack const *Track) const
{
	return std::ranges::find(m_track_set, Track) != m_track_set.end();
}

bool editor_mode::track_selected(TTrack const *Track) const
{
	return Track != nullptr && (m_track_set.size() >= 2 ? in_track_set(Track) : Track == m_node);
}

void editor_mode::track_set_prune()
{
	std::erase_if(m_track_set, [](TTrack const *Track) { return Track == nullptr || Track->m_editorremoved; });
	// the set is the selection only together with the selected track, another one chosen elsewhere ends it
	if (false == m_track_set.empty() && false == in_track_set(selected_track()))
		m_track_set.clear();
}

void editor_mode::track_set_toggle(TTrack &Track)
{
	track_set_prune();
	// the set is the selection only with the selected track in it, a set left from before is forgotten
	if (m_track_set.size() < 2 || false == in_track_set(selected_track()))
		m_track_set.clear();
	if (m_track_set.empty() && &Track == selected_track())
	{
		select_tracks({});
		return;
	}
	if (m_track_set.empty())
		if (auto *selected{selected_track()}; selected != nullptr && selected != &Track)
			m_track_set.push_back(selected);
	if (auto const found{std::ranges::find(m_track_set, &Track)}; found != m_track_set.end())
		m_track_set.erase(found);
	else
		m_track_set.push_back(&Track);
	m_node = m_track_set.empty() ? nullptr : m_track_set.back();
	m_track_point = {};
	ui()->set_node(m_node);
}

void editor_mode::start_track_box(bool const Replace)
{
	auto const &io{ImGui::GetIO()};
	m_track_box.active = true;
	m_track_box.replace = Replace;
	m_track_box.to = {io.MousePos.x, io.MousePos.y};
	m_track_box.from = m_track_box.to;
	m_track_box.hovered = m_hover.track;
}

namespace
{
// whether a point of the track is seen within the box on the screen
bool seen_in_box(screen_projection const &projection, TTrack const &Track, glm::vec2 const &low, glm::vec2 const &high)
{
	for (auto const &path : Track.m_paths)
	{
		bezier const curve{path};
		for (int k = 0; k <= 8; ++k)
			if (ImVec2 screen; projection.project(curve.point(k / 8.0), screen) && screen.x >= low.x && screen.x <= high.x && screen.y >= low.y && screen.y <= high.y)
				return true;
	}
	return false;
}
} // namespace

void editor_mode::finish_track_box()
{
	auto &box{m_track_box};
	if (false == box.active)
		return;
	box.active = false;
	auto const &io{ImGui::GetIO()};
	box.to = {io.MousePos.x, io.MousePos.y};
	if (glm::length(box.to - box.from) < 6.0f)
	{
		// a click on the empty ground: what the renderer finds there, a part of a track seen close up, or nothing
		if (box.replace)
			track_click_select(nullptr);
		else if (box.hovered != nullptr && false == box.hovered->m_editorremoved)
			track_set_toggle(*box.hovered);
		return;
	}
	glm::vec2 const low{std::min(box.from.x, box.to.x), std::min(box.from.y, box.to.y)};
	glm::vec2 const high{std::max(box.from.x, box.to.x), std::max(box.from.y, box.to.y)};
	screen_projection const projection;
	track_set_prune();
	if (m_track_set.size() < 2 || false == in_track_set(selected_track()) || box.replace)
		m_track_set.clear();
	if (m_track_set.empty() && false == box.replace)
		if (auto *selected{selected_track()}; selected != nullptr)
			m_track_set.push_back(selected);
	for (auto *track : simulation::Paths.sequence())
	{
		if (track == nullptr || false == rail(*track) || in_track_set(track) || false == track_filter_takes(*track))
			continue;
		if (seen_in_box(projection, *track, low, high))
			m_track_set.push_back(track);
	}
	auto const found{m_track_set};
	select_tracks(found);
}

namespace
{
material_handle bed_of(TTrack const &Track)
{
	if (Track.eType != tt_Switch)
		return Track.m_material2;
	return Track.SwitchExtension ? Track.SwitchExtension->m_material3 : null_handle;
}
} // namespace

// whether the track is like the one the selection spreads from, in what the rules ask for
bool editor_mode::spread_alike(TTrack const &Track, TTrack const &Start) const
{
	auto const &rules{m_spread};
	if (rules.same_rails && Track.m_material1 != Start.m_material1)
		return false;
	if (rules.same_bed && bed_of(Track) != bed_of(Start))
		return false;
	if (rules.same_speed && std::abs(editor_track::velocity(Track) - editor_track::velocity(Start)) > 0.5)
		return false;
	return true;
}

// the ends the selection spreads on from: of the main track, of the diverging ones too where the rules let it
std::vector<glm::dvec3> editor_mode::spread_exits(TTrack const &Track) const
{
	auto const &rules{m_spread};
	std::vector<glm::dvec3> result;
	if (Track.m_paths.empty())
		return result;
	auto const &main{Track.m_paths.front()};
	result = {main.points[segment_data::point::start], main.points[segment_data::point::end]};
	if (Track.eType == tt_Switch && rules.stop == 2)
		for (std::size_t i = 1; i < Track.m_paths.size(); ++i)
			result.push_back(Track.m_paths[i].points[segment_data::point::end]);
	return result;
}

// whether the selection spreads onto the track by that point of it
bool editor_mode::spread_takes(TTrack const &Track, editor_track::point_ref const &point, TTrack const &Start) const
{
	auto const &rules{m_spread};
	if (false == rail(Track) || Track.eType == tt_Table || false == spread_alike(Track, Start))
		return false;
	return Track.eType != tt_Switch || false == (rules.stop == 0 || (rules.stop == 1 && point.path != 0));
}

std::vector<TTrack *> editor_mode::track_spread_from(TTrack &Start) const
{
	auto const &rules{m_spread};
	std::size_t constexpr limit{20000};
	std::vector<TTrack *> result;
	std::unordered_map<TTrack const *, double> reached{{&Start, 0.0}};
	std::unordered_set<TTrack const *> done;
	using entry = std::pair<double, TTrack *>;
	std::priority_queue<entry, std::vector<entry>, std::greater<entry>> queue;
	queue.push({0.0, &Start});
	auto const reach_on = [this, &Start, &reached, &done, &queue](TTrack *other, editor_track::point_ref const &point, double const further) {
		if (other == nullptr || done.contains(other) || false == spread_takes(*other, point, Start))
			return;
		if (auto const known{reached.find(other)}; known != reached.end() && known->second <= further)
			return;
		reached[other] = further;
		queue.push({further, other});
	};
	while (false == queue.empty() && result.size() < limit)
	{
		auto const [distance, track] = queue.top();
		queue.pop();
		if (false == done.insert(track).second)
			continue;
		result.push_back(track);
		auto const further{distance + track->Length()};
		if (rules.reach > 0.f && further > static_cast<double>(rules.reach))
			continue;
		for (auto const &end : spread_exits(*track))
			for (auto const &[other, point] : editor_track::connected_points(*track, end))
				reach_on(other, point, further);
	}
	// the filter of the selection leaves out what it doesn't take, the walk goes on over it
	std::erase_if(result, [this](TTrack const *Track) { return false == track_filter_takes(*Track); });
	return result;
}

std::span<TTrack *const> editor_mode::track_spread_preview(TTrack &Start) const
{
	auto &spread{m_spread};
	if (auto const signature{spread.stop | (spread.same_rails ? 4 : 0) | (spread.same_bed ? 8 : 0) | (spread.same_speed ? 16 : 0) | (static_cast<int>(spread.reach) << 5)}; spread.from != &Start || spread.signature != signature)
	{
		spread.from = &Start;
		spread.signature = signature;
		spread.preview = track_spread_from(Start);
		spread.length = 0.0;
		for (auto const *track : spread.preview)
			spread.length += track->Length();
	}
	return spread.preview;
}

void editor_mode::track_spread_apply(TTrack &Start)
{
	track_set_prune();
	if (m_track_set.size() < 2 || false == in_track_set(selected_track()))
		m_track_set.clear();
	if (m_track_set.empty())
		if (auto *selected{selected_track()}; selected != nullptr && selected != &Start)
			m_track_set.push_back(selected);
	auto const taken{track_spread_from(Start)};
	if (in_track_set(&Start))
	{
		std::unordered_set<TTrack const *> const out(taken.begin(), taken.end());
		std::erase_if(m_track_set, [&out](TTrack const *Track) { return out.contains(Track); });
	}
	else
		for (auto *track : taken)
			if (false == in_track_set(track))
				m_track_set.push_back(track);
	m_spread.from = nullptr;
	auto const found{m_track_set};
	select_tracks(found);
}

void editor_mode::track_set_grow()
{
	track_set_prune();
	auto const reach{m_spread.reach};
	std::vector<TTrack *> added;
	for (auto *track : m_track_set)
	{
		m_spread.reach = std::max(0.01f, static_cast<float>(track->Length()) - 0.01f);
		for (auto *other : track_spread_from(*track))
			if (false == in_track_set(other) && std::ranges::find(added, other) == added.end())
				added.push_back(other);
	}
	m_spread.reach = reach;
	m_spread.from = nullptr;
	m_track_set.insert(m_track_set.end(), added.begin(), added.end());
}

void editor_mode::render_track_spread_ui()
{
	auto &spread{m_spread};
	auto const open{ImGui::CollapsingHeader(STR_C("Spread along the joins"))};
	item_tooltip("Ctrl+Shift+LMB on a track adds the tracks joined to it to the selection.\nHolding Ctrl+Shift shows what the click takes; on a track of the selection it takes them out");
	if (false == open)
		return;
	auto const gap{std::round(ImGui::GetFontSize() * 0.3f)};
	auto const width{std::floor((ImGui::GetContentRegionAvail().x - 2.0f * gap) / 3.0f)};
	auto const at = [](ImVec2 const Low, ImVec2 const High, float const X, float const Y) { return ImVec2(Low.x + (High.x - Low.x) * X, Low.y + (High.y - Low.y) * Y); };
	std::array const labels{STR_C("Up to a switch"), STR_C("Main track on"), STR_C("Everything joined")};
	std::array const tooltips{"Stop before the switches", "Through the switches, along their main track", "Through everything joined"};
	for (int i = 0; i < 3; ++i)
	{
		if (i > 0)
			ImGui::SameLine(0.0f, gap);
		ImGui::PushID(i);
		if (sketch_tile("##spreadstop", labels[i], spread.stop == i, width, [&at, &i](ImDrawList &List, ImVec2 Low, ImVec2 High, ImU32 Line, ImU32 Made) {
			    auto const dim{(Line & ~IM_COL32_A_MASK) | IM_COL32(0, 0, 0, 70)};
			    List.AddLine(at(Low, High, 0.0f, 0.75f), at(Low, High, 1.0f, 0.75f), dim, 2.0f);
			    List.AddBezierQuadratic(at(Low, High, 0.45f, 0.75f), at(Low, High, 0.7f, 0.75f), at(Low, High, 1.0f, 0.15f), dim, 2.0f);
			    List.AddLine(at(Low, High, 0.0f, 0.75f), at(Low, High, i == 0 ? 0.4f : 1.0f, 0.75f), Made, 2.5f);
			    if (i == 2)
				    List.AddBezierQuadratic(at(Low, High, 0.45f, 0.75f), at(Low, High, 0.7f, 0.75f), at(Low, High, 1.0f, 0.15f), Made, 2.5f);
			    List.AddCircleFilled(at(Low, High, 0.12f, 0.75f), 3.0f, IM_COL32(230, 90, 70, 255));
		    }))
			spread.stop = i;
		item_tooltip(tooltips[i]);
		ImGui::PopID();
	}
	ImGui::PushID("spread");
	auto const more{ImGui::TreeNode(STR_C("More settings"))};
	item_tooltip("Which joined paths the spread takes, by their rails, trackbed and speed, and how far it goes along the tracks");
	if (more)
	{
		ImGui::TextDisabled("%s", STR_C("Only to the paths like the clicked one:"));
		toggle_chips("spreadsame", {{STR_C("rails"), &spread.same_rails, "Lit: the spread takes only the paths with the same rails as the one clicked"},
		                            {STR_C("trackbed"), &spread.same_bed, "Lit: the spread takes only the paths with the same trackbed as the one clicked"},
		                            {STR_C("speed"), &spread.same_speed, "Lit: the spread takes only the paths with the same speed as the one clicked"}});
		if (begin_fields("##spreadfields", 0.55f))
		{
			field_row("Reach along the track (m)");
			ImGui::InputFloat("##spreadreach", &spread.reach, 50.f, 500.f, "%.0f");
			item_tooltip("How far along the tracks the spread goes from the clicked one; 0: no limit");
			ImGui::EndTable();
		}
		ImGui::TreePop();
	}
	ImGui::PopID();
	spread.reach = std::clamp(spread.reach, 0.f, 100000.f);
}

void editor_mode::draw_track_spread() const
{
	if (m_intent.what != track_intent::kind::spread || m_spread.from == nullptr)
		return;
	screen_projection const projection;
	auto *drawlist{ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())};
	auto const removing{in_track_set(m_spread.from)};
	auto const colour{removing ? IM_COL32(255, 90, 70, 220) : IM_COL32(90, 220, 255, 220)};
	for (auto const *track : m_spread.preview)
	{
		if (track->m_editorremoved)
			continue;
		for (auto const &path : track->m_paths)
		{
			bezier const curve{path};
			auto const count{std::clamp(static_cast<int>(curve.plan_length() / 4.0), 4, 48)};
			auto previous{curve.point(0.0)};
			for (int k = 1; k <= count; ++k)
			{
				auto const next{curve.point(static_cast<double>(k) / count)};
				projection.line(drawlist, previous, next, colour, 2.5f);
				previous = next;
			}
		}
	}
}

void editor_mode::draw_track_set() const
{
	screen_projection const projection;
	auto *drawlist{ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())};
	if (m_track_box.active)
	{
		auto const &io{ImGui::GetIO()};
		ImVec2 const from{m_track_box.from.x, m_track_box.from.y};
		drawlist->AddRectFilled(from, io.MousePos, IM_COL32(255, 160, 40, 40));
		drawlist->AddRect(from, io.MousePos, IM_COL32(255, 160, 40, 220), 0.0f, 0, 1.5f);
	}
	if (auto const *listed{m_track_list_hover_frame >= ImGui::GetFrameCount() - 1 ? m_track_list_hover : nullptr}; listed != nullptr && false == listed->m_editorremoved)
		for (auto const &path : listed->m_paths)
		{
			bezier const curve{path};
			auto const count{std::clamp(static_cast<int>(curve.plan_length() / 3.0), 6, 64)};
			auto previous{curve.point(0.0)};
			for (int k = 1; k <= count; ++k)
			{
				auto const next{curve.point(static_cast<double>(k) / count)};
				projection.line(drawlist, previous, next, IM_COL32(255, 255, 255, 240), 6.0f);
				previous = next;
			}
		}
	if (m_track_set.size() < 2 || false == in_track_set(selected_track()))
		return;
	for (auto const *track : m_track_set)
	{
		if (track->m_editorremoved)
			continue;
		for (auto const &path : track->m_paths)
		{
			bezier const curve{path};
			auto const count{std::clamp(static_cast<int>(curve.plan_length() / 3.0), 6, 64)};
			auto previous{curve.point(0.0)};
			for (int k = 1; k <= count; ++k)
			{
				auto const next{curve.point(static_cast<double>(k) / count)};
				projection.line(drawlist, previous, next, IM_COL32(255, 160, 40, 230), 3.0f);
				previous = next;
			}
		}
	}
}

// the tracks of the selection being taken out, as Del does with each: a double switch, a slip and a crossover go whole, the records of the
// switches go with them
struct editor_mode::track_set_removal
{
	editor_mode &editor;
	std::vector<TTrack *> removed;
	// of crossovers taken out: the main tracks of their switches laid, the outer track brought down
	std::vector<std::pair<TTrack *, editor_track::state>> states;
	std::vector<TTrack *> created;
	bool crossovers{false};
	bool lifted{false};
	std::size_t kept{0};

	bool gone(TTrack const *Track) const { return std::ranges::find(removed, Track) != removed.end(); }
	static bool blocked(TTrack const *Track) { return false == Track->Dynamics.empty() || false == scene::Layers.editable(Track); }
	void add(TTrack *Track)
	{
		if (false == gone(Track))
			removed.push_back(Track);
	}
	void take_double(double_switch const &Set)
	{
		if (blocked(Set.first) || blocked(Set.link) || blocked(Set.second))
		{
			++kept;
			return;
		}
		if (auto const known{switch_store::named(*Set.first)})
			switch_store::forget(known->name);
		for (auto *part : {Set.first, Set.link, Set.second})
			if (false == gone(part))
			{
				editor_track::retire(*part);
				removed.push_back(part);
			}
	}
	void take_slip(slip_set const &Slip)
	{
		if (std::ranges::any_of(Slip.parts, blocked))
		{
			++kept;
			return;
		}
		editor.slip_taken_out(Slip, false);
		for (auto *part : Slip.parts)
			add(part);
	}
	// false: the crossover couldn't be taken out, its switch goes as any other
	bool take_crossover(curved_crossover const &Crossover)
	{
		if (blocked(Crossover.first) || blocked(Crossover.second) || blocked(Crossover.insert))
		{
			++kept;
			return true;
		}
		TTrack *first{nullptr};
		TTrack *second{nullptr};
		if (false == editor.take_out_crossover(Crossover, states, created, removed, first, second))
			return false;
		crossovers = true;
		lifted = lifted || Crossover.record.lifted();
		return true;
	}
	void take(TTrack *Track)
	{
		if (gone(Track))
			return;
		if (blocked(Track))
		{
			++kept;
			return;
		}
		if (auto const set{editor.double_of(*Track)})
		{
			take_double(*set);
			return;
		}
		if (auto const slip{editor.slip_of(*Track)})
		{
			take_slip(*slip);
			return;
		}
		if (auto const crossover{editor.crossover_of(*Track)}; crossover.has_value() && take_crossover(*crossover))
			return;
		forget_record(*Track);
		editor_track::retire(*Track);
		removed.push_back(Track);
	}
	static void forget_record(TTrack const &Track)
	{
		if (auto const known{switch_store::of(Track)})
			switch_store::forget(known->name);
		else if (Track.eType == tt_Switch)
			if (auto const named{switch_store::named(Track)})
				switch_store::forget(named->name);
	}
	// the models and the events of the turntables can't stay without their tracks
	void take_turntables() const
	{
		for (auto const *track : removed)
		{
			if (track->eType != tt_Table)
				continue;
			for (auto const instance : editor.turntable_includes(*track))
			{
				scene::Layers.removed(instance, true);
				editor.m_history.back().instances.push_back(instance);
			}
		}
	}
};

void editor_mode::track_set_delete()
{
	track_set_prune();
	// with the editing on the model: a track the scenarios name goes only when the user says so
	if (model_delete_set(m_track_set))
		return;
	profile_library_load();
	auto library{m_profiles};
	track_set_removal removal{*this};
	for (auto *track : m_track_set)
		removal.take(track);
	auto const &removed{removal.removed};
	auto const kept{removal.kept};
	if (std::ranges::any_of(m_route.chain.tracks, [&removal](TTrack const *Each) { return removal.gone(Each); }))
		route_drop();
	if (removal.crossovers)
		switch_store::follow();
	auto const designs{designs_trimmed(removed)};
	push_track_snapshot(std::move(removal.states), std::move(removal.created), removed);
	drives_deleted(removed);
	removal.take_turntables();
	if (removal.crossovers)
		records_to_history();
	if (removal.lifted)
		profiles_to_history(std::move(library));
	m_track_set.clear();
	m_node = nullptr;
	ui()->set_node(nullptr);
	m_track_point = {};
	straight_refresh();
	auto status{format(STR_P("%zu track deleted, Ctrl+Z brings it back", "%zu tracks deleted, Ctrl+Z brings them back", static_cast<long long>(removed.size())), removed.size())};
	if (kept > 0)
		status += format(STR_C(", %zu with vehicles on them or in the files which can't be changed are left"), kept);
	if (false == designs.empty())
		status += "\n" + designs;
	ui()->set_status(status, false);
}

void editor_mode::render_track_set_ui()
{
	track_set_prune();
	if (m_track_set.size() < 2 || false == in_track_set(selected_track()))
		return;
	ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.65f, 0.2f, 1.0f)), STR_P("%d track selected", "%d tracks selected", static_cast<long long>(m_track_set.size())), static_cast<int>(m_track_set.size()));
	ImGui::PushTextWrapPos(0.0f);
	ImGui::TextDisabled("%s", STR_C("Their properties are in the inspector, the gizmo moves them together"));
	ImGui::PopTextWrapPos();
	m_parallel.render_set_options();
	ImGui::Separator();
}

bool editor_mode::track_set_begin(bool const Rotate)
{
	if (std::string reason; false == tracks_editable(m_track_set, reason))
	{
		ui()->set_status(reason, true);
		return false;
	}
	m_track_set_using = true;
	m_track_gizmo_drag = {};
	m_track_gizmo_drag.operation = Rotate ? gizmo_operation::rotate : gizmo_operation::translate;
	m_track_drag = m_track_set;
	m_track_set_joints.clear();
	for (auto *track : m_track_set)
	{
		auto joints{editor_track::joints(*track)};
		std::erase_if(joints, [this](editor_track::joint const &Joint) { return in_track_set(Joint.other); });
		for (auto const &joint : joints)
			if (std::ranges::find(m_track_drag, joint.other) == m_track_drag.end())
				m_track_drag.push_back(joint.other);
		m_track_set_joints.emplace_back(track, std::move(joints));
	}
	std::vector<std::pair<TTrack *, editor_track::state>> states;
	for (auto *track : m_track_drag)
		states.emplace_back(track, editor_track::capture(*track));
	push_track_snapshot(std::move(states));
	records_watch_begin();
	track_gizmo_hold();
	return true;
}

void editor_mode::track_set_turn(double const Angle)
{
	auto &drag{m_track_gizmo_drag};
	auto const step{std::remainder(Angle - drag.angle, 2.0 * glm::pi<double>())};
	if (std::abs(step) < 1e-9)
		return;
	drag.angle += step;
	for (auto const &[member, joints] : m_track_set_joints)
		editor_track::rotate_y(*member, m_track_set_pivot, step);
	for (auto const &[entryFirst, entrySecond] : m_track_set_joints)
		editor_track::follow(*entryFirst, entrySecond);
	m_track_dirty = true;
}

void editor_mode::track_set_move(glm::dvec3 const &Offset)
{
	for (auto const &[entryFirst, entrySecond] : m_track_set_joints)
	{
		editor_track::translate(*entryFirst, Offset);
		editor_track::follow(*entryFirst, entrySecond);
	}
	m_track_dirty = true;
}

void editor_mode::track_set_end()
{
	track_gizmo_settle();
	m_track_dirty = true;
	commit_track_drag(true);
	records_watch_end();
	m_track_set_using = false;
	m_track_drag.clear();
	m_track_set_joints.clear();
	straight_refresh();
}

glm::dvec3 editor_mode::track_set_centre() const
{
	glm::dvec3 centre{0.0};
	for (auto const *track : m_track_set)
		centre += editor_track::pivot(*track);
	return m_track_set.empty() ? centre : centre / static_cast<double>(m_track_set.size());
}

void editor_mode::render_track_set_gizmo()
{
	track_set_prune();
	if (m_track_set.size() < 2)
	{
		m_track_set_using = false;
		return;
	}
	gizmo_frame const frame;
	if (false == m_track_set_using)
	{
		m_track_set_pivot = track_set_centre();
		m_track_set_gizmo = glm::translate(glm::mat4(1.0f), glm::vec3(m_track_set_pivot - frame.camera));
	}
	auto const rotate{m_track_set_using ? m_track_gizmo_drag.operation == gizmo_operation::rotate : m_gizmo_op == gizmo_operation::rotate};
	glm::mat4 delta(1.0f);
	frame.manipulate(rotate ? ImGuizmo::ROTATE_Y : ImGuizmo::TRANSLATE, m_track_set_gizmo, rotate ? EditorSettings.turn_step() : m_gizmo_snap, &delta);
	if (ImGuizmo::IsUsing())
	{
		if (false == m_track_set_using && false == track_set_begin(rotate))
			return;
		if (rotate)
			track_set_turn(std::atan2(static_cast<double>(m_track_set_gizmo[2][0]), static_cast<double>(m_track_set_gizmo[0][0])));
		else if (glm::dvec3 const offset{delta[3]}; glm::length(offset) > 1e-9)
			track_set_move(offset);
		commit_track_drag(false);
	}
	else if (m_track_set_using)
		track_set_end();
}

void editor_mode::render_lineside_ui()
{
	struct tab
	{
		char const *label;
		bool *open;
		bool *expand;
		std::function<void()> render;
	};
	std::array<tab, 3> const tabs{{
	    {"Hectometre posts", &m_hekto.tab().open, &m_hekto.tab().expand, [this]() { m_hekto.render_options(); }},
	    {"Fouling points", &m_fouling.tab().open, &m_fouling.tab().expand, [this]() { m_fouling.render_options(); }},
	    {"Trainset", &m_vehicle.tab().open, &m_vehicle.tab().expand, [this]() { m_vehicle.render_options(); }},
	}};
	// a trainset is a tool of its own, not a thing beside the track
	if (m_vehicle.tab().expand || (m_vehicle.tab().open && false == m_hekto.tab().expand && false == m_fouling.tab().expand))
	{
		for (auto const &entry : tabs)
		{
			*entry.open = false;
			*entry.expand = false;
		}
		m_vehicle.tab().open = true;
		m_lineside_tab = static_cast<int>(tabs.size()) - 1;
		tabs.back().render();
		return;
	}
	m_vehicle.tab().open = false;
	if (false == ImGui::BeginTabBar("##lineside"))
		return;
	for (int i = 0; i + 1 < static_cast<int>(tabs.size()); ++i)
	{
		auto const &entry{tabs[i]};
		auto const wanted{*entry.expand};
		*entry.expand = false;
		*entry.open = ImGui::BeginTabItem(STR_C(entry.label), nullptr, wanted ? ImGuiTabItemFlags_SetSelected : 0);
		if (false == *entry.open)
			continue;
		m_lineside_tab = i;
		entry.render();
		ImGui::EndTabItem();
	}
	ImGui::EndTabBar();
}
