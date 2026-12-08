#include "stdafx.h"
#include "widgets/map.h"
#include "widgets/map_objects.h"
#include "vehicle/Train.h"
#include "vehicle/Camera.h"
#include "simulation/simulation.h"
#include "vehicle/Driver.h"
#include "model/AnimModel.h"
#include "application/application.h"
#include "editor/editorTerrainStreamer.hpp"
#include "widgets/map_icons.h"
#include "world/Sweep.h"
#include <format>
#include <numeric>
#include <numbers>
#include <ranges>
#include <tuple>
#include <cstdint>
#include "vehicle/DynObj.h"
#include "physics/vehicle.h"
#include "world/worldgeometry.h"
#include "simulation/scenerystations.h"
#include "world/stationnames.h"
#include "utilities/utilities.h"
#include "utilities/Timer.h"

namespace
{

int constexpr map_vertex_limit = 48000;
// water, rivers, tunnels, bridges and roads: the rails and the paths of the trains drawn after them have the rest of the static budget
int constexpr map_background_vertex_limit = 16000;
int constexpr map_static_vertex_limit = 28000;
int constexpr map_symbol_vertex_limit = 40000;
int constexpr map_platform_vertex_limit = 42000;
int constexpr map_vehicle_vertex_limit = 47000;

bool map_has_vertex_budget(
	ImDrawList const *draw_list, int const required = 12, int const limit = map_vertex_limit)
{
	return draw_list->VtxBuffer.Size + required < limit;
}

bool map_object_is_interactive(std::shared_ptr<map::map_object> const &object)
{
	return std::dynamic_pointer_cast<map::semaphore>(object) ||
	       std::dynamic_pointer_cast<map::track_switch>(object);
}

// [s] how long a lamp blinking in the mode stays lit and dark, as TAnimModel::RaAnimate() times it with the default times of the
// models (fOnTime, fOffTime)
std::pair<float, float> map_blink_times(TLightState const mode, float const fractional)
{
	float constexpr on_time = 0.5f;
	float constexpr off_time = 0.5f;
	if (fractional < 0.01f)
		return {on_time, off_time};
	if (mode == ls_Off)
		return {fractional * 0.5f, fractional * 0.5f};
	if (mode == ls_On)
		return {fractional * (on_time + off_time), (1.0f - fractional) * (on_time + off_time)};
	return {0.5f / fractional, 0.5f / fractional};
}

// how lit a lamp of a signal is on the map, from the state its events set (the level of TAnimModel::lsLights): the opacities of the
// model change only while it's drawn, so a signal out of sight showed the lamps it was last seen with. a blinking lamp blinks as
// the model would; those lit by the light of the day are as the model has them
float map_signal_light_opacity(std::tuple<float, float, std::optional<glm::vec3>> const &state)
{
	float const level = std::get<0>(state);
	float integral = 0.0f;
	float const fractional = std::modf(std::abs(level), &integral);
	auto const mode = static_cast<TLightState>(integral);
	if (mode != ls_Off && mode != ls_On && mode != ls_Blink)
		return std::clamp(std::get<1>(state), 0.0f, 1.0f);
	if (mode != ls_Blink && fractional < 0.01f)
		return mode == ls_On ? 1.0f : 0.0f;

	auto const [on_time, off_time] = map_blink_times(mode, fractional);
	// the phase shifted by half a second for negative levels, as the model shifts it
	double const time = std::fmod(Timer::GetTime() + (level > 0.0f ? 0.0 : 0.5), static_cast<double>(on_time + off_time));
	return time < on_time ? 1.0f : 0.0f;
}

int map_color_component(float const component)
{
	return static_cast<int>(std::clamp(component * 255.0f, 0.0f, 255.0f));
}

template <std::size_t Count>
void map_draw_closed_outline(ImDrawList *draw_list, std::array<ImVec2, Count> const &points, ImU32 const color, float const thickness)
{
	for (std::size_t point = 0; point < points.size(); ++point)
		draw_list->AddLine(points[point], points[(point + 1) % points.size()], color, thickness);
}

void map_draw_level_crossing(ImDrawList *draw_list, ImVec2 const position, bool const hovered)
{
	draw_list->AddCircleFilled(position, 8.0f, IM_COL32(35, 40, 45, 240));
	ImVec2 const first_start(position.x - 5.0f, position.y - 5.0f);
	ImVec2 const first_end(position.x + 5.0f, position.y + 5.0f);
	ImVec2 const second_start(position.x - 5.0f, position.y + 5.0f);
	ImVec2 const second_end(position.x + 5.0f, position.y - 5.0f);
	draw_list->AddLine(first_start, first_end, IM_COL32(245, 245, 245, 255), 4.0f);
	draw_list->AddLine(second_start, second_end, IM_COL32(245, 245, 245, 255), 4.0f);
	draw_list->AddLine(first_start, first_end, IM_COL32(220, 55, 55, 255), 1.5f);
	draw_list->AddLine(second_start, second_end, IM_COL32(220, 55, 55, 255), 1.5f);
	if (hovered)
		draw_list->AddCircle(position, 11.0f, IM_COL32(120, 200, 255, 255), 0, 2.0f);
}

// the number of a map opened with the + button, for the name of its window: imgui keeps the layout of a window by its name
int next_map_number()
{
	static int count { 1 };
	return ++count;
}

float map_signal_post_length(double scale_length)
{
	return std::lerp(50.0f, 10.0f, std::clamp(static_cast<float>(scale_length) / 100.0f, 0.0f, 1.0f));
}

bool map_shaped_signal_clear(TAnimModel *model)
{
	if (!model)
		return false;
	return std::ranges::any_of(model->m_animlist, [](std::shared_ptr<TAnimContainer> const &animation) {
		return animation && std::abs(animation->AngleGet()) > 5.0;
	});
}

void map_draw_shaped_semaphore_arm(
	ImDrawList *draw_list, ImVec2 pivot, glm::vec2 post_direction, bool clear, bool hovered)
{
	glm::vec2 const normal(-post_direction.y, post_direction.x);
	glm::vec2 arm_axis = normal;
	if (clear)
		arm_axis = glm::normalize(normal + post_direction * 0.7f);
	float constexpr half_length = 7.0f;
	float constexpr half_width = 2.0f;
	std::array<ImVec2, 4> const arm {
		ImVec2(pivot.x - arm_axis.x * half_length - normal.x * half_width,
		       pivot.y - arm_axis.y * half_length - normal.y * half_width),
		ImVec2(pivot.x + arm_axis.x * half_length - normal.x * half_width,
		       pivot.y + arm_axis.y * half_length - normal.y * half_width),
		ImVec2(pivot.x + arm_axis.x * half_length + normal.x * half_width,
		       pivot.y + arm_axis.y * half_length + normal.y * half_width),
		ImVec2(pivot.x - arm_axis.x * half_length + normal.x * half_width,
		       pivot.y - arm_axis.y * half_length + normal.y * half_width)
	};
	draw_list->AddQuadFilled(arm[0], arm[1], arm[2], arm[3], IM_COL32(205, 40, 35, 255));
	for (std::size_t corner = 0; corner < arm.size(); ++corner)
		draw_list->AddLine(
			arm[corner], arm[(corner + 1) % arm.size()],
			hovered ? IM_COL32(120, 200, 255, 255) : IM_COL32(25, 25, 25, 255),
			hovered ? 2.0f : 1.0f);
	ImVec2 const stripe_center(
		pivot.x + arm_axis.x * half_length * 0.62f,
		pivot.y + arm_axis.y * half_length * 0.62f);
	draw_list->AddLine(
		ImVec2(stripe_center.x - normal.x * (half_width - 0.5f),
		       stripe_center.y - normal.y * (half_width - 0.5f)),
		ImVec2(stripe_center.x + normal.x * (half_width - 0.5f),
		       stripe_center.y + normal.y * (half_width - 0.5f)),
		IM_COL32(245, 245, 245, 255), 1.5f);
}

void map_draw_shaped_shunting_disc(
	ImDrawList *draw_list, ImVec2 center, glm::vec2 axis, bool clear, bool hovered)
{
	float constexpr radius = 6.0f;
	ImU32 const outline = hovered ? IM_COL32(120, 200, 255, 255) : IM_COL32(20, 20, 20, 255);
	if (clear)
	{
		draw_list->AddLine(
			ImVec2(center.x - axis.x * radius, center.y - axis.y * radius),
			ImVec2(center.x + axis.x * radius, center.y + axis.y * radius),
			outline, hovered ? 5.0f : 3.0f);
		draw_list->AddLine(
			ImVec2(center.x - axis.x * radius, center.y - axis.y * radius),
			ImVec2(center.x + axis.x * radius, center.y + axis.y * radius),
			IM_COL32(245, 245, 245, 255), 1.5f);
		return;
	}

	draw_list->AddCircleFilled(center, radius, IM_COL32(245, 245, 245, 255));
	draw_list->AddCircle(center, radius, outline, 16, hovered ? 2.0f : 1.0f);
	draw_list->AddLine(
		ImVec2(center.x - axis.x * radius * 0.72f, center.y - axis.y * radius * 0.72f),
		ImVec2(center.x + axis.x * radius * 0.72f, center.y + axis.y * radius * 0.72f),
		IM_COL32(25, 25, 25, 255), 2.5f);
}

bool map_point_in_rect(ImVec2 point, ImVec2 minimum, ImVec2 maximum)
{
	return point.x >= minimum.x && point.x <= maximum.x &&
	       point.y >= minimum.y && point.y <= maximum.y;
}

std::array<ImVec2, 9> map_indicator_semicircle(
	ImVec2 base, glm::vec2 axis, glm::vec2 normal, float radius)
{
	std::array<ImVec2, 9> points;
	points.front() = ImVec2(base.x + normal.x * radius, base.y + normal.y * radius);
	for (int step = 1; step < 8; ++step)
	{
		float const angle = std::numbers::pi_v<float> * static_cast<float>(step) / 8.0f;
		points[static_cast<std::size_t>(step)] = ImVec2(
			base.x + axis.x * std::sin(angle) * radius + normal.x * std::cos(angle) * radius,
			base.y + axis.y * std::sin(angle) * radius + normal.y * std::cos(angle) * radius);
	}
	points.back() = ImVec2(base.x - normal.x * radius, base.y - normal.y * radius);
	return points;
}

bool map_world_bounds_visible(
	glm::dvec2 minimum, glm::dvec2 maximum, glm::mat4 const &transform,
	ImVec2 origin, glm::vec2 surface_size, float world_y, float screen_margin = 0.0f)
{
	std::array<glm::dvec2, 4> const corners {
		minimum, glm::dvec2(minimum.x, maximum.y),
		glm::dvec2(maximum.x, minimum.y), maximum};
	ImVec2 screen_min(std::numeric_limits<float>::max(), std::numeric_limits<float>::max());
	ImVec2 screen_max(std::numeric_limits<float>::lowest(), std::numeric_limits<float>::lowest());
	for (glm::dvec2 const &corner : corners)
	{
		glm::vec4 const ndc = transform * glm::vec4(glm::vec3(corner.x, world_y, corner.y), 1.0f);
		ImVec2 const screen(
			origin.x + (ndc.x + 1.0f) * 0.5f * surface_size.x,
			origin.y + (1.0f - ndc.z) * 0.5f * surface_size.y);
		screen_min.x = std::min(screen_min.x, screen.x);
		screen_min.y = std::min(screen_min.y, screen.y);
		screen_max.x = std::max(screen_max.x, screen.x);
		screen_max.y = std::max(screen_max.y, screen.y);
	}

	return screen_max.x >= origin.x - screen_margin &&
	       screen_min.x <= origin.x + surface_size.x + screen_margin &&
	       screen_max.y >= origin.y - screen_margin &&
	       screen_min.y <= origin.y + surface_size.y + screen_margin;
}

bool clip_map_line(ImVec2 &a, ImVec2 &b, ImVec2 origin, glm::vec2 surface_size)
{
	float const left = origin.x;
	float const top = origin.y;
	float const right = origin.x + surface_size.x;
	float const bottom = origin.y + surface_size.y;
	float const dx = b.x - a.x;
	float const dy = b.y - a.y;
	float t_min = 0.0f;
	float t_max = 1.0f;
	const std::array<float, 4> p{-dx, dx, -dy, dy};
	const std::array<float, 4> q{a.x - left, right - a.x, a.y - top, bottom - a.y};
	for (std::size_t i = 0; i < p.size(); ++i)
	{
		if (p[i] == 0.0f)
		{
			if (q[i] < 0.0f)
				return false;
			continue;
		}

		float const t = q[i] / p[i];
		if (p[i] < 0.0f)
			t_min = std::max(t_min, t);
		else
			t_max = std::min(t_max, t);
		if (t_min > t_max)
			return false;
	}

	ImVec2 const start = a;
	a = ImVec2(start.x + t_min * dx, start.y + t_min * dy);
	b = ImVec2(start.x + t_max * dx, start.y + t_max * dy);
	return true;
}

// the line of the transformed geometry kept as (x, z) of the first point and (x, z) of the second, in the normalized coordinates
void map_draw_cached_line(ImDrawList *draw_list, glm::vec4 const &line, ImVec2 const origin, glm::vec2 const surface_size, ImU32 const color)
{
	ImVec2 a(origin.x + (line.x + 1.0f) * 0.5f * surface_size.x, origin.y + (1.0f - line.y) * 0.5f * surface_size.y);
	ImVec2 b(origin.x + (line.z + 1.0f) * 0.5f * surface_size.x, origin.y + (1.0f - line.w) * 0.5f * surface_size.y);
	if (clip_map_line(a, b, origin, surface_size))
		draw_list->AddLine(a, b, color);
}

// the lines (pairs of points) of the geometry, within the static budget
void map_draw_geometry(
	ImDrawList *draw_list, gfx::geometrybank_handle const &handle, glm::mat4 const &transform, ImVec2 const origin,
	glm::vec2 const surface_size, ImU32 const color, float const thickness)
{
	if (handle == null_handle || !map_has_vertex_budget(draw_list, 12, map_static_vertex_limit))
		return;

	auto const to_screen = [&transform, origin, surface_size](glm::vec3 const &position) {
		glm::vec4 const ndc = transform * glm::vec4(position, 1.0f);
		return ImVec2(origin.x + (ndc.x + 1.0f) * 0.5f * surface_size.x, origin.y + (1.0f - ndc.z) * 0.5f * surface_size.y);
	};
	auto const &vertices = GfxRenderer->Vertices(handle);
	for (std::size_t idx = 0; idx + 1 < vertices.size(); idx += 2)
	{
		if (!map_has_vertex_budget(draw_list, 12, map_static_vertex_limit))
			break;
		ImVec2 a = to_screen(vertices[idx].position);
		ImVec2 b = to_screen(vertices[idx + 1].position);
		if (clip_map_line(a, b, origin, surface_size))
			draw_list->AddLine(a, b, color, thickness);
	}
}

double nice_distance_step(double target)
{
	if (!(target > 0.0) || !std::isfinite(target))
		return 1.0;

	double const magnitude = std::pow(10.0, std::floor(std::log10(target)));
	double const normalized = target / magnitude;
	if (normalized <= 1.0)
		return magnitude;
	if (normalized <= 2.0)
		return 2.0 * magnitude;
	if (normalized <= 5.0)
		return 5.0 * magnitude;
	return 10.0 * magnitude;
}

bool map_toolbar_icon_button(
	char const *id, char const *tooltip, map_icons::icon icon, bool selected, bool &hovered)
{
	ImGui::PushID(id);
	ImGui::PushStyleColor(
		ImGuiCol_Button,
		selected ? ImVec4(0.25f, 0.45f, 0.65f, 1.0f) : ImGui::GetStyleColorVec4(ImGuiCol_Button));
	float const button_size = ImGui::GetFrameHeight();
	bool const clicked = ImGui::Button("##icon", ImVec2(button_size, button_size));
	hovered = ImGui::IsItemHovered();
	ImVec2 const minimum = ImGui::GetItemRectMin();
	ImVec2 const maximum = ImGui::GetItemRectMax();
	ImVec2 const center((minimum.x + maximum.x) * 0.5f, (minimum.y + maximum.y) * 0.5f);
	map_icons::draw(ImGui::GetWindowDrawList(), icon, center, ImGui::GetColorU32(ImGuiCol_Text));

	if (hovered)
	{
		ImGui::BeginTooltip();
		ImGui::TextUnformatted(tooltip);
		ImGui::EndTooltip();
	}
	ImGui::PopStyleColor();
	ImGui::PopID();
	return clicked;
}

// where the camera goes for a point of the map: over the track nearest to it, as high as a man's eyes over the rails, or at the
// height the camera has where no track is near. the point is of the plan the map is drawn in, and goes onto the body (the
// point itself on the plane)
glm::dvec3 teleport_target(glm::vec3 const &Point)
{
	// [m] of the eyes over the rails
	constexpr double eye_height{1.8};
	if (simulation::Region != nullptr)
	{
		if (glm::vec3 const nearest{simulation::Region->find_nearest_track_point(world_geometry::plan_on_body(glm::dvec3{Point}))}; false == glm::isnan(nearest.x))
			return world_geometry::plan_on_body(glm::dvec3{Point.x, world_geometry::height_above_body(glm::dvec3{nearest}) + eye_height, Point.z});
	}
	return world_geometry::plan_on_body(glm::dvec3{Point.x, world_geometry::height_above_body(Global.pCamera.Pos), Point.z});
}

}

ui::map_panel::map_panel(ui_layer &Owner)
	: map_panel(Owner, STR_C("Map")) {}

ui::map_panel::map_panel(ui_layer &Owner, std::string Identifier)
	: ui_panel(std::move(Identifier), false),
	  m_scene{shared_scene()},
	  m_owner{Owner}
{
	size_min = {200, 200};
	window_flags = ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse |
	               ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoBringToFrontOnFocus |
	               ImGuiWindowFlags_NoFocusOnAppearing;
	init_done = true;
}

ui::map_panel::static_scene &ui::map_panel::shared_scene()
{
	static static_scene shared;
	return shared;
}

void ui::map_panel::prepare_static_scene_cache()
{
	if (m_scene.generation != 0 && m_scene.objects_revision == map::Objects.revision)
		return;

	m_scene.water_outlines.clear();
	m_scene.river_lines.clear();
	m_scene.environment_lines.clear();
	m_scene.platform_lines.clear();
	m_scene.station_labels.clear();
	m_scene.switch_tracks.clear();
	m_scene.signal_tracks.clear();
	m_scene.signal_track_tree.clear();
	m_scene.signal_caches.clear();
	cache_static_water();
	for (TTrack *track : simulation::Paths.sequence())
		cache_static_track_lines(track);
	if (!m_scene.signal_tracks.empty())
		build_signal_track_tree(0, m_scene.signal_tracks.size());
	cache_static_station_labels();
	cache_static_platforms();
	cache_signal_directions();
	m_scene.objects_revision = map::Objects.revision;
	++m_scene.generation;
}

void ui::map_panel::cache_static_water()
{
	for (auto const &body : EditorTerrain.water())
	{
		if (body.outline.size() < 3)
			continue;
		cached_water_outline cached_body;
		cached_body.level = body.level;
		cached_body.minimum = glm::dvec2(std::numeric_limits<double>::max());
		cached_body.maximum = glm::dvec2(std::numeric_limits<double>::lowest());
		cached_body.points.reserve(body.outline.size());
		for (auto const &point : body.outline)
		{
			glm::dvec3 const plan = world_geometry::plan_point(glm::dvec3(point.x, body.level, point.y));
			glm::dvec2 const planar_point(plan.x, plan.z);
			cached_body.points.push_back(planar_point);
			cached_body.minimum = glm::min(cached_body.minimum, planar_point);
			cached_body.maximum = glm::max(cached_body.maximum, planar_point);
		}
		m_scene.water_outlines.push_back(std::move(cached_body));
	}
}

void ui::map_panel::append_cached_line(
	cached_world_lines &lines, glm::vec3 const &first, glm::vec3 const &second,
	ImU32 color, float thickness)
{
	lines.vertices.push_back(first);
	lines.vertices.push_back(second);
	if (color != 0 || thickness != 1.0f)
	{
		lines.line_colors.push_back(color);
		lines.line_thicknesses.push_back(thickness);
	}
	glm::dvec2 const first_planar(first.x, first.z);
	glm::dvec2 const second_planar(second.x, second.z);
	lines.minimum = glm::min(lines.minimum, glm::min(first_planar, second_planar));
	lines.maximum = glm::max(lines.maximum, glm::max(first_planar, second_planar));
}

void ui::map_panel::cache_static_track_lines(TTrack *track)
{
	if (!track)
		return;

	if ((track->iCategoryFlag & 15) == 1 && track->Segment)
	{
		signal_track_entry entry;
		entry.track = track;
		entry.sequence_order = m_scene.signal_tracks.size();
		track->Segment->plan_bounds(entry.minimum, entry.maximum);
		m_scene.signal_tracks.push_back(entry);
	}

	if (track->iCategoryFlag == 1 && track->eType == tt_Switch && track->SwitchExtension)
		m_scene.switch_tracks.push_back(track);

	if ((track->iCategoryFlag & 15) == 4 && track->Segment)
	{
		TSegment const &segment = *track->Segment;
		double const length = segment.GetLength();
		if (length <= 0.0)
			return;

		cached_world_lines cached_river;
		double const half_width = 0.5 * std::abs(track->fTrackWidth);
		segment.plan_bounds(cached_river.minimum, cached_river.maximum);
		cached_river.minimum -= glm::dvec2(half_width);
		cached_river.maximum += glm::dvec2(half_width);
		// the banks in the plan: plan_frame() gives the point and the across of the world
		auto const banks = [&segment, half_width](double const at) {
			glm::dvec3 center;
			glm::dvec3 across;
			segment.plan_frame(at, center, across);
			glm::dvec3 const plan_center = world_geometry::plan_point(center);
			glm::dvec3 const plan_across = world_geometry::plan_vector(across);
			return std::pair{plan_center + plan_across * half_width, plan_center - plan_across * half_width};
		};
		auto [previous_left, previous_right] = banks(0.0);
		double distance = std::min(5.0, length);
		bool last = false;
		while (!last)
		{
			auto const [left, right] = banks(distance);
			append_cached_line(cached_river, glm::vec3(previous_left), glm::vec3(left), 0, 1.0f);
			append_cached_line(cached_river, glm::vec3(previous_right), glm::vec3(right), 0, 1.0f);
			previous_left = left;
			previous_right = right;
			last = distance >= length;
			distance = std::min(distance + 5.0, length);
		}
		m_scene.river_lines.push_back(std::move(cached_river));
		return;
	}

	if (track->iCategoryFlag != 1 ||
	    (track->eEnvironment != e_tunnel && track->eEnvironment != e_bridge))
		return;

	auto cache_environment_segment = [this, track](TSegment const *segment) {
		if (!segment)
			return;
		cached_world_lines cached_lines;
		cached_lines.minimum = glm::dvec2(std::numeric_limits<double>::max());
		cached_lines.maximum = glm::dvec2(std::numeric_limits<double>::lowest());
		cached_lines.color = track->eEnvironment == e_tunnel ?
			IM_COL32(190, 125, 235, 230) : IM_COL32(70, 205, 225, 230);
		std::vector<gfx::basic_vertex> vertices;
		segment->render_lines(vertices, 0.5f);
		for (std::size_t idx = 0; idx + 1 < vertices.size(); idx += 2)
			append_cached_line(cached_lines, vertices[idx].position, vertices[idx + 1].position, 0, 1.0f);
		if (!cached_lines.vertices.empty())
			m_scene.environment_lines.push_back(std::move(cached_lines));
	};

	if (track->eType == tt_Switch && track->SwitchExtension)
	{
		cache_environment_segment(track->SwitchExtension->Segments[0].get());
		cache_environment_segment(track->SwitchExtension->Segments[1].get());
	}
	else if (track->eType == tt_Normal)
		cache_environment_segment(track->Segment.get());
}

int ui::map_panel::build_signal_track_tree(std::size_t const first, std::size_t const last)
{
	signal_track_node node;
	node.first = first;
	node.last = last;
	node.minimum = glm::dvec2(std::numeric_limits<double>::max());
	node.maximum = glm::dvec2(std::numeric_limits<double>::lowest());
	for (std::size_t idx = first; idx < last; ++idx)
	{
		node.minimum = glm::min(node.minimum, m_scene.signal_tracks[idx].minimum);
		node.maximum = glm::max(node.maximum, m_scene.signal_tracks[idx].maximum);
	}

	auto const node_index = static_cast<int>(m_scene.signal_track_tree.size());
	m_scene.signal_track_tree.push_back(node);
	if (last - first <= 8)
		return node_index;

	glm::dvec2 const extent = node.maximum - node.minimum;
	int const axis = extent.x >= extent.y ? 0 : 1;
	std::size_t const middle = std::midpoint(first, last);
	std::nth_element(
		m_scene.signal_tracks.begin() + static_cast<std::ptrdiff_t>(first),
		m_scene.signal_tracks.begin() + static_cast<std::ptrdiff_t>(middle),
		m_scene.signal_tracks.begin() + static_cast<std::ptrdiff_t>(last),
		[axis](signal_track_entry const &lhs, signal_track_entry const &rhs) {
			return lhs.minimum[axis] + lhs.maximum[axis] <
			       rhs.minimum[axis] + rhs.maximum[axis];
		});

	int const left = build_signal_track_tree(first, middle);
	int const right = build_signal_track_tree(middle, last);
	m_scene.signal_track_tree[static_cast<std::size_t>(node_index)].left = left;
	m_scene.signal_track_tree[static_cast<std::size_t>(node_index)].right = right;
	return node_index;
}

void ui::map_panel::find_nearest_signal_track(
	int const node_index, glm::dvec3 const &position, TTrack *&nearest_track,
	double &nearest_distance2, std::size_t &nearest_order) const
{
	if (node_index < 0)
		return;

	auto const &node = m_scene.signal_track_tree[static_cast<std::size_t>(node_index)];
	// the bounds of the tracks are in the plan, the position is in the world
	glm::dvec3 const plan_position = world_geometry::plan_point(position);
	glm::dvec2 const point(plan_position.x, plan_position.z);
	if (glm::dvec2 const offset = glm::max(glm::max(node.minimum - point, point - node.maximum), glm::dvec2(0.0));
	    glm::dot(offset, offset) > nearest_distance2)
		return;

	if (node.left < 0 || node.right < 0)
	{
		for (std::size_t idx = node.first; idx < node.last; ++idx)
		{
			TTrack *track = m_scene.signal_tracks[idx].track;
			if (!track || !track->Segment)
				continue;
			glm::dvec3 const nearest_point = world_geometry::plan_point(track->Segment->get_nearest_point(position));
			glm::dvec2 const track_offset(point.x - nearest_point.x, point.y - nearest_point.z);
			double const distance2 = glm::dot(track_offset, track_offset);
			if (distance2 < nearest_distance2 ||
			    (distance2 == nearest_distance2 && m_scene.signal_tracks[idx].sequence_order < nearest_order))
			{
				nearest_distance2 = distance2;
				nearest_track = track;
				nearest_order = m_scene.signal_tracks[idx].sequence_order;
			}
		}
		return;
	}

	auto const bounds_distance2 = [this, &point](int const child_index) {
		auto const &child = m_scene.signal_track_tree[static_cast<std::size_t>(child_index)];
		glm::dvec2 const child_offset =
			glm::max(glm::max(child.minimum - point, point - child.maximum), glm::dvec2(0.0));
		return glm::dot(child_offset, child_offset);
	};
	int first_child = node.left;
	int second_child = node.right;
	if (bounds_distance2(second_child) < bounds_distance2(first_child))
		std::swap(first_child, second_child);
	find_nearest_signal_track(first_child, position, nearest_track, nearest_distance2, nearest_order);
	find_nearest_signal_track(second_child, position, nearest_track, nearest_distance2, nearest_order);
}

glm::dvec2 ui::map_panel::map_signal_direction(glm::dvec3 const &position, float const facing_angle) const
{
	TTrack *nearest_track = nullptr;
	double nearest_distance2 = std::numeric_limits<double>::max();
	std::size_t nearest_order = std::numeric_limits<std::size_t>::max();
	if (!m_scene.signal_track_tree.empty())
		find_nearest_signal_track(0, position, nearest_track, nearest_distance2, nearest_order);
	if (!nearest_track || !nearest_track->Segment)
		return glm::dvec2(1.0, 0.0);

	double const path_length = nearest_track->Segment->GetLength();
	if (!(path_length > 0.0) || !std::isfinite(path_length))
		return glm::dvec2(1.0, 0.0);

	double const segment_distance = nearest_track->Segment->find_nearest_point(position) * path_length;
	glm::dvec3 const track_direction = world_geometry::plan_vector(nearest_track->Segment->GetDirection(segment_distance));
	glm::dvec2 direction(track_direction.x, track_direction.z);
	if (glm::length2(direction) <= 1e-8)
		return glm::dvec2(1.0, 0.0);

	direction = glm::normalize(direction);
	float const yaw = glm::radians(facing_angle);
	if (glm::dvec2 const signal_facing(-std::sin(yaw), -std::cos(yaw));
	    glm::dot(direction, signal_facing) < 0.0)
		direction = -direction;
	return direction;
}

void ui::map_panel::cache_signal_directions()
{
	for (auto const &object : map::Objects.entries)
	{
		auto const semaphore = std::dynamic_pointer_cast<map::semaphore>(object);
		if (!semaphore)
			continue;

		cached_semaphore &cache = m_scene.signal_caches[semaphore.get()];
		cache.lights.resize(semaphore->models.size());
		for (std::size_t idx = 0; idx < semaphore->models.size(); ++idx)
		{
			TAnimModel *model = semaphore->models[idx];
			cached_signal_light &light = cache.lights[idx];
			light.model = model;
			light.direction = map_signal_direction(
				model ? glm::dvec3(model->location()) : glm::dvec3(semaphore->location),
				model ? model->Angles().y : 0.0f);
			light.direction_valid = true;
		}
		if (semaphore->models.empty())
		{
			cache.fallback.direction =
				map_signal_direction(world_geometry::plan_world_point(glm::dvec3(semaphore->location)), 0.0f);
			cache.fallback.direction_valid = true;
		}
	}
}

void ui::map_panel::cache_static_station_labels()
{
	for (basic_event const *source_event : simulation::Events.sequence())
	{
		if (!source_event || source_event->input_command() != TCommandType::cm_PassengerStopPoint)
			continue;
		std::string name = source_event->input_text();
		constexpr std::string_view stop_point_prefix = "PassengerStopPoint:";
		if (!name.starts_with(stop_point_prefix))
			continue;
		name = Bezogonkow(name.substr(stop_point_prefix.size()), true);
		if (!name.empty())
			m_scene.station_labels.emplace_back(
				std::move(name), world_geometry::plan_point(source_event->input_location()));
	}
}

void ui::map_panel::cache_static_platforms()
{
	for (sweep_node const *sweep : simulation::Sweeps.sequence())
	{
		if (!sweep || !sweep->definition().platform)
			continue;

		glm::dvec3 low;
		glm::dvec3 high;
		glm::dvec3 shift;
		if (!sweep->bounds(low, high, shift))
			continue;

		auto const &definition = sweep->definition();
		double const near_side = definition.lateral >= 0.0 ? low.y : high.y;
		double const far_side = definition.lateral >= 0.0 ? high.y : low.y;
		double const start = std::clamp(sweep->start(), 0.0, sweep->length());
		double const end = std::clamp(sweep->end(), start, sweep->length());
		if (end - start < 0.1)
			continue;

		cached_world_lines cached_platform;
		cached_platform.minimum = glm::dvec2(std::numeric_limits<double>::max());
		cached_platform.maximum = glm::dvec2(std::numeric_limits<double>::lowest());
		auto const edge_position = [sweep, &definition, &shift](double at, double side) {
			auto const frame = sweep->frame_at(at);
			double const offset = definition.lateral + sweep->setback(frame) + side + shift.y;
			return world_geometry::plan_point(frame.position + frame.left * offset);
		};
		double distance = start;
		auto near_previous = edge_position(distance, near_side);
		auto far_previous = edge_position(distance, far_side);
		while (distance < end)
		{
			distance = std::min(distance + 3.0, end);
			auto const near_current = edge_position(distance, near_side);
			auto const far_current = edge_position(distance, far_side);
			append_cached_line(cached_platform, glm::vec3(near_previous), glm::vec3(near_current),
			                   IM_COL32(255, 190, 90, 255), 1.5f);
			append_cached_line(cached_platform, glm::vec3(far_previous), glm::vec3(far_current),
			                   IM_COL32(220, 155, 75, 220), 1.0f);
			near_previous = near_current;
			far_previous = far_current;
		}
		append_cached_line(cached_platform, glm::vec3(edge_position(start, near_side)),
		                   glm::vec3(edge_position(start, far_side)), IM_COL32(255, 225, 160, 255), 1.0f);
		append_cached_line(cached_platform, glm::vec3(near_previous), glm::vec3(far_previous),
		                   IM_COL32(255, 225, 160, 255), 1.0f);
		if (!cached_platform.vertices.empty())
			m_scene.platform_lines.push_back(std::move(cached_platform));
	}
}

float ui::map_panel::get_vehicle_rotation() const
{
	if (!simulation::Train)
		return 0.0f;

	TDynamicObject const *vehicle = simulation::Train->Dynamic();
	if (!vehicle)
		return 0.0f;

	glm::vec3 front = world_geometry::plan_vector(glm::dvec3(vehicle->VectorFront())) * (vehicle->DirectionGet() > 0 ? 1.0 : -1.0);
	glm::vec2 north_ptr(0.0f, 1.0f);
	return glm::atan(front.z, front.x) - glm::atan(north_ptr.y, north_ptr.x);
}

void ui::map_panel::prepare_static_view_cache(glm::mat4 const &transform)
{
	if (m_static_view_cache_valid &&
	    m_cached_scene_generation == m_scene.generation &&
	    m_cached_view_transform == transform)
		return;

	m_section_handles.clear();
	m_colored_paths.roads.clear();
	m_visible_switch_tracks.clear();
	m_cached_section_lines.clear();
	m_cached_road_lines.clear();

	for (auto const &section : map::Objects.section_geometry)
	{
		if (map_world_bounds_visible(
			    section.minimum, section.maximum, transform, ImVec2(0.0f, 0.0f),
			    glm::vec2(2.0f), 0.0f, 0.25f))
			m_section_handles.push_back(section.geometry);
	}
	for (auto const &section : map::Objects.road_geometry)
	{
		if (map_world_bounds_visible(
			    section.minimum, section.maximum, transform, ImVec2(0.0f, 0.0f),
			    glm::vec2(2.0f), 0.0f, 0.25f))
			m_colored_paths.roads.push_back(section.geometry);
	}

	ImVec2 const origin(0.0f, 0.0f);
	glm::vec2 const surface_size(2.0f, 2.0f);
	auto segment_visible = [&transform, origin, surface_size](TSegment const *segment) {
		if (!segment)
			return false;
		glm::dvec2 minimum;
		glm::dvec2 maximum;
		segment->plan_bounds(minimum, maximum);
		return map_world_bounds_visible(minimum, maximum, transform, origin, surface_size, 0.0f, 0.25f);
	};

	for (TTrack *track : m_scene.switch_tracks) {
		if (!track || track->iCategoryFlag != 1 || track->eType != tt_Switch || !track->SwitchExtension)
			continue;
		if (segment_visible(track->SwitchExtension->Segments[0].get()) ||
		    segment_visible(track->SwitchExtension->Segments[1].get()))
			m_visible_switch_tracks.push_back(track);
	}

	auto cache_geometry_lines = [&transform](std::vector<gfx::geometrybank_handle> const &handles,
	                                         std::vector<glm::vec4> &lines) {
		for (gfx::geometrybank_handle const &handle : handles)
		{
			if (handle == null_handle)
				continue;
			auto const &vertices = GfxRenderer->Vertices(handle);
			for (std::size_t idx = 0; idx + 1 < vertices.size(); idx += 2)
			{
				glm::vec4 const first = transform * glm::vec4(vertices[idx].position, 1.0f);
				glm::vec4 const second = transform * glm::vec4(vertices[idx + 1].position, 1.0f);
				lines.emplace_back(first.x, first.z, second.x, second.z);
			}
		}
	};
	cache_geometry_lines(m_section_handles, m_cached_section_lines);
	cache_geometry_lines(m_colored_paths.roads, m_cached_road_lines);

	m_cached_scene_generation = m_scene.generation;
	m_cached_view_transform = transform;
	m_static_view_cache_valid = true;
}

void ui::map_panel::collect_map_geometry(glm::mat4 const &transform)
{
	prepare_static_view_cache(transform);

	m_colored_paths.switches.clear();
	m_colored_paths.future.clear();
	m_colored_paths.occupied.clear();
	m_colored_paths.highlighted.clear();

	for (TTrack *track : m_visible_switch_tracks)
		track->get_map_active_paths(m_colored_paths);

	for (TTrack *track : simulation::Paths.sequence())
	{
		if (track && track->iCategoryFlag == 1 && !track->Dynamics.empty())
			track->get_map_future_paths(m_colored_paths);
	}

    for (std::pair<TTrack*, int> &entry : highlighted_switches) {
        if (entry.first)
            entry.first->get_map_paths_for_state(m_colored_paths, entry.second);
    }
}

void ui::map_panel::render_grid(
	ImDrawList *draw_list, ImVec2 origin, glm::vec2 surface_size, glm::mat4 const &transform) const
{
	const auto to_screen = [&transform, origin, surface_size](glm::dvec3 const &position) {
		glm::vec4 const ndc = transform * glm::vec4(glm::vec3(position), 1.0f);
		return ImVec2(origin.x + (ndc.x + 1.0f) * 0.5f * surface_size.x,
		              origin.y + (1.0f - ndc.z) * 0.5f * surface_size.y);
	};
	const auto world_at = [&transform](float x, float z) {
		glm::vec4 const position = glm::inverse(transform) * glm::vec4(x, 0.0f, z, 1.0f);
		return glm::dvec2(position.x, position.z);
	};

	glm::dvec2 const world_x = world_at(1.0f, 0.0f) - world_at(0.0f, 0.0f);
	glm::dvec2 const world_z = world_at(0.0f, 1.0f) - world_at(0.0f, 0.0f);
	auto const screen_origin = to_screen(glm::dvec3(0.0));
	auto const screen_x = to_screen(glm::dvec3(world_x.x, 0.0, world_x.y));
	auto const screen_z = to_screen(glm::dvec3(world_z.x, 0.0, world_z.y));
	float const x_pixels_per_meter = glm::length(glm::vec2(screen_x.x - screen_origin.x, screen_x.y - screen_origin.y));
	float const z_pixels_per_meter = glm::length(glm::vec2(screen_z.x - screen_origin.x, screen_z.y - screen_origin.y));
	float const pixels_per_meter = std::min(x_pixels_per_meter, z_pixels_per_meter);
	if (!(pixels_per_meter > 0.0f) || !std::isfinite(pixels_per_meter))
		return;

	double const spacing = nice_distance_step(std::max(100.0, 70.0 / pixels_per_meter));
	std::array<glm::dvec2, 4> corners{
		world_at(-1.0f, -1.0f), world_at(-1.0f, 1.0f),
		world_at(1.0f, -1.0f), world_at(1.0f, 1.0f)};
	glm::dvec2 minimum(std::numeric_limits<double>::max());
	glm::dvec2 maximum(std::numeric_limits<double>::lowest());
	for (auto const &corner : corners)
	{
		minimum = glm::min(minimum, corner);
		maximum = glm::max(maximum, corner);
	}

	ImU32 const color = IM_COL32(110, 125, 135, 55);
	auto const first_x = static_cast<std::int64_t>(std::floor(minimum.x / spacing));
	auto const last_x = static_cast<std::int64_t>(std::floor(maximum.x / spacing));
	for (std::int64_t x_index = first_x; x_index <= last_x; ++x_index)
	{
		double const x = static_cast<double>(x_index) * spacing;
		auto a = to_screen(glm::dvec3(x, 0.0, minimum.y));
		auto b = to_screen(glm::dvec3(x, 0.0, maximum.y));
		if (map_has_vertex_budget(draw_list) && clip_map_line(a, b, origin, surface_size))
			draw_list->AddLine(a, b, color);
	}
	auto const first_z = static_cast<std::int64_t>(std::floor(minimum.y / spacing));
	auto const last_z = static_cast<std::int64_t>(std::floor(maximum.y / spacing));
	for (std::int64_t z_index = first_z; z_index <= last_z; ++z_index)
	{
		double const z = static_cast<double>(z_index) * spacing;
		auto a = to_screen(glm::dvec3(minimum.x, 0.0, z));
		auto b = to_screen(glm::dvec3(maximum.x, 0.0, z));
		if (map_has_vertex_budget(draw_list) && clip_map_line(a, b, origin, surface_size))
			draw_list->AddLine(a, b, color);
	}
}

ImVec2 ui::map_panel::object_view::to_screen(glm::vec3 const &Position) const
{
	glm::vec4 const ndc = transform * glm::vec4(Position, 1.0f);
	return ImVec2(origin.x + (ndc.x + 1.0f) * 0.5f * surface_size.x,
	              origin.y + (1.0f - ndc.z) * 0.5f * surface_size.y);
}

glm::vec2 ui::map_panel::object_view::screen_direction(glm::dvec2 const &Direction) const
{
	glm::vec4 const transformed =
		transform * glm::vec4(static_cast<float>(Direction.x), 0.0f, static_cast<float>(Direction.y), 0.0f);
	glm::vec2 const direction(transformed.x * surface_size.x * 0.5f, -transformed.z * surface_size.y * 0.5f);
	if (glm::length2(direction) <= 1e-8f || !std::isfinite(glm::length2(direction)))
		return glm::vec2(1.0f, 0.0f);
	return glm::normalize(direction);
}

void ui::map_panel::render_map_lines(
	ImDrawList *draw_list, ImVec2 origin, glm::vec2 surface_size, glm::mat4 const &transform, double const scale_length)
{
	m_hovered_map_object.reset();
	object_view view;
	view.draw_list = draw_list;
	view.origin = origin;
	view.surface_size = surface_size;
	view.transform = transform;
	view.scale_length = scale_length;
	view.mouse_position = ImGui::GetMousePos();
	view.mouse_over_map =
		map_point_in_rect(view.mouse_position, origin, ImVec2(origin.x + surface_size.x, origin.y + surface_size.y));
	view.now = std::chrono::steady_clock::now();

	render_background_lines(view);

	// the rails, and the paths over them, have a budget of their own, left after the background: zoomed out over a scenery of
	// many roads they are still drawn
	for (glm::vec4 const &line : m_cached_section_lines)
	{
		if (!map_has_vertex_budget(draw_list, 12, map_static_vertex_limit))
			break;
		map_draw_cached_line(draw_list, line, origin, surface_size, IM_COL32(190, 195, 200, 255));
	}
	for (auto const &handle : m_colored_paths.future)
		map_draw_geometry(view.draw_list, handle, transform, origin, surface_size, IM_COL32(180, 180, 65, 255), 1.5f);
	for (auto const &handle : m_colored_paths.switches)
		map_draw_geometry(view.draw_list, handle, transform, origin, surface_size, IM_COL32(0, 255, 0, 255), 1.0f);
	for (auto const &handle : m_colored_paths.occupied)
		map_draw_geometry(view.draw_list, handle, transform, origin, surface_size, IM_COL32(255, 0, 0, 255), 1.5f);
	for (auto const &handle : m_colored_paths.highlighted)
		map_draw_geometry(view.draw_list, handle, transform, origin, surface_size, IM_COL32(75, 75, 255, 255), 1.0f);

	render_objects(view);
}

void ui::map_panel::render_background_lines(object_view const &view) const
{
	for (auto const &body : m_scene.water_outlines)
		render_water_outline(view, body);

	float const pixels_per_meter = glm::length(glm::vec2(
		view.to_screen(glm::vec3(1.0f, 0.0f, 0.0f)).x - view.to_screen(glm::vec3(0.0f)).x,
		view.to_screen(glm::vec3(1.0f, 0.0f, 0.0f)).y - view.to_screen(glm::vec3(0.0f)).y));
	double const river_step = std::clamp(4.0 / std::max(static_cast<double>(pixels_per_meter), 1e-6), 5.0, 50.0);
	render_river_lines(view, river_step);
	render_environment_lines(view);
	render_road_lines(view);
}

void ui::map_panel::render_water_outline(object_view const &view, cached_water_outline const &body) const
{
	ImDrawList *const draw_list = view.draw_list;
	ImVec2 const origin = view.origin;
	glm::vec2 const surface_size = view.surface_size;
	glm::mat4 const &transform = view.transform;
	if (!map_has_vertex_budget(draw_list, 2048, map_background_vertex_limit))
		return;
	if (!map_world_bounds_visible(
		    body.minimum, body.maximum, transform, origin, surface_size, static_cast<float>(body.level)))
		return;

	std::vector<ImVec2> outline;
	outline.reserve(std::min<std::size_t>(body.points.size(), 256));
	for (auto const &point : body.points)
	{
		auto const screen = view.to_screen(glm::vec3(point.x, body.level, point.y));
		if (outline.empty() || glm::length(glm::vec2(screen.x - outline.back().x, screen.y - outline.back().y)) >= 3.0f)
			outline.push_back(screen);
	}
	if (outline.size() > 256)
	{
		std::vector<ImVec2> reduced;
		reduced.reserve(256);
		for (std::size_t index = 0; index < 256; ++index)
			reduced.push_back(outline[index * outline.size() / 256]);
		outline = std::move(reduced);
	}

	if (outline.size() < 3)
		return;

	if (int const estimated_fill_vertices = static_cast<int>(outline.size()) * 6;
	    map_has_vertex_budget(draw_list, estimated_fill_vertices, map_background_vertex_limit))
		draw_list->AddConcavePolyFilled(outline.data(), static_cast<int>(outline.size()), IM_COL32(35, 115, 165, 80));

	for (std::size_t index = 0;
	     index < outline.size() && map_has_vertex_budget(draw_list, 12, map_background_vertex_limit); ++index)
	{
		auto start = outline[index];
		auto end = outline[(index + 1) % outline.size()];
		if (clip_map_line(start, end, origin, surface_size))
			draw_list->AddLine(start, end, IM_COL32(80, 190, 230, 230), 2.0f);
	}
}

void ui::map_panel::render_river_lines(object_view const &view, double const river_step) const
{
	ImDrawList *const draw_list = view.draw_list;
	ImVec2 const origin = view.origin;
	glm::vec2 const surface_size = view.surface_size;
	glm::mat4 const &transform = view.transform;
	auto const river_stride = static_cast<std::size_t>(std::ceil(river_step / 5.0));
	for (auto const &river : m_scene.river_lines)
	{
		if (!map_world_bounds_visible(
			    river.minimum, river.maximum, transform, origin, surface_size, 0.0f, 2.0f))
			continue;
		std::size_t const segment_count = river.vertices.size() / 4;
		for (std::size_t first_segment = 0;
		     first_segment < segment_count &&
			     map_has_vertex_budget(draw_list, 12, map_background_vertex_limit);
		     first_segment += river_stride)
		{
			std::size_t const last_segment = std::min(first_segment + river_stride, segment_count) - 1;
			std::size_t const first_vertex = first_segment * 4;
			std::size_t const last_vertex = last_segment * 4;
			auto left_start = view.to_screen(river.vertices[first_vertex]);
			if (ImVec2 left_end = view.to_screen(river.vertices[last_vertex + 1]);
			    clip_map_line(left_start, left_end, origin, surface_size))
				draw_list->AddLine(left_start, left_end, IM_COL32(80, 190, 230, 230), 1.5f);
			auto right_start = view.to_screen(river.vertices[first_vertex + 2]);
			if (ImVec2 right_end = view.to_screen(river.vertices[last_vertex + 3]);
			    map_has_vertex_budget(draw_list, 12, map_background_vertex_limit) &&
			    clip_map_line(right_start, right_end, origin, surface_size))
				draw_list->AddLine(right_start, right_end, IM_COL32(80, 190, 230, 230), 1.5f);
		}
	}
}

void ui::map_panel::render_environment_lines(object_view const &view) const
{
	ImDrawList *const draw_list = view.draw_list;
	ImVec2 const origin = view.origin;
	glm::vec2 const surface_size = view.surface_size;
	glm::mat4 const &transform = view.transform;
	for (auto const &lines : m_scene.environment_lines)
	{
		if (lines.vertices.empty() || !map_has_vertex_budget(draw_list, 12, map_background_vertex_limit))
			continue;
		if (!map_world_bounds_visible(
			    lines.minimum, lines.maximum, transform, origin, surface_size, 0.0f, 3.0f))
			continue;
		for (std::size_t idx = 0; idx + 1 < lines.vertices.size(); idx += 2)
		{
			if (!map_has_vertex_budget(draw_list, 12, map_background_vertex_limit))
				break;
			auto a = view.to_screen(lines.vertices[idx]);
			auto b = view.to_screen(lines.vertices[idx + 1]);
			if (clip_map_line(a, b, origin, surface_size))
				draw_list->AddLine(a, b, lines.color, 3.0f);
		}
	}
}

void ui::map_panel::render_road_lines(object_view const &view) const
{
	ImDrawList *const draw_list = view.draw_list;
	ImVec2 const origin = view.origin;
	glm::vec2 const surface_size = view.surface_size;
	for (glm::vec4 const &line : m_cached_road_lines)
	{
		if (!map_has_vertex_budget(draw_list, 12, map_background_vertex_limit))
			break;
		map_draw_cached_line(draw_list, line, origin, surface_size, IM_COL32(235, 165, 65, 255));
	}
}

int ui::map_panel::signal_layer(object_view const &view, std::shared_ptr<map::map_object> const &object) const
{
	auto const semaphore = std::dynamic_pointer_cast<map::semaphore>(object);
	if (!semaphore)
		return 0;
	if (auto const cache_it = m_scene.signal_caches.find(semaphore.get()); cache_it != m_scene.signal_caches.end())
	{
		glm::dvec2 const direction = cache_it->second.lights.empty()
			? cache_it->second.fallback.direction
			: cache_it->second.lights.front().direction;
		glm::vec4 const transformed_direction =
			view.transform * glm::vec4(static_cast<float>(direction.x), 0.0f,
			                           static_cast<float>(direction.y), 0.0f);
		return -transformed_direction.z > 0.0f ? 1 : 2;
	}
	return 0;
}

void ui::map_panel::render_objects(object_view const &view)
{
	struct OrderedMapObject
	{
		int signal_layer;
		float screen_y;
		std::shared_ptr<map::map_object> object;
	};
	std::vector<OrderedMapObject> visible_map_objects;
	visible_map_objects.reserve(map::Objects.entries.size());
	for (auto const &object : map::Objects.entries)
	{
		glm::vec4 const ndc = view.transform * glm::vec4(object->location, 1.0f);
		if (std::abs(ndc.x) > 1.2f || std::abs(ndc.z) > 1.2f)
			continue;
		float const screen_y = view.origin.y + (1.0f - ndc.z) * 0.5f * view.surface_size.y;
		visible_map_objects.emplace_back(signal_layer(view, object), screen_y, object);
	}
	std::ranges::stable_sort(
		visible_map_objects, [](auto const &lhs, auto const &rhs) {
			return std::tie(lhs.signal_layer, lhs.screen_y) <
			       std::tie(rhs.signal_layer, rhs.screen_y);
		});

	ImDrawList *const draw_list = view.draw_list;
	for (auto const &entry : visible_map_objects)
	{
		if (!map_has_vertex_budget(draw_list, 16, map_symbol_vertex_limit))
			break;
		render_object(view, entry.object);
	}
}

void ui::map_panel::render_object(object_view const &view, std::shared_ptr<map::map_object> const &object)
{
	ImDrawList *const draw_list = view.draw_list;
	if (auto const semaphore = std::dynamic_pointer_cast<map::semaphore>(object))
	{
		draw_signal(view, semaphore);
		return;
	}

	auto const object_position = view.to_screen(object->location);
	if (object_position.x < view.origin.x - 10.0f || object_position.x > view.origin.x + view.surface_size.x + 10.0f ||
	    object_position.y < view.origin.y - 10.0f || object_position.y > view.origin.y + view.surface_size.y + 10.0f)
		return;

	if (auto const indicator = std::dynamic_pointer_cast<map::track_indicator>(object))
	{
		draw_track_indicator(view, *indicator, object_position);
		return;
	}

	bool const object_hovered = view.mouse_over_map &&
		glm::length2(glm::vec2(view.mouse_position.x - object_position.x, view.mouse_position.y - object_position.y)) <= 100.0f;
	if (object_hovered)
		m_hovered_map_object = object;

	if (auto const launcher = std::dynamic_pointer_cast<map::launcher>(object);
	    launcher && launcher->type == map::launcher::level_crossing)
	{
		map_draw_level_crossing(draw_list, object_position, object_hovered);
		return;
	}

	ImU32 color = IM_COL32(255, 220, 70, 255);
	if (std::dynamic_pointer_cast<map::launcher>(object))
		color = IM_COL32(255, 150, 50, 255);
	else if (std::dynamic_pointer_cast<map::track_switch>(object))
		color = IM_COL32(80, 190, 255, 255);
	else if (std::dynamic_pointer_cast<map::obstacle>(object))
		color = IM_COL32(255, 80, 80, 255);
	draw_list->AddCircleFilled(object_position, object_hovered ? 5.0f : 3.0f, color);
	if (object_hovered)
		draw_list->AddCircle(object_position, 9.0f, IM_COL32(120, 200, 255, 255), 0, 2.0f);
}

void ui::map_panel::draw_signal(object_view const &view, std::shared_ptr<map::semaphore> const &sem)
{
	cached_semaphore &signal_cache = m_scene.signal_caches[sem.get()];
	signal_cache.lights.resize(sem->models.size());
	if (sem->models.empty())
	{
		draw_signal_head(view, sem, nullptr, world_geometry::plan_world_point(glm::dvec3(sem->location)), signal_cache.fallback);
		return;
	}
	for (std::size_t idx = 0; idx < sem->models.size(); ++idx)
		draw_signal_head(view, sem, sem->models[idx], sem->models[idx]->location(), signal_cache.lights[idx]);
}

// a head of the signal: Location is the place of its model in the world
void ui::map_panel::draw_signal_head(
	object_view const &view, std::shared_ptr<map::semaphore> const &sem, TAnimModel *model, glm::dvec3 const &location,
	cached_signal_light &cache)
{
	ImVec2 const center = view.to_screen(glm::vec3(world_geometry::plan_point(location)));
	if (float constexpr signal_cull_margin = 80.0f;
	    center.x < view.origin.x - signal_cull_margin ||
	    center.x > view.origin.x + view.surface_size.x + signal_cull_margin ||
	    center.y < view.origin.y - signal_cull_margin ||
	    center.y > view.origin.y + view.surface_size.y + signal_cull_margin)
		return;

	if (cache.model != model)
	{
		cache.model = model;
		cache.direction_valid = false;
		cache.valid = false;
	}
	if (model && (!cache.valid || view.now - cache.refreshed_at >= std::chrono::milliseconds(100)))
	{
		cache.colors.clear();
		for (int i = 0; i < iMaxNumLights; ++i)
		{
			auto const state = model->LightGet(i);
			if (!state)
				continue;
			glm::vec3 const base_color = std::get<2>(*state).value_or(glm::vec3(0.5f));
			float const opacity = map_signal_light_opacity(*state);
			cache.colors.resize(static_cast<std::size_t>(i) + 1, 0);
			cache.colors[static_cast<std::size_t>(i)] = static_cast<std::uint32_t>(IM_COL32(
				map_color_component(base_color.x),
				map_color_component(base_color.y),
				map_color_component(base_color.z),
				static_cast<int>(opacity * 255.0f)));
		}
		cache.refreshed_at = view.now;
		cache.valid = true;
	}
	if (!cache.direction_valid)
	{
		cache.direction = map_signal_direction(location, model ? model->Angles().y : 0.0f);
		cache.direction_valid = true;
	}

	glm::vec2 const post_direction = view.screen_direction(cache.direction);
	if (sem->shunting)
		draw_shunting_head(view, sem, center, post_direction, cache);
	else
		draw_main_head(view, sem, center, post_direction, cache);
}

void ui::map_panel::draw_shunting_head(
	object_view const &view, std::shared_ptr<map::semaphore> const &sem, ImVec2 const center, glm::vec2 const post_direction,
	cached_signal_light const &cache)
{
	ImDrawList *const draw_list = view.draw_list;
	ImVec2 const mouse_position = view.mouse_position;
	float const scale = std::clamp(static_cast<float>(view.scale_length) / 100.0f, 0.0f, 1.0f);
	float const shunt_post_length = std::lerp(20.0f, 10.0f, scale);
	ImVec2 const head_start(
		center.x + post_direction.x * shunt_post_length,
		center.y + post_direction.y * shunt_post_length);
	glm::vec2 const head_axis(post_direction.x, post_direction.y);
	glm::vec2 const head_normal(-head_axis.y, head_axis.x);
	float const lamp_spacing = std::lerp(10.0f, 0.0f, scale);
	float const head_length = 10.0f + (static_cast<float>(cache.colors.size()) - 1.0f) * lamp_spacing;
	float constexpr head_half_width = 5.0f;
	std::array<ImVec2, 4> const head_corners {
		ImVec2(head_start.x - head_normal.x * head_half_width, head_start.y - head_normal.y * head_half_width),
		ImVec2(head_start.x + head_axis.x * head_length - head_normal.x * head_half_width,
		       head_start.y + head_axis.y * head_length - head_normal.y * head_half_width),
		ImVec2(head_start.x + head_axis.x * head_length + head_normal.x * head_half_width,
		       head_start.y + head_axis.y * head_length + head_normal.y * head_half_width),
		ImVec2(head_start.x + head_normal.x * head_half_width, head_start.y + head_normal.y * head_half_width)};
	draw_list->AddLine(center, head_start, IM_COL32(150, 150, 150, 255), 5.0f);
	glm::vec2 const mouse_from_head(mouse_position.x - head_start.x, mouse_position.y - head_start.y);
	bool const shunt_hovered = view.mouse_over_map &&
		((std::abs(glm::dot(mouse_from_head, head_axis)) <= head_length &&
		  std::abs(glm::dot(mouse_from_head, head_normal)) <= head_half_width) ||
		 glm::length2(glm::vec2(mouse_position.x - center.x, mouse_position.y - center.y)) <= 100.0f);
	if (shunt_hovered)
	{
		m_hovered_map_object = sem;
		draw_list->AddLine(center, head_start, IM_COL32(120, 200, 255, 255), 8.0f);
	}
	if (sem->shaped)
	{
		bool const clear = std::ranges::any_of(sem->models, [](TAnimModel *signal_model) {
			return map_shaped_signal_clear(signal_model);
		});
		map_draw_shaped_shunting_disc(draw_list, head_start, head_axis, clear, shunt_hovered);
		return;
	}
	ImU32 const head_color = shunt_hovered ? IM_COL32(120, 200, 255, 255) : IM_COL32(0, 0, 0, 255);
	draw_list->AddQuadFilled(head_corners[0], head_corners[1], head_corners[2], head_corners[3], head_color);
	if (shunt_hovered)
	{
		for (std::size_t corner = 0; corner < head_corners.size(); ++corner)
			draw_list->AddLine(head_corners[corner], head_corners[(corner + 1) % head_corners.size()], head_color, 3.0f);
	}
	for (std::size_t idx = 0; idx < cache.colors.size(); ++idx)
	{
		ImU32 const color = cache.colors[cache.colors.size() - 1 - idx];
		if ((color & IM_COL32_A_MASK) == 0)
			continue;
		float const lamp_offset = 5.0f + static_cast<float>(cache.colors.size() - 1 - idx) * lamp_spacing;
		ImVec2 const lamp_position(head_start.x + head_axis.x * lamp_offset, head_start.y + head_axis.y * lamp_offset);
		draw_list->AddCircleFilled(lamp_position, 2.5f, color);
	}
}

void ui::map_panel::draw_main_head(
	object_view const &view, std::shared_ptr<map::semaphore> const &sem, ImVec2 const center, glm::vec2 const post_direction,
	cached_signal_light const &cache)
{
	ImVec2 const mouse_position = view.mouse_position;
	float const post_length = map_signal_post_length(view.scale_length);
	ImVec2 const post_end(center.x + post_direction.x * post_length, center.y + post_direction.y * post_length);
	glm::vec2 const mouse_from_post(mouse_position.x - center.x, mouse_position.y - center.y);
	float const post_projection_clamped = std::clamp(glm::dot(mouse_from_post, post_direction), 0.0f, post_length);
	glm::vec2 const post_nearest(
		center.x + post_direction.x * post_projection_clamped,
		center.y + post_direction.y * post_projection_clamped);
	glm::vec2 const post_distance(mouse_position.x - post_nearest.x, mouse_position.y - post_nearest.y);
	bool const post_hovered = view.mouse_over_map && glm::length2(post_distance) <= 49.0f;

	if (cache.colors.empty())
	{
		draw_unlit_main_head(view, sem, center, post_end, post_direction, post_hovered);
		return;
	}

	draw_lit_main_head(view, sem, center, post_end, post_direction, post_hovered, cache);
}

void ui::map_panel::draw_striped_post(
	ImDrawList *draw_list, ImVec2 const center, glm::vec2 const post_direction, float const post_segment_length,
	ImU32 const stripe) const
{
	for (int segment = 0; segment < 6; segment += 2)
	{
		ImVec2 const segment_start(
			center.x + post_direction.x * post_segment_length * static_cast<float>(segment),
			center.y + post_direction.y * post_segment_length * static_cast<float>(segment));
		ImVec2 const segment_end(
			center.x + post_direction.x * post_segment_length * static_cast<float>(segment + 1),
			center.y + post_direction.y * post_segment_length * static_cast<float>(segment + 1));
		draw_list->AddLine(segment_start, segment_end, stripe, 3.0f);
	}
}

void ui::map_panel::draw_unlit_main_head(
	object_view const &view, std::shared_ptr<map::semaphore> const &sem, ImVec2 const center, ImVec2 const post_end,
	glm::vec2 const post_direction, bool const post_hovered)
{
	ImDrawList *const draw_list = view.draw_list;
	bool const icon_hovered = view.mouse_over_map &&
		(glm::length2(glm::vec2(view.mouse_position.x - post_end.x, view.mouse_position.y - post_end.y)) <= 100.0f ||
		 post_hovered);
	if (icon_hovered)
		m_hovered_map_object = sem;
	if (sem->shaped)
	{
		draw_list->AddLine(center, post_end, IM_COL32(150, 150, 150, 255), 3.0f);
		if (icon_hovered)
			draw_list->AddLine(center, post_end, IM_COL32(120, 200, 255, 255), 5.0f);
		bool const clear = std::ranges::any_of(sem->models, [](TAnimModel *signal_model) {
			return map_shaped_signal_clear(signal_model);
		});
		map_draw_shaped_semaphore_arm(draw_list, post_end, post_direction, clear, icon_hovered);
		return;
	}

	draw_list->AddLine(center, post_end, IM_COL32(255, 255, 255, 255), 3.0f);
	draw_striped_post(
		draw_list, center, post_direction, map_signal_post_length(view.scale_length) / 6.0f,
		IM_COL32(255, 0, 0, 255));
	if (icon_hovered)
	{
		draw_list->AddLine(center, post_end, IM_COL32(120, 200, 255, 255), 5.0f);
		draw_list->AddCircleFilled(post_end, 5.0f, IM_COL32(255, 210, 70, 255));
		draw_list->AddCircle(post_end, 8.0f, IM_COL32(120, 200, 255, 255), 0, 3.0f);
		return;
	}
	draw_list->AddCircleFilled(post_end, 5.0f, IM_COL32(255, 210, 70, 255));
}

void ui::map_panel::draw_lit_main_head(
	object_view const &view, std::shared_ptr<map::semaphore> const &sem, ImVec2 const center, ImVec2 const post_end,
	glm::vec2 const post_direction, bool const post_hovered, cached_signal_light const &cache)
{
	ImDrawList *const draw_list = view.draw_list;
	ImVec2 const mouse_position = view.mouse_position;
	glm::vec2 const head_axis(post_direction.x, post_direction.y);
	float const lamp_spacing =
		std::lerp(10.0f, 0.0f, std::clamp(static_cast<float>(view.scale_length) / 100.0f, 0.0f, 1.0f));
	float const head_half_length =
		std::max(5.0f, (static_cast<float>(cache.colors.size()) - 1.0f) * lamp_spacing * 0.5f + 4.5f);
	ImVec2 const head_center(post_end.x + head_axis.x * head_half_length, post_end.y + head_axis.y * head_half_length);
	glm::vec2 const head_normal(-head_axis.y, head_axis.x);
	float constexpr head_half_width = 5.0f;
	float const head_body_half_length = std::max(0.0f, head_half_length - head_half_width);
	glm::vec2 const mouse_from_head(mouse_position.x - head_center.x, mouse_position.y - head_center.y);
	bool const signal_hovered = view.mouse_over_map &&
		((std::abs(glm::dot(mouse_from_head, head_axis)) <= head_half_length &&
		  std::abs(glm::dot(mouse_from_head, head_normal)) <= head_half_width) ||
		 post_hovered);
	if (signal_hovered)
		m_hovered_map_object = sem;

	draw_list->AddLine(center, post_end, IM_COL32(245, 245, 245, 255), 3.0f);
	draw_striped_post(
		draw_list, center, post_direction, map_signal_post_length(view.scale_length) / 6.0f,
		IM_COL32(220, 55, 55, 255));
	if (signal_hovered)
		draw_list->AddLine(center, post_end, IM_COL32(120, 200, 255, 255), 5.0f);
	ImVec2 const front_cap_center(
		head_center.x + head_axis.x * head_body_half_length,
		head_center.y + head_axis.y * head_body_half_length);
	ImVec2 const rear_cap_center(
		head_center.x - head_axis.x * head_body_half_length,
		head_center.y - head_axis.y * head_body_half_length);
	auto const add_head_shape = [draw_list, front_cap_center, rear_cap_center](ImU32 const color, float const thickness) {
		float const radius = thickness * 0.5f;
		draw_list->AddLine(rear_cap_center, front_cap_center, color, thickness);
		draw_list->AddCircleFilled(front_cap_center, radius, color);
		draw_list->AddCircleFilled(rear_cap_center, radius, color);
	};
	if (signal_hovered)
		add_head_shape(IM_COL32(120, 200, 255, 255), head_half_width * 2.0f + 3.0f);
	else
		add_head_shape(IM_COL32(0, 0, 0, 255), head_half_width * 2.0f);
	for (std::size_t idx = cache.colors.size(); idx-- > 0;)
	{
		if ((cache.colors[idx] & IM_COL32_A_MASK) == 0)
			continue;
		float const offset =
			static_cast<float>(cache.colors.size() - idx - 1) -
			(static_cast<float>(cache.colors.size()) - 1.0f) * 0.5f;
		ImVec2 const lamp_position(
			head_center.x + head_axis.x * offset * lamp_spacing,
			head_center.y + head_axis.y * offset * lamp_spacing);
		draw_list->AddCircleFilled(lamp_position, 3.6f, static_cast<ImU32>(cache.colors[idx]));
	}
}

void ui::map_panel::draw_track_indicator(
	object_view const &view, map::track_indicator const &indicator, ImVec2 const object_position) const
{
	ImDrawList *const draw_list = view.draw_list;
	ImVec2 const mouse_position = view.mouse_position;
	glm::vec3 const track_direction(indicator.direction_to_track.x, 0.0f, indicator.direction_to_track.y);
	glm::vec3 const marker_direction = glm::length2(track_direction) > 1e-8f
		? track_direction
		: glm::vec3(1.0f, 0.0f, 0.0f);
	ImVec2 const direction_end = view.to_screen(indicator.location + marker_direction);
	glm::vec2 post_direction(direction_end.x - object_position.x, direction_end.y - object_position.y);
	if (glm::length2(post_direction) <= 1e-8f || !std::isfinite(glm::length2(post_direction)))
		return;
	post_direction = glm::normalize(post_direction);
	post_direction = glm::vec2(post_direction.y, -post_direction.x);
	float const post_length = map_signal_post_length(view.scale_length) / 3.0f;
	ImVec2 const post_end(
		object_position.x + post_direction.x * post_length,
		object_position.y + post_direction.y * post_length);
	float constexpr sign_radius = 5.5f;
	ImVec2 const sign_center(
		post_end.x + post_direction.x * sign_radius,
		post_end.y + post_direction.y * sign_radius);
	glm::vec2 const sign_normal(-post_direction.y, post_direction.x);
	glm::vec2 const mouse_from_post(mouse_position.x - object_position.x, mouse_position.y - object_position.y);
	float const post_projection = std::clamp(glm::dot(mouse_from_post, post_direction), 0.0f, post_length);
	glm::vec2 const nearest_post_point = glm::vec2(object_position.x, object_position.y) + post_direction * post_projection;
	glm::vec2 const mouse_from_sign(mouse_position.x - sign_center.x, mouse_position.y - sign_center.y);
	bool const indicator_hovered = view.mouse_over_map &&
		(glm::length2(glm::vec2(mouse_position.x, mouse_position.y) - nearest_post_point) <= 25.0f ||
		 (std::abs(glm::dot(mouse_from_sign, post_direction)) <= sign_radius + 3.0f &&
		  std::abs(glm::dot(mouse_from_sign, sign_normal)) <= sign_radius + 3.0f));
	ImU32 const sign_outline = indicator_hovered ? IM_COL32(120, 200, 255, 255) : IM_COL32(245, 245, 245, 255);
	float const outline_thickness = indicator_hovered ? 2.5f : 1.0f;
	draw_list->AddLine(
		object_position, post_end,
		indicator_hovered ? sign_outline : IM_COL32(150, 150, 150, 255),
		indicator_hovered ? 4.0f : 2.0f);

	if (indicator.indicator_type == map::track_indicator::type::w5)
	{
		std::array<ImVec2, 9> const semicircle =
			map_indicator_semicircle(post_end, post_direction, sign_normal, sign_radius);
		std::array<ImVec2, 9> const outer_semicircle =
			map_indicator_semicircle(post_end, post_direction, sign_normal, sign_radius + 1.5f);
		draw_list->AddConvexPolyFilled(semicircle.data(), static_cast<int>(semicircle.size()), IM_COL32(255, 255, 255, 255));
		map_draw_closed_outline(draw_list, semicircle, IM_COL32(0, 0, 0, 255), outline_thickness);
		map_draw_closed_outline(draw_list, outer_semicircle, sign_outline, outline_thickness);
		return;
	}

	std::array<ImVec2, 4> const corners {
		ImVec2(sign_center.x - post_direction.x * sign_radius - sign_normal.x * sign_radius,
		       sign_center.y - post_direction.y * sign_radius - sign_normal.y * sign_radius),
		ImVec2(sign_center.x + post_direction.x * sign_radius - sign_normal.x * sign_radius,
		       sign_center.y + post_direction.y * sign_radius - sign_normal.y * sign_radius),
		ImVec2(sign_center.x + post_direction.x * sign_radius + sign_normal.x * sign_radius,
		       sign_center.y + post_direction.y * sign_radius + sign_normal.y * sign_radius),
		ImVec2(sign_center.x - post_direction.x * sign_radius + sign_normal.x * sign_radius,
		       sign_center.y - post_direction.y * sign_radius + sign_normal.y * sign_radius)};
	draw_list->AddQuadFilled(corners[0], corners[1], corners[2], corners[3], IM_COL32(0, 0, 0, 255));
	map_draw_closed_outline(draw_list, corners, sign_outline, outline_thickness);
	if (indicator.indicator_type == map::track_indicator::type::w4)
	{
		draw_list->AddLine(
			ImVec2(sign_center.x - post_direction.x * 3.5f, sign_center.y - post_direction.y * 3.5f),
			ImVec2(sign_center.x + post_direction.x * 3.5f, sign_center.y + post_direction.y * 3.5f),
			IM_COL32(255, 255, 255, 255), 2.0f);
		draw_list->AddLine(
			ImVec2(sign_center.x - sign_normal.x * 3.5f, sign_center.y - sign_normal.y * 3.5f),
			ImVec2(sign_center.x + sign_normal.x * 3.5f, sign_center.y + sign_normal.y * 3.5f),
			IM_COL32(255, 255, 255, 255), 2.0f);
		return;
	}

	float constexpr z1_radius = 4.5f;
	float constexpr z1_half_gap = 0.6f;
	ImVec2 const upper_chord(sign_center.x + post_direction.x * z1_half_gap, sign_center.y + post_direction.y * z1_half_gap);
	ImVec2 const lower_chord(sign_center.x - post_direction.x * z1_half_gap, sign_center.y - post_direction.y * z1_half_gap);
	std::array<ImVec2, 9> const upper_half = map_indicator_semicircle(upper_chord, post_direction, sign_normal, z1_radius);
	std::array<ImVec2, 9> const lower_half = map_indicator_semicircle(lower_chord, -post_direction, sign_normal, z1_radius);
	draw_list->AddConvexPolyFilled(upper_half.data(), static_cast<int>(upper_half.size()), IM_COL32(255, 255, 255, 255));
	draw_list->AddConvexPolyFilled(lower_half.data(), static_cast<int>(lower_half.size()), IM_COL32(255, 255, 255, 255));
}

void ui::map_panel::gather_stations()
{
	auto const seen{simulation::StationSourcesRevision()};
	if (seen == m_stations_seen)
		return;
	m_stations_seen = seen;
	std::vector<station> stations;
	for (auto &found : simulation::SceneryStations())
	{
		station &added{stations.emplace_back()};
		added.caption = std::move(found.caption);
		added.key = std::move(found.key);
		for (auto const &stop : found.stops)
			added.stops.push_back(stop.point);
		// the next stop kept for the stations still there
		if (auto const old{std::ranges::find(m_stations, added.key, &station::key)}; old != m_stations.end())
			added.next = old->next;
	}
	m_stations = std::move(stations);
}

void ui::map_panel::render_station_list()
{
	gather_stations();
	if (ImGui::BeginChild("##stations", ImVec2(12.0f * ImGui::GetFontSize(), 0.0f), ImGuiChildFlags_Borders))
	{
		ImGui::SetNextItemWidth(-1.0f);
		ImGui::InputTextWithHint("##filter", STR_C("Search"), m_station_filter.data(), m_station_filter.size());
		// the text typed is utf-8, the keys are of the names in windows-1250
		auto const filter{timetable::station_key(utf8_to_win1250(m_station_filter.data()))};
		for (std::size_t index{0}; index < m_stations.size(); ++index)
		{
			station &entry{m_stations[index]};
			if (false == filter.empty() && entry.key.find(filter) == std::string::npos)
				continue;
			ImGui::PushID(static_cast<int>(index));
			if (ImGui::Selectable(entry.caption.c_str()))
				go_to(entry);
			ImGui::PopID();
		}
	}
	ImGui::EndChild();
}

void ui::map_panel::go_to(station &Station)
{
	if (Station.stops.empty())
		return;
	// the stops of the station one after another, at each click
	// in the plan the map is drawn in: the stop itself on the plane
	auto const stop{world_geometry::plan_point(Station.stops[Station.next % Station.stops.size()])};
	++Station.next;
	Global.CameraTeleport = teleport_target(glm::vec3{stop});
	// the map panned by hand goes over to the station; the other modes follow the camera or the vehicle anyway
	if (mode == MODE_MANUAL)
		translate = glm::vec2(stop.x, stop.z) * -zoom;
}

void ui::map_panel::render_labels(glm::mat4 const &transform, ImVec2 origin, glm::vec2 surface_size) const
{
	ImDrawList *draw_list = ImGui::GetWindowDrawList();
	render_station_labels(transform, origin, surface_size);

	ImVec2 const window_position = ImGui::GetWindowPos();
	ImVec2 const map_screen_origin(window_position.x + origin.x, window_position.y + origin.y);
	render_platform_lines(transform, map_screen_origin, surface_size, draw_list);
	render_vehicle_bodies(transform, map_screen_origin, surface_size, draw_list);
	render_vehicle_labels(transform, origin, map_screen_origin, surface_size, draw_list);
}

void ui::map_panel::render_station_labels(
	glm::mat4 const &transform, ImVec2 const origin, glm::vec2 const surface_size) const
{
	ImDrawList *draw_list = ImGui::GetWindowDrawList();
	std::vector<std::string> station_names;
	ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.85f, 0.9f, 1.0f, 1.0f));
	for (auto const &station : m_scene.station_labels)
	{
		if (station.name.empty() || std::ranges::find(station_names, station.name) != station_names.end())
			continue;

		glm::vec4 ndc_pos = transform * glm::vec4(glm::vec3(station.position), 1.0f);
		if (glm::abs(ndc_pos.x) > 1.0f || glm::abs(ndc_pos.z) > 1.0f)
			continue;
		if (!map_has_vertex_budget(
			    draw_list, static_cast<int>(station.name.size() * 8 + 16), map_platform_vertex_limit))
			break;
		station_names.push_back(station.name);

		ImVec2 const text_size = ImGui::CalcTextSize(station.name.c_str());
		glm::vec2 const gui_pos =
			(glm::vec2(ndc_pos.x, -ndc_pos.z) / 2.0f + 0.5f) * glm::vec2(surface_size.x, surface_size.y);
		ImGui::SetCursorPos(ImVec2(
			origin.x + gui_pos.x - text_size.x / 2.0f,
			origin.y + gui_pos.y - text_size.y / 2.0f));
		ImGui::TextUnformatted(station.name.c_str());
	}
	ImGui::PopStyleColor();
}

void ui::map_panel::render_platform_lines(
	glm::mat4 const &transform, ImVec2 const map_screen_origin, glm::vec2 const surface_size,
	ImDrawList *draw_list) const
{
	draw_list->PushClipRect(
		map_screen_origin,
		ImVec2(map_screen_origin.x + surface_size.x, map_screen_origin.y + surface_size.y),
		true);
	auto const to_screen = [&transform, map_screen_origin, surface_size](glm::dvec3 const &position) {
		glm::vec4 const ndc = transform * glm::vec4(glm::vec3(position), 1.0f);
		return ImVec2(
			map_screen_origin.x + (ndc.x + 1.0f) * 0.5f * surface_size.x,
			map_screen_origin.y + (1.0f - ndc.z) * 0.5f * surface_size.y);
	};
	for (auto const &platform : m_scene.platform_lines)
	{
		if (!map_has_vertex_budget(draw_list, 12, map_platform_vertex_limit) || platform.vertices.empty())
			break;
		if (!map_world_bounds_visible(
			    platform.minimum, platform.maximum, transform, map_screen_origin, surface_size, 0.0f, 3.0f))
			continue;
		for (std::size_t idx = 0; idx + 1 < platform.vertices.size(); idx += 2)
		{
			if (!map_has_vertex_budget(draw_list, 16, map_platform_vertex_limit))
				break;
			ImVec2 a = to_screen(platform.vertices[idx]);
			ImVec2 b = to_screen(platform.vertices[idx + 1]);
			if (clip_map_line(a, b, map_screen_origin, surface_size))
				draw_list->AddLine(a, b, platform.line_colors[idx / 2], platform.line_thicknesses[idx / 2]);
		}
	}
	draw_list->PopClipRect();
}

void ui::map_panel::render_vehicle_bodies(
	glm::mat4 const &transform, ImVec2 const map_screen_origin, glm::vec2 const surface_size,
	ImDrawList *draw_list) const
{
	auto const to_screen = [&transform, map_screen_origin, surface_size](glm::dvec3 const &position) {
		glm::vec4 const ndc = transform * glm::vec4(glm::vec3(position), 1.0f);
		return ImVec2(
			map_screen_origin.x + (ndc.x + 1.0f) * 0.5f * surface_size.x,
			map_screen_origin.y + (1.0f - ndc.z) * 0.5f * surface_size.y);
	};
	struct VisibleVehicle
	{
		float screen_y;
		TDynamicObject const *vehicle;
	};
	std::vector<VisibleVehicle> visible_vehicles;
	visible_vehicles.reserve(simulation::Vehicles.sequence().size());
	for (TDynamicObject const *vehicle : simulation::Vehicles.sequence())
	{
		if (!vehicle->MyTrack || (vehicle->MyTrack->iCategoryFlag & 15) != 1)
			continue;

		glm::vec4 const ndc_pos = transform * glm::vec4(glm::vec3(world_geometry::plan_point(vehicle->GetPosition())), 1.0f);
		if (glm::abs(ndc_pos.x) > 1.0f || glm::abs(ndc_pos.z) > 1.0f)
			continue;
		float const screen_y = map_screen_origin.y + (1.0f - ndc_pos.z) * 0.5f * surface_size.y;
		visible_vehicles.emplace_back(screen_y, vehicle);
	}
	std::ranges::stable_sort(
		visible_vehicles, [](auto const &lhs, auto const &rhs) { return lhs.screen_y < rhs.screen_y; });

	TDynamicObject const *const controlled_vehicle =
		simulation::Train ? simulation::Train->Dynamic() : nullptr;
	for (auto const &entry : visible_vehicles)
	{
		TDynamicObject const *const vehicle = entry.vehicle;
		if (!map_has_vertex_budget(draw_list, 16, map_vehicle_vertex_limit) &&
		    vehicle != controlled_vehicle)
			continue;
		bool const is_train_front = vehicle->Prev() == nullptr;
		glm::dvec3 front = world_geometry::plan_vector(vehicle->VectorFront());
		front.y = 0.0;
		double const front_length = glm::length(front);
		if (!(front_length > 0.0) || !std::isfinite(front_length))
			continue;
		front /= front_length;
		glm::dvec3 const side(-front.z, 0.0, front.x);
		double const half_length = vehicle->GetLength() * 0.5;
		double const half_width = vehicle->GetWidth() * 0.5;
		if (!(half_length > 0.0) || !(half_width > 0.0)
		    || !std::isfinite(half_length) || !std::isfinite(half_width))
			continue;

		glm::dvec3 const center = world_geometry::plan_point(vehicle->GetPosition());
		ImVec2 const front_left = to_screen(center + front * half_length + side * half_width);
		ImVec2 const rear_left = to_screen(center - front * half_length + side * half_width);
		ImVec2 const rear_right = to_screen(center - front * half_length - side * half_width);
		ImVec2 const front_right = to_screen(center + front * half_length - side * half_width);
		ImU32 const fill = is_train_front ? IM_COL32(130, 255, 150, 255) : IM_COL32(100, 220, 125, 255);
		draw_list->AddQuadFilled(front_left, rear_left, rear_right, front_right, fill);
		draw_list->AddQuad(front_left, rear_left, rear_right, front_right, IM_COL32(20, 35, 25, 255), 1.0f);
	}
}

void ui::map_panel::render_vehicle_labels(
	glm::mat4 const &transform, ImVec2 const origin, ImVec2 const map_screen_origin, glm::vec2 const surface_size,
	ImDrawList *draw_list) const
{
	ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.7f, 1.0f, 0.7f, 1.0f));
	for (TDynamicObject const *vehicle : simulation::Vehicles.sequence())
	{
		if (!vehicle->MyTrack || (vehicle->MyTrack->iCategoryFlag & 15) != 1 || vehicle->Prev() || !vehicle->Mechanik)
			continue;

		std::string train_name = vehicle->Mechanik->TrainName();
		if (train_name.empty() || train_name == "none")
			train_name = ToUpper(vehicle->name());
		std::string const label = std::format("{} | {:.0f} km/h", train_name, std::abs(vehicle->GetVelocity()));

		if (!map_has_vertex_budget(
			    draw_list, static_cast<int>(label.size() * 8 + 16), map_vehicle_vertex_limit))
			break;
		auto const ndc_pos = transform * glm::vec4(glm::vec3(world_geometry::plan_point(vehicle->GetPosition())), 1.0f);
		if (glm::abs(ndc_pos.x) > 1.0f || glm::abs(ndc_pos.z) > 1.0f)
			continue;

		auto const gui_pos =
			(glm::vec2(ndc_pos.x, -ndc_pos.z) / 2.0f + 0.5f) * glm::vec2(surface_size.x, surface_size.y);

		auto const textsize = ImGui::CalcTextSize(label.c_str());
		ImGui::SetCursorPos(ImVec2(origin.x + gui_pos.x - textsize.x / 2.0f, origin.y + gui_pos.y - textsize.y / 2.0f));
		ImGui::TextUnformatted(label.c_str());
	}
	ImGui::PopStyleColor();
}

void ui::map_panel::render_camera_frustum(
	ImDrawList *draw_list, ImVec2 screen_origin, glm::vec2 surface_size, glm::mat4 const &transform) const
{
	if (!map_has_vertex_budget(draw_list, 64))
		return;

	TCamera const &camera = Global.pCamera;
	double yaw = camera.Angle.y;
	if (camera.m_owner != nullptr)
	{
		glm::dvec3 owner_forward = camera.m_owner->VectorFront();
		if (simulation::Train && simulation::Train->Dynamic() == camera.m_owner && simulation::Train->Occupied())
			owner_forward *= simulation::Train->Occupied()->CabOccupied() < 0 ? -1.0 : 1.0;
		yaw += std::atan2(-owner_forward.x, -owner_forward.z);
	}
	glm::dvec3 forward(-std::sin(yaw), 0.0, -std::cos(yaw));
	double const forward_length = glm::length(forward);
	if (!(forward_length > 0.0))
		return;

	forward /= forward_length;
	glm::dvec3 const side(-forward.z, 0.0, forward.x);
	double const half_fov = glm::radians(
		static_cast<double>(Global.FieldOfView / std::max(Global.ZoomFactor, 0.01f))) * 0.5;
	double constexpr view_length = 300.0;
	glm::dvec3 const camera_position = world_geometry::plan_point(camera.Pos);
	glm::dvec3 const left =
		camera_position + (forward * std::cos(half_fov) - side * std::sin(half_fov)) * view_length;
	glm::dvec3 const right =
		camera_position + (forward * std::cos(half_fov) + side * std::sin(half_fov)) * view_length;
	auto const to_screen = [&transform, screen_origin, surface_size](glm::dvec3 const &position) {
		glm::vec4 const ndc = transform * glm::vec4(glm::vec3(position), 1.0f);
		return ImVec2(
			screen_origin.x + (ndc.x + 1.0f) * 0.5f * surface_size.x,
			screen_origin.y + (1.0f - ndc.z) * 0.5f * surface_size.y);
	};
	ImVec2 const origin = to_screen(camera_position);
	ImVec2 const left_screen = to_screen(left);
	ImVec2 const right_screen = to_screen(right);
	draw_list->AddTriangleFilled(origin, left_screen, right_screen, IM_COL32(100, 190, 255, 35));
	draw_list->AddLine(origin, left_screen, IM_COL32(100, 190, 255, 160), 1.0f);
	draw_list->AddLine(origin, right_screen, IM_COL32(100, 190, 255, 160), 1.0f);
	draw_list->AddCircleFilled(origin, 5.0f, IM_COL32(100, 190, 255, 255));
	draw_list->AddCircle(origin, 5.0f, IM_COL32(15, 25, 35, 255), 0, 1.5f);
	ImVec2 const tip = to_screen(camera_position + forward * 9.0);
	draw_list->AddLine(origin, tip, IM_COL32(15, 25, 35, 255), 2.0f);
}

void ui::map_panel::render_scale_and_compass(
	ImVec2 const screen_origin, glm::vec2 const surface_size, glm::mat4 const &transform, double const scale_distance) const
{
	const auto to_screen = [&transform, screen_origin, surface_size](glm::dvec3 const &position) {
		glm::vec4 const ndc = transform * glm::vec4(glm::vec3(position), 1.0f);
		return ImVec2(
			screen_origin.x + (ndc.x + 1.0f) * 0.5f * surface_size.x,
			screen_origin.y + (1.0f - ndc.z) * 0.5f * surface_size.y);
	};
	ImVec2 const scale_origin = to_screen(glm::dvec3(0.0));
	ImVec2 const scale_unit = to_screen(glm::dvec3(1.0, 0.0, 0.0));
	float const pixels_per_meter = glm::length(glm::vec2(scale_unit.x - scale_origin.x, scale_unit.y - scale_origin.y));
	if (pixels_per_meter > 0.0f && std::isfinite(pixels_per_meter))
	{
		auto const scale_width = static_cast<float>(scale_distance * pixels_per_meter);
		std::string label;
		if (scale_distance >= 1000.0)
			label = std::format("{:.1f} km", scale_distance / 1000.0);
		else if (scale_distance >= 10.0)
			label = std::format("{:.0f} m", scale_distance);
		else
			label = std::format("{:.1f} m", scale_distance);

		ImVec2 const text_size = ImGui::CalcTextSize(label.c_str());
		ImVec2 const scale_start(screen_origin.x + 12.0f, screen_origin.y + surface_size.y - 16.0f);
		float const scale_y = scale_start.y - text_size.y - 7.0f;
		ImDrawList *draw_list = ImGui::GetWindowDrawList();
		draw_list->PushClipRect(screen_origin, ImVec2(screen_origin.x + surface_size.x, screen_origin.y + surface_size.y), true);
		draw_list->AddRectFilled(
			ImVec2(scale_start.x - 6.0f, scale_y - 4.0f),
			ImVec2(scale_start.x + scale_width + 6.0f, scale_start.y + 5.0f),
			IM_COL32(18, 22, 26, 190), 3.0f);
		draw_list->AddLine(
			ImVec2(scale_start.x, scale_y),
			ImVec2(scale_start.x + scale_width, scale_y),
			IM_COL32(245, 245, 245, 230), 2.0f);
		draw_list->AddLine(
			ImVec2(scale_start.x, scale_y - 3.0f),
			ImVec2(scale_start.x, scale_y + 3.0f),
			IM_COL32(245, 245, 245, 230), 2.0f);
		draw_list->AddLine(
			ImVec2(scale_start.x + scale_width, scale_y - 3.0f),
			ImVec2(scale_start.x + scale_width, scale_y + 3.0f),
			IM_COL32(245, 245, 245, 230), 2.0f);
		draw_list->AddText(
			ImVec2(scale_start.x, scale_y - text_size.y - 2.0f),
			IM_COL32(245, 245, 245, 255), label.c_str());

		ImVec2 const north_origin = to_screen(glm::dvec3(0.0));
		ImVec2 const north_unit = to_screen(glm::dvec3(0.0, 0.0, 1.0));
		glm::vec2 north_direction(north_unit.x - north_origin.x, north_unit.y - north_origin.y);
		if (float const north_length = glm::length(north_direction);
		    north_length > 0.0f && std::isfinite(north_length))
		{
			north_direction /= north_length;
			glm::vec2 const perpendicular(-north_direction.y, north_direction.x);
			ImVec2 const compass_center(
				screen_origin.x + surface_size.x - 34.0f,
				screen_origin.y + surface_size.y - 34.0f);
			glm::vec2 const center(compass_center.x, compass_center.y);
			glm::vec2 const tip = center + north_direction * 11.0f;
			glm::vec2 const base = center - north_direction * 7.0f;
			draw_list->AddRectFilled(
				ImVec2(compass_center.x - 26.0f, compass_center.y - 26.0f),
				ImVec2(compass_center.x + 26.0f, compass_center.y + 26.0f),
				IM_COL32(18, 22, 26, 190), 5.0f);
			draw_list->AddLine(
				ImVec2(base.x, base.y),
				ImVec2(tip.x, tip.y),
				IM_COL32(245, 245, 245, 235), 2.0f);
			draw_list->AddTriangleFilled(
				ImVec2(tip.x + north_direction.x * 4.0f, tip.y + north_direction.y * 4.0f),
				ImVec2(tip.x - north_direction.x * 3.0f + perpendicular.x * 4.0f,
				       tip.y - north_direction.y * 3.0f + perpendicular.y * 4.0f),
				ImVec2(tip.x - north_direction.x * 3.0f - perpendicular.x * 4.0f,
				       tip.y - north_direction.y * 3.0f - perpendicular.y * 4.0f),
				IM_COL32(255, 95, 85, 255));
			ImVec2 const north_label(
				compass_center.x + north_direction.x * 19.0f - ImGui::CalcTextSize("N").x * 0.5f,
				compass_center.y + north_direction.y * 19.0f - ImGui::CalcTextSize("N").y * 0.5f);
			draw_list->AddText(north_label, IM_COL32(245, 245, 245, 255), "N");
		}
		draw_list->PopClipRect();
	}
}

void ui::map_panel::render_contents()
{
    if (!init_done) {
        is_open = false;
        return;
    }
	if (!simulation::Train && mode == MODE_VEHICLE)
		mode = MODE_MANUAL;

	ImVec2 const padding = ImGui::GetStyle().WindowPadding;
	ImVec2 const cursor_origin = ImGui::GetCursorPos();
	ImVec2 const cursor_screen_origin = ImGui::GetCursorScreenPos();
	ImVec2 const available = ImGui::GetContentRegionAvail();
	ImVec2 const window_origin(cursor_origin.x - padding.x, cursor_origin.y - padding.y);
	ImVec2 const screen_origin(cursor_screen_origin.x - padding.x, cursor_screen_origin.y - padding.y);
	ImVec2 const surface_size_im(available.x + padding.x * 2.0f, available.y + padding.y * 2.0f);
	glm::vec2 const surface_size(surface_size_im.x, surface_size_im.y);
	ImGui::SetCursorScreenPos(screen_origin);
	ImGui::SetNextItemAllowOverlap();
	ImGui::InvisibleButton("##map", surface_size_im);
	bool const map_hovered = ImGui::IsItemHovered();

	ImDrawList *draw_list = ImGui::GetWindowDrawList();
	draw_list->ChannelsSplit(2);
	draw_list->ChannelsSetCurrent(1);
	ImGui::SetCursorScreenPos(ImVec2(screen_origin.x + 10.0f, screen_origin.y + 10.0f));

	bool toolbar_hovered = false;
	bool zoom_in_hovered = false;
	bool const zoom_in = map_toolbar_icon_button(
		"zoom-in", STR_C("Zoom in"), map_icons::icon::zoom_in, false, zoom_in_hovered);
	toolbar_hovered = toolbar_hovered || zoom_in_hovered;
	ImGui::SameLine();
	bool zoom_out_hovered = false;
	bool const zoom_out = map_toolbar_icon_button(
		"zoom-out", STR_C("Zoom out"), map_icons::icon::zoom_out, false, zoom_out_hovered);
	toolbar_hovered = toolbar_hovered || zoom_out_hovered;
	ImGui::SameLine();

	glm::mat4 transform;
	transform[0][0] = -1.0f;

	bool pan_hovered = false;
	if (map_toolbar_icon_button(
		    "pan", STR_C("Pan"), map_icons::icon::pan, mode == MODE_MANUAL, pan_hovered))
		mode = MODE_MANUAL;
	toolbar_hovered = toolbar_hovered || pan_hovered;
	ImGui::SameLine();
	bool camera_hovered = false;
	if (map_toolbar_icon_button(
		    "camera", STR_C("Follow camera"), map_icons::icon::camera, mode == MODE_CAMERA, camera_hovered))
		mode = MODE_CAMERA;
	toolbar_hovered = toolbar_hovered || camera_hovered;
	ImGui::SameLine();
	ImGui::BeginDisabled(simulation::Train == nullptr);
	bool vehicle_hovered = false;
	if (map_toolbar_icon_button(
		    "vehicle", STR_C("Follow vehicle"), map_icons::icon::vehicle, mode == MODE_VEHICLE, vehicle_hovered))
		mode = MODE_VEHICLE;
	ImGui::EndDisabled();
	toolbar_hovered = toolbar_hovered || vehicle_hovered;
	ImGui::SameLine();
	bool reset_heading_hovered = false;
	if (map_toolbar_icon_button(
		    "reset-heading", STR_C("Reset map rotation"), map_icons::icon::rotate, false, reset_heading_hovered))
		m_manual_rotation = 0.0f;
	toolbar_hovered = toolbar_hovered || reset_heading_hovered;
	ImGui::SameLine();
	if (ImGui::SmallButton("+##open-another-map"))
		m_owner.add_owned_panel(new map_panel(m_owner, std::format("{}##{}", STR("Map"), next_map_number())));
	bool const open_another_hovered = ImGui::IsItemHovered();
	toolbar_hovered = toolbar_hovered || open_another_hovered;
	ImGui::SameLine();
	ImGui::Checkbox(STR_C("Stations"), &m_station_list);
	toolbar_hovered = toolbar_hovered || ImGui::IsItemHovered();
	if (m_station_list)
	{
		ImGui::SetCursorScreenPos(ImVec2(screen_origin.x + 10.0f, ImGui::GetItemRectMax().y + ImGui::GetStyle().ItemSpacing.y));
		render_station_list();
		toolbar_hovered = toolbar_hovered || ImGui::IsItemHovered();
	}

	glm::mat4 aspect_transform;
	float aspect = surface_size.y / surface_size.x;

	if (aspect > 1.0f / aspect)
		aspect_transform = glm::scale(glm::mat4(), glm::vec3(aspect, 1.0f, 1.0f));
	else
		aspect_transform = glm::scale(glm::mat4(), glm::vec3(1.0f, 1.0f, 1.0f / aspect));

	transform *= aspect_transform;

	if (mode == MODE_MANUAL)
		transform = glm::rotate(transform, m_manual_rotation, glm::vec3(0.0f, 1.0f, 0.0f));

	TDynamicObject const *followed_vehicle = nullptr;
	glm::vec3 follow_position{};
	glm::vec3 follow_direction{};
	glm::vec2 follow_screen_offset{};
	float map_rotation = m_manual_rotation;
	if (mode == MODE_VEHICLE && simulation::Train)
	{
		followed_vehicle = simulation::Train->Dynamic();
		map_rotation = get_vehicle_rotation() + m_manual_rotation;

		transform = glm::rotate(transform, map_rotation, glm::vec3(0.0f, 1.0f, 0.0f));

		follow_position = world_geometry::plan_point(followed_vehicle->GetPosition());
		follow_direction = world_geometry::plan_vector(followed_vehicle->VectorFront()) * (followed_vehicle->DirectionGet() > 0 ? 1.0 : -1.0);
		if (double const zdirection_length = glm::length(follow_direction); zdirection_length > 0.0)
			follow_direction /= zdirection_length;
		follow_direction = glm::rotateY(follow_direction, -m_manual_rotation);
	}
	if (mode == MODE_CAMERA)
	{
		float initial_rotation;
		if (!FreeFlyModeFlag)
			initial_rotation = get_vehicle_rotation();
		else
			initial_rotation = glm::pi<float>();

		map_rotation = initial_rotation - Global.pCamera.Angle.y + m_manual_rotation;

		transform = glm::rotate(transform, map_rotation, glm::vec3(0.0f, 1.0f, 0.0f));

		glm::dvec3 position = world_geometry::plan_point(Global.pCamera.Pos);
		translate = glm::vec2(position.x, position.z) * -zoom;
	}

	glm::vec4 const screen_x = transform * glm::vec4(1.0f, 0.0f, 0.0f, 0.0f);
	float const base_pixels_per_meter = glm::length(glm::vec2(
		screen_x.x * surface_size.x * 0.5f,
		screen_x.z * surface_size.y * -0.5f));
	if (base_pixels_per_meter > 0.0f && std::isfinite(base_pixels_per_meter))
	{
		float const min_zoom = (110.0f / 4000.0f) / base_pixels_per_meter;
		float const max_zoom = (110.0f / 12.5f) / base_pixels_per_meter;
		float const previous_zoom = zoom;
		zoom = std::clamp(zoom, min_zoom, max_zoom);
		if (zoom_in)
			zoom = std::min(zoom * 1.25f, max_zoom);
		else if (zoom_out)
			zoom = std::max(zoom / 1.25f, min_zoom);
		translate *= zoom / previous_zoom;
	}

	if (followed_vehicle)
	{
		double lookahead = 0.0;
		if (double const direction_length = glm::length(follow_direction); direction_length > 0.0)
		{
			glm::vec4 const screen_direction = transform * glm::vec4(glm::vec3(follow_direction), 0.0f);
			double max_lookahead = std::numeric_limits<double>::infinity();
			double const screen_margin = std::min(16.0, 0.1 * std::min(surface_size.x, surface_size.y));
			double const available_width = std::max(0.0, surface_size.x * 0.5 - screen_margin);
			double const available_height = std::max(0.0, surface_size.y * 0.5 - screen_margin);
			double const pixels_per_meter_x = std::abs(screen_direction.x) * surface_size.x * 0.5 * zoom;
			double const pixels_per_meter_y = std::abs(screen_direction.z) * surface_size.y * 0.5 * zoom;
			if (pixels_per_meter_x > 1e-6)
				max_lookahead = std::min(max_lookahead, available_width / pixels_per_meter_x);
			if (pixels_per_meter_y > 1e-6)
				max_lookahead = std::min(max_lookahead, available_height / pixels_per_meter_y);

			double const desired_lookahead = std::abs(followed_vehicle->GetVelocity()) * 10.0;
			lookahead = std::min(desired_lookahead, max_lookahead);
		}
		translate = glm::vec2(follow_position.x, follow_position.z) * -zoom;
		glm::vec4 const screen_direction = transform * glm::vec4(glm::vec3(follow_direction), 0.0f);
		follow_screen_offset = glm::vec2(screen_direction.x, screen_direction.z) * static_cast<float>(-lookahead * zoom);
	}

	transform = glm::translate(transform, glm::vec3(translate.x, 0.0f, translate.y));
	transform = glm::scale(transform, glm::vec3(zoom));
	transform = glm::translate(glm::mat4(1.0f), glm::vec3(follow_screen_offset.x, 0.0f, follow_screen_offset.y)) * transform;
	double const scale_length = 110.0 / (base_pixels_per_meter * zoom);
	double const scale_distance = nice_distance_step(scale_length);

	map::prepare_geometry();
	prepare_static_scene_cache();
	collect_map_geometry(transform);

	draw_list->ChannelsSetCurrent(0);
	draw_list->PushClipRect(screen_origin, ImVec2(screen_origin.x + surface_size.x, screen_origin.y + surface_size.y), true);
	draw_list->AddRectFilled(
		screen_origin,
		ImVec2(screen_origin.x + surface_size.x, screen_origin.y + surface_size.y),
		IM_COL32(18, 22, 26, static_cast<int>(Global.UIBgOpacity * 255.0f)));
	render_grid(draw_list, screen_origin, surface_size, transform);
	render_map_lines(draw_list, screen_origin, surface_size, transform, scale_length);
	draw_list->PopClipRect();

	object_view interaction_view;
	interaction_view.origin = screen_origin;
	interaction_view.surface_size = surface_size;
	interaction_view.transform = transform;
	interaction_view.mouse_over_map = map_hovered;
	interaction_view.mouse_position = ImGui::GetMousePos();
	handle_map_interaction(interaction_view, toolbar_hovered, map_rotation, base_pixels_per_meter);

	render_labels(transform, window_origin, surface_size);

	if (surface_size.x >= 40.0f && surface_size.y >= 40.0f)
	{
		draw_list->PushClipRect(
			screen_origin,
			ImVec2(screen_origin.x + surface_size.x, screen_origin.y + surface_size.y),
			true);
		render_camera_frustum(draw_list, screen_origin, surface_size, transform);
		draw_list->PopClipRect();

		render_scale_and_compass(screen_origin, surface_size, transform, scale_distance);
	}
	ImGui::SetCursorScreenPos(ImVec2(screen_origin.x, screen_origin.y + surface_size.y));
	draw_list->ChannelsMerge();
}

void ui::map_panel::handle_map_interaction(
	object_view const &view, bool const toolbar_hovered, float const map_rotation, float const base_pixels_per_meter)
{
	if (!view.mouse_over_map || toolbar_hovered)
		return;

	auto const &io = ImGui::GetIO();
	glm::vec2 const surface_position(
		view.mouse_position.x - view.origin.x, view.mouse_position.y - view.origin.y);
	glm::vec2 const ndc_position = surface_position / view.surface_size * 2.0f - 1.0f;
	glm::vec3 const world_position =
		glm::inverse(view.transform) * glm::vec4(ndc_position.x, 0.0f, -ndc_position.y, 1.0f);

	if (FreeFlyModeFlag && ImGui::IsMouseClicked(ImGuiMouseButton_Middle))
	{
		Global.FreeCameraInit[0] = world_geometry::plan_on_body(
			glm::dvec3{world_position.x, world_geometry::height_above_body(Global.pCamera.Pos), world_position.z});
	}
	if (ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left))
		Global.CameraTeleport = teleport_target(world_position);

	if (io.MouseWheel != 0.0f &&
	    base_pixels_per_meter > 0.0f &&
	    std::isfinite(base_pixels_per_meter))
	{
		float const previous_zoom = zoom;
		float const min_zoom = (110.0f / 4000.0f) / base_pixels_per_meter;
		float const max_zoom = (110.0f / 12.5f) / base_pixels_per_meter;
		zoom = std::clamp(zoom * std::pow(1.05f, io.MouseWheel), min_zoom, max_zoom);
		translate += (previous_zoom - zoom) * glm::vec2(world_position.x, world_position.z);
	}

	if (mode != MODE_MANUAL && ImGui::IsMouseDragging(ImGuiMouseButton_Left))
	{
		glm::vec4 const world_center = glm::inverse(view.transform) * glm::vec4(0.0f, 0.0f, 0.0f, 1.0f);
		translate = -glm::vec2(world_center.x, world_center.z) * zoom;
		m_manual_rotation = map_rotation;
		mode = MODE_MANUAL;
	}
	if (ImGui::IsMouseDragging(ImGuiMouseButton_Right))
	{
		ImVec2 const delta = ImGui::GetMouseDragDelta(ImGuiMouseButton_Right);
		ImGui::ResetMouseDragDelta(ImGuiMouseButton_Right);
		m_manual_rotation += delta.x * 0.01f;
	}
	if (mode == MODE_MANUAL && ImGui::IsMouseDragging(ImGuiMouseButton_Left))
	{
		ImVec2 const delta = ImGui::GetMouseDragDelta();
		ImGui::ResetMouseDragDelta();
		glm::vec4 const screen_delta(
			delta.x * 2.0f / view.surface_size.x,
			0.0f,
			-delta.y * 2.0f / view.surface_size.y,
			0.0f);
		glm::vec4 const map_delta = glm::inverse(view.transform) * screen_delta;
		translate += glm::vec2(map_delta.x, map_delta.z) * zoom;
		return;
	}

	handle_map_object_interaction(view, world_position, io);
}

void ui::map_panel::handle_map_object_interaction(
	object_view const &view, glm::vec3 const &world_position, ImGuiIO const &io)
{
	float const map_pick_radius = std::max(
		0.03f / zoom, 24.0f / (std::min(view.surface_size.x, view.surface_size.y) * zoom));
	map::sorted_object_list objects =
		map::Objects.find_in_range(glm::vec3(world_position.x, NAN, world_position.z), map_pick_radius);
	if (ImGui::IsMouseReleased(ImGuiMouseButton_Left) &&
	    io.MouseDragMaxDistanceSqr[ImGuiMouseButton_Left] <
		    io.MouseDragThreshold * io.MouseDragThreshold)
		handle_map_left_click(objects);

	if (ImGui::IsMouseReleased(ImGuiMouseButton_Right) &&
	    io.MouseDragMaxDistanceSqr[ImGuiMouseButton_Right] <
		    io.MouseDragThreshold * io.MouseDragThreshold)
	{
		handle_map_right_click(world_position, objects);
		return;
	}
	if (m_hovered_map_object)
	{
		handle_map_object_hover(m_hovered_map_object);
		return;
	}
	if (!objects.empty())
		handle_map_object_hover(objects.begin()->second);
}

void ui::map_panel::handle_map_left_click(map::sorted_object_list const &objects)
{
	std::shared_ptr<map::map_object> clicked_object;
	if (map_object_is_interactive(m_hovered_map_object))
		clicked_object = m_hovered_map_object;
	else if (auto const clicked = std::ranges::find_if(objects, [](auto const &entry) {
		         return map_object_is_interactive(entry.second);
	         });
	         clicked != objects.end())
		clicked_object = clicked->second;

	if (clicked_object)
		handle_map_object_click(*this, clicked_object);
}

void ui::map_panel::handle_map_right_click(
	glm::vec3 const &world_position, map::sorted_object_list &objects)
{
	if (map_object_is_interactive(m_hovered_map_object))
	{
		handle_map_object_click(*this, m_hovered_map_object);
		return;
	}
	if (objects.size() > 1)
	{
		register_popup(std::make_unique<ui::disambiguation_popup>(*this, std::move(objects)));
		return;
	}
	if (objects.size() == 1)
	{
		handle_map_object_click(*this, objects.begin()->second);
		return;
	}

	glm::vec3 nearest = simulation::Region->find_nearest_track_point(
		world_geometry::plan_on_body(glm::dvec3{world_position.x, 0.0, world_position.z}));
	auto const nearest_plan = glm::vec3(world_geometry::plan_point(glm::dvec3{nearest}));
	if (!glm::isnan(nearest.x) &&
	    glm::distance(glm::vec2(world_position.x, world_position.z), glm::vec2(nearest_plan.x, nearest_plan.z)) < 60.0f)
		register_popup(std::make_unique<obstacle_insert_popup>(*this, nearest));
}

void ui::handle_map_object_click(ui_panel &parent, std::shared_ptr<map::map_object> &obj)
{
	if (auto sem = std::dynamic_pointer_cast<map::semaphore>(obj))
	{
		parent.register_popup(std::make_unique<semaphore_popup>(parent, sem));
	}
	else if (auto track = std::dynamic_pointer_cast<map::launcher>(obj))
	{
		parent.register_popup(std::make_unique<event_launcher_popup>(parent, track));
	}
    else if (auto track_switch = std::dynamic_pointer_cast<map::track_switch>(obj))
    {
        parent.register_popup(std::make_unique<track_switch_popup>(parent, track_switch));
    }
	else if (auto obstacle = std::dynamic_pointer_cast<map::obstacle>(obj))
	{
		parent.register_popup(std::make_unique<obstacle_remove_popup>(parent, obstacle));
	}
	else if (auto obstacle = std::dynamic_pointer_cast<map::vehicle>(obj))
	{
		parent.register_popup(std::make_unique<vehicle_popup>(parent, obstacle));
	}
}

void ui::handle_map_object_hover(std::shared_ptr<map::map_object> &obj)
{
	ImGui::BeginTooltip();

	if (auto sem = std::dynamic_pointer_cast<map::semaphore>(obj))
	{
		for (auto &model : sem->models)
		{
			ImGui::PushID(model);
			ImGui::TextUnformatted(model->name().c_str());

			for (int i = 0; i < iMaxNumLights; i++)
			{
				auto state = model->LightGet(i);
				if (!state)
					continue;

				glm::vec3 const lamp_color = std::get<2>(*state).value_or(glm::vec3(0.5f));
				float const opacity = map_signal_light_opacity(*state);
				if (std::get<0>(*state) < 0.0f)
					continue;

				ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(lamp_color.x, lamp_color.y, lamp_color.z, opacity));

				std::string res = "  ##" + std::to_string(i);
				ImGui::Button(res.c_str());

				ImGui::PopStyleColor();
			}

			ImGui::PopID();
		}
	}
	else if (auto sw = std::dynamic_pointer_cast<map::map_object>(obj))
	{
		ImGui::TextUnformatted(sw->name.c_str());
	}

	ImGui::EndTooltip();
}

ui::disambiguation_popup::disambiguation_popup(ui_panel &panel, map::sorted_object_list &&list) : popup(panel), m_list(list) {}

void ui::disambiguation_popup::render_content()
{
	for (auto &item : m_list)
	{
		if (ImGui::Button(item.second->name.c_str()))
		{
			ImGui::CloseCurrentPopup();

			handle_map_object_click(m_parent, item.second);
		}
	}
}

ui::semaphore_popup::semaphore_popup(ui_panel &panel, std::shared_ptr<map::semaphore> const &sem) : popup(panel), m_sem(sem) {}

void ui::semaphore_popup::render_content()
{
	for (auto &model : m_sem->models)
	{
		ImGui::PushID(model);
		ImGui::TextUnformatted(model->name().c_str());

		for (int i = 0; i < iMaxNumLights; i++)
		{
			auto state = model->LightGet(i);
			if (!state)
				continue;

			glm::vec3 lamp_color = std::get<2>(*state).value_or(glm::vec3(0.5f));
			float const opacity = map_signal_light_opacity(*state);
			float level = std::get<0>(*state);

			if (level < 0.0f)
				continue;

			ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(lamp_color.x, lamp_color.y, lamp_color.z, opacity));
			ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(lamp_color.x, lamp_color.y, lamp_color.z, opacity));

			std::string res = "  ##" + std::to_string(i);
			if (ImGui::Button(res.c_str()))
			{
				level += 1.0f;
				if (level >= 3.0f)
					level = 0.0f;

				m_relay.post(user_command::setlight, (double)i, level, GLFW_PRESS, 0, glm::vec3(0.0f), &model->name());
			}

			ImGui::PopStyleColor(2);
		}

		ImGui::PopID();
	}

	ImGui::Separator();

	for (auto &item : m_sem->events)
	{
		std::string displayname = item->name().substr(m_sem->name.size());

		if (displayname.size() < 2)
			continue;

		displayname[1] = std::toupper(displayname[1]);

		if (ImGui::Button(displayname.c_str()))
		{
			m_relay.post(user_command::queueevent, 0.0, 0.0, GLFW_PRESS, 0, glm::vec3(0.0f), &item->name());
		}
	}
}

ui::event_launcher_popup::event_launcher_popup(ui_panel &panel, std::shared_ptr<map::launcher> const &sw) : popup(panel), m_switch(sw) {}

void ui::event_launcher_popup::render_content()
{
	ImGui::TextUnformatted(m_switch->name.c_str());

	const std::string &open_label =
	        m_switch->type == map::launcher::track_switch
	        ? STR("Straight |") : STR("Open |");

	const std::string &close_label =
	        m_switch->type == map::launcher::track_switch
	        ? STR("Divert /") : STR("Close -");

	if (ImGui::Button(open_label.c_str()))
	{
		m_relay.post(user_command::queueevent, 0.0, 0.0, GLFW_PRESS, 0, glm::vec3(0.0f), &m_switch->first_event->name());
		ImGui::CloseCurrentPopup();
	}

	if (ImGui::Button(close_label.c_str()))
	{
		m_relay.post(user_command::queueevent, 0.0, 0.0, GLFW_PRESS, 0, glm::vec3(0.0f), &m_switch->second_event->name());
		ImGui::CloseCurrentPopup();
	}
}

ui::track_switch_popup::track_switch_popup(ui_panel &panel, std::shared_ptr<map::track_switch> const &sw) : popup(panel), m_switch(sw) {}

bool ui::track_switch_popup::render()
{
    ImGui::PushStyleVar(ImGuiStyleVar_Alpha, 0.5f);
    bool ret = popup::render();
    ImGui::PopStyleVar();
    return ret;
}

void ui::track_switch_popup::render_content()
{
    auto &highlight = dynamic_cast<map_panel&>(m_parent).highlighted_switches;

    ImGui::TextUnformatted(m_switch->name.c_str());

    highlight.clear();

    std::array<std::string, 4> names = { "ac", "ad", "bc", "bd" };

    for (size_t i = 0; i < 4; i++) {
        if (m_switch->action[i]) {
            if (ImGui::Button(names[i].c_str()))
                m_relay.post(user_command::queueevent, 0.0, 0.0, GLFW_PRESS, 0, glm::vec3(0.0f), &m_switch->action[i]->name());
            if (ImGui::IsItemHovered()) {
                for (size_t j = 0; j < 4; j++) {
                    if ((names[i][0] - 'a') != j && (names[i][1] - 'a') != j)
                        continue;
                    highlight.push_back(std::make_pair(m_switch->track[j], m_switch->preview[i][j] == '1' ? 1 : 0));
                }
            }
            ImGui::SameLine();
        }
    }
}

ui::obstacle_insert_popup::obstacle_insert_popup(ui_panel &panel, glm::dvec3 const &pos) : popup(panel), m_position(pos)
{
	std::ifstream file;
	file.open("obstaclebank.txt", std::ios_base::in | std::ios_base::binary);

	if (!file.is_open())
		return;

	std::string line;
	while (std::getline(file, line))
	{
		std::istringstream entry(line);

		std::string name;
		std::string data;
		std::getline(entry, name, ':');
		std::getline(entry, data, ':');

		m_obstacles.push_back(std::make_pair(name, data));
	}
}

void ui::obstacle_insert_popup::render_content()
{
	if (m_obstacles.empty()) {
		ImGui::CloseCurrentPopup();
		return;
	}

	ImGui::TextUnformatted(STR_C("Insert obstacle:"));
	for (auto const &entry : m_obstacles)
	{
		if (ImGui::Button(entry.first.c_str()))
		{
			std::string name("obstacle_" + std::to_string(LocalRandom(0.0, 100000.0)));

			std::string payload(name + ':' + entry.second);
			m_relay.post(user_command::insertmodel, 0.0, 0.0, GLFW_PRESS, 0, m_position, &payload);

			auto obstacle = std::make_shared<map::obstacle>();
			obstacle->name = entry.first;
			obstacle->location = world_geometry::plan_point(m_position);
			obstacle->model_name = name;

			map::Objects.entries.push_back(std::move(obstacle));

			ImGui::CloseCurrentPopup();
		}
	}
}

ui::obstacle_remove_popup::obstacle_remove_popup(ui_panel &panel, std::shared_ptr<map::obstacle> const &obstacle)
    : popup(panel), m_obstacle(obstacle) { }

void ui::obstacle_remove_popup::render_content()
{
	if (ImGui::Button(STR_C("Delete obstacle"))) {
		m_relay.post(user_command::deletemodel, 0.0, 0.0, GLFW_PRESS, 0, glm::vec3(), &m_obstacle->model_name);

		auto &entries = map::Objects.entries;
		for (auto it = entries.rbegin(); it != entries.rend(); it++) {
			if (*it == m_obstacle) {
				entries.erase(std::next(it).base());
				break;
			}
		}

		ImGui::CloseCurrentPopup();
	}
}

ui::vehicle_popup::vehicle_popup(ui_panel &panel, std::shared_ptr<map::vehicle> const &obstacle)
    : popup(panel), m_vehicle(obstacle) { }

void ui::vehicle_popup::render_content()
{
	ImGui::TextUnformatted(STR_C("Light signal:"));

	if (ImGui::Button(STR_C("none"))) {
		std::string name = m_vehicle->name + "%SetSignal";
		m_relay.post(user_command::sendaicommand, 0.0, 0.0, GLFW_PRESS, 0, glm::vec3(), &name);

		ImGui::CloseCurrentPopup();
	}
	if (ImGui::Button(STR_C("Pc6"))) {
		std::string name = m_vehicle->name + "%SetSignal";
		m_relay.post(user_command::sendaicommand, Signal_Pc6, 1.0, GLFW_PRESS, 0, glm::vec3(), &name);

		ImGui::CloseCurrentPopup();
	}
	if (ImGui::Button(STR_C("A1"))) {
		std::string name = m_vehicle->name + "%SetSignal";
		m_relay.post(user_command::sendaicommand, Signal_A1, 1.0, GLFW_PRESS, 0, glm::vec3(), &name);

		ImGui::CloseCurrentPopup();
	}

	if (DebugModeFlag) {
		ImGui::NewLine();
		ImGui::TextUnformatted(STR_C("Send command:"));
		ImGui::InputText(STR_C("Command"), command_buf.data(), command_buf.size());

		static std::vector<std::string> possible_commands =
		    {"CabSignal","Overhead","Emergency_brake","Timetable:","SetVelocity","SetProximityVelocity","ShuntVelocity",
		    "Wait_for_orders","Prepare_engine","Change_direction","Obey_train","Bank","Shunt","Loose_shunt",
		    "Jump_to_first_order","Jump_to_order","Warning_signal","Radio_channel","SetLights","SetSignal"};

		ImGui::SameLine();
		if (ImGui::BeginCombo("##cmd_select", nullptr, ImGuiComboFlags_NoPreview | ImGuiComboFlags_HeightLarge))
		{
			for (size_t i = 0; i < possible_commands.size(); i++)
				if (ImGui::Selectable(possible_commands[i].c_str(), false))
					memcpy(command_buf.data(), possible_commands[i].c_str(), possible_commands[i].size() + 1);
			ImGui::EndCombo();
		}

		ImGui::InputInt(STR_C("Param 1"), &command_param1);
		ImGui::InputInt(STR_C("Param 2"), &command_param2);
		if (ImGui::Button(STR_C("Send"))) {
			std::string name = m_vehicle->name + "%" + std::string(command_buf.data());
			m_relay.post(user_command::sendaicommand, command_param1, command_param2, GLFW_PRESS, 0, glm::vec3(), &name);

			ImGui::CloseCurrentPopup();
		}
	}
}
