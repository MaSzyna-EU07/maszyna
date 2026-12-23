#include "stdafx.h"
#include "widgets/map.h"
#include "widgets/map_objects.h"
#include "utilities/Logs.h"
#include "vehicle/Train.h"
#include "vehicle/Camera.h"
#include "simulation/simulation.h"
#include "vehicle/Driver.h"
#include "network/mp_client.h"
#include "model/AnimModel.h"
#include "application/application.h"
#include "vehicle/DynObj.h"
#include "world/worldgeometry.h"
#include "simulation/scenerystations.h"
#include "world/stationnames.h"
#include "utilities/utilities.h"

#include <format>

namespace
{

// where the points of the world land on the surface of the map, as render_labels places them: (ndc.x / 2 + 0.5, -ndc.z / 2 + 0.5)
// times the surface. the transform of the map is affine, so a point is the origin and the axes of the world scaled
struct surface_mapping
{
	glm::vec2 origin{0.f};
	glm::vec2 x{0.f};
	glm::vec2 y{0.f};
	glm::vec2 z{0.f};

	glm::vec2 operator()(glm::vec3 const &Point) const
	{
		return origin + Point.x * x + Point.y * y + Point.z * z;
	}
};

surface_mapping mapping_of(glm::mat4 const &Transform, glm::vec2 const Surface)
{
	auto const axis = [Surface](glm::vec4 const &Column) { return glm::vec2{Column.x * 0.5f * Surface.x, -Column.z * 0.5f * Surface.y}; };
	surface_mapping mapping;
	mapping.x = axis(Transform[0]);
	mapping.y = axis(Transform[1]);
	mapping.z = axis(Transform[2]);
	mapping.origin = axis(Transform[3]) + 0.5f * Surface;
	return mapping;
}

ImU32 colour_of(glm::vec3 const &Colour)
{
	// the alpha of ui.bg.opacity, as the opengl renderer tints the image of the map
	return ImGui::ColorConvertFloat4ToU32(ImVec4{Colour.r, Colour.g, Colour.b, Global.UIBgOpacity});
}

// the lines of the paths put into the draw list as runs of points: a run goes on while its segments join, leaves out the points
// closer than a pixel to the last one it kept, and ends where a segment lies off the surface
class path_painter
{
  public:
	path_painter(ImDrawList &List, ImVec2 const Origin, glm::vec2 const Surface, ImU32 const Colour)
	    : m_list{&List}, m_origin{Origin}, m_surface{Surface}, m_colour{Colour}
	{
	}

	void add(glm::vec2 const From, glm::vec2 const To)
	{
		if (off_the_surface(From, To))
		{
			end();
			return;
		}
		if (m_count > 0 && glm::distance(From, m_last) > joined)
			end();
		if (m_count == 0)
			point(From);
		m_last = To;
		if (glm::distance(To, m_kept) >= step)
			point(To);
	}

	// the run ends at the last point added, kept or not; one of a single point is left out
	void end()
	{
		if (m_count == 0)
			return;
		if (m_kept != m_last)
			point(m_last);
		if (m_count > 1)
			m_list->PathStroke(m_colour, ImDrawFlags_None, width);
		else
			m_list->PathClear();
		m_count = 0;
	}

  private:
	// pixels: a segment starting this close to where the last one ended goes on with its run; the points kept are this far apart
	static constexpr float joined{0.5f};
	static constexpr float step{1.f};
	// pixels beyond the edges a line may reach and still be seen
	static constexpr float margin{2.f};
	// of the lines, pixels: as the opengl renderer draws them
	static constexpr float width{1.f};

	bool off_the_surface(glm::vec2 const A, glm::vec2 const B) const
	{
		auto const low{glm::min(A, B)};
		auto const high{glm::max(A, B)};
		return high.x < -margin || high.y < -margin || low.x > m_surface.x + margin || low.y > m_surface.y + margin;
	}

	void point(glm::vec2 const Point)
	{
		m_list->PathLineTo(ImVec2{m_origin.x + Point.x, m_origin.y + Point.y});
		m_kept = Point;
		++m_count;
	}

	ImDrawList *m_list;
	ImVec2 m_origin;
	glm::vec2 m_surface;
	ImU32 m_colour;
	int m_count{0};
	glm::vec2 m_kept{0.f};
	glm::vec2 m_last{0.f};
};

// the lines of Paths (made of pairs of points) on the surface, in Colour
void paint_paths(path_painter &Painter, std::vector<gfx::geometrybank_handle> const &Paths, surface_mapping const &Mapping)
{
	for (auto const &path : Paths)
	{
		if (GfxRenderer->Primitive(path) != GL_LINES)
			continue;
		auto const &vertices{GfxRenderer->Vertices(path)};
		for (std::size_t first{0}; first + 1 < vertices.size(); first += 2)
			Painter.add(Mapping(vertices[first].position), Mapping(vertices[first + 1].position));
		Painter.end();
	}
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

// updates the lamp opacities of a model; other renderers (vulkan) leave those of the last frame drawn
void update_lamps([[maybe_unused]] TAnimModel *model)
{
#ifdef WITH_OPENGL_MODERN
	if (auto *gl{dynamic_cast<opengl46_renderer *>(GfxRenderer.get())}; gl != nullptr)
		gl->Update_AnimModel(model);
#endif
}

} // namespace

ui::map_panel::map_panel() : ui_panel(STR_C("Map"), false)
{
	size_min = {200, 200};
	size_max = {fb_size, fb_size};
	window_flags = ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse;

#ifdef WITH_OPENGL_MODERN
    // the map is drawn with the geometry banks and the framebuffers of the opengl renderer
    if (auto *renderer = dynamic_cast<opengl46_renderer*>(GfxRenderer.get()); !renderer) {
        // the other renderers (vulkan) get the map drawn as lines of imgui
        m_lines = true;
        m_icon_atlas = GfxRenderer->Fetch_Texture("map_icons");
        WriteLog("map: drawn as lines of the ui");
        return;
    }
#else
    m_lines = true;
    m_icon_atlas = GfxRenderer->Fetch_Texture("map_icons");
    WriteLog("map: drawn as lines of the ui");
    return;
#endif

	gl::shader vert("map.vert");
	gl::shader frag("map.frag");

	m_track_shader = std::unique_ptr<gl::program>(new gl::program({vert, frag}));
	gl::shader poi_frag("map_poi.frag");
	gl::shader poi_geom("map_poi.geom");
	m_poi_shader = std::unique_ptr<gl::program>(new gl::program({vert, poi_frag, poi_geom}));
    m_icon_atlas = GfxRenderer->Fetch_Texture("map_icons");

	m_tex = std::make_unique<opengl_texture>();
    m_tex->alloc_rendertarget(GL_RGB8, GL_RGB, fb_size, fb_size);

	m_fb = std::make_unique<gl::framebuffer>();
	m_fb->attach(*m_tex, GL_COLOR_ATTACHMENT0);

	m_fb->setup_drawing(1);

	if (!m_fb->is_complete())
	{
		ErrorLog("map framebuffer incomplete");
		return;
	}

	if (Global.iMultisampling)
	{
		m_msaa_rb = std::make_unique<gl::renderbuffer>();
		m_msaa_rb->alloc(GL_RGB8, fb_size, fb_size, 1 << Global.iMultisampling);

		m_msaa_fb = std::make_unique<gl::framebuffer>();
		m_msaa_fb->attach(*m_msaa_rb, GL_COLOR_ATTACHMENT0);

		m_msaa_fb->setup_drawing(1);

		if (!m_msaa_fb->is_complete())
		{
			ErrorLog("map multisampling framebuffer incomplete");
			return;
		}
	}

	scene_ubo = std::make_unique<gl::ubo>(sizeof(gl::scene_ubs), 0);

	init_done = true;
}

float ui::map_panel::get_vehicle_rotation() const
{
	const TDynamicObject *vehicle = simulation::Train->Dynamic();
	glm::vec3 front = world_geometry::plan_vector(glm::dvec3(vehicle->VectorFront())) * (vehicle->DirectionGet() > 0 ? 1.0 : -1.0);
	glm::vec2 north_ptr(0.0f, 1.0f);
	return glm::atan(front.z, front.x) - glm::atan(north_ptr.y, north_ptr.x);
}

void ui::map_panel::collect_paths(glm::mat4 const &transform)
{
	cFrustum frustum;
	frustum.calculate(transform, glm::mat4());

	m_colored_paths.switches.clear();
	m_colored_paths.occupied.clear();
	m_colored_paths.future.clear();
    m_colored_paths.highlighted.clear();
	m_section_handles.clear();

	// every section the region has, row by row as the grid of 500 x 500 went
	for (auto const &[key, section] : simulation::Region->all_sections())
	{
		{
			if (frustum.sphere_inside(world_geometry::plan_point(section->area().center), section->area().radius) > 0.f)
			{
				const gfx::geometrybank_handle handle = section->get_map_geometry();
				if (handle != null_handle)
				{
					m_section_handles.push_back(handle);
					section->get_map_active_paths(m_colored_paths);
				}
			}
		}
	}

	for (TTrack *track : simulation::Paths.sequence()) {
		track->get_map_future_paths(m_colored_paths);
	}

    for (std::pair<TTrack*, int> &entry : highlighted_switches) {
        if (entry.first)
            entry.first->get_map_paths_for_state(m_colored_paths, entry.second);
    }
}

void ui::map_panel::render_map_texture(glm::mat4 transform, glm::vec2 surface_size)
{
	collect_paths(transform);

	glDisable(GL_DEPTH_TEST);
	if (Global.iMultisampling)
	{
		m_msaa_fb->clear(GL_COLOR_BUFFER_BIT);
		m_msaa_fb->bind();
	}
	else
	{
		m_fb->clear(GL_COLOR_BUFFER_BIT);
		m_fb->bind();
	}

	m_track_shader->bind();
	glViewport(0, 0, surface_size.x, surface_size.y);

	scene_ubs.projection = transform;
    scene_ubs.cascade_end = glm::vec4(0.5f, 0.5f, 0.5f, 0.0f);
	scene_ubo->update(scene_ubs);
	scene_ubo->bind_uniform();

#ifdef WITH_OPENGL_MODERN
    auto *renderer = dynamic_cast<opengl46_renderer*>(GfxRenderer.get());

    renderer->Draw_Geometry(m_section_handles.begin(), m_section_handles.end());

    scene_ubs.cascade_end = glm::vec4(0.7f, 0.7f, 0.0f, 0.0f);
	scene_ubo->update(scene_ubs);
    renderer->Draw_Geometry(m_colored_paths.future.begin(), m_colored_paths.future.end());

    scene_ubs.cascade_end = glm::vec4(0.0f, 1.0f, 0.0f, 0.0f);
	scene_ubo->update(scene_ubs);
    renderer->Draw_Geometry(m_colored_paths.switches.begin(), m_colored_paths.switches.end());

    scene_ubs.cascade_end = glm::vec4(1.0f, 0.0f, 0.0f, 0.0f);
	scene_ubo->update(scene_ubs);
    renderer->Draw_Geometry(m_colored_paths.occupied.begin(), m_colored_paths.occupied.end());

    scene_ubs.cascade_end = glm::vec4(0.3f, 0.3f, 1.0f, 0.0f);
    scene_ubo->update(scene_ubs);
    renderer->Draw_Geometry(m_colored_paths.highlighted.begin(), m_colored_paths.highlighted.end());

    renderer->Bind_Texture(0, m_icon_atlas);
	m_poi_shader->bind();
    scene_ubs.cascade_end = glm::vec4(1.0f / (surface_size / 200.0f), 1.0f, 0.0f);

	if (map::Objects.poi_dirty) {
		map::Objects.poi_dirty = false;
		simulation::Region->update_poi_geometry();
	}

	scene_ubo->update(scene_ubs);
    renderer->Draw_Geometry(simulation::Region->get_map_poi_geometry());
#endif

	if (Global.iMultisampling)
		m_fb->blit_from(m_msaa_fb.get(), surface_size.x, surface_size.y, GL_COLOR_BUFFER_BIT, GL_COLOR_ATTACHMENT0);

	gl::framebuffer::unbind();
	gl::program::unbind();
}

void ui::map_panel::render_map_lines(glm::mat4 const &transform, ImVec2 const origin, glm::vec2 const surface_size)
{
	collect_paths(transform);

	ImDrawList &list{*ImGui::GetWindowDrawList()};
	ImVec2 const corner{origin.x + surface_size.x, origin.y + surface_size.y};
	list.PushClipRect(origin, corner, true);
	// the black the opengl renderer clears its image with
	list.AddRectFilled(origin, corner, colour_of(glm::vec3{0.0f}));

	auto const mapping{mapping_of(transform, surface_size)};
	// in the order and the colours of render_map_texture
	struct layer
	{
		std::vector<gfx::geometrybank_handle> const *paths;
		glm::vec3 colour;
	};
	std::array const layers{
	    layer{&m_section_handles, glm::vec3{0.5f, 0.5f, 0.5f}},
	    layer{&m_colored_paths.future, glm::vec3{0.7f, 0.7f, 0.0f}},
	    layer{&m_colored_paths.switches, glm::vec3{0.0f, 1.0f, 0.0f}},
	    layer{&m_colored_paths.occupied, glm::vec3{1.0f, 0.0f, 0.0f}},
	    layer{&m_colored_paths.highlighted, glm::vec3{0.3f, 0.3f, 1.0f}},
	};
	for (auto const &entry : layers)
	{
		path_painter painter{list, origin, surface_size, colour_of(entry.colour)};
		paint_paths(painter, *entry.paths, mapping);
	}

	// the icons from the atlas, a slice of it a fifth wide each, 20 pixels square as the opengl renderer draws them
	if (m_icon_atlas != null_handle)
	{
		ITexture &atlas{GfxRenderer->Texture(m_icon_atlas)};
		atlas.create();
		auto const atlas_id{static_cast<ImTextureID>(atlas.get_id())};
		constexpr float half{10.0f};
		ImU32 const tint{colour_of(glm::vec3{1.0f})};
		for (auto const &object : map::Objects.entries)
		{
			gfx::basic_vertex const vertex{object->vertex()};
			glm::vec2 const at{mapping(vertex.position)};
			if (at.x < -half || at.y < -half || at.x > surface_size.x + half || at.y > surface_size.y + half)
				continue;
			list.AddImage(atlas_id, ImVec2{origin.x + at.x - half, origin.y + at.y - half}, ImVec2{origin.x + at.x + half, origin.y + at.y + half},
			              ImVec2{vertex.texture.x, 1.0f}, ImVec2{vertex.texture.y, 0.0f}, tint);
		}
	}
	list.PopClipRect();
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

void ui::map_panel::render_labels(glm::mat4 transform, ImVec2 origin, glm::vec2 surface_size) const
{
	ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.7f, 1.0f, 0.7f, 1.0f));
	for (TDynamicObject const *vehicle : simulation::Vehicles.sequence())
	{
		if (vehicle->Prev() || !vehicle->Mechanik)
			continue;

		std::string label = vehicle->Mechanik->TrainName();
		if (label.empty() || label == "none")
			label = ToUpper(vehicle->name());

		glm::vec4 ndc_pos = transform * glm::vec4(glm::vec3(world_geometry::plan_point(vehicle->GetPosition())), 1.0f);
		if (glm::abs(ndc_pos.x) > 1.0f || glm::abs(ndc_pos.z) > 1.0f)
			continue;

		glm::vec2 gui_pos = (glm::vec2(ndc_pos.x, -ndc_pos.z) / 2.0f + 0.5f) * glm::vec2(surface_size.x, surface_size.y);

		TDynamicObject const *veh = vehicle;

		ImVec2 textsize = ImGui::CalcTextSize(label.c_str());
		ImGui::SetCursorPos(ImVec2(origin.x + gui_pos.x - textsize.x / 2.0f, origin.y + gui_pos.y - textsize.y / 2.0f));
		ImGui::TextUnformatted(label.c_str());
	}
	ImGui::PopStyleColor();

	auto const &mp = network::mp_client::instance();
	if (mp.is_active())
	{
		ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0.35f, 0.85f, 1.0f, 1.0f));
		for (auto const &rp : mp.remote_players_summary())
		{
			if (!rp.has_position)
			{
				continue;
			}
			glm::vec4 ndc_pos = transform * glm::vec4(glm::vec3(rp.position), 1.0f);
			if (glm::abs(ndc_pos.x) > 1.0f || glm::abs(ndc_pos.z) > 1.0f)
			{
				continue;
			}
			glm::vec2 gui_pos = (glm::vec2(ndc_pos.x, -ndc_pos.z) / 2.0f + 0.5f) * glm::vec2(surface_size.x, surface_size.y);
			std::string label = rp.consist_label.empty()
			    ? rp.login
			    : (rp.login + " [" + rp.consist_label + "]");
			ImVec2 textsize = ImGui::CalcTextSize(label.c_str());
			ImGui::SetCursorPos(ImVec2(origin.x + gui_pos.x - textsize.x / 2.0f, origin.y + gui_pos.y - textsize.y / 2.0f));
			ImGui::TextUnformatted(label.c_str());
		}
		ImGui::PopStyleColor();
	}
}

void ui::map_panel::render_contents()
{
    if (!init_done && !m_lines) {
        is_open = false;
        return;
    }
    // the lines of the tracks, made the first time the map is drawn
    simulation::Region->create_map_geometry();

	{
		auto const &mp = network::mp_client::instance();
		if (mp.is_active()) {
			if (mp.has_dispatchers()) {
				if (mp.is_dispatcher()) {
					ImGui::TextColored(ImVec4(0.35f, 0.85f, 1.0f, 1.0f), "%s", STR_C("Dispatcher: your changes of the switches and signals reach all the players."));
				} else {
					ImGui::TextColored(ImVec4(1.0f, 0.7f, 0.25f, 1.0f), STR_C("Dispatchers in the room: %d. The switches and signals are theirs to change."), mp.dispatcher_count());
				}
			} else {
				ImGui::TextDisabled("%s", STR_C("No dispatcher in the room: your changes of the switches and signals stay in your game."));
			}
		}
	}

	{
		float prev_zoom = zoom;

		if (ImGui::Button("+"))
			zoom *= 2.0f;
		ImGui::SameLine();

		if (ImGui::Button("-"))
			zoom /= 2.0f;
		ImGui::SameLine();

		float x = zoom / prev_zoom;
		translate *= x;
	}

	glm::mat4 transform;
	transform[0][0] = -1.0f;

    ImGui::RadioButton(STR_C("Pan"), (int *)&mode, 0);
	ImGui::SameLine();
    ImGui::RadioButton(STR_C("Follow camera"), (int *)&mode, 1);
	ImGui::SameLine();
    ImGui::RadioButton(STR_C("Follow vehicle"), (int *)&mode, 2);
	ImGui::SameLine();
	ImGui::Checkbox(STR_C("Stations"), &m_station_list);

	if (m_station_list)
	{
		render_station_list();
		ImGui::SameLine();
	}

	ImVec2 surface_size_im = ImGui::GetContentRegionAvail();
	glm::vec2 surface_size(surface_size_im.x, surface_size_im.y);

	glm::mat4 aspect_transform;
	float aspect = surface_size.y / surface_size.x;

	if (aspect > 1.0f / aspect)
		aspect_transform = glm::scale(glm::mat4(), glm::vec3(aspect, 1.0f, 1.0f));
	else
		aspect_transform = glm::scale(glm::mat4(), glm::vec3(1.0f, 1.0f, 1.0f / aspect));

	transform *= aspect_transform;

	if (mode == MODE_VEHICLE && simulation::Train)
	{
		float rotation = get_vehicle_rotation();

		transform = glm::rotate(transform, rotation, glm::vec3(0.0f, 1.0f, 0.0f));

		glm::dvec3 position = world_geometry::plan_point(simulation::Train->Dynamic()->GetPosition());
		translate = glm::vec2(position.x, position.z) * -zoom;
	}
	if (mode == MODE_CAMERA)
	{
		float initial_rotation;
		if (!FreeFlyModeFlag)
			initial_rotation = get_vehicle_rotation();
		else
			initial_rotation = glm::pi<float>();

		float rotation = initial_rotation - Global.pCamera.Angle.y;

		transform = glm::rotate(transform, rotation, glm::vec3(0.0f, 1.0f, 0.0f));

		glm::dvec3 position = world_geometry::plan_point(Global.pCamera.Pos);
		translate = glm::vec2(position.x, position.z) * -zoom;
	}

	transform = glm::translate(transform, glm::vec3(translate.x, 0.0f, translate.y));
	transform = glm::scale(transform, glm::vec3(zoom));

	// imgui takes no item of an empty size
	if (m_lines && (surface_size.x < 1.0f || surface_size.y < 1.0f))
		return;

	if (!m_lines)
		render_map_texture(transform, surface_size);

	ImVec2 window_origin = ImGui::GetCursorPos();
	ImVec2 screen_origin = ImGui::GetCursorScreenPos();

	if (m_lines)
	{
		ImGui::InvisibleButton("##map", surface_size_im);
		render_map_lines(transform, screen_origin, surface_size);
	}
	else
	{
		// Specify alpha for the map image tint so the map window
		// honors the ui.bg.opacity setting like other windows.
		// Make the button frame fully transparent so ImageButton's
		// ImGuiCol_Button background (green and opaque on hover) doesn't
		// show behind the tinted image.
		ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.0f, 0.0f, 0.0f, 0.0f));
		ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.0f, 0.0f, 0.0f, 0.0f));
		ImGui::PushStyleColor(ImGuiCol_ButtonActive, ImVec4(0.0f, 0.0f, 0.0f, 0.0f));
		// imgui 1.89+ takes the frame padding of the image button from the style
		ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(0.0f, 0.0f));
		ImGui::ImageButton("##map",
						   (ImTextureID)(intptr_t)(m_tex->id),
						   surface_size_im,
						   ImVec2(0, surface_size.y / fb_size),
						   ImVec2(surface_size.x / fb_size, 0),
						   ImVec4(0.0f, 0.0f, 0.0f, 0.0f),
						   ImVec4(1.0f, 1.0f, 1.0f, Global.UIBgOpacity));
		ImGui::PopStyleVar();
		ImGui::PopStyleColor(3);
	}

	if (ImGui::IsItemHovered())
	{
		const ImVec2 screen_pos = ImGui::GetMousePos();
		const glm::vec2 surface_pos(screen_pos.x - screen_origin.x, screen_pos.y - screen_origin.y);
		const glm::vec2 ndc_pos = surface_pos / surface_size * 2.0f - 1.0f;
		const ImGuiIO &io = ImGui::GetIO();

		if (io.MouseWheel != 0.0f)
		{
			float prev_zoom = zoom;
			zoom *= std::pow(2.0, io.MouseWheel);
			float x = zoom / prev_zoom;

			glm::vec4 corrected = glm::inverse(aspect_transform) * glm::vec4(ndc_pos.x, 0.0f, ndc_pos.y, 1.0f);
			translate += glm::vec2(corrected.x, corrected.z);
			translate *= x;

			glm::vec2 surface_screen_center = glm::vec2(screen_origin.x, screen_origin.y) + surface_size / 2.0f;
			Application.set_cursor_pos(surface_screen_center.x, surface_screen_center.y);
		}

        if (FreeFlyModeFlag && ImGui::IsMouseClicked(2)) {
            glm::vec3 world_pos = glm::inverse(transform) * glm::vec4(ndc_pos.x, 0.0f, -ndc_pos.y, 1.0f);

            // picked in the plan, put on the body at the height the camera has above it
            Global.FreeCameraInit[0] = world_geometry::plan_on_body(glm::dvec3{world_pos.x, world_geometry::height_above_body(Global.pCamera.Pos), world_pos.z});
        }
		if (ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left))
		{
			Global.CameraTeleport = teleport_target(glm::vec3(glm::inverse(transform) * glm::vec4(ndc_pos.x, 0.0f, -ndc_pos.y, 1.0f)));
		}
		if (mode == 0 && ImGui::IsMouseDragging(0))
		{
			ImVec2 delta_im = ImGui::GetMouseDragDelta();
			ImGui::ResetMouseDragDelta();

			glm::vec2 delta(delta_im.x, delta_im.y);

			translate -= delta / surface_size * 2.0f;
		}
		else
		{
			glm::vec3 world_pos = glm::inverse(transform) * glm::vec4(ndc_pos.x, 0.0f, -ndc_pos.y, 1.0f);

			map::sorted_object_list objects = map::Objects.find_in_range(glm::vec3(world_pos.x, NAN, world_pos.z), 0.03f / zoom);

			if (ImGui::IsMouseClicked(1))
			{
				auto const &mp = network::mp_client::instance();
				if (mp.is_active() && mp.has_dispatchers() && !mp.is_dispatcher())
				{
					// Switch/signal control is locked to dispatchers while any dispatcher is present
				}
				else if (objects.size() > 1)
					register_popup(std::make_unique<ui::disambiguation_popup>(*this, std::move(objects)));
				else if (objects.size() == 1)
					handle_map_object_click(*this, objects.begin()->second);
				else
				{
					glm::vec3 nearest = simulation::Region->find_nearest_track_point(world_geometry::plan_on_body(glm::dvec3{world_pos.x, 0.0, world_pos.z}));
					auto const nearestplan{glm::vec3(world_geometry::plan_point(glm::dvec3{nearest}))};
					if (!glm::isnan(nearest.x)
					        && glm::distance(glm::vec2(world_pos.x, world_pos.z), glm::vec2(nearestplan.x, nearestplan.z)) < 60.0f)
						register_popup(std::make_unique<obstacle_insert_window>(*this, std::move(nearest)));
				}
			}
			else if (!objects.empty())
			{
				handle_map_object_hover(objects.begin()->second);
			}
		}
	}

	render_labels(transform, window_origin, surface_size);
}

void ui::handle_map_object_click(ui_panel &parent, std::shared_ptr<map::map_object> &obj)
{
	if (auto sem = std::dynamic_pointer_cast<map::semaphore>(obj))
	{
		parent.register_popup(std::make_unique<semaphore_window>(parent, std::move(sem)));
	}
	else if (auto track = std::dynamic_pointer_cast<map::launcher>(obj))
	{
		parent.register_popup(std::make_unique<launcher_window>(parent, std::move(track)));
	}
    else if (auto track_switch = std::dynamic_pointer_cast<map::track_switch>(obj))
    {
        parent.register_popup(std::make_unique<track_switch_window>(parent, std::move(track_switch)));
    }
	else if (auto obstacle = std::dynamic_pointer_cast<map::obstacle>(obj))
	{
		parent.register_popup(std::make_unique<obstacle_remove_window>(parent, std::move(obstacle)));
	}
	else if (auto blocking = std::dynamic_pointer_cast<map::vehicle>(obj))
	{
		parent.register_popup(std::make_unique<vehicle_click_window>(parent, std::move(blocking)));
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
				update_lamps(model);
				auto state = model->LightGet(i);
				if (!state)
					continue;

				glm::vec3 current_color = std::get<2>(*state).value_or(glm::vec3(0.5f)) * std::get<1>(*state);
				if (std::get<0>(*state) < 0.0f)
					continue;

				ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(current_color.x, current_color.y, current_color.z, 1.0f));

				std::string res = std::format("  ##{}", i);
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

ui::semaphore_window::semaphore_window(ui_panel &panel, std::shared_ptr<map::semaphore> &&sem) : popup(panel), m_sem(sem) {}

void ui::semaphore_window::render_content()
{
	for (auto &model : m_sem->models)
	{
		ImGui::PushID(model);
		ImGui::TextUnformatted(model->name().c_str());

		for (int i = 0; i < iMaxNumLights; i++)
		{
#ifdef WITH_OPENGL_MODERN
            // update lamp opacities; other renderers (vulkan) leave those of the last frame drawn
            if (auto *gl{dynamic_cast<opengl46_renderer *>(GfxRenderer.get())}; gl != nullptr)
                gl->Update_AnimModel(model);
#endif
			auto state = model->LightGet(i);
			if (!state)
				continue;

			glm::vec3 lamp_color = std::get<2>(*state).value_or(glm::vec3(0.5f));
			glm::vec3 current_color = lamp_color * std::get<1>(*state);
			float level = std::get<0>(*state);

			if (level < 0.0f)
				continue;

			ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(lamp_color.x, lamp_color.y, lamp_color.z, 1.0f));
			ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(current_color.x, current_color.y, current_color.z, 1.0f));

			std::string res = std::format("  ##{}", i);
			if (ImGui::Button(res.c_str()))
			{
				level += 1.0f;
				if (level >= 3.0f)
					level = 0.0f;

				m_relay.post(user_command::setlight, (double)i, level, GLFW_PRESS, 0, glm::vec3(0.0f), &model->name());
				network::mp_client::instance().send_dispatcher_light(model->name(), i, level);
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
			network::mp_client::instance().send_dispatcher_event(item->name());
		}
	}
}

ui::launcher_window::launcher_window(ui_panel &panel, std::shared_ptr<map::launcher> &&sw) : popup(panel), m_switch(sw) {}

void ui::launcher_window::render_content()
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
		network::mp_client::instance().send_dispatcher_event(m_switch->first_event->name());
		ImGui::CloseCurrentPopup();
	}

	if (ImGui::Button(close_label.c_str()))
	{
		m_relay.post(user_command::queueevent, 0.0, 0.0, GLFW_PRESS, 0, glm::vec3(0.0f), &m_switch->second_event->name());
		network::mp_client::instance().send_dispatcher_event(m_switch->second_event->name());
		ImGui::CloseCurrentPopup();
	}
}

ui::track_switch_window::track_switch_window(ui_panel &panel, std::shared_ptr<map::track_switch> &&sw) : popup(panel), m_switch(sw) {}

bool ui::track_switch_window::render()
{
    ImGui::PushStyleVar(ImGuiStyleVar_Alpha, 0.5f);
    bool ret = popup::render();
    ImGui::PopStyleVar();
    return ret;
}

void ui::track_switch_window::render_content()
{
    auto &highlight = dynamic_cast<map_panel&>(m_parent).highlighted_switches;

    ImGui::TextUnformatted(m_switch->name.c_str());

    highlight.clear();

    std::array<std::string, 4> names = { "ac", "ad", "bc", "bd" };

    for (size_t i = 0; i < 4; i++) {
        if (m_switch->action[i]) {
            if (ImGui::Button(names[i].c_str()))
            {
                m_relay.post(user_command::queueevent, 0.0, 0.0, GLFW_PRESS, 0, glm::vec3(0.0f), &m_switch->action[i]->name());
                network::mp_client::instance().send_dispatcher_event(m_switch->action[i]->name());
            }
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

ui::obstacle_insert_window::obstacle_insert_window(ui_panel &panel, glm::dvec3 const &pos) : popup(panel), m_position(pos)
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

		m_obstacles.emplace_back(name, data);
	}
}

void ui::obstacle_insert_window::render_content()
{
	if (m_obstacles.empty()) {
		ImGui::CloseCurrentPopup();
		return;
	}

	ImGui::TextUnformatted(STR_C("Insert obstacle:"));
	for (auto const &[entryFirst, entrySecond] : m_obstacles)
	{
		if (ImGui::Button(entryFirst.c_str()))
		{
			std::string name(std::format("obstacle_{:f}", LocalRandom(0.0, 100000.0)));

			std::string payload(name + ':' + entrySecond);
			m_relay.post(user_command::insertmodel, 0.0, 0.0, GLFW_PRESS, 0, m_position, &payload);

			auto obstacle = std::make_shared<map::obstacle>();
			obstacle->name = entryFirst;
			obstacle->location = world_geometry::plan_point(m_position);
			obstacle->model_name = name;

			std::vector<gfx::basic_vertex> vertices;
			vertices.emplace_back(std::move(obstacle->vertex()));
			gfx::userdata_array userdata{};
			GfxRenderer->Append(vertices, userdata, simulation::Region->get_map_poi_geometry(), GL_POINTS);

			map::Objects.entries.push_back(std::move(obstacle));

			ImGui::CloseCurrentPopup();
		}
	}
}

ui::obstacle_remove_window::obstacle_remove_window(ui_panel &panel, std::shared_ptr<map::obstacle> &&obstacle)
    : popup(panel), m_obstacle(obstacle) { }

void ui::obstacle_remove_window::render_content()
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

		map::Objects.poi_dirty = true;

		ImGui::CloseCurrentPopup();
	}
}

ui::vehicle_click_window::vehicle_click_window(ui_panel &panel, std::shared_ptr<map::vehicle> &&obstacle)
    : popup(panel), m_vehicle(obstacle) { }

void ui::vehicle_click_window::render_content()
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
