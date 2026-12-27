#pragma once

#include "gl/shader.h"
#include "model/Texture.h"
#include "application/uilayer.h"
#include "widgets/map_objects.h"
#include "widgets/popup.h"
#include "gl/framebuffer.h"
#include "rendering/frustum.h"
#ifdef WITH_OPENGL_MODERN
#include "rendering/opengl46/opengl46renderer.h"
#endif

namespace ui
{

class disambiguation_popup : public popup
{
	map::sorted_object_list m_list;

  public:
	disambiguation_popup(ui_panel &panel, map::sorted_object_list &&list);

	void render_content() override;
};

class semaphore_window : public popup
{
	std::shared_ptr<map::semaphore> m_sem;
	[[no_unique_address]] command_relay m_relay;

	void render_lamp(TAnimModel &model, int Lamp) const;

  public:
	semaphore_window(ui_panel &panel, std::shared_ptr<map::semaphore> sem);

	void render_content() override;
};

class launcher_window : public popup
{
	std::shared_ptr<map::launcher> m_switch;
	[[no_unique_address]] command_relay m_relay;

  public:
	launcher_window(ui_panel &panel, std::shared_ptr<map::launcher> sw);

	void render_content() override;
};

class track_switch_window : public popup
{
    std::shared_ptr<map::track_switch> m_switch;
    [[no_unique_address]] command_relay m_relay;

  public:
    track_switch_window(ui_panel &panel, std::shared_ptr<map::track_switch> sw);

	bool render() override;
    void render_content() override;
};

class obstacle_insert_window : public popup
{
	glm::dvec3 m_position;
	std::vector<std::pair<std::string, std::string>> m_obstacles;
	[[no_unique_address]] command_relay m_relay;

  public:
	obstacle_insert_window(ui_panel &panel, glm::dvec3 const &pos);

	void render_content() override;
};

class obstacle_remove_window : public popup
{
	std::shared_ptr<map::obstacle> m_obstacle;
	[[no_unique_address]] command_relay m_relay;

  public:
	obstacle_remove_window(ui_panel &panel, std::shared_ptr<map::obstacle> obstacle);

	void render_content() override;
};

class vehicle_click_window : public popup
{
	std::shared_ptr<map::vehicle> m_vehicle;
	[[no_unique_address]] command_relay m_relay;

	std::array<char, 128> command_buf = { 0 };
	int command_param1 = 0;
	int command_param2 = 0;

  public:
	vehicle_click_window(ui_panel &panel, std::shared_ptr<map::vehicle> obstacle);

	void render_content() override;
};

class map_panel : public ui_panel
{
    friend class track_switch_window;

	std::unique_ptr<gl::program> m_track_shader;
	std::unique_ptr<gl::program> m_poi_shader;
	std::unique_ptr<gl::framebuffer> m_msaa_fb;
	std::unique_ptr<gl::renderbuffer> m_msaa_rb;
	texture_handle m_icon_atlas;

	std::unique_ptr<gl::framebuffer> m_fb;
	std::unique_ptr<opengl_texture> m_tex;

	std::unique_ptr<gl::ubo> scene_ubo;
	gl::scene_ubs scene_ubs;

	std::vector<gfx::geometrybank_handle> m_section_handles;
	map_colored_paths m_colored_paths;

    const int fb_size = 1024;

	glm::vec2 translate;
	float zoom = 1.0f / 1000.0f;
	enum { MODE_MANUAL = 0, MODE_CAMERA, MODE_VEHICLE } mode = MODE_MANUAL;

	float get_vehicle_rotation() const;
	// the paths seen through transform: the tracks of the sections, the route ahead, the switches as set, the tracks occupied
	// and those of the switch pointed at
	void collect_paths(glm::mat4 const &transform);
	void render_map_texture(glm::mat4 const &transform, glm::vec2 surface_size);
	// the map drawn with imgui into the window's draw list, the top left corner of the surface at origin
	void render_map_lines(glm::mat4 const &transform, ImVec2 origin, glm::vec2 surface_size);
	void render_labels(glm::mat4 const &transform, ImVec2 origin, glm::vec2 surface_size) const;
	// the parts of render_contents(): the scale by the buttons, the map turned and moved to what it follows, the map as an item of the window
	void render_session_note() const;
	void render_zoom_buttons();
	glm::mat4 follow(glm::mat4 transform);
	void render_surface(glm::mat4 const &transform, ImVec2 screen_origin, glm::vec2 surface_size);
	// the mouse over the map: the wheel, the camera, the map dragged, and what's on the map at the point
	void handle_mouse(glm::mat4 const &transform, glm::mat4 const &aspect_transform, ImVec2 screen_origin, glm::vec2 surface_size);
	void zoom_with_wheel(glm::mat4 const &aspect_transform, glm::vec2 ndc_pos, glm::vec2 surface_screen_center);
	void point_at_objects(glm::vec3 const &world_pos);

	bool init_done = false;
	// the renderer can't draw the map into an image (not the opengl renderer): the map is drawn as lines of imgui
	bool m_lines = false;

	// the stations of the scenery, of their W4 stop points (memory cells and events), for the list the camera goes to them by
	struct station
	{
		std::string caption; // as shown, utf-8
		std::string key; // timetable::station_key(), the stop points of one station gathered by it
		std::vector<glm::dvec3> stops;
		std::size_t next{0}; // the stop gone to the next time
	};
	struct station_list
	{
		std::vector<station> entries;
		std::size_t seen{0}; // the count of the memory cells and the events the list was made of
		bool shown{false};
		std::array<char, 64> filter{};
	};
	station_list m_stations;
	void gather_stations();
	// the list beside the map, the camera taken to the station clicked
	void render_station_list();
	void go_to(station &Station);

    std::vector<std::pair<TTrack*, int>> highlighted_switches;

  public:
	map_panel();
	void render_contents() override;
};

void handle_map_object_click(ui_panel &parent, std::shared_ptr<map::map_object> const &obj);
void handle_map_object_hover(std::shared_ptr<map::map_object> const &obj);
} // namespace ui
