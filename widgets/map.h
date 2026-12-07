#pragma once

#include <cstdint>
#include <chrono>
#include <cstddef>
#include <memory>
#include <unordered_map>

#include "application/uilayer.h"
#include "widgets/map_objects.h"
#include "widgets/popup.h"

class TAnimModel;

namespace ui
{

class disambiguation_popup : public popup
{
	map::sorted_object_list m_list;

  public:
	disambiguation_popup(ui_panel &panel, map::sorted_object_list &&list);

	void render_content() override;
};

class semaphore_popup : public popup
{
	std::shared_ptr<map::semaphore> m_sem;
	command_relay m_relay;

  public:
	semaphore_popup(ui_panel &panel, std::shared_ptr<map::semaphore> &&sem);

	virtual void render_content() override;
};

class event_launcher_popup : public popup
{
	std::shared_ptr<map::launcher> m_switch;
	command_relay m_relay;

  public:
	event_launcher_popup(ui_panel &panel, std::shared_ptr<map::launcher> &&sw);

	virtual void render_content() override;
};

class track_switch_popup : public popup
{
    std::shared_ptr<map::track_switch> m_switch;
    command_relay m_relay;

  public:
    track_switch_popup(ui_panel &panel, std::shared_ptr<map::track_switch> &&sw);

	virtual bool render() override;
    virtual void render_content() override;
};

class obstacle_insert_popup : public popup
{
	glm::dvec3 m_position;
	std::vector<std::pair<std::string, std::string>> m_obstacles;
	command_relay m_relay;

  public:
	obstacle_insert_popup(ui_panel &panel, glm::dvec3 const &pos);

	virtual void render_content() override;
};

class obstacle_remove_popup : public popup
{
	std::shared_ptr<map::obstacle> m_obstacle;
	command_relay m_relay;

  public:
	obstacle_remove_popup(ui_panel &panel, std::shared_ptr<map::obstacle> &&obstacle);

	virtual void render_content() override;
};

class vehicle_popup : public popup
{
	std::shared_ptr<map::vehicle> m_vehicle;
	command_relay m_relay;

	std::array<char, 128> command_buf = { 0 };
	int command_param1 = 0;
	int command_param2 = 0;

  public:
	vehicle_popup(ui_panel &panel, std::shared_ptr<map::vehicle> &&obstacle);

	virtual void render_content() override;
};

class map_panel : public ui_panel
{
    friend class track_switch_popup;

	struct signal_track_entry
	{
		TTrack *track { nullptr };
		glm::dvec2 minimum {};
		glm::dvec2 maximum {};
		std::size_t sequence_order { 0 };
	};

	struct signal_track_node
	{
		glm::dvec2 minimum {};
		glm::dvec2 maximum {};
		std::size_t first { 0 };
		std::size_t last { 0 };
		int left { -1 };
		int right { -1 };
	};

	struct cached_signal_light
	{
		TAnimModel *model { nullptr };
		std::chrono::steady_clock::time_point refreshed_at {};
		glm::dvec2 direction {};
		std::vector<std::uint32_t> colors;
		bool valid { false };
		bool direction_valid { false };
	};

	struct cached_semaphore
	{
		std::vector<cached_signal_light> lights;
		cached_signal_light fallback;
	};

	struct cached_world_lines
	{
		std::vector<glm::vec3> vertices;
		glm::dvec2 minimum;
		glm::dvec2 maximum;
		ImU32 color { 0 };
		std::vector<ImU32> line_colors;
		std::vector<float> line_thicknesses;
	};

	struct cached_water_outline
	{
		std::vector<glm::dvec2> points;
		double level;
		glm::dvec2 minimum;
		glm::dvec2 maximum;
	};

	struct cached_station_label
	{
		std::string name;
		glm::dvec3 position;
	};

	// what the map shows of the scenery that doesn't change, in the plan: made once for the objects of the scenery
	// (map::objects::revision), shared by all the maps open
	struct static_scene
	{
		std::size_t objects_revision { 0 };
		std::size_t generation { 0 }; // counted up each time it's made anew
		std::vector<TTrack *> switch_tracks;
		std::vector<signal_track_entry> signal_tracks;
		std::vector<signal_track_node> signal_track_tree;
		std::unordered_map<map::semaphore const *, cached_semaphore> signal_caches;
		std::vector<cached_water_outline> water_outlines;
		std::vector<cached_world_lines> river_lines;
		std::vector<cached_world_lines> environment_lines;
		std::vector<cached_world_lines> platform_lines;
		std::vector<cached_station_label> station_labels;
	};
	static static_scene &shared_scene();

	// what drawing the objects of the map needs to know of the view
	struct object_view
	{
		ImDrawList *draw_list { nullptr };
		ImVec2 origin;
		glm::vec2 surface_size;
		glm::mat4 transform;
		double scale_length { 0.0 };
		bool mouse_over_map { false };
		ImVec2 mouse_position;
		std::chrono::steady_clock::time_point now;

		ImVec2 to_screen(glm::vec3 const &Position) const;
		// the direction of the plan Direction points in on the screen, of unit length
		glm::vec2 screen_direction(glm::dvec2 const &Direction) const;
	};

	static_scene &m_scene;
	std::size_t m_cached_scene_generation { 0 };
	std::vector<gfx::geometrybank_handle> m_section_handles;
	std::vector<glm::vec4> m_cached_section_lines;
	std::vector<glm::vec4> m_cached_road_lines;
	map_colored_paths m_colored_paths;
	glm::mat4 m_cached_view_transform { 0.0f };
	bool m_static_view_cache_valid { false };
	std::vector<TTrack *> m_visible_switch_tracks;

	glm::vec2 translate;
	float zoom = 1.0f / 1000.0f;
	float m_manual_rotation { 0.0f };
	enum { MODE_MANUAL = 0, MODE_CAMERA, MODE_VEHICLE } mode = MODE_MANUAL;
	std::shared_ptr<map::map_object> m_hovered_map_object;

	float get_vehicle_rotation();
	void prepare_static_scene_cache();
	int build_signal_track_tree(std::size_t first, std::size_t last);
	void find_nearest_signal_track(
		int node_index, glm::dvec3 const &position, TTrack *&nearest_track,
		double &nearest_distance2, std::size_t &nearest_order) const;
	glm::dvec2 map_signal_direction(glm::dvec3 const &position, float facing_angle) const;
	void cache_signal_directions();
	void cache_static_water();
	void cache_static_track_lines(TTrack *track);
	void cache_static_station_labels();
	void cache_static_platforms();
	static void append_cached_line(
		cached_world_lines &lines, glm::vec3 const &first, glm::vec3 const &second,
		ImU32 color, float thickness);
	void prepare_static_view_cache(glm::mat4 const &transform);
	void collect_map_geometry(glm::mat4 transform);
	void render_grid(ImDrawList *draw_list, ImVec2 origin, glm::vec2 surface_size, glm::mat4 transform);
	void render_map_lines(ImDrawList *draw_list, ImVec2 origin, glm::vec2 surface_size, glm::mat4 transform, double scale_length);
	void render_labels(glm::mat4 transform, ImVec2 origin, glm::vec2 surface_size);
	void render_camera_frustum(ImDrawList *draw_list, ImVec2 screen_origin, glm::vec2 surface_size, glm::mat4 transform);
	void render_background_lines(object_view const &view);
	void render_objects(object_view const &view);
	void draw_signal(object_view const &view, std::shared_ptr<map::semaphore> const &sem);
	void draw_signal_head(
		object_view const &view, std::shared_ptr<map::semaphore> const &sem, TAnimModel *model, glm::dvec3 const &location,
		cached_signal_light &cache);
	void draw_shunting_head(
		object_view const &view, std::shared_ptr<map::semaphore> const &sem, ImVec2 center, glm::vec2 post_direction,
		cached_signal_light const &cache);
	void draw_main_head(
		object_view const &view, std::shared_ptr<map::semaphore> const &sem, ImVec2 center, glm::vec2 post_direction,
		cached_signal_light const &cache);
	void draw_track_indicator(object_view const &view, map::track_indicator const &indicator, ImVec2 object_position) const;
	void render_scale_and_compass(
		ImVec2 screen_origin, glm::vec2 surface_size, glm::mat4 const &transform, double scale_distance) const;

	bool init_done = false;

	// the stations of the scenery, of their W4 stop points (memory cells and events), for the list the camera goes to them by
	struct station
	{
		std::string caption; // as shown, utf-8
		std::string key; // timetable::station_key(), the stop points of one station gathered by it
		std::vector<glm::dvec3> stops;
		std::size_t next{0}; // the stop gone to the next time
	};
	std::vector<station> m_stations;
	std::size_t m_stations_seen{0}; // the count of the memory cells and the events the list was made of
	bool m_station_list{false};
	std::array<char, 64> m_station_filter{};
	void gather_stations();
	// the list beside the map, the camera taken to the station clicked
	void render_station_list();
	void go_to(station &Station);

    std::vector<std::pair<TTrack*, int>> highlighted_switches;

  public:
	explicit map_panel(ui_layer &Owner);
	void render_contents() override;

  private:
	map_panel(ui_layer &Owner, std::string Identifier);
	ui_layer &m_owner;
};

void handle_map_object_click(ui_panel &parent, std::shared_ptr<map::map_object> &obj);
void handle_map_object_hover(std::shared_ptr<map::map_object> &obj);
} // namespace ui
