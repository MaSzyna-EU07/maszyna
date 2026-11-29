/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "model/eu07m/eu07m_model.h"

#include <glm/mat4x4.hpp>
#include <glm/vec3.hpp>

#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

class TAnimModel;
class TDynamicObject;
class TModel3d;
class TSubModel;
namespace scene
{
class basic_node;
}

// the window of an EU07M model: of the scenery instance selected in the editor, or with nothing selected, of the vehicle driven. the
// tree of its nodes beside the properties of the one picked (its place, range, components and the part of the vehicle it's in),
// the lamps, couplers, hoses and pantographs of the vehicle to hold, and the clips and the channels of a scenery model to try on
// the instance. in the 3d view the node picked is framed and moved with a gizmo, and the light sources are marked. what is edited
// shows on the model at once; the geometry, the mapping and the materials aren't edited here
class eu07m_model_panel
{
  public:
	void render(scene::basic_node *Node);
	// moves the camera to look at a point of the world, framing a sphere of the radius given
	std::function<void(glm::dvec3 const &, double)> focus;
	// the gizmo of the node picked is shown in the 3d view, in place of the one of the editor
	bool gizmo_shown() const { return m_gizmoshown; }
	// the last press of the left button in the 3d view went to the gizmo or to a mark of a light, not to picking a node
	bool took_press() const { return m_tookpress; }
	// picks the first node of the name in the model shown; false when it has none (the self-test of the editor)
	bool select_node(std::string_view Name);

  private:
	enum class gizmo : int { none, move, turn };

	bool load(TModel3d &Model);
	void render_header();
	void render_model_tab();
	void render_tree_node(std::uint32_t Index);
	void render_properties();
	// the lamps, the coupler hooks, the hoses and the pantographs of the vehicle, held as they're set here
	void render_parts_tab() const;
	// the hold of the part of the vehicle the node is in, if it's in one
	void render_node_hold(std::uint32_t Index) const;
	void render_node_settings(std::uint32_t Index);
	void render_component(std::uint32_t Index);
	void render_model_components();
	void render_clips(TAnimModel &Instance);
	void render_channels(TAnimModel &Instance);
	// over the 3d view: the frame of the node picked, the marks of the light sources and the gizmo
	void render_view();
	void render_gizmo(glm::dmat4 const &Placement, glm::dvec3 const &Camera);
	void select(std::uint32_t Node);
	// the submodel of the node in the model the game has, or none when that model doesn't match the file
	TSubModel *submodel(std::uint32_t Node) const;
	// where the model is drawn: its space in the world
	std::optional<glm::dmat4> placement() const;
	// the change of a component shown on the model the game has
	void show_change(std::uint32_t Index) const;
	void moved(std::uint32_t Node);
	void add_light(std::uint32_t Parent);
	void fly_to(std::uint32_t Node) const;
	void save();

	bool m_open{true};
	bool m_tofront{false}; // the window is brought to the front in the next frame
	TModel3d *m_source{nullptr}; // the model shown, as the game has it
	TAnimModel *m_instance{nullptr}; // the scenery instance shown, none for a vehicle
	TDynamicObject *m_vehicle{nullptr}; // the vehicle shown, none for a scenery instance
	int m_vehiclepart{0}; // 0: the body of the vehicle, 1: its cab
	std::string m_path; // of the .eu07m file, empty when the model has none
	eu07m::model m_model;
	std::vector<TSubModel *> m_submodels; // of the nodes of the file, in the model the game has; empty when they don't match
	bool m_dirty{false};
	std::string m_message;
	std::int64_t m_selected{-1}; // the node picked
	bool m_scrolltoselected{false};
	std::optional<std::pair<glm::vec3, glm::vec3>> m_box; // of the geometry of the node picked, in its space
	gizmo m_gizmo{gizmo::move};
	bool m_marks{true}; // the light sources marked in the 3d view
	bool m_gizmoshown{false};
	bool m_tookpress{false};
	int m_lightkind{0}; // of the light source to add: 0 a point, 1 a spot
	std::vector<float> m_cliptimes; // the times the clips are held at, seconds
	std::vector<float> m_channels; // the values the channels were set to
};
