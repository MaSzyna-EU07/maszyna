/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/editoruimodel.h"
#include "application/modelview.h"

#include "application/editorprojection.h"
#include "application/uistyle.h"

#include "model/AnimModel.h"
#include "model/Model3d.h"
#include "model/eu07m/eu07m_build.h"
#include "model/eu07m/eu07m_convert.h"
#include "model/nearestbox.h"
#include "scene/scenenode.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "utilities/functionref.h"
#include "utilities/translation.h"
#include "utilities/utilities.h"
#include "vehicle/DynObj.h"
#include "vehicle/Train.h"

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>
#include <glm/gtc/type_ptr.hpp>

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <format>
#include <fstream>
#include <iterator>
#include <limits>
#include <map>
#include <ranges>
#include <set>
#include <span>
#include <sstream>
#include <string_view>
#include <utility>
#include <vector>

namespace
{

namespace payload = eu07m::payload;

// the nodes of a model the panel shows open at once
constexpr std::size_t small_model{32};

// the radius of the sphere around a node the camera frames, metres: close enough to see a lamp
constexpr double node_focus_radius{1.0};

// the flags of a node of a light source added here, as those of the light points converted from E3D: a transform of its own
// (0x8000) and the passes it is drawn in (0xB0)
constexpr std::uint32_t light_node_flags{0x80B0};

// the room left for the labels beside the fields of the properties, in heights of the font
constexpr float label_width{13.f};

// the model of the part of the vehicle: 0 the body, 1 the cab
TModel3d *vehicle_model(TDynamicObject const *Vehicle, int const Part)
{
	if (Vehicle == nullptr)
	{
		return nullptr;
	}
	return Part == 1 ? Vehicle->mdKabina : Vehicle->mdModel;
}

// the submodels of the model in the order of the nodes of its file: the tree the game has, walked depth first
void collect_submodels(TSubModel *Submodel, std::vector<TSubModel *> &Submodels)
{
	for (auto *submodel{Submodel}; submodel != nullptr; submodel = submodel->NextGet())
	{
		Submodels.push_back(submodel);
		collect_submodels(submodel->ChildGet(), Submodels);
	}
}

struct type_name
{
	std::uint32_t type;
	char const *name;
};

// what a component is, in words
char const *component_name(std::uint32_t const Type)
{
	namespace component = eu07m::component;
	static std::array<type_name, 16> const names{{{component::properties, "Properties"},
	                                              {component::socket, "Socket"},
	                                              {component::joint, "Joint"},
	                                              {component::spring, "Spring"},
	                                              {component::chain, "Chain"},
	                                              {component::variants, "Variants"},
	                                              {component::channel, "Channel"},
	                                              {component::light_slot, "Light slot"},
	                                              {component::light, "Light source"},
	                                              {component::emitter, "Emitter"},
	                                              {component::model_reference, "Attached model"},
	                                              {component::collision, "Collision shape"},
	                                              {component::legacy_animation, "Moves in the game"},
	                                              {component::legacy_text, "Text (E3D)"},
	                                              {component::legacy_stars, "Stars (E3D)"},
	                                              {component::legacy_material, "Material (E3D)"}}};
	auto const found{std::ranges::find(names, Type, &type_name::type)};
	return found != names.end() ? STR_C(found->name) : STR_C("Component");
}

struct part_label
{
	char const *name;
	char const *text;
};

// what a part of the vehicle is, in words; its own name when it isn't known
char const *part_text(char const *Name)
{
	static std::array<part_label, 24> const labels{{{"headlamp11", "Upper headlamp, front"},
	                                                {"headlamp12", "Right headlamp, front"},
	                                                {"headlamp13", "Left headlamp, front"},
	                                                {"highbeam12", "Right high beam, front"},
	                                                {"highbeam13", "Left high beam, front"},
	                                                {"headsignal12", "Right signal lamp, front"},
	                                                {"headsignal13", "Left signal lamp, front"},
	                                                {"headlamp21", "Upper headlamp, rear"},
	                                                {"headlamp22", "Right headlamp, rear"},
	                                                {"headlamp23", "Left headlamp, rear"},
	                                                {"highbeam22", "Right high beam, rear"},
	                                                {"highbeam23", "Left high beam, rear"},
	                                                {"headsignal22", "Right signal lamp, rear"},
	                                                {"headsignal23", "Left signal lamp, rear"},
	                                                {"coupler1", "Coupler hook, front"},
	                                                {"coupler2", "Coupler hook, rear"},
	                                                {"cpneumatic1", "Brake hose, front"},
	                                                {"cpneumatic1r", "Brake hose, front, other side"},
	                                                {"cpneumatic2", "Brake hose, rear"},
	                                                {"cpneumatic2r", "Brake hose, rear, other side"},
	                                                {"pneumatic1", "Supply hose, front"},
	                                                {"pneumatic1r", "Supply hose, front, other side"},
	                                                {"pneumatic2", "Supply hose, rear"},
	                                                {"pneumatic2r", "Supply hose, rear, other side"}}};
	std::string_view const name{Name};
	auto const found{std::ranges::find_if(labels, [name](part_label const &Label) { return name == Label.name; })};
	return found != labels.end() ? STR_C(found->text) : Name;
}

// the lamps are named head... and high...
bool is_lamp(std::string_view const Name)
{
	return Name.starts_with("head") || Name.starts_with("high");
}

// the lamps of the front end have 1 before their last digit, those of the rear 2
bool is_front(std::string_view const Name)
{
	return (Name.size() >= 2) && (Name[Name.size() - 2] == '1');
}

bool edit_flag(char const *Label, std::uint8_t &Flags, std::uint8_t const Bit)
{
	auto set{(Flags & Bit) != 0};
	if (false == ImGui::Checkbox(Label, &set))
	{
		return false;
	}
	Flags = static_cast<std::uint8_t>(set ? (Flags | Bit) : (Flags & ~Bit));
	return true;
}

// a rotation as a quaternion x y z w, edited as angles in degrees
bool edit_rotation(char const *Label, std::array<float, 4> &Rotation)
{
	glm::quat const turn{Rotation[3], Rotation[0], Rotation[1], Rotation[2]};
	auto angles{glm::degrees(glm::eulerAngles(turn))};
	if (false == ImGui::DragFloat3(Label, glm::value_ptr(angles), 0.5f, 0.f, 0.f, "%.4f", ImGuiSliderFlags_NoRoundToFormat))
	{
		return false;
	}
	auto const turned{glm::normalize(glm::quat{glm::radians(angles)})};
	Rotation = {turned.x, turned.y, turned.z, turned.w};
	return true;
}

// the place of the node in the space of its parent
bool edit_place(eu07m::node_record &Node)
{
	auto changed{ImGui::DragFloat3(STR_C("Position, m"), Node.translation.data(), 0.005f, 0.f, 0.f, "%.4f", ImGuiSliderFlags_NoRoundToFormat)};
	changed |= edit_rotation(STR_C("Rotation, °"), Node.rotation);
	return changed;
}

// the distances from which and up to which the node is drawn, kept squared
bool edit_range(eu07m::node_record &Node)
{
	auto from{std::sqrt(std::max(Node.range_min_sq, 0.f))};
	auto to{std::sqrt(std::max(Node.range_max_sq, 0.f))};
	auto changed{false};
	if (ImGui::DragFloat(STR_C("Visible from, m"), &from, 0.5f, 0.f, 100000.f, "%.4f", ImGuiSliderFlags_NoRoundToFormat))
	{
		Node.range_min_sq = from * from;
		changed = true;
	}
	if (ImGui::DragFloat(STR_C("Visible up to, m (0: no limit)"), &to, 0.5f, 0.f, 100000.f, "%.4f", ImGuiSliderFlags_NoRoundToFormat))
	{
		Node.range_max_sq = to * to;
		changed = true;
	}
	return changed;
}

// a point light shines all around (the cone of -1); a spot made of one gets a cone to start with
void set_light_kind(payload::light &Light, payload::light_kind const Kind)
{
	Light.kind = Kind;
	if (Kind == payload::light_kind::point)
	{
		Light.cos_falloff = -1.f;
		Light.cos_hotspot = -1.f;
	}
	else if (Light.cos_falloff <= -1.f)
	{
		Light.cos_falloff = std::cos(glm::radians(30.f));
		Light.cos_hotspot = std::cos(glm::radians(20.f));
	}
}

// a value of a light that a change made other, made so in another light too
template <typename Value> void copyChanged(Value const &Before, Value const &After, Value &Into)
{
	if (std::memcmp(&Before, &After, sizeof(Value)) != 0)
	{
		Into = After;
	}
}

// what a change of one light made other, made so in another light: the rest of it stays as it is
void copyLightChanges(payload::light const &Before, payload::light const &After, payload::light &Light)
{
	if (After.kind != Before.kind)
	{
		set_light_kind(Light, After.kind);
	}
	auto const flags{static_cast<std::uint8_t>(Before.flags ^ After.flags)};
	Light.flags = static_cast<std::uint8_t>((Light.flags & ~flags) | (After.flags & flags));
	copyChanged(Before.color, After.color, Light.color);
	copyChanged(Before.hotspot_power, After.hotspot_power, Light.hotspot_power);
	copyChanged(Before.radius, After.radius, Light.radius);
	copyChanged(Before.near_start, After.near_start, Light.near_start);
	copyChanged(Before.near_end, After.near_end, Light.near_end);
	copyChanged(Before.far_decay, After.far_decay, Light.far_decay);
	copyChanged(Before.far_radius, After.far_radius, Light.far_radius);
	// the beam only of a spot
	if ((Light.kind == payload::light_kind::spot) && (After.kind == payload::light_kind::spot))
	{
		copyChanged(Before.cos_falloff, After.cos_falloff, Light.cos_falloff);
		copyChanged(Before.cos_hotspot, After.cos_hotspot, Light.cos_hotspot);
	}
}

// the components aimed at the node, whether its range lists them or not
std::vector<std::uint32_t> node_components(eu07m::model const &Model, std::uint32_t const Node)
{
	std::vector<std::uint32_t> components;
	for (std::uint32_t idx = 0; idx < Model.components.size(); ++idx)
	{
		if ((Model.components[idx].kind == eu07m::target_kind::node) && (Model.components[idx].target == Node))
		{
			components.push_back(idx);
		}
	}
	return components;
}

// the name of the node and what its components are, in words
std::string node_label(eu07m::model const &Model, std::uint32_t const Node, std::vector<std::uint32_t> const &Components)
{
	auto const name{Model.string(Model.nodes[Node].name)};
	auto label{name.empty() ? std::string{STR_C("(no name)")} : std::string{name}};
	std::vector<char const *> kinds;
	for (auto const component : Components)
	{
		// every part read from a .t3d carries its material; listing it says nothing
		if (Model.components[component].type == eu07m::component::legacy_material)
		{
			continue;
		}
		auto const *kind{component_name(Model.components[component].type)};
		if (std::ranges::find(kinds, kind) == kinds.end())
		{
			kinds.push_back(kind);
		}
	}
	for (std::size_t idx = 0; idx < kinds.size(); ++idx)
	{
		label += (idx == 0 ? "  [" : ", ");
		label += kinds[idx];
	}
	if (false == kinds.empty())
	{
		label += "]";
	}
	return label;
}

} // namespace

namespace
{

using box = std::pair<glm::vec3, glm::vec3>;

// the box of the geometry of the node, in its space; none for a node without geometry
std::optional<box> node_box(eu07m::model const &Model, std::uint32_t const Node)
{
	auto const mesh{Model.nodes[Node].mesh};
	if ((mesh < 0) || (static_cast<std::size_t>(mesh) >= Model.meshes.size()))
	{
		return std::nullopt;
	}
	auto const &record{Model.meshes[mesh]};
	std::optional<box> result;
	auto const last{std::min<std::size_t>(std::size_t{record.primitive_first} + record.primitive_count, Model.primitives.size())};
	for (auto idx = std::size_t{record.primitive_first}; idx < last; ++idx)
	{
		auto const &primitive{Model.primitives[idx]};
		auto const end{std::min<std::size_t>(std::size_t{primitive.base_vertex} + primitive.vertex_count, Model.positions.size())};
		for (auto vertex = std::size_t{primitive.base_vertex}; vertex < end; ++vertex)
		{
			glm::vec3 const point{Model.positions[vertex][0], Model.positions[vertex][1], Model.positions[vertex][2]};
			result = result ? box{glm::min(result->first, point), glm::max(result->second, point)} : box{point, point};
		}
	}
	return result;
}

// the space of the submodel in the space of the model, as it stands in the file (not as an animation turned it)
glm::dmat4 model_space(TSubModel const &Submodel)
{
	float4x4 matrix;
	Submodel.ParentMatrix(&matrix);
	return glm::dmat4{glm::make_mat4(matrix.readArray())};
}

glm::dvec3 point_of(glm::dmat4 const &Matrix, glm::dvec3 const &Point)
{
	return glm::dvec3{Matrix * glm::dvec4{Point, 1.0}};
}

// the twelve edges of the box in the space of Matrix
void draw_box(ImDrawList *Drawlist, screen_projection const &Projection, glm::dmat4 const &Matrix, box const &Box, ImU32 const Color)
{
	auto const corner = [&Matrix, &Box](int const Index) {
		return point_of(Matrix, glm::dvec3{(Index & 1) ? Box.second.x : Box.first.x, (Index & 2) ? Box.second.y : Box.first.y, (Index & 4) ? Box.second.z : Box.first.z});
	};
	for (int idx = 0; idx < 8; ++idx)
	{
		for (int const axis : {1, 2, 4})
		{
			if ((idx & axis) == 0)
			{
				Projection.line(Drawlist, corner(idx), corner(idx | axis), Color, 2.f);
			}
		}
	}
}

// the axes of the space of Matrix from its origin: x red, y green, z blue
void draw_axes(ImDrawList *Drawlist, screen_projection const &Projection, glm::dmat4 const &Matrix, double const Length)
{
	auto const origin{point_of(Matrix, glm::dvec3{0.0})};
	Projection.line(Drawlist, origin, point_of(Matrix, glm::dvec3{Length, 0.0, 0.0}), IM_COL32(230, 60, 60, 255), 2.f);
	Projection.line(Drawlist, origin, point_of(Matrix, glm::dvec3{0.0, Length, 0.0}), IM_COL32(60, 210, 60, 255), 2.f);
	Projection.line(Drawlist, origin, point_of(Matrix, glm::dvec3{0.0, 0.0, Length}), IM_COL32(70, 120, 255, 255), 2.f);
}

ImU32 light_colour(payload::light const &Light, int const Alpha)
{
	auto const channel = [](float const Value) { return static_cast<int>(std::clamp(Value, 0.f, 1.f) * 255.f); };
	return IM_COL32(channel(Light.color[0]), channel(Light.color[1]), channel(Light.color[2]), Alpha);
}

// the radius of the mark of a light source, pixels
constexpr float mark_radius{7.f};

} // namespace

namespace
{

using part_hold = TDynamicObject::part_hold;
using pantograph_hold = TDynamicObject::pantograph_hold;

// the buttons of a lamp, a coupler or a hose, and of a pantograph, in the order of these holds
constexpr std::array part_holds{part_hold::on, part_hold::off, part_hold::xon, part_hold::none};
constexpr std::array pantograph_holds{pantograph_hold::up, pantograph_hold::down, pantograph_hold::none};

// the most changes taken back
constexpr std::size_t undo_depth{50};

// how far from the box of the geometry of a part a click still picks it, metres
constexpr double pick_margin{0.03};

// the radius of the sphere the camera frames around a vehicle, in its lengths
constexpr double vehicle_focus{0.6};

struct colour_preset
{
	char const *name;
	std::array<float, 3> colour;
};

// the colours a light is often given
constexpr std::array<colour_preset, 7> colour_presets{{{"Warm white", {1.f, 0.85f, 0.6f}},
                                                       {"White", {1.f, 1.f, 1.f}},
                                                       {"Cold white", {0.8f, 0.9f, 1.f}},
                                                       {"Red", {1.f, 0.08f, 0.04f}},
                                                       {"Yellow", {1.f, 0.75f, 0.1f}},
                                                       {"Green", {0.1f, 1.f, 0.3f}},
                                                       {"Blue", {0.2f, 0.45f, 1.f}}}};

// a row of buttons of which one is chosen, as a switch of a few positions; the position clicked, none when none was
std::optional<std::size_t> choice_buttons(char const *Id, std::size_t const Chosen, std::span<char const *const> const Labels);

// where the label of a field begins, right of the field as ImGui puts it; taken before the row of buttons the label is for
float labelColumn()
{
	return ImGui::GetCursorPosX() + ImGui::CalcItemWidth() + ImGui::GetStyle().ItemInnerSpacing.x;
}

// the label of a row of buttons, in the column of the labels of the fields
void rowLabel(float const Column, char const *Label)
{
	ImGui::SameLine();
	if (ImGui::GetCursorPosX() < Column)
	{
		ImGui::SetCursorPosX(Column);
	}
	ImGui::TextUnformatted(Label);
}

// a hint, dimmed and wrapped to the width of the panel
void hint(char const *Text)
{
	ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
	ImGui::TextWrapped("%s", Text);
	ImGui::PopStyleColor();
}

// the colours of a mesh: the one of the light, in the shade and of the shine
bool edit_colours(t3d_edit::Look &Look)
{
	auto changes{ImGui::ColorEdit3(STR_C("Colour"), glm::value_ptr(Look.diffuse))};
	if (ImGui::IsItemHovered())
	{
		ImGui::SetTooltip("%s", STR_C("The colour the texture is multiplied by; with no texture the colour of the part (Diffuse)"));
	}
	changes |= ImGui::ColorEdit3(STR_C("Shade colour"), glm::value_ptr(Look.ambient));
	changes |= ImGui::ColorEdit3(STR_C("Shine"), glm::value_ptr(Look.specular));
	return changes;
}

// whether and when the part glows, as selfillum: has it
bool edit_glow(t3d_edit::Look &Look)
{
	std::size_t chosen{2};
	if (Look.selfIllum == "false")
	{
		chosen = 0;
	}
	else if (Look.selfIllum == "true")
	{
		chosen = 1;
	}
	std::array const kinds{STR_C("Never"), STR_C("Always"), STR_C("In the dark")};
	std::array<char const *, 3> constexpr written{"false", "true", "0.5"};
	auto const column{labelColumn()};
	auto const clicked{choice_buttons("##glow", chosen, kinds)};
	rowLabel(column, STR_C("Glow"));
	if (clicked && (*clicked != chosen))
	{
		Look.selfIllum = written[*clicked];
		return true;
	}
	if (chosen != 2)
	{
		return false;
	}
	auto level{std::clamp(t3d_edit::LightLevel(Look.selfIllum), 0.f, 1.f)};
	auto const changes{ImGui::DragFloat(STR_C("Below the light of"), &level, 0.001f, 0.f, 1.f, "%.4f", ImGuiSliderFlags_NoRoundToFormat | ImGuiSliderFlags_AlwaysClamp)};
	if (ImGui::IsItemHovered())
	{
		ImGui::SetTooltip("%s", STR_C("The light of the day below which the part glows: 0 the darkest night, 1 the full day"));
	}
	if (changes)
	{
		Look.selfIllum = t3d_edit::Number(std::round(level * 10000.f) / 10000.0);
	}
	return changes;
}

// the opacity as TSubModel::Load takes it from what the file has: 0..1, or in percent
float opacity_of(float const Written)
{
	if (Written > 1.f)
	{
		return std::min(1.f, Written * 0.01f);
	}
	if (Written < -1.f)
	{
		return std::max(-1.f, Written * 0.01f);
	}
	return Written;
}

bool edit_opacity(t3d_edit::Look &Look)
{
	std::array const kinds{STR_C("Opaque"), STR_C("Glass")};
	std::size_t const chosen{opacity_of(Look.opacity) < 0.999f ? 1u : 0u};
	auto const column{labelColumn()};
	auto const clicked{choice_buttons("##opacity", chosen, kinds)};
	if (ImGui::IsItemHovered())
	{
		ImGui::SetTooltip("%s", STR_C("A glass is drawn after the opaque parts, through the transparent places of its texture"));
	}
	rowLabel(column, STR_C("Opacity"));
	if ((false == clicked.has_value()) || (*clicked == chosen))
	{
		return false;
	}
	Look.opacity = *clicked == 1 ? 0.f : 100.f;
	return true;
}

struct anim_kind
{
	char const *written;
	char const *name;
};
constexpr std::array<anim_kind, 14> anim_kinds{{
    {"false", "No motion"},
    {"seconds", "Hand of the seconds"},
    {"seconds_jump", "Hand of the seconds, jumping"},
    {"minutes", "Hand of the minutes"},
    {"minutes_jump", "Hand of the minutes, jumping"},
    {"hours", "Hand of the hours"},
    {"hours_jump", "Hand of the hours, jumping"},
    {"hours24", "Hand of the hours, once a day"},
    {"hours24_jump", "Hand of the hours, once a day, jumping"},
    {"billboard", "Turns to the camera"},
    {"wind", "Sways in the wind"},
    {"sky", "Sky"},
    {"digital", "Counter of digits"},
    {"digiclk", "Clock of digits"},
}};

// how the part moves by itself, as anim: has it; Writable: the file has the line to change
bool edit_anim(t3d_edit::Look &Look, bool const Writable)
{
	auto const found{std::ranges::find_if(anim_kinds, [&Look](anim_kind const &Kind) { return Look.anim == Kind.written; })};
	auto const shown{found != anim_kinds.end() ? std::string{STR_C(found->name)} : Look.anim};
	auto changes{false};
	ImGui::BeginDisabled(false == Writable);
	if (ImGui::BeginCombo(STR_C("Motion"), shown.c_str()))
	{
		for (auto const &kind : anim_kinds)
		{
			if (ImGui::Selectable(STR_C(kind.name), Look.anim == kind.written) && (Look.anim != kind.written))
			{
				Look.anim = kind.written;
				changes = true;
			}
		}
		ImGui::EndCombo();
	}
	ImGui::EndDisabled();
	if ((false == Writable) && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
	{
		ImGui::SetTooltip("%s", STR_C("The file has no Anim: line for this part"));
	}
	return changes;
}

std::optional<std::size_t> choice_buttons(char const *Id, std::size_t const Chosen, std::span<char const *const> const Labels)
{
	std::optional<std::size_t> clicked;
	ImGui::PushID(Id);
	for (std::size_t idx = 0; idx < Labels.size(); ++idx)
	{
		if (idx > 0)
		{
			ImGui::SameLine(0.f, ImGui::GetStyle().ItemInnerSpacing.x);
		}
		auto const chosen{idx == Chosen};
		if (chosen)
		{
			ImGui::PushStyleColor(ImGuiCol_Button, ImGui::GetStyleColorVec4(ImGuiCol_HeaderActive));
		}
		if (ImGui::Button(Labels[idx]))
		{
			clicked = idx;
		}
		if (chosen)
		{
			ImGui::PopStyleColor();
		}
	}
	ImGui::PopID();
	return clicked;
}

template <typename Value_, std::size_t Size_> std::size_t position_of(std::array<Value_, Size_> const &Values, Value_ const Value)
{
	return static_cast<std::size_t>(std::ranges::find(Values, Value) - Values.begin());
}

// the name of a part in the first column of a table, the tooltip on it
void part_cell(char const *Text, char const *Tooltip)
{
	ImGui::TableNextRow();
	ImGui::TableNextColumn();
	ImGui::AlignTextToFramePadding();
	ImGui::TextUnformatted(Text);
	if ((Tooltip != nullptr) && ImGui::IsItemHovered())
	{
		ImGui::SetTooltip("%s", Tooltip);
	}
	ImGui::TableNextColumn();
}

// a row of a table: how the editor holds a part of the vehicle
void part_hold_row(TDynamicObject &Vehicle, std::size_t const Part)
{
	auto const *name{TDynamicObject::held_part_name(Part)};
	auto const variants{std::format("{0}_on / {0}_off / {0}_xon", name)};
	part_cell(part_text(name), variants.c_str());
	std::array const lamp{STR_C("Lit"), STR_C("Off"), STR_C("Dimmed"), STR_C("As the vehicle has it")};
	std::array const coupler{STR_C("Connected"), STR_C("Disconnected"), STR_C("Other position"), STR_C("As the vehicle has it")};
	if (auto const clicked{choice_buttons(name, position_of(part_holds, Vehicle.held_part(Part)), is_lamp(name) ? lamp : coupler)}; clicked.has_value())
	{
		Vehicle.hold_part(Part, part_holds[*clicked]);
	}
}

// a row of a table: how the editor holds a pantograph
void pantograph_hold_row(TDynamicObject &Vehicle, int const Pantograph)
{
	auto const number{Pantograph + 1};
	auto const label{std::vformat(STR("Pantograph {}"), std::make_format_args(number))};
	part_cell(label.c_str(), nullptr);
	std::array const labels{STR_C("Up"), STR_C("Down"), STR_C("As the vehicle has it")};
	if (auto const clicked{choice_buttons(label.c_str(), position_of(pantograph_holds, Vehicle.held_pantograph(Pantograph)), labels)}; clicked.has_value())
	{
		Vehicle.hold_pantograph(Pantograph, pantograph_holds[*clicked]);
	}
}

// the parts of the vehicle Pick takes, those the model has, in a table under the title, with buttons to hold them all at once
template <typename Pick_> void part_group(TDynamicObject &Vehicle, char const *Title, bool const Lamps, Pick_ const &Pick)
{
	std::vector<std::size_t> parts;
	for (std::size_t idx = 0; idx < TDynamicObject::held_part_total; ++idx)
	{
		if (Vehicle.held_part_present(idx) && Pick(std::string_view{TDynamicObject::held_part_name(idx)}))
		{
			parts.push_back(idx);
		}
	}
	if (parts.empty())
	{
		return;
	}
	ImGui::SeparatorText(Title);
	ImGui::PushID(Title);
	auto const all = [&Vehicle, &parts](part_hold const Hold) {
		for (auto const part : parts)
		{
			Vehicle.hold_part(part, Hold);
		}
	};
	if (ImGui::SmallButton(Lamps ? STR_C("All on") : STR_C("Connect all")))
	{
		all(part_hold::on);
	}
	ImGui::SameLine();
	if (ImGui::SmallButton(Lamps ? STR_C("All off") : STR_C("Disconnect all")))
	{
		all(part_hold::off);
	}
	ImGui::SameLine();
	if (ImGui::SmallButton(STR_C("As in the vehicle")))
	{
		all(part_hold::none);
	}
	if (ImGui::BeginTable("##parts", 2, ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_RowBg))
	{
		for (auto const part : parts)
		{
			part_hold_row(Vehicle, part);
		}
		ImGui::EndTable();
	}
	ImGui::PopID();
}

// the vehicle is still in the simulation
bool vehicle_exists(TDynamicObject const *Vehicle)
{
	return std::ranges::find(simulation::Vehicles.sequence(), Vehicle) != simulation::Vehicles.sequence().end();
}

// the scenery model is still in the scenery
bool instance_exists(TAnimModel const *Instance)
{
	return std::ranges::find(simulation::Instances.sequence(), Instance) != simulation::Instances.sequence().end();
}

// the scenery model the node is, null when it's something else or is no longer in the scenery. the node isn't looked into: it may
// have been deleted
TAnimModel const *instance_of(scene::basic_node const *Node)
{
	auto const &instances{simulation::Instances.sequence()};
	auto const found{std::ranges::find_if(instances, [Node](TAnimModel const *Instance) { return static_cast<scene::basic_node const *>(Instance) == Node; })};
	return found != instances.end() ? *found : nullptr;
}

// the light sources of the lamps of the scenery model shining however close the camera is, or only as far off as the game has them
void lightUpClose(TAnimModel *const Instance, bool const Close)
{
	if ((Instance != nullptr) && instance_exists(Instance))
	{
		Instance->LightsUpClose(Close);
	}
}

// the place of the node, its range and its flags as another record has them
bool same_place(eu07m::node_record const &Left, eu07m::node_record const &Right)
{
	return (Left.translation == Right.translation) && (Left.rotation == Right.rotation) && (Left.scale == Right.scale) && (Left.flags == Right.flags) &&
	       (Left.range_min_sq == Right.range_min_sq) && (Left.range_max_sq == Right.range_max_sq);
}

// the point lies in the box, or within the margin of it
bool inside(std::pair<glm::vec3, glm::vec3> const &Box, glm::dvec3 const &Point, double const Margin)
{
	auto const low{glm::dvec3{Box.first} - Margin};
	auto const high{glm::dvec3{Box.second} + Margin};
	return (Point.x >= low.x) && (Point.y >= low.y) && (Point.z >= low.z) && (Point.x <= high.x) && (Point.y <= high.y) && (Point.z <= high.z);
}

// the turn which brings -z, the axis of a spot, onto the direction
glm::quat aim(glm::vec3 const &Direction)
{
	glm::vec3 const axis{0.f, 0.f, -1.f};
	auto const cosine{glm::dot(axis, Direction)};
	if (cosine < -0.9999f)
	{
		// the other way round: half a turn about y
		return glm::quat{0.f, 0.f, 1.f, 0.f};
	}
	auto const cross{glm::cross(axis, Direction)};
	return glm::normalize(glm::quat{1.f + cosine, cross.x, cross.y, cross.z});
}

// a text with no case, to look for another in it
std::string lowered(std::string_view const Text)
{
	std::string result{Text};
	std::ranges::transform(result, result.begin(), [](unsigned char const Character) { return static_cast<char>(std::tolower(Character)); });
	return result;
}

// the half angle of a cone in degrees, from its cosine
float cone_degrees(float const Cosine)
{
	return glm::degrees(std::acos(std::clamp(Cosine, -1.f, 1.f)));
}

// the width of the beam of a spot and its bright middle, in degrees from its axis
bool edit_beam(payload::light &Light)
{
	auto changes{false};
	auto width{cone_degrees(Light.cos_falloff)};
	auto middle{std::min(cone_degrees(Light.cos_hotspot), width)};
	if (ImGui::DragFloat(STR_C("Beam width, °"), &width, 0.05f, 1.f, 89.f, "%.4f", ImGuiSliderFlags_NoRoundToFormat | ImGuiSliderFlags_AlwaysClamp))
	{
		Light.cos_falloff = std::cos(glm::radians(width));
		Light.cos_hotspot = std::cos(glm::radians(std::min(middle, width)));
		changes = true;
	}
	if (ImGui::IsItemHovered())
	{
		ImGui::SetTooltip("%s", STR_C("From the axis of the beam to its edge"));
	}
	if (ImGui::DragFloat(STR_C("Bright middle, °"), &middle, 0.05f, 0.f, width, "%.4f", ImGuiSliderFlags_NoRoundToFormat | ImGuiSliderFlags_AlwaysClamp))
	{
		Light.cos_hotspot = std::cos(glm::radians(middle));
		changes = true;
	}
	if (ImGui::IsItemHovered())
	{
		ImGui::SetTooltip("%s", STR_C("The middle of the beam lit fully; from there to the edge it fades"));
	}
	return changes;
}


// the colour of what is to be looked at: a model which can't be changed, changes not saved
constexpr ImVec4 warning_colour{1.f, 0.7f, 0.3f, 1.f};
// the button to save while there's something to save
constexpr ImVec4 save_colour{0.2f, 0.5f, 0.25f, 1.f};

// the whole text of a file; none when it can't be read
std::optional<std::string> whole_file(std::string const &Path)
{
	std::ifstream file{Path, std::ios::binary};
	if (false == file.is_open())
	{
		return std::nullopt;
	}
	std::string text{std::istreambuf_iterator<char>{file}, std::istreambuf_iterator<char>{}};
	if (file.bad())
	{
		return std::nullopt;
	}
	return text;
}

// a file is replaced whole or not at all: the text goes into a file beside it (write_beside), which then takes its place
// (put_in_place)
std::filesystem::path temporary_of(std::filesystem::path const &Path)
{
	auto temporary{Path};
	temporary += ".tmp";
	return temporary;
}

// the text written beside the file, which can be replaced: not one marked read-only (a lock of the SVN, a folder of Steam)
bool write_beside(std::filesystem::path const &Path, std::string_view const Text)
{
	std::error_code error;
	if (auto const status{std::filesystem::status(Path, error)};
	    (false == static_cast<bool>(error)) && ((status.permissions() & std::filesystem::perms::owner_write) == std::filesystem::perms::none))
	{
		return false;
	}
	auto const temporary{temporary_of(Path)};
	std::ofstream file{temporary, std::ios::binary | std::ios::trunc};
	file.write(Text.data(), static_cast<std::streamsize>(Text.size()));
	// closed before the check: the buffer is written out there, and a fault of it (a full disk) is seen
	file.close();
	if (file.fail())
	{
		// the one cut short goes
		std::filesystem::remove(temporary, error);
		return false;
	}
	return true;
}

// the text written beside the file takes its place; failing, the file stays as it was
bool put_in_place(std::filesystem::path const &Path)
{
	auto const temporary{temporary_of(Path)};
	std::error_code error;
	std::filesystem::rename(temporary, Path, error);
	if (error)
	{
		std::filesystem::remove(temporary, error);
		return false;
	}
	return true;
}

// the settings of the light in the words of the .t3d, over those the file has (none: of a light made anew)
t3d_edit::Light t3d_light(payload::light const &Light, t3d_edit::Light const *Base)
{
	auto result{Base != nullptr ? *Base : t3d_edit::Light{}};
	result.colour = {Light.color[0], Light.color[1], Light.color[2]};
	result.cosFalloff = Light.cos_falloff;
	result.cosHotspot = Light.cos_hotspot;
	result.power = Light.hotspot_power;
	result.radius = Light.radius;
	result.castShadows = (Light.flags & payload::light_flags::no_shadows) == 0;
	result.softFalloff = (Light.flags & payload::light_flags::soft_falloff) != 0;
	result.shadeSelf = (Light.flags & payload::light_flags::shade_self) != 0;
	result.lightOnly = (Light.flags & payload::light_flags::light_only) != 0;
	if (Base == nullptr)
	{
		result.nearStart = Light.near_start;
		result.nearEnd = Light.near_end;
		result.farDecay = Light.far_decay;
		result.farRadius = Light.far_radius;
	}
	return result;
}

bool same_light(std::optional<payload::light> const &Left, std::optional<payload::light> const &Right)
{
	if (Left.has_value() != Right.has_value())
	{
		return false;
	}
	return (false == Left.has_value()) || (std::memcmp(&*Left, &*Right, sizeof(payload::light)) == 0);
}

bool different(glm::mat4 const &Left, glm::mat4 const &Right)
{
	for (int column = 0; column < 4; ++column)
	{
		for (int row = 0; row < 4; ++row)
		{
			if (std::abs(Left[column][row] - Right[column][row]) > 1e-6f)
			{
				return true;
			}
		}
	}
	return false;
}

// the 16 numbers of the transform of the submodel moved by Change, a change in the space of its parent as the game has it. the
// game has that space turned (Turned) where the file has the axes of the model; false when a number comes out as none
// the 16 numbers of the transform of the submodel made those of Matrix; false when a number comes out as none
bool matrix_edits(t3d_edit::Submodel const &Record, glm::mat4 const &Matrix, std::vector<t3d_edit::Edit> &Edits);

bool transform_edits(t3d_edit::Submodel const &Record, bool const Turned, glm::mat4 const &Change, std::vector<t3d_edit::Edit> &Edits)
{
	auto const turn{Turned ? t3d_edit::AxesTurn() : glm::mat4{1.f}};
	return matrix_edits(Record, turn * Change * turn * Record.matrix, Edits);
}

bool matrix_edits(t3d_edit::Submodel const &Record, glm::mat4 const &Matrix, std::vector<t3d_edit::Edit> &Edits)
{
	auto const &matrix{Matrix};
	// the numbers in the order of the file, column by column as glm holds them
	auto const element{[](glm::mat4 const &Matrix, std::size_t const Index) { return Matrix[static_cast<glm::length_t>(Index / 4)][static_cast<glm::length_t>(Index % 4)]; }};
	if (false == std::ranges::all_of(std::views::iota(std::size_t{0}, std::size_t{16}), [&](std::size_t const Index) { return std::isfinite(element(matrix, Index)); }))
	{
		return false;
	}
	// a number which comes out as it was stays as the file writes it ("1.0" isn't made "1")
	for (std::size_t idx = 0; idx < Record.transform.size(); ++idx)
	{
		auto const value{element(matrix, idx)};
		auto const old{element(Record.matrix, idx)};
		// what the floats the change went through leave (1 coming back as 1.000002) isn't a change: a hundredth of a millimetre is less
		// than anyone moves a part
		if (std::abs(value - old) > 1e-5f * std::max(1.f, std::abs(old)))
		{
			Edits.emplace_back(Record.transform[idx], t3d_edit::Number(value));
		}
	}
	return true;
}

struct light_preset
{
	char const *name;
	char const *tooltip;
	bool spot;
	std::array<float, 3> colour;
	float power;
	float radius;
	float width; // of the beam of a spot, degrees from its axis
	float middle;
	bool shadows;
};

// lights as they are often made, to start from
constexpr std::array<light_preset, 4> light_presets_list{{
    {"Street lamp", "A warm lamp shining down on the street around it", true, {1.f, 0.85f, 0.6f}, 1.5f, 0.1f, 60.f, 40.f, true},
    {"Headlamp", "A white beam shining far ahead", true, {1.f, 1.f, 0.95f}, 3.f, 0.08f, 20.f, 10.f, true},
    {"Signal lamp", "A small red lamp, seen from far, lighting little around it", false, {1.f, 0.08f, 0.04f}, 0.3f, 0.05f, 0.f, 0.f, false},
    {"Lamp inside", "A dim warm bulb for a room or a cab", false, {1.f, 0.85f, 0.6f}, 0.5f, 0.05f, 0.f, 0.f, false},
}};

// a row of buttons of the ready-made lights; true when one set the light
bool light_presets(payload::light &Light)
{
	ImGui::TextDisabled("%s", STR_C("Ready-made:"));
	auto changed{false};
	for (auto const &preset : light_presets_list)
	{
		ImGui::SameLine();
		if (ImGui::SmallButton(STR_C(preset.name)))
		{
			set_light_kind(Light, preset.spot ? payload::light_kind::spot : payload::light_kind::point);
			Light.color = {preset.colour[0], preset.colour[1], preset.colour[2], 1.f};
			Light.hotspot_power = preset.power;
			Light.radius = preset.radius;
			if (preset.spot)
			{
				Light.cos_falloff = std::cos(glm::radians(preset.width));
				Light.cos_hotspot = std::cos(glm::radians(preset.middle));
			}
			Light.flags = static_cast<std::uint8_t>(preset.shadows ? (Light.flags & ~payload::light_flags::no_shadows) : (Light.flags | payload::light_flags::no_shadows));
			changed = true;
		}
		if (ImGui::IsItemHovered())
		{
			ImGui::SetTooltip("%s", STR_C(preset.tooltip));
		}
	}
	return changed;
}

// the states of a lamp of a scenery model (TAnimModel::lsLights) to pick from, as the scenery and the events write them
struct lamp_state
{
	float value;
	char const *name;
};

constexpr std::array<lamp_state, 6> lamp_states{{
    {0.f, "Off"},
    {1.f, "Lit"},
    {1.5f, "Blinking"},
    {-1.5f, "Blinking, the other way"},
    {3.f, "Lit when it's dark"},
    {4.f, "Lit when it's dark, off late at night"},
}};

std::string lamp_state_name(float const Value)
{
	if (auto const found{std::ranges::find(lamp_states, Value, &lamp_state::value)}; found != lamp_states.end())
	{
		return STR_C(found->name);
	}
	auto const text{t3d_edit::Number(Value)};
	return std::vformat(STR("Other ({})"), std::make_format_args(text));
}

// the vertices of the mesh of the node moved by Offset
void shift_mesh(eu07m::model &Model, std::uint32_t const Node, glm::vec3 const &Offset)
{
	auto const mesh{Model.nodes[Node].mesh};
	if ((mesh < 0) || (static_cast<std::size_t>(mesh) >= Model.meshes.size()))
	{
		return;
	}
	auto const &record{Model.meshes[mesh]};
	auto const last{std::min<std::size_t>(std::size_t{record.primitive_first} + record.primitive_count, Model.primitives.size())};
	for (auto idx = std::size_t{record.primitive_first}; idx < last; ++idx)
	{
		auto const &primitive{Model.primitives[idx]};
		auto const end{std::min<std::size_t>(std::size_t{primitive.base_vertex} + primitive.vertex_count, Model.positions.size())};
		for (auto vertex = std::size_t{primitive.base_vertex}; vertex < end; ++vertex)
		{
			for (int axis = 0; axis < 3; ++axis)
			{
				Model.positions[vertex][static_cast<std::size_t>(axis)] += Offset[axis];
			}
		}
	}
}

// a mesh of its own for the node, drawing what Mesh draws: its primitives copied, their vertices and indices shared
std::int32_t duplicate_mesh(eu07m::model &Model, std::int32_t const Mesh, std::uint32_t const Node)
{
	auto record{Model.meshes[static_cast<std::size_t>(Mesh)]};
	auto const first{static_cast<std::uint32_t>(Model.primitives.size())};
	for (std::uint32_t idx = 0; idx < record.primitive_count; ++idx)
	{
		auto primitive{Model.primitives[std::size_t{record.primitive_first} + idx]};
		primitive.node = Node;
		Model.primitives.push_back(primitive);
	}
	record.primitive_first = first;
	Model.meshes.push_back(record);
	return static_cast<std::int32_t>(Model.meshes.size() - 1);
}

// the last child of the submodel, none when it has none
TSubModel *last_child(TSubModel const &Parent)
{
	auto *child{Parent.Child};
	while ((child != nullptr) && (child->Next != nullptr))
	{
		child = child->Next;
	}
	return child;
}

// the edits within a place taken out, and all but the last of those at the same place, left out: a part taken out or written again
// elsewhere takes the changes of its text along, and the parent: of a part hung on another one is the one written last
void tidy(std::vector<t3d_edit::Edit> &Edits)
{
	std::vector<t3d_edit::Edit> kept;
	for (std::size_t idx = 0; idx < Edits.size(); ++idx)
	{
		auto const &edit{Edits[idx]};
		auto const within = [&edit](t3d_edit::Edit const &Other) {
			return (&Other != &edit) && Other.text.empty() && (Other.where.begin < Other.where.end) && (Other.where.begin <= edit.where.begin) && (edit.where.end <= Other.where.end) &&
			       (edit.where.begin < Other.where.end) && ((Other.where.begin != edit.where.begin) || (Other.where.end != edit.where.end));
		};
		if (auto const later{std::any_of(Edits.begin() + static_cast<std::ptrdiff_t>(idx) + 1, Edits.end(),
		                                 [&edit](t3d_edit::Edit const &Other) { return (Other.where.begin == edit.where.begin) && (Other.where.end == edit.where.end); })};
		    later || std::ranges::any_of(Edits, within))
		{
			continue;
		}
		kept.push_back(edit);
	}
	Edits = std::move(kept);
}

glm::vec3 shift_of(std::unordered_map<TSubModel const *, glm::vec3> const &Shifts, TSubModel const *Part)
{
	auto const found{Shifts.find(Part)};
	return found != Shifts.end() ? found->second : glm::vec3{0.f};
}

void scanModelFiles(std::vector<std::string> &files)
{
	std::error_code error;
	for (std::filesystem::recursive_directory_iterator entry{"models", std::filesystem::directory_options::skip_permission_denied, error}, end; entry != end; entry.increment(error))
	{
		std::error_code status;
		if (auto const extension{ToLower(entry->path().extension().string())}; (false == entry->is_regular_file(status)) || ((extension != ".e3d") && (extension != ".t3d")))
		{
			continue;
		}
		files.push_back(std::filesystem::relative(entry->path(), "models", status).generic_string());
	}
	std::ranges::sort(files);
}

void findModelFiles(std::vector<std::string> const &files, std::string const &search, std::vector<std::size_t> &found)
{
	auto const wanted_text{lowered(search)};
	found.clear();
	for (std::size_t idx = 0; idx < files.size(); ++idx)
	{
		if (lowered(files[idx]).find(wanted_text) != std::string::npos)
		{
			found.push_back(idx);
		}
	}
}

template <typename Model, typename Keys, typename Counts>
void collectNodeKeys(Model const &model, Keys &keys, Counts &counts)
{
	for (auto const &node : model.nodes)
	{
		// a submodel at the top is under none, and so is one under the node the game adds above those of a vehicle, without a name
		auto const parent{node.parent >= 0 ? lowered(model.string(model.nodes[static_cast<std::size_t>(node.parent)].name)) : std::string{}};
		keys.emplace_back(parent.empty() ? std::string{"none"} : parent, lowered(model.string(node.name)));
		++counts[keys.back()];
	}
}

template <typename Files, typename Records>
void collectRecords(Files const &files, std::set<std::string, std::less<>> const &names, Records &records)
{
	for (std::size_t file = 0; file < files.size(); ++file)
	{
		auto const &submodels{files[file].text.submodels};
		for (std::size_t idx = 0; idx < submodels.size(); ++idx)
		{
			auto parent{lowered(submodels[idx].parent)};
			if (false == names.contains(parent))
			{
				parent = "none";
			}
			records[{std::move(parent), lowered(submodels[idx].name)}].emplace_back(file, idx);
		}
	}
}

// the one complete record of the files a part of the model is written as, none where the files have it twice or not whole
template <typename Files, typename Records, typename Key>
std::optional<std::pair<std::size_t, std::size_t>> uniqueRecord(Files const &files, Records const &records, Key const &key, std::size_t const count)
{
	auto const found{records.find(key)};
	if ((found == records.end()) || (found->second.size() != 1) || (count != 1))
	{
		return std::nullopt;
	}
	auto const [file, record]{found->second.front()};
	if (false == files[file].text.submodels[record].complete)
	{
		return std::nullopt;
	}
	return std::make_pair(file, record);
}

// the transform the files give a part of the model. when more of them write one of its name, as the top part of a model made of
// includes often is, it is the one they have alike, or that of those with the children the part has
template <typename Files, typename Records, typename Key>
std::optional<glm::mat4> writtenMatrix(Files const &files, Records const &records, Key const &key, std::vector<t3d_edit::Loaded> const &loaded, std::vector<std::string> const &children)
{
	auto const found{records.find(key)};
	if (found == records.end())
	{
		return std::nullopt;
	}
	std::vector<t3d_edit::Submodel const *> all;
	for (auto const &[file, record] : found->second)
	{
		all.push_back(&files[file].text.submodels[record]);
	}
	if (auto const common{t3d_edit::CommonMatrix(all)}; common.has_value() || (all.size() < 2))
	{
		return common;
	}
	std::vector<t3d_edit::Submodel const *> alike;
	for (auto const &one : loaded)
	{
		if (auto const *submodel{&files[one.file].text.submodels[one.record]}; (std::ranges::find(all, submodel) != all.end()) && (one.children == children))
		{
			alike.push_back(submodel);
		}
	}
	return t3d_edit::CommonMatrix(alike);
}

// the names of the parts right under a part, in lowercase and sorted
template <typename Model>
std::vector<std::string> childNames(Model const &model, std::uint32_t const index)
{
	std::vector<std::string> names;
	for (auto idx{index + 1}; idx < model.nodes[index].subtree_end; idx = model.nodes[idx].subtree_end)
	{
		names.push_back(lowered(model.string(model.nodes[idx].name)));
	}
	std::ranges::sort(names);
	return names;
}

template <typename Files>
void collectNames(Files const &files, std::set<std::string, std::less<>> &names)
{
	for (auto const &read : files)
	{
		for (auto const &submodel : read.text.submodels)
		{
			names.insert(lowered(submodel.name));
		}
	}
}

} // namespace

void eu07m_model_panel::update(scene::basic_node *Selected, bool const Active)
{
	m_gizmoshown = false;
	m_active = Active;
	if ((m_pickedvehicle != nullptr) && (false == vehicle_exists(m_pickedvehicle)))
	{
		m_pickedvehicle = nullptr;
	}
	if ((pickedInstance != nullptr) && (false == instance_exists(pickedInstance)))
	{
		pickedInstance = nullptr;
	}
	if ((m_target.vehicle != nullptr) && (false == vehicle_exists(m_target.vehicle)))
	{
		open(target{});
	}
	// the time stands still in the editor: the held pantographs are moved here
	if (m_target.vehicle != nullptr)
	{
		m_target.vehicle->step_held_pantographs(ImGui::GetIO().DeltaTime);
	}
	if (false == Active)
	{
		m_placing.reset();
		m_tookpress = false;
		lightUpClose(m_target.instance, false);
		return;
	}
	if ((m_target.instance != nullptr) && (false == instance_exists(m_target.instance)))
	{
		open(target{});
	}
	if (Selected != m_lastselected)
	{
		// a scenery model clicked is edited in place of the vehicle picked
		m_lastselected = Selected;
		if (dynamic_cast<TAnimModel *>(Selected) != nullptr)
		{
			m_pickedvehicle = nullptr;
			pickedInstance = nullptr;
		}
	}
	if (auto const next{wanted(Selected)}; next == m_target)
	{
		m_kept.reset();
	}
	else if (false == m_dirty)
	{
		open(next);
	}
	else if ((false == m_kept.has_value()) || (*m_kept != next))
	{
		m_pending = next;
	}
	// the lamps of the scenery model shown are looked at from up close, where the game wouldn't light the light sources of signals
	lightUpClose(m_target.instance, true);
	render_unsaved_popup();
	if (m_placing.has_value() && ImGui::IsKeyPressed(ImGuiKey_Escape, false))
	{
		m_placing.reset();
	}
	if ((m_source == nullptr) || m_path.empty())
	{
		return;
	}
	// the model as it is between the presses and the drags: a change made by the next one takes it back to this
	if ((false == ImGui::IsAnyItemActive()) && (false == ImGuizmo::IsUsing()))
	{
		m_before = take(false);
		m_changing = false;
	}
	render_view();
}

eu07m_model_panel::target eu07m_model_panel::wanted(scene::basic_node *Selected) const
{
	target result;
	if (m_pickedvehicle != nullptr)
	{
		result.vehicle = m_pickedvehicle;
	}
	else if (auto *instance{dynamic_cast<TAnimModel *>(Selected)}; instance != nullptr)
	{
		result.instance = instance;
		return result;
	}
	else if (pickedInstance != nullptr)
	{
		result.instance = pickedInstance;
		return result;
	}
	else if (simulation::Train != nullptr)
	{
		result.vehicle = simulation::Train->Dynamic();
	}
	// the cab isn't loaded while the driver is outside
	if ((result.vehicle != nullptr) && (m_part == 1) && (result.vehicle->mdKabina != nullptr))
	{
		result.part = 1;
		if ((simulation::Train != nullptr) && (simulation::Train->Dynamic() == result.vehicle))
		{
			result.cab = simulation::Train->CabIndex();
		}
	}
	return result;
}

void eu07m_model_panel::release_holds()
{
	restoreLamps();
	undoLampTests();
	lightUpClose(m_target.instance, false);
	restPoses();
	if ((m_target.vehicle != nullptr) && vehicle_exists(m_target.vehicle))
	{
		m_target.vehicle->release_holds();
	}
}

void eu07m_model_panel::set_turning(bool const Turning)
{
	// the parts are shown moving only while they're dragged so: the gizmo moves them from where the file has them
	if (Animating())
	{
		restPoses();
	}
	m_gizmo = Turning ? gizmo::turn : gizmo::move;
}

void eu07m_model_panel::SetAnimating()
{
	m_gizmo = gizmo::animate;
	m_whole = false;
	m_placing.reset();
}

void eu07m_model_panel::SetPivoting()
{
	if (Animating())
	{
		restPoses();
	}
	m_gizmo = gizmo::pivot;
	m_whole = false;
	m_placing.reset();
}

void eu07m_model_panel::set_whole(bool const Whole)
{
	if (Whole && Animating())
	{
		set_turning(false);
	}
	m_whole = Whole;
}

void eu07m_model_panel::open(target const &Target)
{
	// the parts shown moving go back to rest on what was shown, and so do the lamps
	restPoses();
	restoreLamps();
	// the vehicle shown before has its parts and pantographs back: a hold is only for the vehicle in the panel
	if (Target.vehicle != m_target.vehicle)
	{
		release_holds();
	}
	lightUpClose(m_target.instance, false);
	m_target = Target;
	m_pending.reset();
	m_kept.reset();
	m_undo.clear();
	m_redo.clear();
	savedStep = 0;
	m_placing.reset();
	m_source = nullptr;
	m_path.clear();
	m_problem.clear();
	m_model = eu07m::model{};
	t3dFiles.clear();
	t3dLinks.clear();
	m_submodels.clear();
	m_boxes.clear();
	m_selected = -1;
	m_dirty = false;
	m_message.clear();
	pivotShift.clear();
	savedPivots.clear();
	looks.clear();
	names.clear();
	copies.clear();
	dropped.reset();
	typedFor = -1;
	auto *source{Target.instance != nullptr ? Target.instance->pModel : vehicle_model(Target.vehicle, Target.part)};
	if (source != nullptr)
	{
		load(*source);
	}
}

bool eu07m_model_panel::load(TModel3d &Model)
{
	m_source = &Model;
	// for now only the text of a model is changed here: a model given only as .e3d or .ng3d isn't
	auto const path{FileCased(Model.NameGet() + ".t3d")};
	if (path.empty())
	{
		m_problem = STR("This model has no .t3d file, only a ready-made one (.e3d or .ng3d). For now only models with a .t3d file can be changed here.");
		return false;
	}
	std::string error;
	T3dFile own{path, t3d_edit::FileKey(Model.NameGet() + ".t3d"), {}};
	if (auto text{whole_file(path)}; (false == text.has_value()) || (false == t3d_edit::Parse(std::move(*text), own.text, error)))
	{
		auto const reason{error.empty() ? std::string{STR_C("the file can't be opened")} : error};
		m_problem = std::vformat(STR("The .t3d file of the model can't be read: {}"), std::make_format_args(reason));
		return false;
	}
	t3dFiles.push_back(std::move(own));
	readIncludes(0, 0);
	// the model held while it's edited: made of the model as the game has it, its nodes in the order of the submodels
	std::vector<std::string> faults;
	m_model = eu07m::convert(Model, faults);
	collect_submodels(Model.GetSMRoot(), m_submodels);
	if (m_submodels.size() != m_model.nodes.size())
	{
		m_submodels.clear();
		m_problem = STR("The parts of the model the game has can't be matched with the model. Open the scenery again and try once more.");
		return false;
	}
	m_path = path;
	for (std::uint32_t idx = 0; idx < m_model.nodes.size(); ++idx)
	{
		m_boxes.push_back(node_box(m_model, idx));
	}
	linkText(false);
	m_before = take(false);
	return true;
}

void eu07m_model_panel::readIncludes(std::size_t const File, int const Depth)
{
	// the game follows the includes as deep as they go; a file which includes itself is read once here
	if (constexpr int deepest{16}; Depth >= deepest)
	{
		return;
	}
	auto const included{t3dFiles[File].text.included};
	for (auto const &include : included)
	{
		auto name{t3d_edit::FileKey(include.file)};
		if (std::ranges::any_of(t3dFiles, [&name](T3dFile const &Read) { return Read.name == name; }))
		{
			continue;
		}
		// named from the folder of the game, as the game opens it
		auto path{FileCased(include.file)};
		std::string error;
		T3dFile read{std::move(path), std::move(name), {}};
		if (read.path.empty())
		{
			continue;
		}
		if (auto text{whole_file(read.path)}; (false == text.has_value()) || (false == t3d_edit::Parse(std::move(*text), read.text, error)))
		{
			continue;
		}
		t3dFiles.push_back(std::move(read));
		readIncludes(t3dFiles.size() - 1, Depth + 1);
	}
}

void eu07m_model_panel::linkText(bool const Keep)
{
	// the submodels of the files by their parent and their name; a pair written twice can't be told apart. a submodel whose parent none
	// of the files has hangs at the top, as the game puts it (TModel3d::AddTo())
	std::set<std::string, std::less<>> submodelNames;
	collectNames(t3dFiles, submodelNames);
	std::map<std::pair<std::string, std::string>, std::vector<std::pair<std::size_t, std::size_t>>> records;
	collectRecords(t3dFiles, submodelNames, records);
	std::vector<std::pair<std::string, std::string>> keys;
	std::map<std::pair<std::string, std::string>, std::size_t> counts;
	collectNodeKeys(m_model, keys, counts);
	std::vector<t3d_edit::File> files;
	for (auto const &read : t3dFiles)
	{
		files.push_back({.name = read.name, .text = &read.text});
	}
	auto const loaded{t3d_edit::LoadOrder(files)};
	auto previous{std::move(t3dLinks)};
	t3dLinks.clear();
	// the places of the parts in the model as the game has them and as the files write them, the parents first; the node without a
	// name the game puts above the parts of a vehicle is at the top of the file
	auto const world{eu07m::model_transforms(m_model)};
	std::vector<std::optional<glm::mat4>> written(m_model.nodes.size());
	for (std::uint32_t idx = 0; idx < m_model.nodes.size(); ++idx)
	{
		auto const *submodel{m_submodels[idx]};
		T3dLink link;
		if (auto const unique{uniqueRecord(t3dFiles, records, keys[idx], counts[keys[idx]])}; unique.has_value())
		{
			link.file = unique->first;
			link.record = unique->second;
		}
		link.matrix = writtenMatrix(t3dFiles, records, keys[idx], loaded, childNames(m_model, idx));
		if (auto const kept{previous.find(submodel)}; Keep && (kept != previous.end()))
		{
			// the game hasn't loaded the model again: its axes stand as they did
			link.turned = kept->second.turned;
			link.axesKnown = kept->second.axesKnown;
			link.turnsChildren = kept->second.turnsChildren;
		}
		else
		{
			linkAxes(idx, link);
		}
		link.local = eu07m::local_transform(m_model, idx);
		auto const parent{m_model.nodes[idx].parent};
		link.parent = parent >= 0 ? m_submodels[static_cast<std::size_t>(parent)] : nullptr;
		if (auto const above{parent >= 0 ? written[static_cast<std::size_t>(parent)] : std::optional{glm::mat4{1.f}}}; link.matrix.has_value() && above.has_value())
		{
			written[idx] = *above * *link.matrix;
		}
		else if ((parent < 0) && m_model.string(m_model.nodes[idx].name).empty())
		{
			written[idx] = glm::mat4{1.f};
		}
		if (auto const kept{previous.find(submodel)}; Keep && (kept != previous.end()) && kept->second.space.has_value())
		{
			link.space = kept->second.space;
		}
		else if (written[idx].has_value())
		{
			link.space = glm::inverse(world[idx]) * t3d_edit::AxesTurn() * *written[idx];
		}
		link.rangeMinSq = m_model.nodes[idx].range_min_sq;
		link.rangeMaxSq = m_model.nodes[idx].range_max_sq;
		link.light = lightPayload(idx);
		t3dLinks[submodel] = link;
	}
}

void eu07m_model_panel::linkAxes(std::uint32_t const Node, T3dLink &Link) const
{
	// the game turns the axes of the submodels at the top, and goes on down through those with no transform and no animation
	// (TSubModel::InitialRotate)
	if (auto const parent{m_model.nodes[Node].parent}; parent < 0)
	{
		Link.turned = true;
	}
	else
	{
		auto const *above{m_submodels[static_cast<std::size_t>(parent)]};
		auto const &up{t3dLinks.at(above)};
		auto const animated{(above->Flags() & 0x4000) != 0};
		Link.turned = up.turnsChildren;
		// whether the one above passes the turn on is known from the file when it's written in it
		Link.axesKnown = up.axesKnown && ((false == up.turned) || animated || up.matrix.has_value());
	}
	auto const animated{(m_submodels[Node]->Flags() & 0x4000) != 0};
	Link.turnsChildren = Link.turned && (false == animated) && Link.matrix.has_value() && (*Link.matrix == glm::mat4{1.f});
}

void eu07m_model_panel::render_unsaved_popup()
{
	auto const title{std::string{STR_C("Changes not saved")} + "###eu07munsaved"};
	if (m_pending && (false == ImGui::IsPopupOpen(title.c_str())))
	{
		ImGui::OpenPopup(title.c_str());
	}
	if (false == ImGui::BeginPopupModal(title.c_str(), nullptr, ImGuiWindowFlags_AlwaysAutoResize))
	{
		return;
	}
	auto const name{std::filesystem::path{m_path}.filename().string()};
	ImGui::TextUnformatted(std::vformat(STR("The model {} has changes which aren't saved."), std::make_format_args(name)).c_str());
	if (ImGui::Button(STR_C("Save")))
	{
		save();
		if (m_pending && (false == m_dirty))
		{
			open(*m_pending);
		}
		else
		{
			// not saved: the message says why, the model stays
			m_kept = m_pending;
			m_pending.reset();
		}
		ImGui::CloseCurrentPopup();
	}
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Discard")))
	{
		// the model the game has is taken back to the file too
		backToSaved();
		if (m_pending)
		{
			open(*m_pending);
		}
		ImGui::CloseCurrentPopup();
	}
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Keep editing")))
	{
		m_kept = m_pending;
		m_pending.reset();
		ImGui::CloseCurrentPopup();
	}
	ImGui::EndPopup();
}

void eu07m_model_panel::render_bank()
{
	render_insert();
	// drawn ahead of update(): the model may have been deleted since the last frame (Ctrl+Z of putting it in)
	if (auto const *instance{m_pickedvehicle != nullptr ? instance_of(m_lastselected) : nullptr}; instance != nullptr)
	{
		auto const &name{instance->name()};
		auto const label{std::vformat(STR("Back to {}"), std::make_format_args(name))};
		if (ImGui::Button(label.c_str()))
		{
			m_pickedvehicle = nullptr;
		}
	}
	ImGui::SeparatorText(STR_C("Vehicles"));
	if ((place_vehicle != nullptr) && ImGui::Button(STR_C("Place a vehicle...")))
	{
		place_vehicle();
	}
	if (ImGui::IsItemHovered())
	{
		ImGui::SetTooltip("%s", STR_C("The Trainset tool of the tracks: click a track, pick the vehicle and Place it; F7 brings you back here"));
	}
	auto const &vehicles{simulation::Vehicles.sequence()};
	if (vehicles.empty())
	{
		ImGui::TextDisabled("%s", STR_C("The scenery has no vehicles."));
		return;
	}
	ImGui::TextDisabled("%s", STR_C("A click picks the vehicle and takes the camera to it"));
	if (false == ImGui::BeginChild("##eu07mvehicles", ImVec2(0.f, 0.f), ImGuiChildFlags_Borders))
	{
		ImGui::EndChild();
		return;
	}
	auto const *driven{simulation::Train != nullptr ? simulation::Train->Dynamic() : nullptr};
	ImGuiListClipper clipper;
	clipper.Begin(static_cast<int>(vehicles.size()));
	while (clipper.Step())
	{
		for (auto idx = clipper.DisplayStart; idx < clipper.DisplayEnd; ++idx)
		{
			auto *vehicle{vehicles[static_cast<std::size_t>(idx)]};
			auto label{vehicle->name()};
			if (vehicle == driven)
			{
				label += std::string{"  "} + STR_C("(driven)");
			}
			label += std::format("##vehicle{}", idx);
			if (ImGui::Selectable(label.c_str(), vehicle == m_target.vehicle))
			{
				m_pickedvehicle = vehicle;
				pickedInstance = nullptr;
				fly_to_vehicle(*vehicle);
			}
		}
	}
	ImGui::EndChild();
}

void eu07m_model_panel::render_vehicle_part()
{
	auto *vehicle{m_target.vehicle};
	if (auto const cab{(vehicle->mdKabina != nullptr) && (vehicle->mdKabina != vehicle->mdModel)}; false == cab)
	{
		// the cab is loaded only by getting in: the button does what the game does then
		if (ImGui::Button(STR_C("Enter the cab")))
		{
			open_cab();
		}
		if (ImGui::IsItemHovered())
		{
			ImGui::SetTooltip("%s", STR_C("Loads the cab of the vehicle as the game does when you get in, and puts the camera in the seat of the driver"));
		}
		return;
	}
	std::array const parts{STR_C("Body"), STR_C("Cab")};
	if (auto const clicked{choice_buttons("##part", static_cast<std::size_t>(m_target.part), parts)}; clicked.has_value())
	{
		// the other part is shown in the next frame; from the cab the camera goes out to look at the body
		m_part = static_cast<int>(*clicked);
		if ((m_part == 1) && (enter_cab != nullptr))
		{
			enter_cab(*vehicle);
		}
		else if (m_part == 0)
		{
			fly_to_vehicle(*vehicle);
		}
	}
	if (m_target.part == 1)
	{
		renderCabChoice(*vehicle);
		// the lights of the cab switched whatever the tool, as the switches in the cab are
		renderCabLights();
		renderCabLamps();
	}
}

void eu07m_model_panel::renderCabChoice(TDynamicObject &Vehicle)
{
	auto const *train{cabTrain()};
	if ((train == nullptr) || (take_cab == nullptr))
	{
		return;
	}
	// in the order of the vehicle: the front cab, the rear one, the engine room between them
	struct cab_entry
	{
		int index;
		char const *label;
	};
	std::array const entries{cab_entry{1, STR_C("Cab 1")}, cab_entry{2, STR_C("Cab 2")}, cab_entry{0, STR_C("Engine room")}};
	auto const defined{train->DefinedCabs()};
	std::vector<int> indices;
	std::vector<char const *> labels;
	std::size_t chosen{0};
	for (auto const &entry : entries)
	{
		if (false == defined[static_cast<std::size_t>(entry.index)])
		{
			continue;
		}
		if (entry.index == train->CabIndex())
		{
			chosen = labels.size();
		}
		indices.emplace_back(entry.index);
		labels.emplace_back(entry.label);
	}
	if (labels.size() < 2)
	{
		return;
	}
	// another cab is another model: the changes of this one are saved or taken back first
	ImGui::BeginDisabled(m_dirty);
	if (auto const clicked{choice_buttons("##cab", chosen, labels)}; clicked && (*clicked != chosen) && (false == take_cab(Vehicle, indices[*clicked])))
	{
		m_message = STR("That cab couldn't be loaded, the log says why");
	}
	ImGui::EndDisabled();
	if (m_dirty && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
	{
		ImGui::SetTooltip("%s", STR_C("Save the changes of this cab, or take them back, before going to another one"));
	}
}

bool eu07m_model_panel::open_cab()
{
	auto *vehicle{m_target.vehicle != nullptr ? m_target.vehicle : m_pickedvehicle};
	if ((vehicle == nullptr) || (enter_cab == nullptr))
	{
		return false;
	}
	m_pickedvehicle = vehicle;
	pickedInstance = nullptr;
	if (false == enter_cab(*vehicle))
	{
		m_message = STR("The vehicle has no cab of its own to get in");
		return false;
	}
	m_part = 1;
	return true;
}

namespace
{

// the rows of the list of the files which are seen; place is given the one clicked
void modelFileRows(ImGuiListClipper const &clipper, std::vector<std::string> const &files, std::vector<std::size_t> const &found, function_ref<void(std::string const &)> const place)
{
	for (auto idx = clipper.DisplayStart; idx < clipper.DisplayEnd; ++idx)
	{
		auto const &file{files[found[static_cast<std::size_t>(idx)]]};
		if (ImGui::Selectable(std::format("{}##file{}", file, idx).c_str()))
		{
			place(file);
		}
	}
}

} // namespace

void eu07m_model_panel::render_insert()
{
	if (place_model == nullptr)
	{
		return;
	}
	ImGui::SeparatorText(STR_C("Add a model"));
	auto searched{false};
	if (false == m_scanned)
	{
		// the folder of the models looked through once, when the list is first opened
		m_scanned = true;
		searched = true;
		scanModelFiles(m_files);
	}
	std::array<char, 64> buffer{};
	std::memcpy(buffer.data(), m_filesearch.data(), std::min(m_filesearch.size(), buffer.size() - 1));
	ImGui::SetNextItemWidth(-1.f);
	if (ImGui::InputTextWithHint("##modelsearch", STR_C("Search, e.g. latarnia"), buffer.data(), buffer.size()))
	{
		m_filesearch = buffer.data();
		searched = true;
	}
	if (searched)
	{
		findModelFiles(m_files, m_filesearch, m_found);
	}
	ImGui::TextDisabled("%s", STR_C("A click puts the model in front of the camera; then Whole model in the toolbar moves it"));
	if (ImGui::BeginChild("##eu07mfiles", ImVec2(0.f, ImGui::GetTextLineHeightWithSpacing() * 8.f), ImGuiChildFlags_Borders))
	{
		ImGuiListClipper clipper;
		clipper.Begin(static_cast<int>(m_found.size()));
		while (clipper.Step())
		{
			modelFileRows(clipper, m_files, m_found, place_model);
		}
	}
	ImGui::EndChild();
}

void eu07m_model_panel::render_header()
{
	// drawn ahead of update(): the model may have been deleted since the last frame (Ctrl+Z of putting it in)
	if ((m_target.instance != nullptr) && (false == instance_exists(m_target.instance)))
	{
		open(target{});
	}
	if ((m_source == nullptr) || ((m_target.vehicle == nullptr) && (m_target.instance == nullptr)))
	{
		ImGui::TextWrapped("%s", STR_C("No model to edit. Click a model in the scenery, or pick a vehicle in the list below."));
		return;
	}
	auto const name{m_target.vehicle != nullptr ? m_target.vehicle->name() : m_target.instance->name()};
	ImGui::SeparatorText(name.empty() ? STR_C("(no name)") : name.c_str());
	if (m_target.vehicle != nullptr)
	{
		render_vehicle_part();
	}
	if (false == m_problem.empty())
	{
		ImGui::PushStyleColor(ImGuiCol_Text, warning_colour);
		ImGui::TextWrapped("%s", m_problem.c_str());
		ImGui::PopStyleColor();
		if (false == m_message.empty())
		{
			ImGui::TextWrapped("%s", m_message.c_str());
		}
		return;
	}
	ImGui::TextDisabled("%s", m_path.c_str());
	if (ImGui::IsItemHovered())
	{
		ImGui::SetTooltip("%s", STR_C("For now only models with a .t3d file can be changed; Save writes into that .t3d."));
	}
	// the button to save stands out while there's something to save
	ImGui::BeginDisabled(false == m_dirty);
	if (m_dirty)
	{
		ImGui::PushStyleColor(ImGuiCol_Button, save_colour);
	}
	auto const saved{ImGui::Button(STR_C("Save"))};
	if (m_dirty)
	{
		ImGui::PopStyleColor();
	}
	ImGui::EndDisabled();
	if (saved)
	{
		save();
	}
	if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
	{
		ImGui::SetTooltip("%s", STR_C("Writes the changes into the .t3d file of the model; until then nothing of it is changed on the disk"));
	}
	ImGui::SameLine();
	ImGui::BeginDisabled(m_undo.empty());
	if (ImGui::Button(STR_C("Undo")))
	{
		undo();
	}
	ImGui::EndDisabled();
	if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
	{
		ImGui::SetTooltip("%s", STR_C("Takes the last change of the model back (Ctrl+Z)"));
	}
	ImGui::SameLine();
	ImGui::BeginDisabled(m_redo.empty());
	if (ImGui::Button(STR_C("Redo")))
	{
		redo();
	}
	ImGui::EndDisabled();
	if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
	{
		ImGui::SetTooltip("%s", STR_C("Makes the change taken back again (Ctrl+Y)"));
	}
	ImGui::SameLine();
	if (m_dirty)
	{
		ImGui::TextColored(ui_style::Ink(warning_colour), "%s", STR_C("Not saved"));
	}
	else
	{
		ImGui::TextDisabled("%s", STR_C("Nothing to save"));
	}
	if (false == m_message.empty())
	{
		ImGui::TextWrapped("%s", m_message.c_str());
	}
}

void eu07m_model_panel::renderList()
{
	// one header for the lists of the tools, so that it stays open or closed whichever tool is picked
	std::array const titles{STR_C("Lights"), STR_C("Vehicle parts"), STR_C("All parts")};
	if (auto const title{std::string{titles[static_cast<std::size_t>(m_tool)]} + "###eu07mlist"}; false == ImGui::CollapsingHeader(title.c_str(), ImGuiTreeNodeFlags_DefaultOpen))
	{
		return;
	}
	switch (m_tool)
	{
	using enum tool;
	case lights:
		render_lights_page();
		break;
	case parts:
		render_parts_page();
		break;
	case elements:
		render_elements_page();
		break;
	}
}

void eu07m_model_panel::renderLightEntry(std::uint32_t const idx, std::vector<std::uint32_t> &listed, std::optional<std::uint32_t> &range)
{
	auto const &record{m_model.components[idx]};
	listed.push_back(record.target);
	payload::light light;
	std::memcpy(&light, m_model.component_data.data() + record.data_offset, sizeof(light));
	ImGui::PushID(static_cast<int>(idx));
	ImGui::ColorButton("##colour", ImVec4(light.color[0], light.color[1], light.color[2], 1.f), ImGuiColorEditFlags_NoTooltip | ImGuiColorEditFlags_NoPicker);
	ImGui::SameLine();
	auto const kind{light.kind == payload::light_kind::spot ? STR_C("spot") : STR_C("bulb")};
	if (auto const label{std::format("{}  ({})", part_name(record.target), kind)}; ImGui::Selectable(label.c_str(), picked(record.target), ImGuiSelectableFlags_AllowDoubleClick))
	{
		if (ImGui::GetIO().KeyShift)
		{
			range = record.target;
		}
		else
		{
			clicked(record.target);
		}
		if (ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left))
		{
			fly_to(record.target);
		}
	}
	ImGui::PopID();
}

void eu07m_model_panel::renderLightPlacing()
{
if (m_placing.has_value())
{
	ImGui::TextColored(ui_style::Ink(ImVec4(1.f, 0.85f, 0.3f, 1.f)), "%s", STR_C("Click the model where the light is to be. Esc gives it up."));
	if (ImGui::Button(STR_C("Cancel")))
	{
		m_placing.reset();
	}
}
else
{
	ImGui::BeginDisabled(m_submodels.empty());
	if (ImGui::Button(STR_C("+ Bulb")))
	{
		m_placing = false;
	}
	if (ImGui::IsItemHovered())
	{
		ImGui::SetTooltip("%s", STR_C("A light which shines all around, as a bulb; then a click on the model puts it there"));
	}
	ImGui::SameLine();
	if (ImGui::Button(STR_C("+ Spot")))
	{
		m_placing = true;
	}
	if (ImGui::IsItemHovered())
	{
		ImGui::SetTooltip("%s", STR_C("A light which shines one way, as a headlamp; then a click on the model puts it there, shining towards the camera"));
	}
	ImGui::EndDisabled();
}
}

void eu07m_model_panel::render_lights_page()
{
	renderLightPlacing();
	ImGui::SameLine();
	ImGui::Checkbox(STR_C("Light marks"), &m_marks);
	ImGui::SameLine();
	ImGui::TextDisabled("(?)");
	if (ImGui::IsItemHovered())
	{
		ImGui::SetTooltip("%s", STR_C("Ctrl+click picks another light source too, or no longer; Shift+click in the list picks all from the one picked to the one clicked. What is changed then is changed in all the lights picked."));
	}
	if (false == lightingParts().empty())
	{
		hint(STR_C("A new light hangs on the lamp clicked, or the nearest one; in the cab on the lamp of the cab. It shines when the game lights the lamp up."));
	}
	std::vector<std::uint32_t> listed;
	std::optional<std::uint32_t> range;
	for (std::uint32_t idx = 0; idx < m_model.components.size(); ++idx)
	{
		if (auto const &record{m_model.components[idx]};
		    (record.type != eu07m::component::light) || (record.kind != eu07m::target_kind::node) || (record.target >= m_model.nodes.size()) ||
		    (std::size_t{record.data_offset} + sizeof(payload::light) > m_model.component_data.size()))
		{
			continue;
		}
		renderLightEntry(idx, listed, range);
	}
	if (range.has_value())
	{
		pickRange(listed, *range);
	}
	if (listed.empty())
	{
		ImGui::TextDisabled("%s", STR_C("The model has no light sources yet."));
	}
}

void eu07m_model_panel::render_parts_page() const
{
	if ((m_target.vehicle == nullptr) || (m_target.part != 0))
	{
		ImGui::TextWrapped("%s", STR_C("The parts of a vehicle are held on its body: pick Body above."));
		return;
	}
	auto &vehicle{*m_target.vehicle};
	ImGui::TextWrapped("%s", STR_C("The vehicle keeps a part as set here until As the vehicle has it is chosen. Nothing of it goes into the file."));
	if (vehicle.pantograph_count() > 0)
	{
		ImGui::SeparatorText(STR_C("Pantographs"));
		if (ImGui::BeginTable("##pantographs", 2, ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_RowBg))
		{
			for (int idx = 0; idx < vehicle.pantograph_count(); ++idx)
			{
				pantograph_hold_row(vehicle, idx);
			}
			ImGui::EndTable();
		}
	}
	part_group(vehicle, STR_C("Front lights"), true, [](std::string_view const Name) { return is_lamp(Name) && is_front(Name); });
	part_group(vehicle, STR_C("Rear lights"), true, [](std::string_view const Name) { return is_lamp(Name) && (false == is_front(Name)); });
	part_group(vehicle, STR_C("Couplers and hoses"), false, [](std::string_view const Name) { return false == is_lamp(Name); });
}

void eu07m_model_panel::render_elements_page()
{
	std::array<char, 64> buffer{};
	std::memcpy(buffer.data(), m_filter.data(), std::min(m_filter.size(), buffer.size() - 1));
	ImGui::SetNextItemWidth(-1.f);
	if (ImGui::InputTextWithHint("##filter", STR_C("Search by name"), buffer.data(), buffer.size()))
	{
		m_filter = buffer.data();
	}
	if (ImGui::IsItemHovered())
	{
		ImGui::SetTooltip("%s", STR_C("All the parts of the model, as they hang one on another. A click picks one, a double click takes the camera to it."));
	}
	// as high as the parts, at most a dozen of them; the edge below drags it higher
	auto const rows{std::clamp(static_cast<float>(m_model.nodes.size()), 3.f, 12.f)};
	if (auto const height{ImGui::GetTextLineHeightWithSpacing() * rows + ImGui::GetStyle().WindowPadding.y * 2.f}; false == ImGui::BeginChild("##eu07mtree", ImVec2(0.f, height), ImGuiChildFlags_Borders | ImGuiChildFlags_ResizeY))
	{
		ImGui::EndChild();
		return;
	}
	if (m_filter.empty())
	{
		for (std::uint32_t idx = 0; idx < m_model.nodes.size(); idx = m_model.nodes[idx].subtree_end)
		{
			render_tree_node(idx);
		}
		ImGui::EndChild();
		// a part dropped on another one hangs on it, once the tree is drawn
		if (auto const drop{std::exchange(dropped, std::nullopt)}; drop.has_value())
		{
			reparentNode(drop->first, drop->second);
		}
		return;
	}
	// what is looked for: the parts of the name, as a list
	auto const wanted_text{lowered(m_filter)};
	for (std::uint32_t idx = 0; idx < m_model.nodes.size(); ++idx)
	{
		auto const name{part_name(idx)};
		if (lowered(name).find(wanted_text) == std::string::npos)
		{
			continue;
		}
		auto const label{std::format("{}##found{}", name, idx)};
		if (ImGui::Selectable(label.c_str(), picked(idx), ImGuiSelectableFlags_AllowDoubleClick))
		{
			clicked(idx);
			if (ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left))
			{
				fly_to(idx);
			}
		}
	}
	ImGui::EndChild();
}

void eu07m_model_panel::render_tree_node(std::uint32_t const Index)
{
	auto const &node{m_model.nodes[Index]};
	auto const components{node_components(m_model, Index)};
	auto const label{std::format("{}##node{}", node_label(m_model, Index, components), Index)};
	auto flags{ImGuiTreeNodeFlags_OpenOnArrow | ImGuiTreeNodeFlags_OpenOnDoubleClick | ImGuiTreeNodeFlags_SpanAvailWidth};
	if (node.subtree_end == Index + 1)
	{
		flags |= ImGuiTreeNodeFlags_Leaf;
	}
	if (m_model.nodes.size() <= small_model)
	{
		flags |= ImGuiTreeNodeFlags_DefaultOpen;
	}
	if (picked(Index))
	{
		flags |= ImGuiTreeNodeFlags_Selected;
	}
	// picked in the view: the tree opens down to it
	if ((m_selected == static_cast<std::int64_t>(Index)) && m_scrolltoselected)
	{
		ImGui::SetScrollHereY();
		m_scrolltoselected = false;
	}
	if (m_selected > static_cast<std::int64_t>(Index) && m_selected < static_cast<std::int64_t>(node.subtree_end) && m_scrolltoselected)
	{
		ImGui::SetNextItemOpen(true);
	}
	auto const opened{ImGui::TreeNodeEx(label.c_str(), flags)};
	if (ImGui::IsItemClicked(ImGuiMouseButton_Left) && (false == ImGui::IsItemToggledOpen()))
	{
		clicked(Index);
	}
	treeDragDrop(Index);
	if (ImGui::IsItemHovered() && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left))
	{
		fly_to(Index);
	}
	if (false == opened)
	{
		return;
	}
	for (auto child = Index + 1; child < node.subtree_end; child = m_model.nodes[child].subtree_end)
	{
		render_tree_node(child);
	}
	ImGui::TreePop();
}

void eu07m_model_panel::render_selection()
{
	render_header();
	if (m_path.empty())
	{
		return;
	}
	ImGui::PushItemWidth(-ImGui::GetFontSize() * label_width);
	renderList();
	std::optional<std::uint32_t> picked;
	if ((m_selected >= 0) && (m_selected < static_cast<std::int64_t>(m_model.nodes.size())))
	{
		picked = static_cast<std::uint32_t>(m_selected);
		auto const index{*picked};
		auto const count{m_together.size() + 1};
		auto const title{m_together.empty() ? part_name(index) : std::vformat(STR("{} light sources"), std::make_format_args(count))};
		ImGui::SeparatorText(title.c_str());
		if (false == m_together.empty())
		{
			hint(STR_C("Changes go to all of them; the values shown are of the first one"));
		}
		else
		{
			renderKind(index);
			renderLampTest(index);
		}
	}
	renderPreview(picked);
	renderChanges(picked);
	ImGui::PopItemWidth();
}

void eu07m_model_panel::renderKind(std::uint32_t const Index) const
{
	if (light_of(Index).has_value())
	{
		ImGui::TextDisabled("%s", STR_C("A light source"));
	}
	else
	{
		ImGui::TextDisabled("%s", m_model.nodes[Index].mesh >= 0 ? STR_C("A part of the model") : STR_C("An empty point"));
	}
	ImGui::SameLine();
	if (ImGui::SmallButton(STR_C("Show")))
	{
		fly_to(Index);
	}
}

namespace
{

// the part shown when the lamp of the part ..._on is dark
std::string lamp_off_name(std::string_view const On)
{
	return std::string{On.substr(0, On.size() - 3)} + "_off";
}

} // namespace

bool eu07m_model_panel::cabLamp(std::uint32_t const Node) const
{
	return (m_target.part == 1) && (m_source != nullptr) && lowered(nameOf(Node)).ends_with("_on");
}

void eu07m_model_panel::renderCabLamps()
{
	std::vector<std::uint32_t> lamps;
	for (std::uint32_t idx = 0; idx < m_model.nodes.size(); ++idx)
	{
		if (cabLamp(idx))
		{
			lamps.emplace_back(idx);
		}
	}
	if (lamps.empty())
	{
		return;
	}
	auto const count{lamps.size()};
	ImGui::SetNextItemOpen(true, ImGuiCond_Once);
	if (false == ImGui::TreeNode("##cablamps", "%s", std::vformat(STR("Lamps of the cab ({})"), std::make_format_args(count)).c_str()))
	{
		return;
	}
	hint(STR_C("Lit here in the editor only, to see them and to hang a light source on them: it shines when the game lights the lamp up."));
	ImGui::BeginChild("##cablamplist", ImVec2(0.f, static_cast<float>(std::min<std::size_t>(count, 8)) * ImGui::GetFrameHeightWithSpacing()));
	std::array const states{STR_C("Off"), STR_C("On")};
	for (auto const idx : lamps)
	{
		auto const name{nameOf(idx)};
		ImGui::PushID(static_cast<int>(idx));
		auto const lit{lampTests.contains(name)};
		if (auto const clicked{choice_buttons("##lamp", lit ? 1 : 0, states)}; clicked && ((*clicked == 1) != lit))
		{
			setLampTest(name, *clicked == 1);
		}
		ImGui::SameLine();
		if (ImGui::Selectable(name.substr(0, name.size() - 3).c_str(), m_selected == static_cast<std::int64_t>(idx)))
		{
			select(idx);
			m_scrolltoselected = true;
		}
		ImGui::PopID();
	}
	ImGui::EndChild();
	ImGui::TreePop();
}

void eu07m_model_panel::renderLampTest(std::uint32_t const Index)
{
	auto const name{nameOf(Index)};
	if (false == cabLamp(Index))
	{
		return;
	}
	std::array const states{STR_C("Off"), STR_C("On")};
	auto const lit{lampTests.contains(name)};
	if (auto const clicked{choice_buttons("##lamptest", lit ? 1 : 0, states)}; clicked && ((*clicked == 1) != lit))
	{
		setLampTest(name, *clicked == 1);
	}
	ImGui::SameLine();
	ImGui::TextUnformatted(STR_C("Lamp (in the editor only)"));
}

void eu07m_model_panel::setLampTest(std::string const &Name, bool const Lit)
{
	if (m_source != lampTestModel)
	{
		undoLampTests();
		lampTestModel = m_source;
	}
	auto *on{m_source != nullptr ? m_source->GetFromName(Name) : nullptr};
	if (on == nullptr)
	{
		return;
	}
	auto *off{m_source->GetFromName(lamp_off_name(Name))};
	if (Lit)
	{
		lampTests.try_emplace(Name, lamp_test{on->iVisible, off != nullptr ? off->iVisible : 0});
		return;
	}
	if (auto const found{lampTests.find(Name)}; found != lampTests.end())
	{
		on->iVisible = found->second.on;
		if (off != nullptr)
		{
			off->iVisible = found->second.off;
		}
		lampTests.erase(found);
	}
}

void eu07m_model_panel::undoLampTests()
{
	if (lampTestModel != nullptr)
	{
		for (auto const &[name, before] : lampTests)
		{
			if (auto *on{lampTestModel->GetFromName(name)}; on != nullptr)
			{
				on->iVisible = before.on;
			}
			if (auto *off{lampTestModel->GetFromName(lamp_off_name(name))}; off != nullptr)
			{
				off->iVisible = before.off;
			}
		}
	}
	lampTests.clear();
}

void eu07m_model_panel::ShowLampTests()
{
	if ((m_source == nullptr) || (m_source != lampTestModel))
	{
		undoLampTests();
		return;
	}
	for (auto const &[name, before] : lampTests)
	{
		if (auto *on{m_source->GetFromName(name)}; on != nullptr)
		{
			on->iVisible = 1;
		}
		if (auto *off{m_source->GetFromName(lamp_off_name(name))}; off != nullptr)
		{
			off->iVisible = 0;
		}
	}
}

bool eu07m_model_panel::LampTestForTest(std::string const &Name, bool const Lit)
{
	if ((m_source == nullptr) || (m_source->GetFromName(Name) == nullptr))
	{
		return false;
	}
	setLampTest(Name, Lit);
	return true;
}

void eu07m_model_panel::renderPreview(std::optional<std::uint32_t> const Picked)
{
	auto const lamps{(m_target.instance != nullptr) && (m_target.instance->iNumLights > 0)};
	auto const target{Picked.has_value() ? submodel(*Picked) : nullptr};
	auto const moving{Picked.has_value() ? movingPart(*Picked) : std::nullopt};
	auto const holds{(target != nullptr) && (m_target.vehicle != nullptr) && (m_target.part == 0) &&
	                 ((m_target.vehicle->part_of(target) < TDynamicObject::held_part_total) || (m_target.vehicle->pantograph_of(target) >= 0))};
	if ((false == lamps) && (false == moving.has_value()) && (false == holds))
	{
		return;
	}
	if (false == ImGui::CollapsingHeader(STR_C("Preview only"), ImGuiTreeNodeFlags_DefaultOpen))
	{
		return;
	}
	if (holds)
	{
		renderHolds(*target);
	}
	// how it moves in the game, shown without changing anything: also for a part the file can't have changed here
	if (moving.has_value())
	{
		renderMotion(*moving);
	}
	renderLamps();
}

void eu07m_model_panel::renderChanges(std::optional<std::uint32_t> const Picked)
{
	if (false == ImGui::CollapsingHeader(STR_C("Changes to save"), ImGuiTreeNodeFlags_DefaultOpen))
	{
		return;
	}
	if (false == Picked.has_value())
	{
		hint(STR_C("Click a part of the model in the view, or pick one in the list above, to change it here."));
		return;
	}
	auto const index{*Picked};
	auto const light{light_of(index)};
	renderSource(index);
	if (false == writable(index))
	{
		ImGui::PushStyleColor(ImGuiCol_Text, warning_colour);
		ImGui::TextWrapped("%s", STR_C("This part can't be changed here: another part of the model has the same name, or the file it comes from can't be read."));
		ImGui::PopStyleColor();
		return;
	}
	if (light.has_value() && (false == m_together.empty()))
	{
		render_light_settings(*light);
		return;
	}
	syncTyped(index);
	renderName(index);
	if (light.has_value())
	{
		render_light_settings(*light);
	}
	else
	{
		renderLook(index);
	}
	render_place(index);
	renderTree(index);
	render_remove(index);
}

void eu07m_model_panel::renderHolds(TSubModel const &Target)
{
	// the part of the vehicle it is in
	auto const part{m_target.vehicle->part_of(&Target)};
	auto const pantograph{m_target.vehicle->pantograph_of(&Target)};
	if (false == ImGui::BeginTable("##hold", 2, ImGuiTableFlags_SizingFixedFit))
	{
		return;
	}
	if (part < TDynamicObject::held_part_total)
	{
		part_hold_row(*m_target.vehicle, part);
	}
	if (pantograph >= 0)
	{
		pantograph_hold_row(*m_target.vehicle, pantograph);
	}
	ImGui::EndTable();
}

TTrain *eu07m_model_panel::cabTrain() const
{
	if ((m_target.vehicle == nullptr) || (m_target.part != 1) || (simulation::Train == nullptr) || (simulation::Train->Dynamic() != m_target.vehicle))
	{
		return nullptr;
	}
	return simulation::Train;
}

std::optional<std::uint32_t> eu07m_model_panel::cabLampPart() const
{
	auto const *train{cabTrain()};
	auto const *lamp{train != nullptr ? train->CabLightSubmodel() : nullptr};
	auto const found{lamp != nullptr ? std::ranges::find(m_submodels, lamp) : m_submodels.end()};
	if (found == m_submodels.end())
	{
		return std::nullopt;
	}
	auto const index{static_cast<std::uint32_t>(std::distance(m_submodels.begin(), found))};
	return canHoldLight(index) ? std::optional{index} : std::nullopt;
}

void eu07m_model_panel::renderCabLights() const
{
	auto *train{cabTrain()};
	if (train == nullptr)
	{
		return;
	}
	// as the lights are listed in TTrain::cab_lights
	std::array const innerNames{STR_C("Cab light"), STR_C("Cab light dimmed"), STR_C("Desk light"), STR_C("Instrument light"), STR_C("Timetable light"), STR_C("Compartment lights")};
	std::array const states{STR_C("Off"), STR_C("On")};
	for (std::size_t idx = 0; idx < TTrain::cab_lights.size(); ++idx)
	{
		auto const light{TTrain::cab_lights[idx]};
		if (false == train->HasCabLight(light))
		{
			continue;
		}
		ImGui::PushID(static_cast<int>(idx));
		if (auto const clicked{choice_buttons("##cablight", train->CabLightOn(light) ? 1 : 0, states)}; clicked && ((*clicked == 1) != train->CabLightOn(light)))
		{
			train->ToggleCabLight(light);
		}
		ImGui::SameLine();
		ImGui::TextUnformatted(innerNames[idx]);
		if (auto const key{cab_light_key != nullptr ? cab_light_key(static_cast<int>(light)) : std::string{}}; false == key.empty())
		{
			ImGui::SameLine();
			ImGui::TextDisabled("(%s)", key.c_str());
		}
		ImGui::PopID();
	}
}

std::vector<std::uint32_t> eu07m_model_panel::lightingParts() const
{
	std::vector<TSubModel const *> lamps;
	if (m_target.instance != nullptr)
	{
		m_target.instance->LampParts(lamps);
	}
	else if ((m_target.vehicle != nullptr) && (m_target.part == 0))
	{
		m_target.vehicle->LampParts(lamps);
	}
	else if (auto const *train{cabTrain()}; train != nullptr)
	{
		train->LampParts(lamps);
	}
	std::vector<std::uint32_t> parts;
	for (std::uint32_t idx = 0; idx < m_submodels.size(); ++idx)
	{
		if (((std::ranges::find(lamps, m_submodels[idx]) != lamps.end()) || cabLamp(idx)) && canHoldLight(idx))
		{
			parts.emplace_back(idx);
		}
	}
	return parts;
}

std::optional<std::uint32_t> eu07m_model_panel::lightingParent(std::optional<std::uint32_t> const Clicked, glm::dvec3 const &Point) const
{
	auto const parts{lightingParts()};
	auto const where{placement()};
	if (parts.empty() || (false == where.has_value()))
	{
		return std::nullopt;
	}
	// the part of the lighting clicked, or the one the part clicked is in
	for (auto part{Clicked.has_value() ? static_cast<std::int32_t>(*Clicked) : -1}; part >= 0; part = m_model.nodes[static_cast<std::size_t>(part)].parent)
	{
		if (std::ranges::find(parts, static_cast<std::uint32_t>(part)) != parts.end())
		{
			return static_cast<std::uint32_t>(part);
		}
	}
	// in the cab the lamp of the cab, else the part of the lighting nearest to the click
	if (auto const lamp{cabLampPart()}; lamp.has_value())
	{
		return lamp;
	}
	// by where their geometry is: the lamps of a vehicle often have one origin, that of the model
	std::vector<BoxedPoint> boxes;
	boxes.reserve(parts.size());
	for (auto const part : parts)
	{
		BoxedPoint lamp{.point = point_of(glm::inverse(*where * model_space(*m_submodels[part])), Point)};
		if (auto const &bounds{m_boxes[part]}; bounds.has_value())
		{
			lamp.low = bounds->first;
			lamp.high = bounds->second;
		}
		boxes.push_back(lamp);
	}
	return parts[NearestBox(boxes)];
}

bool eu07m_model_panel::render_remove(std::uint32_t const Index)
{
	auto const *target{submodel(Index)};
	auto const removable{(target != nullptr) && (target->Parent != nullptr) && writable(Index) && eu07m::node_removable(m_model, Index)};
	ImGui::Separator();
	ImGui::BeginDisabled(false == removable);
	auto const clicked{ImGui::Button(STR_C("Remove (Del)"))};
	ImGui::EndDisabled();
	if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
	{
		ImGui::SetTooltip("%s", removable ? STR_C("Takes it out of the model, with what it draws; Ctrl+Z brings it back")
		                                  : STR_C("This part can't be taken out: it has parts under it, or something else in the model points at it (an animation, a light slot, a skin)"));
	}
	return clicked && remove_selected();
}

void eu07m_model_panel::render_light_settings(std::uint32_t const Component)
{
	auto const &record{m_model.components[Component]};
	if ((record.data_size < sizeof(payload::light)) || (std::size_t{record.data_offset} + sizeof(payload::light) > m_model.component_data.size()))
	{
		return;
	}
	payload::light light;
	std::memcpy(&light, m_model.component_data.data() + record.data_offset, sizeof(light));
	auto const before{light};
	ImGui::SeparatorText(STR_C("Light"));
	auto changes{light_presets(light)};
	auto const spot{light.kind == payload::light_kind::spot};
	std::array const kinds{STR_C("Bulb"), STR_C("Spot")};
	if (auto const clicked{choice_buttons("##kind", spot ? 1 : 0, kinds)}; clicked && ((*clicked == 1) != spot))
	{
		set_light_kind(light, *clicked == 1 ? payload::light_kind::spot : payload::light_kind::point);
		changes = true;
	}
	changes |= ImGui::ColorEdit3(STR_C("Colour"), light.color.data());
	for (auto const &preset : colour_presets)
	{
		ImGui::PushID(preset.name);
		if (ImGui::ColorButton(STR_C(preset.name), ImVec4(preset.colour[0], preset.colour[1], preset.colour[2], 1.f)))
		{
			std::ranges::copy(preset.colour, light.color.begin());
			changes = true;
		}
		ImGui::PopID();
		ImGui::SameLine(0.f, ImGui::GetStyle().ItemInnerSpacing.x);
	}
	ImGui::NewLine();
	changes |= ImGui::DragFloat(STR_C("Brightness"), &light.hotspot_power, 0.002f, 0.f, 1000.f, "%.4f", ImGuiSliderFlags_NoRoundToFormat | ImGuiSliderFlags_AlwaysClamp);
	if (ImGui::IsItemHovered())
	{
		ImGui::SetTooltip("%s", STR_C("How strongly it lights what is around it. Ctrl+click types a value"));
	}
	changes |= ImGui::DragFloat(STR_C("Glowing spot, m"), &light.radius, 0.0005f, 0.f, 10.f, "%.4f", ImGuiSliderFlags_NoRoundToFormat | ImGuiSliderFlags_AlwaysClamp);
	if (ImGui::IsItemHovered())
	{
		ImGui::SetTooltip("%s", STR_C("The size of the glowing ball seen where the light is; 0 shows none"));
	}
	if (light.kind == payload::light_kind::spot)
	{
		changes |= edit_beam(light);
	}
	if (auto shadows{(light.flags & payload::light_flags::no_shadows) == 0}; ImGui::Checkbox(STR_C("Casts shadows"), &shadows))
	{
		// the box says it casts them, the flag that it doesn't
		light.flags ^= payload::light_flags::no_shadows;
		changes = true;
	}
	changes |= edit_flag(STR_C("Soft edge"), light.flags, payload::light_flags::soft_falloff);
	changes |= edit_flag(STR_C("Lights this model too"), light.flags, payload::light_flags::shade_self);
	if (false == changes)
	{
		return;
	}
	std::memcpy(m_model.component_data.data() + record.data_offset, &light, sizeof(light));
	lightsChanged(before, light);
	changed();
	show_change(Component);
}

void eu07m_model_panel::render_place(std::uint32_t const Index)
{
	auto &node{m_model.nodes[Index]};
	ImGui::SeparatorText(STR_C("Position"));
	if ((node.flags & eu07m::node_flags::matrix) != 0)
	{
		ImGui::TextDisabled("%s", STR_C("This part is placed in a way this window doesn't change"));
	}
	else
	{
		ImGui::TextWrapped("%s", STR_C("Arrows move it, rings turn it."));
		std::array const modes{STR_C("Move"), STR_C("Turn"), STR_C("Pivot")};
		auto current{0};
		if (m_gizmo == gizmo::turn)
		{
			current = 1;
		}
		else if (m_gizmo == gizmo::pivot)
		{
			current = 2;
		}
		if (auto const clicked{choice_buttons("##gizmo", current, modes)}; clicked.has_value() && (*clicked == 2))
		{
			SetPivoting();
		}
		else if (clicked.has_value())
		{
			set_turning(*clicked == 1);
		}
		if (Pivoting())
		{
			renderPivot(Index);
		}
		if (ImGui::TreeNode(STR_C("Exact values")))
		{
			if (edit_place(node))
			{
				moved(Index);
			}
			ImGui::TreePop();
		}
	}
	if (false == ImGui::TreeNode(STR_C("Seen from")))
	{
		return;
	}
	if (edit_range(node))
	{
		changed();
		if (auto *target{submodel(Index)}; target != nullptr)
		{
			m_source->SetEditorRange(*target, node.range_min_sq, node.range_max_sq);
		}
	}
	ImGui::TreePop();
}

void eu07m_model_panel::choose_tool(tool const Tool)
{
	m_tool = Tool;
	m_placing.reset();
}

bool eu07m_model_panel::editable(scene::basic_node const *Node) const
{
	auto const *instance{dynamic_cast<TAnimModel const *>(Node)};
	return (instance != nullptr) && (instance->pModel != nullptr) && (false == FileCased(instance->pModel->NameGet() + ".t3d").empty());
}

void eu07m_model_panel::PickInstance(TAnimModel &Instance)
{
	m_pickedvehicle = nullptr;
	pickedInstance = &Instance;
}

bool eu07m_model_panel::pick_vehicle(std::string_view const Name, int const Part)
{
	auto const &vehicles{simulation::Vehicles.sequence()};
	auto const wanted_name{lowered(Name)};
	auto const found{std::ranges::find_if(vehicles, [&wanted_name](TDynamicObject const *Vehicle) { return lowered(Vehicle->name()) == wanted_name; })};
	if (found == vehicles.end())
	{
		return false;
	}
	m_pickedvehicle = *found;
	pickedInstance = nullptr;
	m_part = Part;
	if (Part == 1)
	{
		return (enter_cab != nullptr) && enter_cab(**found);
	}
	fly_to_vehicle(**found);
	return true;
}

bool eu07m_model_panel::save_model()
{
	if (m_path.empty())
	{
		return false;
	}
	save();
	return false == m_dirty;
}

bool eu07m_model_panel::set_brightness(float const Brightness)
{
	auto const light{m_selected >= 0 ? light_of(static_cast<std::uint32_t>(m_selected)) : std::nullopt};
	if (false == light.has_value())
	{
		return false;
	}
	auto const &record{m_model.components[*light]};
	if (std::size_t{record.data_offset} + sizeof(payload::light) > m_model.component_data.size())
	{
		return false;
	}
	payload::light value;
	std::memcpy(&value, m_model.component_data.data() + record.data_offset, sizeof(value));
	auto const before{value};
	value.hotspot_power = Brightness;
	std::memcpy(m_model.component_data.data() + record.data_offset, &value, sizeof(value));
	lightsChanged(before, value);
	changed();
	show_change(*light);
	return true;
}

bool eu07m_model_panel::MoveSelectedForTest(glm::dvec3 const &Offset, double const Turn)
{
	auto const where{placement()};
	auto const index{static_cast<std::uint32_t>(std::max<std::int64_t>(m_selected, 0))};
	auto const *target{m_selected >= 0 ? submodel(index) : nullptr};
	if ((false == where.has_value()) || (target == nullptr) || (false == writable(index)) || ((m_model.nodes[index].flags & eu07m::node_flags::matrix) != 0))
	{
		return false;
	}
	// the place in the world turned about the vertical through the part and moved, then back into the space of the parent, as
	// render_gizmo() does with what the gizmo gives
	auto const before{*where * model_space(*target)};
	auto const origin{point_of(before, glm::dvec3{0.0})};
	auto const turn{glm::translate(glm::dmat4{1.0}, origin) * glm::rotate(glm::dmat4{1.0}, glm::radians(Turn), glm::dvec3{0.0, 1.0, 0.0}) * glm::translate(glm::dmat4{1.0}, -origin)};
	auto const world{glm::translate(glm::dmat4{1.0}, Offset) * turn * before};
	if (auto const parent{target->Parent != nullptr ? model_space(*target->Parent) : glm::dmat4{1.0}}; false == eu07m::set_transform(m_model.nodes[index], glm::mat4{glm::inverse(*where * parent) * world}, 1e-3f))
	{
		return false;
	}
	moved(index);
	return true;
}

std::optional<std::array<glm::dvec3, 3>> eu07m_model_panel::SelectedPlaceForTest() const
{
	auto const where{placement()};
	auto const *target{m_selected >= 0 ? submodel(static_cast<std::uint32_t>(m_selected)) : nullptr};
	if ((false == where.has_value()) || (target == nullptr))
	{
		return std::nullopt;
	}
	auto const space{*where * model_space(*target)};
	auto const origin{point_of(space, glm::dvec3{0.0})};
	return std::array{origin, glm::normalize(point_of(space, glm::dvec3{0.0, 0.0, -1.0}) - origin), glm::normalize(point_of(space, glm::dvec3{1.0, 0.0, 0.0}) - origin)};
}

bool eu07m_model_panel::select_node(std::string_view const Name)
{
	auto const nodes{eu07m::find_nodes(m_model, Name)};
	if (nodes.empty())
	{
		return false;
	}
	select(nodes.front());
	m_scrolltoselected = true;
	return true;
}

bool eu07m_model_panel::add_test_light(bool const Spot)
{
	// in the middle of the geometry of the part picked, as a click there would put it
	auto const where{placement()};
	// the first part when none is picked
	auto const part{m_model.nodes.empty() ? std::nullopt : std::optional<std::uint32_t>{static_cast<std::uint32_t>(std::max<std::int64_t>(m_selected, 0))}};
	auto const *target{part ? submodel(*part) : nullptr};
	if ((false == where.has_value()) || (target == nullptr))
	{
		return false;
	}
	auto const &bounds{m_boxes[*part]};
	auto const middle{bounds ? glm::dvec3{(bounds->first + bounds->second) * 0.5f} : glm::dvec3{0.0}};
	auto const count{m_model.nodes.size()};
	m_placing = Spot;
	place_light(point_of(*where * model_space(*target), middle), part);
	return m_model.nodes.size() > count;
}

void eu07m_model_panel::select(std::uint32_t const Node)
{
	m_selected = Node;
	m_together.clear();
}

void eu07m_model_panel::clicked(std::uint32_t const Node)
{
	if (ImGui::GetIO().KeyCtrl)
	{
		pickToo(Node);
		return;
	}
	select(Node);
}

void eu07m_model_panel::pickToo(std::uint32_t const Node)
{
	// light sources only are picked together, and only with a light source
	if ((m_selected < 0) || (false == light_of(Node).has_value()) || (false == light_of(static_cast<std::uint32_t>(m_selected)).has_value()))
	{
		select(Node);
		return;
	}
	if (static_cast<std::int64_t>(Node) != m_selected)
	{
		if (std::erase(m_together, Node) == 0)
		{
			m_together.push_back(Node);
		}
		return;
	}
	// the one picked no longer: the first of the others takes its place
	if (false == m_together.empty())
	{
		m_selected = m_together.front();
		m_together.erase(m_together.begin());
	}
}

void eu07m_model_panel::pickRange(std::vector<std::uint32_t> const &Listed, std::uint32_t const Node)
{
	auto const from{std::ranges::find(Listed, static_cast<std::uint32_t>(std::max<std::int64_t>(m_selected, 0)))};
	auto const to{std::ranges::find(Listed, Node)};
	if ((m_selected < 0) || (from == Listed.end()) || (to == Listed.end()))
	{
		select(Node);
		return;
	}
	auto const first{std::min(from, to)};
	auto const last{std::max(from, to)};
	m_together.clear();
	std::ranges::copy_if(std::ranges::subrange(first, last + 1), std::back_inserter(m_together), [this](std::uint32_t const Light) { return static_cast<std::int64_t>(Light) != m_selected; });
}

bool eu07m_model_panel::picked(std::uint32_t const Node) const
{
	return (m_selected == static_cast<std::int64_t>(Node)) || (std::ranges::find(m_together, Node) != m_together.end());
}

void eu07m_model_panel::lightsChanged(payload::light const &Before, payload::light const &After)
{
	for (auto const node : m_together)
	{
		auto const component{light_of(node)};
		if ((false == component.has_value()) || (false == writable(node)))
		{
			continue;
		}
		auto const &record{m_model.components[*component]};
		if (std::size_t{record.data_offset} + sizeof(payload::light) > m_model.component_data.size())
		{
			continue;
		}
		payload::light light;
		std::memcpy(&light, m_model.component_data.data() + record.data_offset, sizeof(light));
		copyLightChanges(Before, After, light);
		std::memcpy(m_model.component_data.data() + record.data_offset, &light, sizeof(light));
		show_change(*component);
	}
}

bool eu07m_model_panel::PickTooForTest(std::string_view const Name)
{
	auto const nodes{eu07m::find_nodes(m_model, Name)};
	if (nodes.empty())
	{
		return false;
	}
	pickToo(nodes.front());
	return picked(nodes.front());
}

std::string eu07m_model_panel::LightsPickedForTest() const
{
	std::vector<std::uint32_t> nodes{m_together};
	if (m_selected >= 0)
	{
		nodes.insert(nodes.begin(), static_cast<std::uint32_t>(m_selected));
	}
	std::string text;
	for (auto const node : nodes)
	{
		auto const component{light_of(node)};
		if (false == component.has_value())
		{
			continue;
		}
		payload::light light;
		std::memcpy(&light, m_model.component_data.data() + m_model.components[*component].data_offset, sizeof(light));
		text += std::format("{} {:.2f}; ", part_name(node), light.hotspot_power);
	}
	return text;
}

TSubModel *eu07m_model_panel::submodel(std::uint32_t const Node) const
{
	return Node < m_submodels.size() ? m_submodels[Node] : nullptr;
}

std::optional<glm::dmat4> eu07m_model_panel::placement() const
{
	if (m_target.vehicle != nullptr)
	{
		return glm::translate(glm::dmat4{1.0}, m_target.vehicle->GetPosition()) * m_target.vehicle->mMatrix;
	}
	auto const *instance{m_target.instance};
	if (instance == nullptr)
	{
		return std::nullopt;
	}
	// turned about y, then x, then z, and scaled, the way the instance is drawn
	auto const angles{glm::radians(glm::dvec3{instance->Angles()})};
	auto matrix{glm::translate(glm::dmat4{1.0}, instance->location())};
	matrix = glm::rotate(matrix, angles.y, glm::dvec3{0.0, 1.0, 0.0});
	matrix = glm::rotate(matrix, angles.x, glm::dvec3{1.0, 0.0, 0.0});
	matrix = glm::rotate(matrix, angles.z, glm::dvec3{0.0, 0.0, 1.0});
	return glm::scale(matrix, glm::dvec3{instance->Scale()});
}

std::optional<std::uint32_t> eu07m_model_panel::node_at(glm::dvec3 const &Point) const
{
	auto const where{placement()};
	if (false == where.has_value())
	{
		return std::nullopt;
	}
	std::optional<std::uint32_t> best;
	auto bestvolume{std::numeric_limits<double>::max()};
	for (std::uint32_t idx = 0; (idx < m_boxes.size()) && (idx < m_submodels.size()); ++idx)
	{
		auto const &bounds{m_boxes[idx]};
		auto const *target{m_submodels[idx]};
		// a part hidden now, such as a lamp off, isn't what was clicked
		if ((false == bounds.has_value()) || (target == nullptr) || (target->iVisible == 0))
		{
			continue;
		}
		if (false == inside(*bounds, point_of(glm::inverse(*where * posedSpace(*target)), Point), pick_margin))
		{
			continue;
		}
		auto const size{glm::dvec3{bounds->second - bounds->first} + 2.0 * pick_margin};
		if (auto const volume{size.x * size.y * size.z}; volume < bestvolume)
		{
			best = idx;
			bestvolume = volume;
		}
	}
	return best;
}

std::optional<std::uint32_t> eu07m_model_panel::light_of(std::uint32_t const Node) const
{
	for (std::uint32_t idx = 0; idx < m_model.components.size(); ++idx)
	{
		auto const &record{m_model.components[idx]};
		if ((record.type == eu07m::component::light) && (record.kind == eu07m::target_kind::node) && (record.target == Node))
		{
			return idx;
		}
	}
	return std::nullopt;
}

std::string eu07m_model_panel::part_name(std::uint32_t const Node) const
{
	auto const name{nameOf(Node)};
	std::string own{name.empty() ? std::string{STR_C("(no name)")} : name};
	auto const *target{submodel(Node)};
	if ((m_target.vehicle == nullptr) || (m_target.part != 0) || (target == nullptr))
	{
		return own;
	}
	if (auto const part{m_target.vehicle->part_of(target)}; part < TDynamicObject::held_part_total)
	{
		return std::format("{} ({})", part_text(TDynamicObject::held_part_name(part)), own);
	}
	if (auto const pantograph{m_target.vehicle->pantograph_of(target)}; pantograph >= 0)
	{
		auto const number{pantograph + 1};
		return std::format("{} ({})", std::vformat(STR("Pantograph {}"), std::make_format_args(number)), own);
	}
	return own;
}

void eu07m_model_panel::render_view()
{
	auto const where{placement()};
	if ((false == where.has_value()) || m_submodels.empty())
	{
		return;
	}
	screen_projection const projection;
	auto *drawlist{ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())};
	auto const clicked{ImGui::IsMouseClicked(ImGuiMouseButton_Left) && (false == ImGui::GetIO().WantCaptureMouse)};
	if (clicked)
	{
		m_tookpress = false;
		pressAt = glm::vec2{ImGui::GetMousePos().x, ImGui::GetMousePos().y};
	}
	if (Animating())
	{
		renderPoseDrag();
	}
	// what a click is to do now, by the cursor
	if (m_placing.has_value() && (false == ImGui::GetIO().WantCaptureMouse))
	{
		auto const mouse{ImGui::GetMousePos()};
		ImGui::GetForegroundDrawList()->AddText(ImVec2(mouse.x + 18.f, mouse.y + 4.f), IM_COL32(255, 220, 90, 255), STR_C("Click the model where the light is to be"));
	}
	if (m_marks)
	{
		render_marks(*where, clicked && (false == m_placing.has_value()));
	}
	// the part picked: its frame and its axes, and the gizmo to move it
	auto const *target{m_selected >= 0 ? submodel(static_cast<std::uint32_t>(m_selected)) : nullptr};
	if (target == nullptr)
	{
		return;
	}
	auto const space{*where * posedSpace(*target)};
	if (auto const &bounds{m_boxes[static_cast<std::size_t>(m_selected)]}; bounds.has_value())
	{
		draw_box(drawlist, projection, space, *bounds, overlay_color::selected);
	}
	draw_axes(drawlist, projection, space, 0.3);
	if (Animating())
	{
		renderMotionAxis(*where);
	}
	render_gizmo(*where, GfxRenderer->Camera_Position());
}

void eu07m_model_panel::render_marks(glm::dmat4 const &Placement, bool const Clicked)
{
	screen_projection const projection;
	auto *drawlist{ImGui::GetBackgroundDrawList(ImGui::GetMainViewport())};
	auto const mouse{ImGui::GetMousePos()};
	for (auto const &record : m_model.components)
	{
		if ((record.type != eu07m::component::light) || (record.kind != eu07m::target_kind::node) || (submodel(record.target) == nullptr) ||
		    (std::size_t{record.data_offset} + sizeof(payload::light) > m_model.component_data.size()))
		{
			continue;
		}
		payload::light light;
		std::memcpy(&light, m_model.component_data.data() + record.data_offset, sizeof(light));
		auto const space{Placement * posedSpace(*submodel(record.target))};
		ImVec2 centre;
		if (false == projection.project(point_of(space, glm::dvec3{0.0}), centre))
		{
			continue;
		}
		if (light.kind == payload::light_kind::spot)
		{
			// the axis of a spot is the -z of its node
			projection.line(drawlist, point_of(space, glm::dvec3{0.0}), point_of(space, glm::dvec3{0.0, 0.0, -0.6}), light_colour(light, 255), 2.f);
		}
		auto const marked{picked(record.target)};
		drawlist->AddCircleFilled(centre, mark_radius, light_colour(light, 220));
		drawlist->AddCircle(centre, mark_radius + 1.f, marked ? overlay_color::selected : IM_COL32(0, 0, 0, 200), 0, marked ? 3.f : 1.5f);
		auto const dx{mouse.x - centre.x};
		auto const dy{mouse.y - centre.y};
		if (Clicked && (dx * dx + dy * dy <= (mark_radius + 3.f) * (mark_radius + 3.f)))
		{
			clicked(record.target);
			m_scrolltoselected = true;
			m_tookpress = true;
		}
	}
}

void eu07m_model_panel::render_gizmo(glm::dmat4 const &Placement, glm::dvec3 const &Camera)
{
	auto const index{static_cast<std::uint32_t>(m_selected)};
	auto const *target{submodel(index)};
	if (m_placing.has_value() || moves_whole() || Animating() || (target == nullptr) || ((m_model.nodes[index].flags & eu07m::node_flags::matrix) != 0) || (false == writable(index)) ||
	    (Pivoting() && (false == canPivot(index))))
	{
		return;
	}
	m_gizmoshown = true;
	ImGuizmo::BeginFrame();
	ImGuizmo::SetOrthographic(Global.EditorOrtho);
	ImGuiIO const &io{ImGui::GetIO()};
	ImGuizmo::SetRect(0.f, 0.f, io.DisplaySize.x, io.DisplaySize.y);
	auto const view{GfxRenderer->Camera_View_Matrix()};
	auto const projection{EditorProjection(io.DisplaySize.y > 0.f ? io.DisplaySize.x / io.DisplaySize.y : 1.f)};
	// the model in the space of the camera, its position taken off, as the gizmo of the editor works
	auto const model{glm::translate(glm::dmat4{1.0}, -Camera) * Placement};
	auto matrix{glm::mat4{model * model_space(*target)}};
	auto const operation{m_gizmo == gizmo::turn ? ImGuizmo::ROTATE : ImGuizmo::TRANSLATE};
	ImGuizmo::Manipulate(glm::value_ptr(view), glm::value_ptr(projection), operation, ImGuizmo::LOCAL, glm::value_ptr(matrix));
	if (ImGui::IsMouseClicked(ImGuiMouseButton_Left) && ImGuizmo::IsOver())
	{
		m_tookpress = true;
	}
	if (false == ImGuizmo::IsUsing())
	{
		return;
	}
	if (Pivoting())
	{
		// where the arrows took the pivot, in the space of the part as it stands
		if (auto const offset{glm::vec3{glm::inverse(model * model_space(*target)) * glm::dvec4{glm::dvec3{glm::vec3{matrix[3]}}, 1.0}}}; glm::length(offset) > 1e-5f)
		{
			movePivot(index, offset);
		}
		return;
	}
	// back to the space of the parent of the node
	auto const parent{target->Parent != nullptr ? model_space(*target->Parent) : glm::dmat4{1.0}};
	auto const local{glm::mat4{glm::inverse(model * parent) * glm::dmat4{matrix}}};
	if (eu07m::set_transform(m_model.nodes[index], local, 1e-3f))
	{
		moved(index);
	}
}

void eu07m_model_panel::moved(std::uint32_t const Node)
{
	m_model.nodes[Node].flags &= ~eu07m::node_flags::no_transform;
	changed();
	if (auto *target{submodel(Node)}; target != nullptr)
	{
		m_source->SetEditorTransform(*target, eu07m::local_transform(m_model, Node));
	}
}

void eu07m_model_panel::show_change(std::uint32_t const Index) const
{
	auto const &record{m_model.components[Index]};
	if ((m_source == nullptr) || (record.type != eu07m::component::light) || (record.kind != eu07m::target_kind::node) || (record.data_size < sizeof(payload::light)) ||
	    (std::size_t{record.data_offset} + sizeof(payload::light) > m_model.component_data.size()))
	{
		return;
	}
	auto *target{submodel(record.target)};
	if ((target == nullptr) || (target->eType != TP_FREESPOTLIGHT))
	{
		return;
	}
	payload::light light;
	std::memcpy(&light, m_model.component_data.data() + record.data_offset, sizeof(light));
	TModel3d::ApplyEU07MLight(*target, light);
	m_source->state_changed();
}

void eu07m_model_panel::changed()
{
	m_dirty = true;
	// one change for a press, a drag or a typing: the model as it was before it
	if (m_changing)
	{
		return;
	}
	m_changing = true;
	push_change(m_before);
}

eu07m_model_panel::snapshot eu07m_model_panel::take(bool const Whole) const
{
	snapshot result;
	result.nodes = m_model.nodes;
	result.components = m_model.components;
	result.component_data = m_model.component_data;
	result.clips = m_model.clips;
	result.pivots = pivotShift;
	result.looks = looks;
	result.names = names;
	if (Whole)
	{
		result.whole = m_model;
	}
	return result;
}

void eu07m_model_panel::restore(snapshot const &Snapshot)
{
	auto const before{m_model.nodes};
	if (Snapshot.whole)
	{
		m_model = *Snapshot.whole;
	}
	else
	{
		m_model.nodes = Snapshot.nodes;
		m_model.components = Snapshot.components;
		m_model.component_data = Snapshot.component_data;
		m_model.clips = Snapshot.clips;
	}
	// the places and the ranges changed shown on the model the game has; a change of the tree changes nothing else
	if ((before.size() == m_model.nodes.size()) && (m_source != nullptr) && (Snapshot.change.what != tree_change::kind::moved))
	{
		for (std::uint32_t idx = 0; idx < before.size(); ++idx)
		{
			auto *target{submodel(idx)};
			if ((target == nullptr) || same_place(before[idx], m_model.nodes[idx]))
			{
				continue;
			}
			if ((m_model.nodes[idx].flags & eu07m::node_flags::matrix) == 0)
			{
				m_source->SetEditorTransform(*target, eu07m::local_transform(m_model, idx));
			}
			m_source->SetEditorRange(*target, m_model.nodes[idx].range_min_sq, m_model.nodes[idx].range_max_sq);
		}
	}
	// the pivots moved since back where they were: the vertices of the game, and those of the model held unless it came back whole
	for (std::uint32_t idx = 0; (idx < m_submodels.size()) && (idx < m_model.nodes.size()); ++idx)
	{
		auto const back{shift_of(pivotShift, m_submodels[idx]) - shift_of(Snapshot.pivots, m_submodels[idx])};
		if (glm::length(back) > 0.f)
		{
			shiftVertices(idx, back, false == Snapshot.whole.has_value());
		}
	}
	pivotShift = Snapshot.pivots;
	restoreLooks(Snapshot.looks);
	restoreNames(Snapshot.names);
	typedFor = -1;
}

void eu07m_model_panel::apply_tree(tree_change const &Change, bool const Forward)
{
	if ((Change.what == tree_change::kind::none) || (Change.submodel == nullptr) || (m_source == nullptr) || m_submodels.empty())
	{
		return;
	}
	if (Change.what == tree_change::kind::moved)
	{
		// hung back where it was, or again where it was moved: the model held has its nodes in the order of then already
		m_submodels = Forward ? Change.after : Change.before;
		m_source->UnlinkEditorSubmodel(*Change.submodel);
		m_source->LinkEditorSubmodel(*Change.submodel, Forward ? *Change.movedParent : *Change.parent, Forward ? Change.movedPrevious : Change.previous);
		auto const index{static_cast<std::uint32_t>(std::ranges::find(m_submodels, Change.submodel) - m_submodels.begin())};
		m_source->SetEditorTransform(*Change.submodel, eu07m::local_transform(m_model, index));
		m_boxes.clear();
		for (std::uint32_t idx = 0; idx < m_model.nodes.size(); ++idx)
		{
			m_boxes.push_back(node_box(m_model, idx));
		}
		m_together.clear();
		m_pick_after = index;
		return;
	}
	// a light added is taken out again when the change is taken back, one taken out is put back
	if ((Change.what == tree_change::kind::added) == Forward)
	{
		if ((Change.parent == nullptr) || (Change.index > m_submodels.size()))
		{
			return;
		}
		m_source->LinkEditorSubmodel(*Change.submodel, *Change.parent, Change.previous);
		m_together.clear();
		auto const parts{Change.subtree.empty() ? std::vector<TSubModel *>{Change.submodel} : Change.subtree};
		m_submodels.insert(m_submodels.begin() + Change.index, parts.begin(), parts.end());
		for (std::uint32_t idx = 0; idx < parts.size(); ++idx)
		{
			m_boxes.insert(m_boxes.begin() + Change.index + idx, node_box(m_model, Change.index + idx));
		}
		// the part back is picked again, as it was when it was taken out
		m_pick_after = Change.index;
		return;
	}
	auto const count{std::max<std::size_t>(Change.subtree.size(), 1)};
	if (Change.index + count > m_submodels.size())
	{
		return;
	}
	m_source->UnlinkEditorSubmodel(*Change.submodel);
	m_submodels.erase(m_submodels.begin() + Change.index, m_submodels.begin() + Change.index + static_cast<std::ptrdiff_t>(count));
	m_boxes.erase(m_boxes.begin() + Change.index, m_boxes.begin() + Change.index + static_cast<std::ptrdiff_t>(count));
	m_together.clear();
	if (m_selected == static_cast<std::int64_t>(Change.index))
	{
		m_selected = -1;
	}
}

void eu07m_model_panel::push_change(snapshot Snapshot)
{
	// changed anew after taking back steps the file has: there is no way to them any more
	if (savedStep.has_value() && (*savedStep > m_undo.size()))
	{
		savedStep.reset();
	}
	m_undo.push_back(std::move(Snapshot));
	if (m_undo.size() > undo_depth)
	{
		m_undo.erase(m_undo.begin());
		if (savedStep.has_value())
		{
			savedStep = (*savedStep > 0) ? std::optional{*savedStep - 1} : std::nullopt;
		}
	}
	m_redo.clear();
	m_dirty = true;
}

void eu07m_model_panel::backToSaved()
{
	// as far back as there is, when the steps kept don't lead to the model as the file has it
	auto const step{savedStep.value_or(0)};
	while ((m_undo.size() > step) && undo())
	{
		// down to the model as it was saved
	}
	while ((m_undo.size() < step) && redo())
	{
		// up to it, when changes the file has were taken back
	}
}

bool eu07m_model_panel::undo()
{
	if (m_undo.empty())
	{
		return false;
	}
	auto entry{std::move(m_undo.back())};
	m_undo.pop_back();
	auto again{take(entry.whole.has_value())};
	again.change = entry.change;
	restore(entry);
	apply_tree(entry.change, false);
	m_redo.push_back(std::move(again));
	settled();
	return true;
}

bool eu07m_model_panel::redo()
{
	if (m_redo.empty())
	{
		return false;
	}
	auto entry{std::move(m_redo.back())};
	m_redo.pop_back();
	auto back{take(entry.whole.has_value())};
	back.change = entry.change;
	restore(entry);
	apply_tree(entry.change, true);
	m_undo.push_back(std::move(back));
	settled();
	return true;
}

void eu07m_model_panel::settled()
{
	m_dirty = true;
	m_message.clear();
	m_placing.reset();
	m_before = take(false);
	m_changing = false;
	// the lights as they are now
	for (std::uint32_t idx = 0; idx < m_model.components.size(); ++idx)
	{
		show_change(idx);
	}
	if (m_selected >= static_cast<std::int64_t>(m_model.nodes.size()))
	{
		m_selected = -1;
	}
	std::erase_if(m_together, [this](std::uint32_t const Node) { return Node >= m_model.nodes.size(); });
	if (auto const part{std::exchange(m_pick_after, std::nullopt)}; part && (*part < m_model.nodes.size()))
	{
		select(*part);
		m_scrolltoselected = true;
	}
}

void eu07m_model_panel::add_light(std::uint32_t const Parent, glm::vec3 const &Position, glm::quat const &Rotation, bool const Spot)
{
	auto *parent{submodel(Parent)};
	if ((parent == nullptr) || (m_source == nullptr))
	{
		return;
	}
	if (false == canHoldLight(Parent))
	{
		m_message = STR("A light can't be put on this part: the .t3d can't name it, as it comes from another file or another part has its name. Click another part.");
		return;
	}
	auto before{take(true)};
	// a name the model doesn't have yet
	std::string name;
	for (int number = 1; name.empty() || (false == eu07m::find_nodes(m_model, name).empty()); ++number)
	{
		name = std::format("light_{}", number);
	}
	eu07m::node_record node;
	node.name = m_model.intern(name);
	node.legacy_flags = light_node_flags;
	node.translation = {Position.x, Position.y, Position.z};
	node.rotation = {Rotation.x, Rotation.y, Rotation.z, Rotation.w};
	auto const index{eu07m::insert_node(m_model, static_cast<std::int32_t>(Parent), node)};
	payload::light light;
	light.color = {1.f, 0.9f, 0.7f, 1.f};
	// without a cone yet: a spot gets the one it's given to start with
	light.cos_falloff = -1.f;
	set_light_kind(light, Spot ? payload::light_kind::spot : payload::light_kind::point);
	std::vector<std::byte> data(sizeof(light));
	std::memcpy(data.data(), &light, sizeof(light));
	eu07m::add_component(m_model, eu07m::component::light, eu07m::target_kind::node, index, data);
	// on the model the game has, the last child of the parent as in the file
	auto *previous{parent->Child};
	while ((previous != nullptr) && (previous->Next != nullptr))
	{
		previous = previous->Next;
	}
	auto &added{m_source->AddEditorLight(*parent, name, eu07m::local_transform(m_model, index), light_node_flags, light)};
	m_submodels.insert(m_submodels.begin() + index, &added);
	m_boxes.emplace(m_boxes.begin() + index, std::nullopt);
	before.change = {tree_change::kind::added, index, &added, parent, previous};
	push_change(std::move(before));
	m_before = take(false);
	// the new light is picked, to be moved with the gizmo
	select(index);
	m_scrolltoselected = true;
	m_message = std::vformat(STR("Added the light {}. Drag the arrows in the view to move it"), std::make_format_args(name));
}

std::optional<std::string> eu07m_model_panel::moveFault(std::uint32_t const Node, std::uint32_t const Parent) const
{
	if (auto const count{m_model.nodes.size()}; (Node >= count) || (Parent >= count) || (m_submodels.size() != count) || (m_source == nullptr))
	{
		return std::string{STR("This part can't be hung there")};
	}
	auto const &node{m_model.nodes[Node]};
	if ((node.parent < 0) || (m_submodels[Node]->Parent == nullptr))
	{
		return std::string{STR("The parts at the top of the model stay there")};
	}
	if (node.parent == static_cast<std::int32_t>(Parent))
	{
		return std::string{STR("It hangs on that part already")};
	}
	if ((Parent >= Node) && (Parent < node.subtree_end))
	{
		return std::string{STR("A part can't hang on itself, nor on a part under it")};
	}
	if (false == canHoldLight(Parent))
	{
		return std::string{STR("The file can't name that part as the one this part hangs on: another part has its name, or it isn't written in the files read")};
	}
	// a light hangs on a part of the lighting, so that it shines when the game lights that up
	if (auto const lighting{lightingParts()}; light_of(Node).has_value() && (false == lighting.empty()) && (std::ranges::find(lighting, Parent) == lighting.end()))
	{
		return std::string{STR("A light hangs only on a part of the lighting: one the game lights up, as a lamp")};
	}
	if (false == writable(Node))
	{
		return std::string{STR("This part can't be changed here: another part of the model has the same name, or the file it comes from can't be read.")};
	}
	// written again with the parts under it at the end of its file, when the part it hangs on comes after it there: a part of a file the
	// .t3d includes stays in that file, under a part of it
	auto const own{t3dLinks.find(m_submodels[Node])};
	auto const file{own != t3dLinks.end() ? own->second.file : std::size_t{0}};
	auto const outside{std::any_of(m_submodels.begin() + Node, m_submodels.begin() + node.subtree_end, [this, file](TSubModel const *Part) {
		auto const found{t3dLinks.find(Part)};
		return (found != t3dLinks.end()) && ((false == found->second.record.has_value()) || (found->second.file != file));
	})};
	if (auto const holder{t3dLinks.find(m_submodels[Parent])}; outside || ((file != 0) && ((holder == t3dLinks.end()) || (holder->second.file != file))))
	{
		return std::string{STR("This part, or a part under it, is written in a file the .t3d includes: it can hang only on a part of that file")};
	}
	// its matrix is written whole: the axes of its file and of that of the new parent are to be known
	if ((false == vertexSpace(Node).has_value()) || (false == vertexSpace(Parent).has_value()))
	{
		return std::string{STR("The file writes the place of this part so that it can't be hung on that part")};
	}
	auto const world{eu07m::model_transforms(m_model)};
	if (auto record{node}; false == eu07m::set_transform(record, glm::inverse(world[Parent]) * world[Node]))
	{
		return std::string{STR("This part is placed in a way this window doesn't change")};
	}
	return std::nullopt;
}

std::optional<std::string> eu07m_model_panel::copyFault(std::uint32_t const Node) const
{
	if ((Node >= m_model.nodes.size()) || (m_submodels.size() != m_model.nodes.size()) || (m_source == nullptr))
	{
		return std::string{STR("This part can't be copied")};
	}
	auto const &node{m_model.nodes[Node]};
	if ((node.parent < 0) || (false == canHoldLight(static_cast<std::uint32_t>(node.parent))))
	{
		return std::string{STR("The file can't name the part this one hangs on, so a copy of it can't be written beside it")};
	}
	for (auto idx{Node}; idx < node.subtree_end; ++idx)
	{
		auto const *part{m_submodels[idx]};
		auto const found{t3dLinks.find(part)};
		if ((found == t3dLinks.end()) || (false == found->second.record.has_value()) || (false == found->second.axesKnown) ||
		    (glm::length(shift_of(pivotShift, part) - shift_of(savedPivots, part)) > 0.f))
		{
			return std::string{STR("Save first: a part added here, or one whose pivot was moved, can't be copied yet")};
		}
		// the text of a file included with parameters has them in place of its values, which the .t3d of the model wouldn't fill in
		if (auto const &whole{t3dFiles[found->second.file].text.submodels[*found->second.record].whole}; std::string_view{t3dFiles[found->second.file].text.text}.substr(whole.begin, whole.end - whole.begin).find("(p") != std::string_view::npos)
		{
			return std::string{STR("A part of a file included with parameters can't be copied")};
		}
		auto const &record{m_model.nodes[idx]};
		if (false == found->second.space.has_value())
		{
			return std::string{STR("The file writes the place of this part so that it can't be hung on that part")};
		}
		if (auto copy{record}; ((record.flags & eu07m::node_flags::matrix) != 0) && (false == eu07m::set_transform(copy, eu07m::local_transform(m_model, idx))))
		{
			return std::string{STR("This part is placed in a way this window doesn't change")};
		}
	}
	return std::nullopt;
}

bool eu07m_model_panel::reparentNode(std::uint32_t const Node, std::uint32_t const Parent)
{
	if (auto const fault{moveFault(Node, Parent)}; fault.has_value())
	{
		m_message = *fault;
		return false;
	}
	restPoses();
	auto const world{eu07m::model_transforms(m_model)};
	auto const local{glm::inverse(world[Parent]) * world[Node]};
	auto before{take(true)};
	auto const nodes{m_model.nodes};
	auto const order{m_submodels};
	std::uint32_t moved{0};
	if (false == eu07m::move_node(m_model, Node, static_cast<std::int32_t>(Parent), moved))
	{
		return false;
	}
	auto &record{m_model.nodes[moved]};
	record.flags &= ~(eu07m::node_flags::matrix | eu07m::node_flags::no_transform);
	eu07m::set_transform(record, local);
	// the submodels in the order the nodes are in now: the subtree after the last of the parts under the new parent
	std::vector<TSubModel *> block(m_submodels.begin() + Node, m_submodels.begin() + nodes[Node].subtree_end);
	m_submodels.erase(m_submodels.begin() + Node, m_submodels.begin() + nodes[Node].subtree_end);
	m_submodels.insert(m_submodels.begin() + moved, block.begin(), block.end());
	m_boxes.clear();
	for (std::uint32_t idx = 0; idx < m_model.nodes.size(); ++idx)
	{
		m_boxes.push_back(node_box(m_model, idx));
	}
	// on the model the game has: the last child of the new parent, where it is in the world
	auto *part{m_submodels[moved]};
	auto *parent{m_submodels[static_cast<std::size_t>(record.parent)]};
	before.change.what = tree_change::kind::moved;
	before.change.index = moved;
	before.change.submodel = part;
	before.change.parent = part->Parent;
	before.change.previous = m_source->UnlinkEditorSubmodel(*part);
	before.change.movedParent = parent;
	before.change.movedPrevious = last_child(*parent);
	before.change.before = order;
	before.change.after = m_submodels;
	m_source->LinkEditorSubmodel(*part, *parent, before.change.movedPrevious);
	m_source->SetEditorTransform(*part, local);
	push_change(std::move(before));
	m_before = take(false);
	select(moved);
	m_scrolltoselected = true;
	auto const name{part_name(moved)};
	auto const holder{part_name(static_cast<std::uint32_t>(record.parent))};
	m_message = std::vformat(STR("{} hangs on {} now, where it was. Ctrl+Z takes it back"), std::make_format_args(name, holder));
	return true;
}

std::optional<std::uint32_t> eu07m_model_panel::addEmpty(std::uint32_t const Parent)
{
	auto *parent{submodel(Parent)};
	if ((parent == nullptr) || (m_source == nullptr) || (false == canHoldLight(Parent)))
	{
		return std::nullopt;
	}
	restPoses();
	auto before{take(true)};
	auto const name{freeName("empty")};
	eu07m::node_record node;
	node.name = m_model.intern(name);
	auto const index{eu07m::insert_node(m_model, static_cast<std::int32_t>(Parent), node)};
	before.change.previous = last_child(*parent);
	auto &added{m_source->AddEditorEmpty(*parent, name, eu07m::local_transform(m_model, index))};
	m_submodels.insert(m_submodels.begin() + index, &added);
	m_boxes.emplace(m_boxes.begin() + index, std::nullopt);
	before.change.what = tree_change::kind::added;
	before.change.index = index;
	before.change.submodel = &added;
	before.change.parent = parent;
	push_change(std::move(before));
	m_before = take(false);
	select(index);
	m_scrolltoselected = true;
	m_message = std::vformat(STR("Added the empty point {}. Drag parts onto it in the list to hang them on it"), std::make_format_args(name));
	return index;
}

std::optional<std::uint32_t> eu07m_model_panel::copyPart(std::uint32_t const Node)
{
	if (auto const fault{copyFault(Node)}; fault.has_value())
	{
		m_message = *fault;
		return std::nullopt;
	}
	restPoses();
	auto before{take(true)};
	auto const end{m_model.nodes[Node].subtree_end};
	auto const parent{m_model.nodes[Node].parent};
	auto *holder{m_submodels[static_cast<std::size_t>(parent)]};
	before.change.previous = last_child(*holder);
	// the copies go after the parts copied, under the same parent: the nodes copied keep their places
	std::unordered_map<std::uint32_t, std::uint32_t> made;
	std::vector<TSubModel *> parts;
	for (auto idx{Node}; idx < end; ++idx)
	{
		auto const above{idx == Node ? parent : static_cast<std::int32_t>(made.at(static_cast<std::uint32_t>(m_model.nodes[idx].parent)))};
		auto const local{eu07m::local_transform(m_model, idx)};
		auto const name{freeName(nameOf(idx) + "_copy")};
		auto record{m_model.nodes[idx]};
		record.name = m_model.intern(name);
		record.component_first = 0;
		record.component_count = 0;
		record.flags &= ~(eu07m::node_flags::matrix | eu07m::node_flags::no_transform);
		eu07m::set_transform(record, local);
		auto const light{lightPayload(idx)};
		auto const at{eu07m::insert_node(m_model, above, record)};
		if (m_model.nodes[at].mesh >= 0)
		{
			m_model.nodes[at].mesh = duplicate_mesh(m_model, m_model.nodes[at].mesh, at);
		}
		if (light.has_value())
		{
			std::vector<std::byte> data(sizeof(*light));
			std::memcpy(data.data(), &*light, sizeof(*light));
			eu07m::add_component(m_model, eu07m::component::light, eu07m::target_kind::node, at, data);
		}
		auto const *source{m_submodels[idx]};
		auto *liveParent{idx == Node ? holder : m_submodels[made.at(static_cast<std::uint32_t>(m_model.nodes[idx].parent))]};
		auto &copy{m_source->AddEditorCopy(*liveParent, *source, name, local)};
		m_submodels.insert(m_submodels.begin() + at, &copy);
		copies[&copy] = source;
		if (auto const look{looks.find(source)}; look != looks.end())
		{
			looks[&copy] = look->second;
		}
		made[idx] = at;
		parts.push_back(&copy);
	}
	if (false == m_model.bounds.empty())
	{
		eu07m::compute_bounds(m_model);
	}
	m_boxes.clear();
	for (std::uint32_t idx = 0; idx < m_model.nodes.size(); ++idx)
	{
		m_boxes.push_back(node_box(m_model, idx));
	}
	auto const index{made.at(Node)};
	before.change.what = tree_change::kind::added;
	before.change.index = index;
	before.change.submodel = parts.front();
	before.change.parent = holder;
	before.change.subtree = parts;
	push_change(std::move(before));
	m_before = take(false);
	for (std::uint32_t idx = 0; idx < m_model.components.size(); ++idx)
	{
		show_change(idx);
	}
	select(index);
	m_scrolltoselected = true;
	auto const name{nameOf(index)};
	m_message = std::vformat(STR("Copied as {}, in the same place. Drag the arrows in the view to move it"), std::make_format_args(name));
	return index;
}

bool eu07m_model_panel::pivotTo(std::uint32_t const Node, std::uint32_t const Other)
{
	if ((Other >= m_model.nodes.size()) || (Other == Node) || (false == canPivot(Node)))
	{
		m_message = STR("The pivot of this part can't be moved there");
		return false;
	}
	auto const world{eu07m::model_transforms(m_model)};
	auto const offset{glm::vec3{glm::inverse(world[Node]) * world[Other] * glm::vec4{0.f, 0.f, 0.f, 1.f}}};
	changed();
	if (false == movePivot(Node, offset))
	{
		return false;
	}
	auto const name{part_name(Other)};
	m_message = std::vformat(STR("The pivot is at the origin of {} now"), std::make_format_args(name));
	return true;
}

void eu07m_model_panel::treeDragDrop(std::uint32_t const Index)
{
	if (ImGui::BeginDragDropSource())
	{
		ImGui::SetDragDropPayload("EU07M_NODE", &Index, sizeof(Index));
		ImGui::TextUnformatted(part_name(Index).c_str());
		ImGui::TextDisabled("%s", STR_C("Drop it on the part it is to hang on"));
		ImGui::EndDragDropSource();
	}
	if (false == ImGui::BeginDragDropTarget())
	{
		return;
	}
	if (auto const *payload{ImGui::AcceptDragDropPayload("EU07M_NODE")}; (payload != nullptr) && (payload->DataSize == sizeof(std::uint32_t)))
	{
		std::uint32_t node{0};
		std::memcpy(&node, payload->Data, sizeof(node));
		dropped = std::pair{node, Index};
	}
	ImGui::EndDragDropTarget();
}

void eu07m_model_panel::renderTree(std::uint32_t const Index)
{
	ImGui::SeparatorText(STR_C("Tree"));
	renderParent(Index);
	auto const holds{canHoldLight(Index)};
	ImGui::BeginDisabled(false == holds);
	if (ImGui::Button(STR_C("+ Empty point")))
	{
		addEmpty(Index);
	}
	ImGui::EndDisabled();
	if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
	{
		ImGui::SetTooltip("%s", holds ? STR_C("A point with nothing to see, where this part is placed: the parts hung on it move with it, as a group")
		                              : STR_C("The file can't name this part as the one a new part hangs on: another part has its name, or it isn't written in the files read"));
	}
	ImGui::SameLine();
	auto const fault{copyFault(Index)};
	ImGui::BeginDisabled(fault.has_value());
	if (ImGui::Button(STR_C("Copy")))
	{
		copyPart(Index);
	}
	ImGui::EndDisabled();
	if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
	{
		ImGui::SetTooltip("%s", fault.has_value() ? fault->c_str() : STR_C("A copy of the part with the parts hung on it, in the same place beside it: move it then"));
	}
}

void eu07m_model_panel::renderParent(std::uint32_t const Index)
{
	auto const parent{m_model.nodes[Index].parent};
	auto const shown{parent >= 0 ? part_name(static_cast<std::uint32_t>(parent)) : std::string{STR("the top of the model")}};
	std::optional<std::uint32_t> chosen;
	if (ImGui::BeginCombo(STR_C("Hangs on"), shown.c_str()))
	{
		for (std::uint32_t idx = 0; idx < m_model.nodes.size(); ++idx)
		{
			if (moveFault(Index, idx).has_value())
			{
				continue;
			}
			auto const label{std::format("{}##hang{}", part_name(idx), idx)};
			if (ImGui::Selectable(label.c_str(), false))
			{
				chosen = idx;
			}
		}
		ImGui::EndCombo();
	}
	if (ImGui::IsItemHovered())
	{
		ImGui::SetTooltip("%s", STR_C("The part it hangs on and moves with; it stays where it is in the world. A part dragged in the list of all the parts onto another one hangs on it too"));
	}
	if (chosen.has_value())
	{
		reparentNode(Index, *chosen);
	}
}

std::optional<std::string> eu07m_model_panel::EmptyForTest()
{
	if ((m_selected < 0) || (m_selected >= static_cast<std::int64_t>(m_model.nodes.size())))
	{
		return std::nullopt;
	}
	auto const index{addEmpty(static_cast<std::uint32_t>(m_selected))};
	return index.has_value() ? std::optional{nameOf(*index)} : std::nullopt;
}

std::optional<std::string> eu07m_model_panel::CopyForTest()
{
	if ((m_selected < 0) || (m_selected >= static_cast<std::int64_t>(m_model.nodes.size())))
	{
		return std::nullopt;
	}
	auto const index{copyPart(static_cast<std::uint32_t>(m_selected))};
	return index.has_value() ? std::optional{nameOf(*index)} : std::nullopt;
}

bool eu07m_model_panel::ParentForTest(std::string_view const Name)
{
	auto const nodes{eu07m::find_nodes(m_model, Name)};
	return (m_selected >= 0) && (false == nodes.empty()) && reparentNode(static_cast<std::uint32_t>(m_selected), nodes.front());
}

bool eu07m_model_panel::PivotToForTest(std::string_view const Name)
{
	auto const nodes{eu07m::find_nodes(m_model, Name)};
	return (m_selected >= 0) && (false == nodes.empty()) && pivotTo(static_cast<std::uint32_t>(m_selected), nodes.front());
}

std::string eu07m_model_panel::TreeForTest() const
{
	std::string text;
	for (std::uint32_t idx = 0; (idx < m_model.nodes.size()) && (idx < m_submodels.size()); ++idx)
	{
		auto const parent{m_model.nodes[idx].parent};
		auto const *part{m_submodels[idx]};
		text += std::format("{}<{}|{}<{}; ", nameOf(idx), parent >= 0 ? nameOf(static_cast<std::uint32_t>(parent)) : std::string{"none"}, part->pName,
		                    part->Parent != nullptr ? part->Parent->pName : std::string{"none"});
	}
	return text;
}

std::optional<std::vector<std::pair<std::string, std::string>>> eu07m_model_panel::SavedTextsForTest()
{
	std::vector<std::pair<std::size_t, std::string>> written;
	if (m_path.empty() || t3dFiles.empty() || (false == savedTexts(written)))
	{
		return std::nullopt;
	}
	std::vector<std::pair<std::string, std::string>> texts;
	for (auto &[file, text] : written)
	{
		texts.emplace_back(t3dFiles[file].name, std::move(text));
	}
	return texts;
}

void eu07m_model_panel::place_light(glm::dvec3 const &Point, std::optional<std::uint32_t> const Part)
{
	auto const spot{m_placing.value_or(false)};
	m_placing.reset();
	// on the part of the lighting clicked or nearest (lightingParent()), so that it shines when the game lights that up; on the part
	// clicked in a model without lighting. a light clicked gets one beside it rather than under it
	auto parent{Part.value_or(0u)};
	if (light_of(parent).has_value() && (m_model.nodes[parent].parent >= 0))
	{
		parent = static_cast<std::uint32_t>(m_model.nodes[parent].parent);
	}
	if (auto const lamp{lightingParent(Part, Point)}; lamp.has_value())
	{
		parent = *lamp;
	}
	auto const *target{submodel(parent)};
	auto const where{placement()};
	if ((target == nullptr) || (false == where.has_value()))
	{
		return;
	}
	auto const inverse{glm::inverse(*where * model_space(*target))};
	glm::vec3 const position{point_of(inverse, Point)};
	// a spot shines back where it was clicked from
	auto const towards{glm::dvec3{inverse * glm::dvec4{glm::dvec3{Global.pCamera.Pos} - Point, 0.0}}};
	auto const rotation{glm::length(towards) > 1e-6 ? aim(glm::normalize(glm::vec3{towards})) : glm::quat{1.f, 0.f, 0.f, 0.f}};
	add_light(parent, position, rotation, spot);
}

bool eu07m_model_panel::pick(scene::basic_node const *Picked)
{
	if ((false == m_active) || m_submodels.empty() || (false == placement().has_value()) || (moves_whole() && (false == m_placing.has_value())))
	{
		return false;
	}
	// a vehicle isn't a node of the scenery: a click on it hits none, or the node behind it
	if (auto const ours{m_target.instance != nullptr ? Picked == m_target.instance : ((Picked == nullptr) || hidesNode(*Picked))}; false == ours)
	{
		return false;
	}
	auto const [part, point]{pickHit()};
	lastHit = part;
	lastHitAt = pressAt;
	if (false == point.has_value())
	{
		return m_target.instance != nullptr;
	}
	if ((m_target.vehicle != nullptr) && (false == part.has_value()))
	{
		return false;
	}
	if (m_placing.has_value())
	{
		place_light(*point, part);
		return true;
	}
	if (false == part.has_value())
	{
		return true;
	}
	// grabbed to be dragged: the part which moves in the game, the clicked one or the one it hangs on
	auto const moving{Animating() ? movingPart(*part) : std::nullopt};
	select(moving.value_or(*part));
	m_scrolltoselected = true;
	if (false == Animating())
	{
		return true;
	}
	if (false == moving.has_value())
	{
		m_message = STR("This part doesn't move in the game. Only a part which moves can be dragged with Animate.");
		return true;
	}
	// the pick comes a few frames after the press: the drag starts only while the button is still held
	if (ImGui::IsMouseDown(ImGuiMouseButton_Left))
	{
		auto const found{motions.find(*moving)};
		auto const start{found != motions.end() ? found->second : defaultMotion(*moving)};
		if (found == motions.end())
		{
			setMotion(*moving, start);
		}
		poseDrag = PoseDrag{*moving, pressAt.y, start.value};
	}
	return true;
}

bool eu07m_model_panel::remove_selected()
{
	if ((false == m_active) || (m_selected < 0) || (m_selected >= static_cast<std::int64_t>(m_model.nodes.size())))
	{
		return false;
	}
	auto const index{static_cast<std::uint32_t>(m_selected)};
	auto *target{submodel(index)};
	if ((target == nullptr) || (target->Parent == nullptr) || (false == writable(index)) || (false == eu07m::node_removable(m_model, index)))
	{
		return false;
	}
	auto before{take(true)};
	auto *parent{target->Parent};
	auto const name{part_name(index)};
	auto const light{light_of(index).has_value()};
	if (false == eu07m::remove_node(m_model, index))
	{
		return false;
	}
	auto *previous{m_source->UnlinkEditorSubmodel(*target)};
	m_submodels.erase(m_submodels.begin() + index);
	m_boxes.erase(m_boxes.begin() + index);
	before.change = {tree_change::kind::removed, index, target, parent, previous};
	push_change(std::move(before));
	m_before = take(false);
	m_selected = -1;
	m_together.clear();
	m_message = light ? std::vformat(STR("Removed the light {}. Ctrl+Z brings it back"), std::make_format_args(name))
	                  : std::vformat(STR("Removed {}. Ctrl+Z brings it back"), std::make_format_args(name));
	return true;
}

void eu07m_model_panel::fly_to(std::uint32_t const Node) const
{
	auto const where{placement()};
	auto const *target{submodel(Node)};
	if ((focus == nullptr) || (target == nullptr) || (false == where.has_value()))
	{
		return;
	}
	// the node in the model, or the middle of its geometry when it has no offset of its own
	focus(point_of(*where, glm::dvec3{target->offset(0.01f)}), node_focus_radius);
}

void eu07m_model_panel::fly_to_vehicle(TDynamicObject const &Vehicle) const
{
	if (focus != nullptr)
	{
		focus(Vehicle.GetPosition(), std::max(5.0, Vehicle.GetLength() * vehicle_focus));
	}
}

void eu07m_model_panel::save()
{
	if (m_path.empty() || t3dFiles.empty())
	{
		return;
	}
	// every file is made before any is written: a fault leaves them all as they were
	std::vector<std::pair<std::size_t, std::string>> written;
	if (false == savedTexts(written))
	{
		return;
	}
	if (false == writeTexts(written))
	{
		return;
	}
	linkText(true);
	m_dirty = false;
	savedStep = m_undo.size();
	auto const aside{setBinaryAside()};
	m_message = savedMessage(written);
	if (false == aside.empty())
	{
		m_message += ' ';
		m_message += aside;
	}
}

bool eu07m_model_panel::savedTexts(std::vector<std::pair<std::size_t, std::string>> &Written)
{
	std::vector<std::vector<t3d_edit::Edit>> edits(t3dFiles.size());
	std::vector<std::string> appended(t3dFiles.size());
	std::string fault;
	auto const relocated{relocations()};
	auto done{removedEdits(edits, fault)};
	for (std::uint32_t idx = 0; done && (idx < m_model.nodes.size()); ++idx)
	{
		done = nodeEdits(idx, relocated, edits, appended, fault);
	}
	if (false == done)
	{
		m_message = std::vformat(STR("Not saved: {}"), std::make_format_args(fault));
		return false;
	}
	parentEdits(relocated, edits);
	for (std::size_t file = 0; file < t3dFiles.size(); ++file)
	{
		if (appended[file].empty())
		{
			continue;
		}
		// the parts added or copied go at the end of the .t3d of the model, those written again at the end of their file: after the
		// parts they hang on
		auto const &own{t3dFiles[file].text};
		auto const end{own.text.size()};
		edits[file].emplace_back(t3d_edit::Span{end, end}, (own.text.ends_with('\n') ? std::string{} : own.newline) + appended[file]);
	}
	std::ranges::for_each(edits, tidy);
	return editedTexts(edits, Written);
}

bool eu07m_model_panel::writeTexts(std::vector<std::pair<std::size_t, std::string>> const &Written)
{
	// every text is written beside its file before any file is replaced: a file which can't be written leaves them all as they
	// were
	for (auto idx = std::size_t{0}; idx < Written.size(); ++idx)
	{
		if (write_beside(t3dFiles[Written[idx].first].path, Written[idx].second))
		{
			continue;
		}
		for (auto const &[file, text] : std::span{Written}.first(idx))
		{
			std::error_code error;
			std::filesystem::remove(temporary_of(t3dFiles[file].path), error);
		}
		auto const name{std::filesystem::path{t3dFiles[Written[idx].first].path}.filename().string()};
		m_message = std::vformat(STR("Not saved: {} can't be written"), std::make_format_args(name));
		return false;
	}
	std::vector<std::string> placed;
	std::optional<std::size_t> failed;
	for (auto const &[file, text] : Written)
	{
		if (failed.has_value())
		{
			std::error_code error;
			std::filesystem::remove(temporary_of(t3dFiles[file].path), error);
			continue;
		}
		if (false == put_in_place(t3dFiles[file].path))
		{
			failed = file;
			continue;
		}
		// what the file holds now is where the next save starts from
		std::string error;
		t3d_edit::Parse(text, t3dFiles[file].text, error);
		pivotsWritten(file);
		placed.push_back(t3dFiles[file].name);
	}
	if (false == failed.has_value())
	{
		return true;
	}
	auto const name{std::filesystem::path{t3dFiles[*failed].path}.filename().string()};
	if (placed.empty())
	{
		m_message = std::vformat(STR("Not saved: {} can't be written"), std::make_format_args(name));
		return false;
	}
	// a file taken by another program in the meantime: those replaced before it hold the change, the rest is saved by the next save
	linkText(true);
	std::string list;
	for (auto const &file : placed)
	{
		list += list.empty() ? file : ", " + file;
	}
	m_message = std::vformat(STR("Saved in part: {} can't be written, the files before it are: {}"), std::make_format_args(name, list));
	return false;
}

bool eu07m_model_panel::nodeEdits(std::uint32_t const Node, std::vector<bool> const &Relocated, std::vector<std::vector<t3d_edit::Edit>> &Edits, std::vector<std::string> &Appended,
                                  std::string &Fault) const
{
	auto const &node{m_model.nodes[Node]};
	auto const found{t3dLinks.find(m_submodels[Node])};
	if (found == t3dLinks.end())
	{
		if (auto const copy{copies.find(m_submodels[Node])}; copy != copies.end())
		{
			return copyText(Node, copy->second, Appended.front(), Fault);
		}
		return addedText(Node, Appended.front(), Fault);
	}
	auto const &link{found->second};
	auto const local{eu07m::local_transform(m_model, Node)};
	auto const moved{different(local, link.local) || reparented(Node)};
	auto const ranged{(node.range_min_sq != link.rangeMinSq) || (node.range_max_sq != link.rangeMaxSq)};
	auto const lit{false == same_light(lightPayload(Node), link.light)};
	auto const pivot{shift_of(pivotShift, m_submodels[Node]) - shift_of(savedPivots, m_submodels[Node])};
	auto const relocated{Relocated[Node]};
	if ((false == moved) && (false == ranged) && (false == lit) && (glm::length(pivot) <= 0.f) && (false == textChanged(Node)) && (false == reparented(Node)) && (false == relocated))
	{
		return true;
	}
	if (false == writable(Node))
	{
		auto const name{part_name(Node)};
		Fault = std::vformat(STR("{} isn't written in the .t3d or the files it includes, so its change can't be saved"), std::make_format_args(name));
		return false;
	}
	auto const &file{t3dFiles[link.file]};
	auto const &record{file.text.submodels[*link.record]};
	std::vector<t3d_edit::Edit> changes;
	if (false == recordEdits(Node, link, record, false, changes, Fault))
	{
		return false;
	}
	lookEdits(Node, record, file.text.submodels, *link.record, changes);
	if (false == relocated)
	{
		std::ranges::move(changes, std::back_inserter(Edits[link.file]));
		return true;
	}
	// hung on a part its file writes after it: taken out where it is and written again at the end of the file, after that part
	changes.emplace_back(record.parentSpan, nameOf(static_cast<std::uint32_t>(node.parent)));
	Edits[link.file].emplace_back(record.whole, std::string{});
	return appendRecord(file.text, record, std::move(changes), Edits[link.file], Appended[link.file], Fault);
}

bool eu07m_model_panel::recordEdits(std::uint32_t const Node, T3dLink const &Link, t3d_edit::Submodel const &Record, bool const Copy, std::vector<t3d_edit::Edit> &Changes,
                                    std::string &Fault) const
{
	auto const &node{m_model.nodes[Node]};
	auto const local{eu07m::local_transform(m_model, Node)};
	if (auto const whole{Copy || reparented(Node)}; whole || different(local, Link.local))
	{
		// the change of the place is the same in the file: the turn the game gave the axes is taken off it and put back; a part copied or
		// hung on another one has its matrix written whole
		auto const matrix{whole ? fileMatrix(Node) : std::nullopt};
		auto const placed{whole ? matrix.has_value() && matrix_edits(Record, *matrix, Changes) : transform_edits(Record, Link.turned, local * glm::inverse(Link.local), Changes)};
		if (false == placed)
		{
			auto const name{part_name(Node)};
			Fault = std::vformat(STR("the place of {} isn't a number"), std::make_format_args(name));
			return false;
		}
	}
	if ((node.range_min_sq != Link.rangeMinSq) || (node.range_max_sq != Link.rangeMaxSq))
	{
		std::ranges::move(t3d_edit::RangeEdits(Record, node.range_min_sq, node.range_max_sq), std::back_inserter(Changes));
	}
	if (auto const light{lightPayload(Node)}; light.has_value() && (false == same_light(light, Link.light)))
	{
		std::ranges::move(t3d_edit::LightEdits(Record, t3d_light(*light, &Record.settings), t3dFiles[Link.file].text.newline), std::back_inserter(Changes));
	}
	if (Copy)
	{
		// its own name, under the part it hangs on, with the look it has
		if (auto const look{looks.find(m_submodels[Node])}; look != looks.end())
		{
			std::ranges::move(t3d_edit::LookEdits(Record, look->second), std::back_inserter(Changes));
		}
		Changes.emplace_back(Record.nameSpan, nameOf(Node));
		Changes.emplace_back(Record.parentSpan, nameOf(static_cast<std::uint32_t>(node.parent)));
		return true;
	}
	auto const pivot{shift_of(pivotShift, m_submodels[Node]) - shift_of(savedPivots, m_submodels[Node])};
	if (glm::length(pivot) <= 0.f)
	{
		return true;
	}
	if (false == Record.geometry)
	{
		auto const name{part_name(Node)};
		Fault = std::vformat(STR("the vertices of {} can't be read in its file, so its pivot can't be saved"), std::make_format_args(name));
		return false;
	}
	// the vertices go the other way than the pivot; where the game turned them, they're turned back to the axes of the file
	auto const turn{Link.turnsChildren ? t3d_edit::AxesTurn() : glm::mat4{1.f}};
	std::ranges::move(t3d_edit::PositionEdits(Record, glm::vec3{turn * glm::vec4{-pivot, 0.f}}), std::back_inserter(Changes));
	return true;
}

bool eu07m_model_panel::addedText(std::uint32_t const Node, std::string &Appended, std::string &Fault) const
{
	auto const &node{m_model.nodes[Node]};
	auto const light{lightPayload(Node)};
	// a light or an empty point added here, written whole under its parent
	if ((node.parent < 0) || (false == canHoldLight(static_cast<std::uint32_t>(node.parent))) || ((false == light.has_value()) && (false == addedEmpty(Node))))
	{
		auto const name{part_name(Node)};
		Fault = std::vformat(STR("{} can't be written into the .t3d"), std::make_format_args(name));
		return false;
	}
	auto const parent{static_cast<std::uint32_t>(node.parent)};
	auto const matrix{fileMatrix(Node)};
	if (false == matrix.has_value())
	{
		auto const name{part_name(Node)};
		Fault = std::vformat(STR("the place of {} isn't a number"), std::make_format_args(name));
		return false;
	}
	auto const &newline{t3dFiles.front().text.newline};
	Appended += light.has_value() ? t3d_edit::LightText(nameOf(parent), nameOf(Node), *matrix, t3d_light(*light, nullptr), newline)
	                              : t3d_edit::EmptyText(nameOf(parent), nameOf(Node), *matrix, newline);
	return true;
}

std::optional<glm::mat4> eu07m_model_panel::vertexSpace(std::uint32_t const Node) const
{
	if (auto const *link{textLink(Node)}; link != nullptr)
	{
		return link->space;
	}
	// a light or an empty point added here: no vertices, its place is its transform
	return (Node < m_submodels.size()) && (false == copies.contains(m_submodels[Node])) ? std::optional{glm::mat4{1.f}} : std::nullopt;
}

std::optional<glm::mat4> eu07m_model_panel::fileMatrix(std::uint32_t const Node) const
{
	auto const parent{m_model.nodes[Node].parent};
	if (parent < 0)
	{
		return std::nullopt;
	}
	// where the file has it, the game has it turned with the whole model: game = turn * file for the part and its parent alike
	auto const above{vertexSpace(static_cast<std::uint32_t>(parent))};
	auto const own{vertexSpace(Node)};
	if ((false == above.has_value()) || (false == own.has_value()))
	{
		return std::nullopt;
	}
	return glm::inverse(*above) * eu07m::local_transform(m_model, Node) * *own;
}

bool eu07m_model_panel::copyText(std::uint32_t const Node, TSubModel const *Source, std::string &Appended, std::string &Fault) const
{
	auto const found{t3dLinks.find(Source)};
	if (auto const parent{m_model.nodes[Node].parent}; (found == t3dLinks.end()) || (false == found->second.record.has_value()) || (parent < 0) || (false == canHoldLight(static_cast<std::uint32_t>(parent))))
	{
		auto const name{part_name(Node)};
		Fault = std::vformat(STR("{} can't be written into the .t3d"), std::make_format_args(name));
		return false;
	}
	// the text of the part copied, from whichever file writes it; the copy goes into the .t3d of the model alone
	auto const &file{t3dFiles[found->second.file]};
	auto const &record{file.text.submodels[*found->second.record]};
	std::vector<t3d_edit::Edit> changes;
	if (false == recordEdits(Node, found->second, record, true, changes, Fault))
	{
		return false;
	}
	std::vector<t3d_edit::Edit> outside;
	return appendRecord(file.text, record, std::move(changes), outside, Appended, Fault);
}

bool eu07m_model_panel::appendRecord(t3d_edit::Document const &File, t3d_edit::Submodel const &Record, std::vector<t3d_edit::Edit> Changes, std::vector<t3d_edit::Edit> &Outside, std::string &Appended,
                                     std::string &Fault) const
{
	std::vector<t3d_edit::Edit> inside;
	for (auto &change : Changes)
	{
		auto &into{(change.where.begin >= Record.whole.begin) && (change.where.end <= Record.whole.end) ? inside : Outside};
		into.push_back(std::move(change));
	}
	std::string text;
	if (false == t3d_edit::RecordText(File.text, Record, std::move(inside), File.newline, text))
	{
		Fault = STR("the changes overlap in the file");
		return false;
	}
	Appended += text;
	return true;
}

bool eu07m_model_panel::reparented(std::uint32_t const Node) const
{
	auto const found{t3dLinks.find(m_submodels[Node])};
	if (found == t3dLinks.end())
	{
		return false;
	}
	auto const parent{m_model.nodes[Node].parent};
	return found->second.parent != (parent >= 0 ? m_submodels[static_cast<std::size_t>(parent)] : nullptr);
}

std::vector<bool> eu07m_model_panel::relocations() const
{
	std::vector<bool> result(m_model.nodes.size(), false);
	for (std::uint32_t idx = 0; idx < result.size(); ++idx)
	{
		if (result[idx] || (false == reparented(idx)) || (m_model.nodes[idx].parent < 0))
		{
			continue;
		}
		// the parent is written before it, in the same file, or it is written again after it
		auto const &link{t3dLinks.at(m_submodels[idx])};
		if (auto const above{t3dLinks.find(m_submodels[static_cast<std::size_t>(m_model.nodes[idx].parent)])}; (above != t3dLinks.end()) && above->second.record.has_value() && link.record.has_value() && (above->second.file == link.file) && (*above->second.record < *link.record))
		{
			continue;
		}
		std::fill(result.begin() + idx, result.begin() + m_model.nodes[idx].subtree_end, true);
	}
	return result;
}

void eu07m_model_panel::parentEdits(std::vector<bool> const &Relocated, std::vector<std::vector<t3d_edit::Edit>> &Edits) const
{
	for (std::uint32_t idx = 0; idx < m_model.nodes.size(); ++idx)
	{
		if (Relocated[idx] || (false == reparented(idx)))
		{
			continue;
		}
		auto const &link{t3dLinks.at(m_submodels[idx])};
		if (link.record.has_value())
		{
			Edits[link.file].emplace_back(t3dFiles[link.file].text.submodels[*link.record].parentSpan, nameOf(static_cast<std::uint32_t>(m_model.nodes[idx].parent)));
		}
	}
}

bool eu07m_model_panel::removedEdits(std::vector<std::vector<t3d_edit::Edit>> &Edits, std::string &Fault) const
{
	for (auto const &[part, link] : t3dLinks)
	{
		if (std::ranges::find(m_submodels, part) != m_submodels.end())
		{
			continue;
		}
		if (false == link.record.has_value())
		{
			Fault = STR("a part taken out isn't written in the .t3d or the files it includes");
			return false;
		}
		Edits[link.file].emplace_back(t3dFiles[link.file].text.submodels[*link.record].whole, std::string{});
	}
	return true;
}

std::optional<std::size_t> eu07m_model_panel::fileOf(std::uint32_t const Node) const
{
	if (Node >= m_submodels.size())
	{
		return std::nullopt;
	}
	auto const found{t3dLinks.find(m_submodels[Node])};
	if ((found == t3dLinks.end()) || (false == found->second.record.has_value()))
	{
		return std::nullopt;
	}
	return found->second.file;
}

void eu07m_model_panel::renderSource(std::uint32_t const Node)
{
	auto const file{fileOf(Node)};
	if ((false == file.has_value()) || (*file == 0))
	{
		return;
	}
	auto const &name{t3dFiles[*file].name};
	ImGui::TextWrapped("%s", std::vformat(STR("From the file {}, which the .t3d of the model includes. A change of this part is saved into that file."), std::make_format_args(name)).c_str());
	// the models of the game read once, on a thread of their own, the first time a part of a file included is picked
	includeIndex.Start(std::filesystem::current_path(), {std::filesystem::path{"dynamic"}, std::filesystem::path{"models"}});
	if (false == includeIndex.Ready())
	{
		auto const read{includeIndex.FilesRead()};
		auto const found{includeIndex.FilesFound()};
		ImGui::TextDisabled("%s", std::vformat(STR("Counting the models which include it: {} of {} files read"), std::make_format_args(read, found)).c_str());
		return;
	}
	auto const users{includeIndex.Users(name)};
	auto const count{users.size()};
	ImGui::PushStyleColor(ImGuiCol_Text, warning_colour);
	ImGui::TextWrapped("%s", std::vformat(STR("The number of .t3d files which include it, directly or through other files: {}. A change saved here changes all of them."), std::make_format_args(count)).c_str());
	ImGui::PopStyleColor();
	if ((count > 0) && ImGui::TreeNode(STR_C("Which files")))
	{
		for (auto const &user : users)
		{
			ImGui::TextUnformatted(user.c_str());
		}
		ImGui::TreePop();
	}
}

bool eu07m_model_panel::editedTexts(std::vector<std::vector<t3d_edit::Edit>> const &Edits, std::vector<std::pair<std::size_t, std::string>> &Written)
{
	// with no change at all the .t3d of the model is written as it was, as a save always did
	auto const unchanged{std::ranges::all_of(Edits, [](std::vector<t3d_edit::Edit> const &Changes) { return Changes.empty(); })};
	for (std::size_t file = 0; file < t3dFiles.size(); ++file)
	{
		if (Edits[file].empty() && ((file > 0) || (false == unchanged)))
		{
			continue;
		}
		// a file changed on the disk since it was read isn't written over: that change would be lost
		if (auto const disk{whole_file(t3dFiles[file].path)}; (false == disk.has_value()) || (*disk != t3dFiles[file].text.text))
		{
			auto const name{std::filesystem::path{t3dFiles[file].path}.filename().string()};
			m_message = std::vformat(STR("Not saved: {} was changed on the disk since the model was opened here. Open the model again to see that change."), std::make_format_args(name));
			return false;
		}
		std::string text;
		if (false == t3d_edit::Apply(t3dFiles[file].text.text, Edits[file], text))
		{
			auto const overlap{std::string{STR("the changes overlap in the file")}};
			m_message = std::vformat(STR("Not saved: {}"), std::make_format_args(overlap));
			return false;
		}
		Written.emplace_back(file, std::move(text));
	}
	return true;
}

std::string eu07m_model_panel::savedMessage(std::vector<std::pair<std::size_t, std::string>> const &Written) const
{
	auto const own{std::ranges::any_of(Written, [](std::pair<std::size_t, std::string> const &File) { return File.first == 0; })};
	std::string message{own ? STR("Saved into the .t3d. The game shows the change when it loads the model again, the next time the scenery is opened.")
	                        : STR("Saved. The game shows the change when it loads the model again, the next time the scenery is opened.")};
	for (auto const &[file, text] : Written)
	{
		if (file == 0)
		{
			continue;
		}
		auto const &name{t3dFiles[file].name};
		message += ' ';
		if (includeIndex.Ready())
		{
			auto const count{includeIndex.Users(name).size()};
			message += std::vformat(STR("Written into {} too, which this many .t3d files include: {}."), std::make_format_args(name, count));
		}
		else
		{
			message += std::vformat(STR("Written into {} too: every model which includes it changes with it."), std::make_format_args(name));
		}
	}
	if (std::ranges::any_of(Written, [](std::pair<std::size_t, std::string> const &File) { return File.first != 0; }))
	{
		// only the .e3d of the model edited is set aside (setBinaryAside)
		message += ' ';
		message += STR("A model with an .e3d of its own beside its .t3d keeps loading the old version from it, till that .e3d is made anew or moved away.");
	}
	return message;
}

bool eu07m_model_panel::writable(std::uint32_t const Node) const
{
	if (Node >= m_submodels.size())
	{
		return false;
	}
	if (auto const *link{textLink(Node)}; link != nullptr)
	{
		return link->record.has_value() && link->axesKnown;
	}
	// a light or an empty point added here, on a part the file can name
	auto const parent{m_model.nodes[Node].parent};
	return (parent >= 0) && canHoldLight(static_cast<std::uint32_t>(parent));
}

bool eu07m_model_panel::canHoldLight(std::uint32_t const Node) const
{
	if (Node >= m_submodels.size())
	{
		return false;
	}
	// the light names its parent; the game takes the first part of the name it finds, so the name is to be the only one
	auto const name{lowered(nameOf(Node))};
	if (auto const same{std::ranges::count_if(std::views::iota(std::uint32_t{0}, static_cast<std::uint32_t>(m_model.nodes.size())),
	                                          [this, &name](std::uint32_t const Other) { return lowered(nameOf(Other)) == name; })};
	    name.empty() || (same != 1))
	{
		return false;
	}
	auto const *link{textLink(Node)};
	if (link == nullptr)
	{
		// an empty point added here holds what the part it hangs on can
		auto const parent{m_model.nodes[Node].parent};
		return addedEmpty(Node) && (parent >= 0) && canHoldLight(static_cast<std::uint32_t>(parent));
	}
	auto const animated{(m_submodels[Node]->Flags() & 0x4000) != 0};
	return link->axesKnown && ((false == link->turned) || animated || link->record.has_value());
}

eu07m_model_panel::T3dLink const *eu07m_model_panel::textLink(std::uint32_t const Node) const
{
	if (Node >= m_submodels.size())
	{
		return nullptr;
	}
	if (auto const found{t3dLinks.find(m_submodels[Node])}; found != t3dLinks.end())
	{
		return &found->second;
	}
	if (auto const copy{copies.find(m_submodels[Node])}; copy != copies.end())
	{
		if (auto const source{t3dLinks.find(copy->second)}; source != t3dLinks.end())
		{
			return &source->second;
		}
	}
	return nullptr;
}

bool eu07m_model_panel::addedEmpty(std::uint32_t const Node) const
{
	return (Node < m_submodels.size()) && (textLink(Node) == nullptr) && (m_model.nodes[Node].mesh < 0) && (false == light_of(Node).has_value());
}

std::string eu07m_model_panel::freeName(std::string const &Base) const
{
	auto const taken = [this](std::string const &Name) {
		auto const wanted{lowered(Name)};
		return std::ranges::any_of(std::views::iota(std::uint32_t{0}, static_cast<std::uint32_t>(m_model.nodes.size())), [this, &wanted](std::uint32_t const Node) { return lowered(nameOf(Node)) == wanted; });
	};
	auto name{Base};
	int number{2};
	while (taken(name))
	{
		name = std::format("{}_{}", Base, number);
		++number;
	}
	return name;
}

std::optional<eu07m::payload::light> eu07m_model_panel::lightPayload(std::uint32_t const Node) const
{
	auto const component{light_of(Node)};
	if (false == component.has_value())
	{
		return std::nullopt;
	}
	auto const &record{m_model.components[*component]};
	if ((record.data_size < sizeof(payload::light)) || (std::size_t{record.data_offset} + sizeof(payload::light) > m_model.component_data.size()))
	{
		return std::nullopt;
	}
	payload::light light;
	std::memcpy(&light, m_model.component_data.data() + record.data_offset, sizeof(light));
	return light;
}

std::string eu07m_model_panel::setBinaryAside() const
{
	// the game loads the .e3d in place of the .t3d when it finds one, unless it's told to take the text first
	if (Global.priorityLoadText3D || (m_source == nullptr))
	{
		return {};
	}
	std::filesystem::path const binary{FileCased(m_source->NameGet() + ".e3d")};
	if (binary.empty())
	{
		return {};
	}
	auto const name{binary.filename().string()};
	auto backup{binary};
	backup += ".bak";
	std::error_code error;
	std::filesystem::rename(binary, backup, error);
	if (error)
	{
		return std::vformat(STR("The game still loads the old {} in its place: delete it, or rename it, to see the change."), std::make_format_args(name));
	}
	return std::vformat(STR("The old {0} was renamed to {0}.bak, so that the game loads the .t3d."), std::make_format_args(name));
}

namespace
{
// the direction of the axis of the part in the model, unit; none for a degenerate transform
std::optional<glm::dvec3> axis_direction(glm::dmat4 const &Space, int const Axis)
{
	glm::dvec3 const direction{Space[Axis]};
	if (glm::length(direction) <= 1e-9)
	{
		return std::nullopt;
	}
	return glm::normalize(direction);
}

// the axis of the part in words: whether it stands up or lies in the model, and the colour it's drawn in at the part (x red,
// y green, z blue, as draw_axes() draws them)
char const *axis_label(glm::dmat4 const &Space, int const Axis)
{
	static std::array<std::array<char const *, 3>, 2> const labels{{{"Vertical (red)", "Vertical (green)", "Vertical (blue)"}, {"Horizontal (red)", "Horizontal (green)", "Horizontal (blue)"}}};
	auto const direction{axis_direction(Space, Axis)};
	auto const upright{direction.has_value() && (std::abs(direction->y) >= 0.7071)};
	return STR_C(labels[upright ? 0 : 1][static_cast<std::size_t>(std::clamp(Axis, 0, 2))]);
}

// the axis of the part which stands most upright in the model: the hinge of a gate or of a door
int upright_axis(glm::dmat4 const &Space)
{
	auto best{1};
	auto most{-1.0};
	for (int axis = 0; axis < 3; ++axis)
	{
		if (auto const direction{axis_direction(Space, axis)}; direction.has_value() && (std::abs(direction->y) > most))
		{
			most = std::abs(direction->y);
			best = axis;
		}
	}
	return best;
}

// how far along the ray it enters the box widened by Margin, from where it starts; none when it misses it. Direction needn't be of
// unit length: the distance is counted in its lengths
std::optional<double> ray_box(glm::dvec3 const &Origin, glm::dvec3 const &Direction, std::pair<glm::vec3, glm::vec3> const &Box, double const Margin)
{
	auto nearest{0.0};
	auto farthest{std::numeric_limits<double>::max()};
	for (int axis = 0; axis < 3; ++axis)
	{
		auto const low{static_cast<double>(Box.first[axis]) - Margin};
		auto const high{static_cast<double>(Box.second[axis]) + Margin};
		if (std::abs(Direction[axis]) < 1e-12)
		{
			// along the slab: inside it all the way, or never
			if ((Origin[axis] < low) || (Origin[axis] > high))
			{
				return std::nullopt;
			}
			continue;
		}
		auto const first{(low - Origin[axis]) / Direction[axis]};
		auto const second{(high - Origin[axis]) / Direction[axis]};
		nearest = std::max(nearest, std::min(first, second));
		farthest = std::min(farthest, std::max(first, second));
		if (nearest > farthest)
		{
			return std::nullopt;
		}
	}
	return nearest;
}

// where the ray meets the triangle, from either face, as the distance along it in the lengths of Direction; none when it misses it
// (Moller and Trumbore)
std::optional<double> ray_triangle(glm::dvec3 const &Origin, glm::dvec3 const &Direction, std::array<glm::dvec3, 3> const &Corners)
{
	auto const edge1{Corners[1] - Corners[0]};
	auto const edge2{Corners[2] - Corners[0]};
	auto const across{glm::cross(Direction, edge2)};
	auto const determinant{glm::dot(edge1, across)};
	if (std::abs(determinant) < 1e-12)
	{
		return std::nullopt;
	}
	auto const toOrigin{Origin - Corners[0]};
	auto const u{glm::dot(toOrigin, across) / determinant};
	if ((u < 0.0) || (u > 1.0))
	{
		return std::nullopt;
	}
	auto const up{glm::cross(toOrigin, edge1)};
	if (auto const v{glm::dot(Direction, up) / determinant}; (v < 0.0) || (u + v > 1.0))
	{
		return std::nullopt;
	}
	auto const distance{glm::dot(edge2, up) / determinant};
	if (distance <= 0.0)
	{
		return std::nullopt;
	}
	return distance;
}

// the position of an element of the primitive, in the space of its node; none past the streams
std::optional<glm::dvec3> element_position(eu07m::model const &Model, eu07m::primitive_record const &Primitive, std::size_t const Element)
{
	auto const element{std::size_t{Primitive.first_index} + Element};
	auto vertex{std::size_t{Primitive.base_vertex}};
	if ((Primitive.flags & eu07m::primitive_flags::indexed) == 0)
	{
		vertex += element;
	}
	else if ((Primitive.flags & eu07m::primitive_flags::index32) != 0)
	{
		if (element >= Model.indices32.size())
		{
			return std::nullopt;
		}
		vertex += Model.indices32[element];
	}
	else
	{
		if (element >= Model.indices16.size())
		{
			return std::nullopt;
		}
		vertex += Model.indices16[element];
	}
	if (vertex >= Model.positions.size())
	{
		return std::nullopt;
	}
	auto const &point{Model.positions[vertex]};
	return glm::dvec3{point[0], point[1], point[2]};
}

// the triangles of a primitive of Count elements, as its topology makes them; none for points and lines
std::size_t triangle_count(eu07m::topology const Topology, std::size_t const Count)
{
	using enum eu07m::topology;
	if (Topology == triangles)
	{
		return Count / 3;
	}
	if (((Topology == triangle_strip) || (Topology == triangle_fan)) && (Count >= 3))
	{
		return Count - 2;
	}
	return 0;
}

// where the ray meets a triangle of the primitive, in the space of its node
std::optional<double> ray_primitive_triangle(eu07m::model const &Model, eu07m::primitive_record const &Primitive, std::size_t const Triangle, glm::dvec3 const &Origin,
                                             glm::dvec3 const &Direction)
{
	auto const topology{static_cast<eu07m::topology>(Primitive.flags & eu07m::primitive_flags::topology_mask)};
	std::array<std::size_t, 3> elements{Triangle * 3, Triangle * 3 + 1, Triangle * 3 + 2};
	if (topology == eu07m::topology::triangle_strip)
	{
		elements = {Triangle, Triangle + 1, Triangle + 2};
	}
	else if (topology == eu07m::topology::triangle_fan)
	{
		elements = {0, Triangle + 1, Triangle + 2};
	}
	std::array<glm::dvec3, 3> corners;
	for (std::size_t corner = 0; corner < 3; ++corner)
	{
		auto const position{element_position(Model, Primitive, elements[corner])};
		if (false == position.has_value())
		{
			return std::nullopt;
		}
		corners[corner] = *position;
	}
	return ray_triangle(Origin, Direction, corners);
}

// where the ray meets the geometry of the node first, in its space. Triangles tells whether the node has any to be met: a node of
// points or lines is hit by its box
struct geometry_hit
{
	bool triangles{false};
	std::optional<double> distance;
};

geometry_hit ray_node(eu07m::model const &Model, std::uint32_t const Node, glm::dvec3 const &Origin, glm::dvec3 const &Direction)
{
	geometry_hit result;
	auto const mesh{Model.nodes[Node].mesh};
	if ((mesh < 0) || (static_cast<std::size_t>(mesh) >= Model.meshes.size()))
	{
		return result;
	}
	auto const &record{Model.meshes[static_cast<std::size_t>(mesh)]};
	auto const last{std::min<std::size_t>(std::size_t{record.primitive_first} + record.primitive_count, Model.primitives.size())};
	for (auto idx = std::size_t{record.primitive_first}; idx < last; ++idx)
	{
		auto const &primitive{Model.primitives[idx]};
		auto const count{triangle_count(static_cast<eu07m::topology>(primitive.flags & eu07m::primitive_flags::topology_mask), primitive.index_count)};
		result.triangles = result.triangles || (count > 0);
		for (std::size_t triangle = 0; triangle < count; ++triangle)
		{
			if (auto const distance{ray_primitive_triangle(Model, primitive, triangle, Origin, Direction)}; distance.has_value() && ((false == result.distance.has_value()) || (*distance < *result.distance)))
			{
				result.distance = distance;
			}
		}
	}
	return result;
}

constexpr float degrees_per_pixel{0.5f};
constexpr float metres_per_pixel{0.005f};
constexpr ImU32 hint_colour{IM_COL32(255, 220, 90, 255)};

// whether the primitive is drawn with the camera right at the model: of the most detailed level, with no node above it shown only from
// some distance on
bool closeUp(eu07m::model const &Model, eu07m::primitive_record const &Primitive)
{
	if ((Primitive.flags & eu07m::primitive_flags::lod_mask) != 0)
		return false;
	auto node{static_cast<std::int64_t>(Primitive.node)};
	while ((node >= 0) && (node < static_cast<std::int64_t>(Model.nodes.size())))
	{
		if (Model.nodes[static_cast<std::size_t>(node)].range_min_sq > 0.f)
			return false;
		node = Model.nodes[static_cast<std::size_t>(node)].parent;
	}
	return true;
}

// a hint beside the cursor, with a dark edge so that it reads on the sky as well as on the ground
void cursor_hint(ImDrawList &List, ImVec2 const Mouse, char const *Text)
{
	ImVec2 const at{Mouse.x + 18.f, Mouse.y + 4.f};
	List.AddText(ImVec2(at.x + 1.f, at.y + 1.f), IM_COL32(0, 0, 0, 200), Text);
	List.AddText(at, hint_colour, Text);
}
} // namespace

namespace
{
using model_facts = eu07m_model_panel::facts;

// the box of a part, in its Space, taken into the box of the model
void addBox(std::optional<model_facts> &Facts, glm::dmat4 const &Space, box const &Box)
{
	auto const &[low, high]{Box};
	for (int corner = 0; corner < 8; ++corner)
	{
		auto const point{point_of(Space, glm::dvec3{(corner & 1) != 0 ? high.x : low.x, (corner & 2) != 0 ? high.y : low.y, (corner & 4) != 0 ? high.z : low.z})};
		if (false == Facts.has_value())
			Facts = model_facts{point, point, 0};
		Facts->low = glm::min(Facts->low, point);
		Facts->high = glm::max(Facts->high, point);
	}
}

std::size_t closeUpTriangles(eu07m::model const &Model)
{
	std::size_t result{0};
	for (auto const &primitive : Model.primitives)
	{
		if (closeUp(Model, primitive))
			result += triangle_count(static_cast<eu07m::topology>(primitive.flags & eu07m::primitive_flags::topology_mask), primitive.index_count);
	}
	return result;
}
} // namespace

std::optional<eu07m_model_panel::facts> eu07m_model_panel::FactsOf(TModel3d &Model)
{
	// the vertices of a streamed model are read when it's drawn; they're wanted here
	Model.pin_geometry();
	std::vector<std::string> faults;
	auto const converted{eu07m::convert(Model, faults)};
	std::vector<TSubModel *> submodels;
	collect_submodels(Model.GetSMRoot(), submodels);
	std::optional<facts> result;
	for (std::uint32_t node = 0; node < converted.nodes.size() && node < submodels.size(); ++node)
	{
		if (auto const bounds{node_box(converted, node)}; bounds.has_value())
			addBox(result, model_space(*submodels[node]), *bounds);
	}
	if (result.has_value())
		result->triangles = closeUpTriangles(converted);
	return result;
}

std::optional<eu07m_model_panel::facts> eu07m_model_panel::Facts() const
{
	std::optional<facts> result;
	for (std::size_t node = 0; node < m_boxes.size() && node < m_submodels.size(); ++node)
	{
		if (false == m_boxes[node].has_value() || m_submodels[node] == nullptr)
			continue;
		addBox(result, posedSpace(*m_submodels[node]), *m_boxes[node]);
	}
	if (result.has_value())
		result->triangles = closeUpTriangles(m_model);
	return result;
}

part_poses *eu07m_model_panel::poseHolder() const
{
	if ((m_target.vehicle != nullptr) && vehicle_exists(m_target.vehicle))
	{
		return &m_target.vehicle->EditorPoses();
	}
	if ((m_target.instance != nullptr) && instance_exists(m_target.instance))
	{
		return &m_target.instance->EditorPoses();
	}
	return nullptr;
}

bool eu07m_model_panel::animatable(std::uint32_t const Node) const
{
	auto const *target{submodel(Node)};
	// a light point has the flag for its glare, not for a movement
	if ((target == nullptr) || ((target->Flags() & 0x4000) == 0) || (target->eType == TP_FREESPOTLIGHT))
	{
		return false;
	}
	// what turns to the camera, the sky and the counters move by rules of their own, not as a part does
	using enum TAnimType;
	auto const kind{target->b_Anim};
	return (kind != at_Billboard) && (kind != at_Sky) && (kind != at_Digital) && (kind != at_DigiClk);
}

std::optional<std::uint32_t> eu07m_model_panel::movingPart(std::uint32_t const Node) const
{
	// the parents come before their children in the nodes
	for (auto node{static_cast<std::int64_t>(Node)}; (node >= 0) && (node < static_cast<std::int64_t>(m_model.nodes.size())); node = m_model.nodes[static_cast<std::size_t>(node)].parent)
	{
		if (animatable(static_cast<std::uint32_t>(node)))
		{
			return static_cast<std::uint32_t>(node);
		}
	}
	return std::nullopt;
}

std::optional<glm::vec3> eu07m_model_panel::gameAxis(std::uint32_t const Node, bool const Slide) const
{
	auto const *target{submodel(Node)};
	if (target == nullptr)
	{
		return std::nullopt;
	}
	auto const &axis{Slide ? target->v_TransVector : target->v_RotateAxis};
	glm::vec3 const direction{axis.x, axis.y, axis.z};
	if (glm::length(direction) <= 1e-6f)
	{
		return std::nullopt;
	}
	return glm::normalize(direction);
}

eu07m_model_panel::Motion eu07m_model_panel::defaultMotion(std::uint32_t const Node) const
{
	Motion result;
	auto const *target{submodel(Node)};
	if (target == nullptr)
	{
		return result;
	}
	using enum TAnimType;
	switch (target->b_Anim)
	{
	case at_Translate:
		result.slide = true;
		break;
	case at_SecondsJump:
	case at_MinutesJump:
	case at_HoursJump:
	case at_Hours24Jump:
	case at_Seconds:
	case at_Minutes:
	case at_Hours:
	case at_Hours24:
	case at_Wind:
		// the hands of a clock, and what the wind sways, turn about their y
		result.axis = 1;
		return result;
	default:
		break;
	}
	if (auto const game{gameAxis(Node, result.slide)}; false == game.has_value())
	{
		// what the game hasn't moved yet: a gate, a door turns about its upright axis most often
		result.axis = upright_axis(model_space(*target));
		return result;
	}
	result.axis = 3;
	// from where the game has it now, when this instance put it there, so that it doesn't jump when it's grabbed
	if (auto const owner{m_target.vehicle != nullptr ? reinterpret_cast<std::uintptr_t>(m_target.vehicle) : reinterpret_cast<std::uintptr_t>(m_target.instance)}; target->iAnimOwner == owner)
	{
		result.value = result.slide ? glm::length(glm::vec3{target->v_TransVector.x, target->v_TransVector.y, target->v_TransVector.z}) : target->f_Angle;
	}
	return result;
}

void eu07m_model_panel::setMotion(std::uint32_t const Node, Motion const &Moved)
{
	auto *target{submodel(Node)};
	auto *holder{poseHolder()};
	if ((target == nullptr) || (holder == nullptr))
	{
		return;
	}
	auto const pose{PartPose(Moved.slide, motionAxis(Node, Moved), Moved.value)};
	holder->Set(*target, pose);
	motions[Node] = Moved;
	if (pose == glm::mat4{1.f})
	{
		posedParts.erase(target);
	}
	else
	{
		posedParts[target] = glm::dmat4{pose};
	}
	// the instance is drawn on its own while a part of it is moved, as one an event animates
	if (m_target.instance != nullptr)
	{
		m_target.instance->draw_alone();
	}
}

glm::vec3 eu07m_model_panel::motionAxis(std::uint32_t const Node, Motion const &Moved) const
{
	if (auto const game{gameAxis(Node, Moved.slide)}; (Moved.axis == 3) && game.has_value())
	{
		return *game;
	}
	glm::vec3 axis{0.f};
	axis[std::clamp(Moved.axis, 0, 2)] = 1.f;
	return axis;
}

void eu07m_model_panel::renderMotionAxis(glm::dmat4 const &Placement) const
{
	if (m_selected < 0)
	{
		return;
	}
	auto const moving{movingPart(static_cast<std::uint32_t>(m_selected))};
	auto const *part{moving.has_value() ? submodel(*moving) : nullptr};
	if (part == nullptr)
	{
		return;
	}
	auto const found{motions.find(*moving)};
	auto const axis{glm::dvec3{motionAxis(*moving, found != motions.end() ? found->second : defaultMotion(*moving))}};
	// the hinge, or the rail it slides on, through the origin of the part and over its size
	auto length{1.0};
	if ((*moving < m_boxes.size()) && m_boxes[*moving].has_value())
	{
		length = std::max(0.5, 0.6 * glm::length(glm::dvec3{m_boxes[*moving]->second - m_boxes[*moving]->first}));
	}
	auto const space{Placement * posedSpace(*part)};
	screen_projection const projection;
	projection.line(ImGui::GetBackgroundDrawList(ImGui::GetMainViewport()), point_of(space, -axis * length), point_of(space, axis * length), hint_colour, 3.f);
}

bool eu07m_model_panel::canPivot(std::uint32_t const Node) const
{
	if ((Node >= m_submodels.size()) || (false == writable(Node)) || ((m_model.nodes[Node].flags & eu07m::node_flags::matrix) != 0))
	{
		return false;
	}
	auto const found{t3dLinks.find(m_submodels[Node])};
	if ((found == t3dLinks.end()) || (false == found->second.record.has_value()))
	{
		return false;
	}
	auto const &link{found->second};
	// a transform the game put into the vertices when it loaded the model (convertmodels) leaves no space of the part to move them in
	if (auto const &record{t3dFiles[link.file].text.submodels[*link.record]}; (false == record.geometry) || ((false == record.identity) && (false == different(link.local, glm::mat4{1.f}))))
	{
		return false;
	}
	// the children move back by as much, so their places are written too
	for (std::uint32_t idx = 0; idx < m_model.nodes.size(); ++idx)
	{
		if ((m_model.nodes[idx].parent == static_cast<std::int32_t>(Node)) && ((false == writable(idx)) || ((m_model.nodes[idx].flags & eu07m::node_flags::matrix) != 0)))
		{
			return false;
		}
	}
	return true;
}

bool eu07m_model_panel::shiftVertices(std::uint32_t const Node, glm::vec3 const &Offset, bool const Held)
{
	if (auto *target{submodel(Node)}; (target == nullptr) || (m_source == nullptr) || (false == m_source->ShiftEditorVertices(*target, Offset)))
	{
		return false;
	}
	if (Held)
	{
		shift_mesh(m_model, Node, Offset);
	}
	if (Node < m_boxes.size())
	{
		m_boxes[Node] = node_box(m_model, Node);
	}
	return true;
}

bool eu07m_model_panel::movePivot(std::uint32_t const Node, glm::vec3 const &Offset)
{
	if ((false == canPivot(Node)) || (false == shiftVertices(Node, -Offset, true)))
	{
		m_message = STR("The pivot of this part can't be moved: the game doesn't keep its vertices to change, or the file doesn't write them so that they can be.");
		return false;
	}
	pivotShift[m_submodels[Node]] += Offset;
	// the transform goes to the pivot and the children come back by as much, so that nothing moves where it's drawn
	eu07m::set_transform(m_model.nodes[Node], eu07m::local_transform(m_model, Node) * glm::translate(glm::mat4{1.f}, Offset));
	moved(Node);
	for (std::uint32_t idx = 0; idx < m_model.nodes.size(); ++idx)
	{
		if (m_model.nodes[idx].parent != static_cast<std::int32_t>(Node))
		{
			continue;
		}
		eu07m::set_transform(m_model.nodes[idx], glm::translate(glm::mat4{1.f}, -Offset) * eu07m::local_transform(m_model, idx));
		moved(idx);
	}
	return true;
}

void eu07m_model_panel::pivotsWritten(std::size_t const File)
{
	for (auto const &[part, link] : t3dLinks)
	{
		if (link.record.has_value() && (link.file == File))
		{
			savedPivots[part] = shift_of(pivotShift, part);
		}
	}
}

void eu07m_model_panel::renderPivot(std::uint32_t const Index)
{
	if (false == canPivot(Index))
	{
		ImGui::TextDisabled("%s", STR_C("The pivot of this part can't be moved here: its vertices aren't written in its file so that they can be changed."));
		return;
	}
	ImGui::TextWrapped("%s", STR_C("The arrows in the view move the pivot, the point the part turns about in the game; the part stays where it is. Its vertices are written anew on Save."));
	if (ImGui::Button(STR_C("Pivot to centre")) && (Index < m_boxes.size()) && m_boxes[Index].has_value())
	{
		changed();
		movePivot(Index, 0.5f * (m_boxes[Index]->first + m_boxes[Index]->second));
	}
	// a part of the list dropped here: the pivot goes to its origin, as a hinge marked by an empty point
	ImGui::SameLine();
	ImGui::Button(STR_C("Drop a part here"));
	if (ImGui::IsItemHovered())
	{
		ImGui::SetTooltip("%s", STR_C("The pivot goes to the origin of the part dropped here"));
	}
	if (ImGui::BeginDragDropTarget())
	{
		if (auto const *payload{ImGui::AcceptDragDropPayload("EU07M_NODE")}; (payload != nullptr) && (payload->DataSize == sizeof(std::uint32_t)))
		{
			std::uint32_t other{0};
			std::memcpy(&other, payload->Data, sizeof(other));
			pivotTo(Index, other);
		}
		ImGui::EndDragDropTarget();
	}
	if (ImGui::IsItemHovered())
	{
		ImGui::SetTooltip("%s", STR_C("Drag a part from the list of all the parts onto this button: the pivot moves to the point that part is placed at"));
	}
}

void eu07m_model_panel::renderLamps()
{
	auto *const instance{m_target.instance};
	if ((instance == nullptr) || (instance->iNumLights <= 0))
	{
		return;
	}
	ImGui::SeparatorText(STR_C("Lamps of the model"));
	ImGui::SameLine();
	ImGui::TextDisabled("(?)");
	if (ImGui::IsItemHovered())
	{
		ImGui::SetTooltip("%s", STR_C("The parts lit and dark (Light_On## and Light_Off##), as the scenery sets them at the start and the events change them. A state picked here is shown only, till it's made the default of the model in the scenery."));
	}
	for (int idx = 0; idx < instance->iNumLights; ++idx)
	{
		renderLamp(instance, idx);
	}
	if (lampDefaults.empty())
	{
		return;
	}
	// the states picked are shown only: kept in the scenery, or given up
	if (ImGui::Button(STR_C("Keep")) && (set_default_lamps != nullptr) && set_default_lamps(*instance, lampDefaults))
	{
		lampDefaults.clear();
	}
	if (ImGui::IsItemHovered())
	{
		ImGui::SetTooltip("%s", STR_C("The model starts with these states in the scenery: they're saved with it (its lights), Ctrl+Z takes it back"));
	}
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Revert")))
	{
		restoreLamps();
	}
	hint(STR_C("Lamps marked * are only shown. Keep writes them with the scenery when it's saved."));
}

void eu07m_model_panel::renderLamp(TAnimModel const *instance, int const idx)
{
	ImGui::PushID(idx);
	auto const value{instance->lsLights[static_cast<std::size_t>(idx)]};
	// numbered as the parts of the lamp are, Light_On00 and Light_Off00; one shown other than the scenery has it is marked
	auto const number{std::format("{:02}", idx)};
	auto const changed{(static_cast<std::size_t>(idx) < lampDefaults.size()) && (lampDefaults[static_cast<std::size_t>(idx)] != value)};
	auto const label{std::vformat(STR("Lamp {}"), std::make_format_args(number)) + (changed ? " *" : "")};
	if (changed)
	{
		ImGui::PushStyleColor(ImGuiCol_Text, warning_colour);
	}
	auto const opened{ImGui::BeginCombo(label.c_str(), lamp_state_name(value).c_str())};
	if (changed)
	{
		ImGui::PopStyleColor();
	}
	if (opened)
	{
		for (auto const &state : lamp_states)
		{
			if (ImGui::Selectable(STR_C(state.name), state.value == value) && (state.value != value))
			{
				pickLamp(idx, state.value);
			}
		}
		ImGui::EndCombo();
	}
	ImGui::PopID();
}

t3d_edit::Submodel const *eu07m_model_panel::t3dRecord(std::uint32_t const Node) const
{
	if (Node >= m_submodels.size())
	{
		return nullptr;
	}
	auto const *link{textLink(Node)};
	if ((link == nullptr) || (false == link->record.has_value()))
	{
		return nullptr;
	}
	return &t3dFiles[link->file].text.submodels[*link->record];
}

std::optional<t3d_edit::Look> eu07m_model_panel::lookOf(std::uint32_t const Node) const
{
	auto const *record{t3dRecord(Node)};
	if ((record == nullptr) || (false == record->looked))
	{
		return std::nullopt;
	}
	if (auto const found{looks.find(m_submodels[Node])}; found != looks.end())
	{
		return found->second;
	}
	return record->look;
}

std::string eu07m_model_panel::nameOf(std::uint32_t const Node) const
{
	if (Node < m_submodels.size())
	{
		if (auto const found{names.find(m_submodels[Node])}; found != names.end())
		{
			return found->second;
		}
	}
	return std::string{m_model.string(m_model.nodes[Node].name)};
}

void eu07m_model_panel::syncTyped(std::uint32_t const Index)
{
	if (typedFor == static_cast<std::int64_t>(Index))
	{
		return;
	}
	typedFor = Index;
	typedName = nameOf(Index);
	auto const look{lookOf(Index)};
	typedMap = look.has_value() ? look->map : std::string{};
}

void eu07m_model_panel::renderName(std::uint32_t const Index)
{
	if (t3dRecord(Index) == nullptr)
	{
		return;
	}
	std::array<char, 128> buffer{};
	std::memcpy(buffer.data(), typedName.data(), std::min(typedName.size(), buffer.size() - 1));
	if (ImGui::InputText(STR_C("Name"), buffer.data(), buffer.size()))
	{
		typedName = buffer.data();
	}
	if (ImGui::IsItemHovered())
	{
		ImGui::SetTooltip("%s", STR_C("One word. The scenery, the .mmd of a vehicle and the events find the part by its name: rename it there too. Enter renames it"));
	}
	if (ImGui::IsItemDeactivatedAfterEdit() && (false == renameNode(Index, typedName)))
	{
		typedName = nameOf(Index);
	}
}

bool eu07m_model_panel::renameNode(std::uint32_t const Node, std::string const &Name)
{
	auto *const part{submodel(Node)};
	if ((part == nullptr) || (m_source == nullptr) || (Name == nameOf(Node)))
	{
		return false;
	}
	if (auto const taken{std::ranges::any_of(std::views::iota(std::uint32_t{0}, static_cast<std::uint32_t>(m_model.nodes.size())), [this, &Name, Node](std::uint32_t const Other) { return (Other != Node) && (ToLower(nameOf(Other)) == ToLower(Name)); })}; taken || (false == t3d_edit::Writable(Name)))
	{
		m_message = STR("A name is one word with no spaces, and no other part of the model has it");
		return false;
	}
	changed();
	names[part] = Name;
	m_source->SetEditorName(*part, Name);
	return true;
}

bool eu07m_model_panel::editMap(t3d_edit::Look &Look)
{
	std::array<char, 256> buffer{};
	std::memcpy(buffer.data(), typedMap.data(), std::min(typedMap.size(), buffer.size() - 1));
	if (ImGui::InputText(STR_C("Texture"), buffer.data(), buffer.size()))
	{
		typedMap = buffer.data();
	}
	if (ImGui::IsItemHovered())
	{
		ImGui::SetTooltip("%s", STR_C("The texture or the .mat of the part, from the folder of the textures, as the file writes it. Enter puts it on"));
	}
	auto changes{false};
	if (ImGui::IsItemDeactivatedAfterEdit())
	{
		if (t3d_edit::Writable(typedMap))
		{
			Look.map = typedMap;
			changes = true;
		}
		else
		{
			typedMap = Look.map;
		}
	}
	// no texture, or one of the skins the scenery node gives
	std::array<char const *, 5> constexpr written{"none", "-1", "-2", "-3", "-4"};
	std::array const labels{STR_C("No texture"), STR_C("Skin 1"), STR_C("Skin 2"), STR_C("Skin 3"), STR_C("Skin 4")};
	auto const current{std::ranges::find_if(written, [&Look](char const *Written) { return Look.map == Written; })};
	auto const chosen{static_cast<std::size_t>(current - written.begin())};
	if (auto const clicked{choice_buttons("##skin", chosen, labels)}; clicked && (*clicked != chosen))
	{
		Look.map = written[*clicked];
		typedMap = Look.map;
		changes = true;
	}
	return changes;
}

void eu07m_model_panel::renderLook(std::uint32_t const Index)
{
	auto const *record{t3dRecord(Index)};
	auto const current{lookOf(Index)};
	auto *const part{submodel(Index)};
	if ((record == nullptr) || (false == current.has_value()) || (part == nullptr) || (m_source == nullptr) || (record->map.end <= record->map.begin))
	{
		return;
	}
	ImGui::SeparatorText(STR_C("Look"));
	auto look{*current};
	auto changes{editMap(look)};
	changes |= edit_colours(look);
	changes |= edit_glow(look);
	changes |= edit_opacity(look);
	changes |= edit_anim(look, record->animSpan.end > record->animSpan.begin);
	if (false == changes)
	{
		return;
	}
	changed();
	looks[part] = look;
	showLook(*part, look, *current);
}

void eu07m_model_panel::showLook(TSubModel &Part, t3d_edit::Look const &Look, t3d_edit::Look const &Before) const
{
	auto const newmap{Look.map != Before.map};
	auto const kept{Global.asCurrentTexturePath};
	if (newmap)
	{
		// the folder of the textures of the model, as the game sets it for its loading: that of the vehicle, or the folder of the
		// model under that of the textures
		if (m_target.vehicle != nullptr)
		{
			Global.asCurrentTexturePath = m_target.vehicle->asBaseDir;
		}
		else
		{
			auto name{m_source->NameGet()};
			if (name.starts_with(paths::models))
			{
				name.erase(0, std::string_view{paths::models}.size());
			}
			Global.asCurrentTexturePath = model_view::Opened(name) ? model_view::TextureFolder(Global.model_view) : std::string{paths::textures} + name.substr(0, name.rfind('/') + 1);
		}
	}
	m_source->SetEditorLook(Part, Look, newmap);
	Global.asCurrentTexturePath = kept;
}

std::optional<std::string> eu07m_model_panel::LookSelectedForTest(std::string_view const Field, std::string const &Value)
{
	if ((m_selected < 0) || (m_selected >= static_cast<std::int64_t>(m_submodels.size())))
	{
		return std::nullopt;
	}
	auto const index{static_cast<std::uint32_t>(m_selected)};
	if (Field == "name")
	{
		renameNode(index, Value);
		return nameOf(index);
	}
	auto look{lookOf(index)};
	auto *const part{submodel(index)};
	if ((false == look.has_value()) || (part == nullptr) || (m_source == nullptr))
	{
		return std::nullopt;
	}
	auto const before{*look};
	if (Field == "map")
	{
		look->map = Value;
	}
	else if (Field == "diffuse")
	{
		std::istringstream colour{Value};
		colour >> look->diffuse.r >> look->diffuse.g >> look->diffuse.b;
	}
	else if (Field == "glow")
	{
		look->selfIllum = Value;
	}
	else if (Field == "opacity")
	{
		look->opacity = std::stof(Value);
	}
	else if (Field == "anim")
	{
		look->anim = Value;
	}
	changed();
	looks[part] = *look;
	showLook(*part, *look, before);
	return std::format("map {} diffuse {:.2f} {:.2f} {:.2f} glow {} opacity {} anim {} light {:.2f} flags {:#x}", look->map, look->diffuse.r, look->diffuse.g, look->diffuse.b, look->selfIllum, look->opacity, look->anim,
	                   part->fLight, part->iFlags & 0x403Fu);
}

void eu07m_model_panel::restoreLooks(std::unordered_map<TSubModel const *, t3d_edit::Look> const &Wanted)
{
	for (std::uint32_t idx = 0; idx < m_submodels.size(); ++idx)
	{
		auto *const part{m_submodels[idx]};
		auto const now{looks.find(part)};
		auto const then{Wanted.find(part)};
		auto const *record{t3dRecord(idx)};
		if (((now == looks.end()) && (then == Wanted.end())) || (record == nullptr) || (m_source == nullptr))
		{
			continue;
		}
		auto const &had{now != looks.end() ? now->second : record->look};
		if (auto const &back{then != Wanted.end() ? then->second : record->look}; had != back)
		{
			showLook(*part, back, had);
		}
	}
	looks = Wanted;
}

void eu07m_model_panel::restoreNames(std::unordered_map<TSubModel const *, std::string> const &Wanted)
{
	for (std::uint32_t idx = 0; idx < m_submodels.size(); ++idx)
	{
		auto *const part{m_submodels[idx]};
		auto const now{names.find(part)};
		auto const then{Wanted.find(part)};
		if (((now == names.end()) && (then == Wanted.end())) || (m_source == nullptr))
		{
			continue;
		}
		auto const original{std::string{m_model.string(m_model.nodes[idx].name)}};
		auto const &had{now != names.end() ? now->second : original};
		if (auto const &back{then != Wanted.end() ? then->second : original}; had != back)
		{
			m_source->SetEditorName(*part, back);
		}
	}
	names = Wanted;
}

bool eu07m_model_panel::textChanged(std::uint32_t const Node) const
{
	auto const *record{t3dRecord(Node)};
	if (record == nullptr)
	{
		return false;
	}
	auto const look{looks.find(m_submodels[Node])};
	auto const name{names.find(m_submodels[Node])};
	return ((look != looks.end()) && (look->second != record->look)) || ((name != names.end()) && (name->second != record->name));
}

void eu07m_model_panel::lookEdits(std::uint32_t const Node, t3d_edit::Submodel const &Record, std::vector<t3d_edit::Submodel> const &Records, std::size_t const RecordIndex,
                                  std::vector<t3d_edit::Edit> &Changes) const
{
	if (auto const look{looks.find(m_submodels[Node])}; look != looks.end())
	{
		std::ranges::move(t3d_edit::LookEdits(Record, look->second), std::back_inserter(Changes));
	}
	if (auto const name{names.find(m_submodels[Node])}; name != names.end())
	{
		std::ranges::move(t3d_edit::RenameEdits(Records, RecordIndex, name->second), std::back_inserter(Changes));
	}
}

void eu07m_model_panel::pickLamp(int const Lamp, float const State)
{
	auto *const instance{m_target.instance};
	if ((instance == nullptr) || (Lamp < 0) || (Lamp >= instance->iNumLights))
	{
		return;
	}
	if (lampDefaults.empty())
	{
		lampDefaults.assign(instance->lsLights.begin(), instance->lsLights.begin() + instance->iNumLights);
	}
	instance->LightSet(Lamp, State);
	instance->LightsAtOnce();
}

bool eu07m_model_panel::SetLampForTest(int const Lamp, float const State)
{
	if ((m_target.instance == nullptr) || (Lamp < 0) || (Lamp >= m_target.instance->iNumLights))
	{
		return false;
	}
	pickLamp(Lamp, State);
	return true;
}

std::string eu07m_model_panel::LampsForTest() const
{
	auto *const instance{m_target.instance};
	if (instance == nullptr)
	{
		return "no scenery model";
	}
	std::string text;
	for (int idx = 0; idx < instance->iNumLights; ++idx)
	{
		if (auto const light{instance->LightGet(idx)}; light.has_value())
		{
			text += std::format("{}: state {} opacity {:.2f}; ", idx, std::get<0>(*light), std::get<1>(*light));
		}
	}
	return text.empty() ? std::string{"no lamps"} : text;
}

void eu07m_model_panel::restoreLamps()
{
	if (auto *const instance{m_target.instance}; (false == lampDefaults.empty()) && (instance != nullptr) && instance_exists(instance))
	{
		for (int idx = 0; (idx < instance->iNumLights) && (static_cast<std::size_t>(idx) < lampDefaults.size()); ++idx)
		{
			instance->LightSet(idx, lampDefaults[static_cast<std::size_t>(idx)]);
		}
		instance->LightsAtOnce();
	}
	lampDefaults.clear();
}

void eu07m_model_panel::restPoses()
{
	if (auto *holder{poseHolder()}; holder != nullptr)
	{
		holder->Rest();
	}
	motions.clear();
	posedParts.clear();
	poseDrag.reset();
}

void eu07m_model_panel::renderMotion(std::uint32_t const Index)
{
	ImGui::SeparatorText(STR_C("Movement"));
	if (static_cast<std::int64_t>(Index) != m_selected)
	{
		auto const name{part_name(Index)};
		ImGui::TextDisabled("%s", std::vformat(STR("It moves with {}"), std::make_format_args(name)).c_str());
	}
	if (false == Animating())
	{
		ImGui::TextWrapped("%s", STR_C("This part moves in the game. To see how, pick Animate, grab the part in the view and drag it up or down."));
		if (ImGui::Button(STR_C("Animate")))
		{
			SetAnimating();
		}
		return;
	}
	ImGui::TextWrapped("%s", STR_C("Grab it in the view and drag it up or down; with Shift it goes slowly. Nothing of it goes into the file."));
	auto const found{motions.find(Index)};
	auto const before{found != motions.end() ? found->second : defaultMotion(Index)};
	auto moved{before};
	std::array const kinds{STR_C("Turn"), STR_C("Slide")};
	if (auto const clicked{choice_buttons("##motionkind", moved.slide ? 1 : 0, kinds)}; clicked && ((*clicked == 1) != moved.slide))
	{
		moved.slide = (*clicked == 1);
		moved.value = 0.f;
		moved.axis = gameAxis(Index, moved.slide).has_value() ? 3 : upright_axis(model_space(*submodel(Index)));
	}
	// the axes named by how they stand in the model and by their colours at the part; the one the game uses first, when it's known
	ImGui::TextUnformatted(STR_C("Axis"));
	if (gameAxis(Index, moved.slide).has_value() && ImGui::RadioButton(STR_C("As in the game"), moved.axis == 3))
	{
		moved.axis = 3;
	}
	auto const space{model_space(*submodel(Index))};
	for (int axis = 0; axis < 3; ++axis)
	{
		auto const label{std::format("{}##motionaxis{}", axis_label(space, axis), axis)};
		if (ImGui::RadioButton(label.c_str(), moved.axis == axis))
		{
			moved.axis = axis;
		}
	}
	if (moved.slide)
	{
		ImGui::SliderFloat(STR_C("Shift, m"), &moved.value, -2.f, 2.f, "%.4f", ImGuiSliderFlags_NoRoundToFormat);
	}
	else
	{
		ImGui::SliderFloat(STR_C("Angle, °"), &moved.value, -180.f, 180.f, "%.4f", ImGuiSliderFlags_NoRoundToFormat);
	}
	if (ImGui::Button(STR_C("Reset")))
	{
		moved.value = 0.f;
	}
	// the others shown moving too: they go back together
	if (auto const others{posedParts.size() - (posedParts.contains(submodel(Index)) ? 1 : 0)}; others > 0)
	{
		ImGui::SameLine();
		if (ImGui::Button(STR_C("Reset all")))
		{
			restPoses();
			return;
		}
	}
	if (moved != before)
	{
		setMotion(Index, moved);
	}
}

void eu07m_model_panel::renderPoseDrag()
{
	auto const mouse{ImGui::GetMousePos()};
	auto *foreground{ImGui::GetForegroundDrawList()};
	if (poseDrag.has_value() && (false == ImGui::IsMouseDown(ImGuiMouseButton_Left)))
	{
		poseDrag.reset();
	}
	if (false == poseDrag.has_value())
	{
		if (false == ImGui::GetIO().WantCaptureMouse)
		{
			cursor_hint(*foreground, mouse, STR_C("Grab a part which moves and drag it up or down"));
		}
		return;
	}
	auto const found{motions.find(poseDrag->node)};
	if (found == motions.end())
	{
		poseDrag.reset();
		return;
	}
	auto moved{found->second};
	// up turns it one way, down the other; Shift slowly, for a fine look
	auto const pace{ImGui::GetIO().KeyShift ? 0.2f : 1.f};
	auto const pixels{poseDrag->startY - mouse.y};
	moved.value = poseDrag->startValue + pixels * pace * (moved.slide ? metres_per_pixel : degrees_per_pixel);
	if (moved != found->second)
	{
		setMotion(poseDrag->node, moved);
	}
	auto const text{moved.slide ? std::format("{:.2f} m", moved.value) : std::format("{:.0f}\xc2\xb0", moved.value)};
	cursor_hint(*foreground, mouse, text.c_str());
}

glm::dmat4 eu07m_model_panel::posedSpace(TSubModel const &Submodel) const
{
	auto const rest{model_space(Submodel)};
	if (posedParts.empty())
	{
		return rest;
	}
	// a part shown moving moves what hangs on it in its own space: the ones above the submodel, and itself, from the top one down
	std::vector<TSubModel const *> chain;
	for (auto const *part{&Submodel}; part != nullptr; part = part->Parent)
	{
		chain.push_back(part);
	}
	glm::dmat4 moved{1.0};
	for (auto const *part : std::views::reverse(chain))
	{
		auto const found{posedParts.find(part)};
		if (found == posedParts.end())
		{
			continue;
		}
		auto const space{model_space(*part)};
		moved = moved * space * found->second * glm::inverse(space);
	}
	return moved * rest;
}

std::optional<std::string> eu07m_model_panel::PoseSelectedForTest(float const Value)
{
	if ((m_selected < 0) || (m_selected >= static_cast<std::int64_t>(m_model.nodes.size())))
	{
		return std::nullopt;
	}
	auto const moving{movingPart(static_cast<std::uint32_t>(m_selected))};
	if (false == moving.has_value())
	{
		return std::nullopt;
	}
	SetAnimating();
	auto const found{motions.find(*moving)};
	auto moved{found != motions.end() ? found->second : defaultMotion(*moving)};
	moved.value = Value;
	setMotion(*moving, moved);
	return std::string{m_model.string(m_model.nodes[*moving].name)};
}

std::optional<double> eu07m_model_panel::partOnRay(std::uint32_t const Node, glm::dmat4 const &Placement, glm::dvec3 const &Origin, glm::dvec3 const &Direction) const
{
	auto const &bounds{m_boxes[Node]};
	auto const *target{m_submodels[Node]};
	// a part hidden now, such as a lamp off, isn't what was clicked
	if ((false == bounds.has_value()) || (target == nullptr) || (target->iVisible == 0))
	{
		return std::nullopt;
	}
	// the ray in the space of the part; the distance along it stays the same
	auto const inverse{glm::inverse(Placement * posedSpace(*target))};
	auto const origin{point_of(inverse, Origin)};
	auto const direction{glm::dvec3{inverse * glm::dvec4{Direction, 0.0}}};
	auto const distance{ray_box(origin, direction, *bounds, pick_margin)};
	if (false == distance.has_value())
	{
		return std::nullopt;
	}
	// by its triangles when it has any: the box of a part around the camera, such as the walls of a cab, is met by every ray at once
	auto const geometry{ray_node(m_model, Node, origin, direction)};
	return geometry.triangles ? geometry.distance : distance;
}

std::optional<std::pair<std::uint32_t, glm::dvec3>> eu07m_model_panel::nodeOnRay(glm::dvec3 const &Origin, glm::dvec3 const &Direction, std::optional<std::uint32_t> const After) const
{
	auto const where{placement()};
	if (false == where.has_value())
	{
		return std::nullopt;
	}
	std::vector<std::pair<std::uint32_t, double>> hits;
	for (std::uint32_t idx = 0; (idx < m_boxes.size()) && (idx < m_submodels.size()); ++idx)
	{
		if (auto const distance{partOnRay(idx, *where, Origin, Direction)}; distance.has_value())
		{
			hits.emplace_back(idx, *distance);
		}
	}
	if (hits.empty())
	{
		return std::nullopt;
	}
	std::ranges::sort(hits, {}, &std::pair<std::uint32_t, double>::second);
	auto chosen{hits.begin()};
	if (After.has_value())
	{
		if (auto const found{std::ranges::find(hits, *After, &std::pair<std::uint32_t, double>::first)}; (found != hits.end()) && (std::next(found) != hits.end()))
		{
			chosen = std::next(found);
		}
	}
	return std::pair{chosen->first, Origin + Direction * chosen->second};
}

std::string eu07m_model_panel::ClickForTest(glm::vec2 const Point)
{
	pressAt = Point;
	auto const [part, point]{pickHit()};
	lastHit = part;
	lastHitAt = pressAt;
	return part.has_value() ? nameOf(*part) : std::string{};
}

bool eu07m_model_panel::hidesNode(scene::basic_node const &Node) const
{
	glm::dvec3 origin;
	glm::dvec3 direction;
	screen_projection{}.ray(ImVec2(pressAt.x, pressAt.y), origin, direction);
	auto const hit{nodeOnRay(origin, direction)};
	// only a model can stand before the vehicle: the ground and the tracks are under it
	return hit.has_value() && ((instance_of(&Node) == nullptr) || (glm::distance(origin, hit->second) < glm::distance(origin, Node.location())));
}

eu07m_model_panel::PickHit eu07m_model_panel::pickHit() const
{
	PickHit result;
	glm::dvec3 origin;
	glm::dvec3 direction;
	screen_projection{}.ray(ImVec2(pressAt.x, pressAt.y), origin, direction);
	// a click again where the last one was goes on to the part behind the one it hit
	auto const again{lastHit.has_value() && (glm::distance(pressAt, lastHitAt) < 4.f)};
	if (auto const hit{nodeOnRay(origin, direction, again ? lastHit : std::nullopt)}; hit.has_value())
	{
		result.part = hit->first;
		result.point = hit->second;
		return result;
	}
	// past all the parts: the ground under the cursor, where a light may still be put, with the part holding that point if one does
	if (GfxRenderer->Mouse_Hit())
	{
		result.point = glm::dvec3{Global.pCamera.Pos} + GfxRenderer->Mouse_Position();
		result.part = node_at(*result.point);
	}
	return result;
}
