/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/editoruipanels.h"
#include "scene/scenenodegroups.h"
#include "scene/scenelayers.h"
#include "scene/sceneeditor.h"

#include "utilities/globalsession.h"
#include "vehicle/Camera.h"
#include "model/AnimModel.h"
#include "world/Track.h"
#include "world/Event.h"
#include "world/MemCell.h"
#include "application/editoruilayer.h"
#include "application/editormodeshared.h"
#include "rendering/renderer.h"
#include "simulation/simulation.h"
#include "utilities/Logs.h"
#include "utilities/translation.h"
#include "editor/editorModelSets.hpp"
#include "editor/editorFormat.hpp"
#include "editor/editorSettings.hpp"
#include "world/catenary_scene.h"
#include "imgui/imgui_internal.h"

#include <algorithm>
#include <array>
#include <cfloat>
#include <cstring>
#include <filesystem>
#include <format>
#include <set>
#include <string_view>

namespace
{
// tells why provided text can't be the name of a node, empty text if it can. the scenery parser has to get it back as a single token
std::string node_name_issue(std::string_view const Name)
{
	if (Name.find_first_of(" \t\r\n;\"") != std::string::npos)
	{
		return STR_C("a name can't hold spaces, semicolons or quotes");
	}
	if (Name.find("//") != std::string::npos || Name.find("/*") != std::string::npos)
	{
		return STR_C("a name can't hold a comment mark");
	}
	if (Name == "include")
	{
		return STR_C("this word has a meaning of its own in scenery files");
	}
	return {};
}

// list entry; the selected one is drawn with the accent colour, like selections in the starter
bool list_item(char const *Label, bool const Selected)
{
	if (Selected)
		ImGui::PushStyleColor(ImGuiCol_Header, ImGui::GetStyleColorVec4(ImGuiCol_HeaderActive));
	auto const clicked{ImGui::Selectable(Label, Selected)};
	if (Selected)
		ImGui::PopStyleColor();
	return clicked;
}

// name of the payload of a node definition dragged out of the node bank
char const *const template_payload{"EU07_NODEBANK_ENTRY"};

// a node definition of the node bank dropped on the item drawn last. returns: true if one was, with its text
bool dropped_template(std::string &Template)
{
	auto dropped{false};
	if (ImGui::BeginDragDropTarget())
	{
		if (auto const *payload{ImGui::AcceptDragDropPayload(template_payload)}; payload != nullptr && payload->DataSize > 0)
		{
			Template.assign(static_cast<char const *>(payload->Data), static_cast<std::size_t>(payload->DataSize));
			dropped = true;
		}
		ImGui::EndDragDropTarget();
	}
	return dropped;
}

// a card: the image fills its square, or what's missing is said in its place, and the label is under it, cut short with an
// ellipsis. returns: true if it was clicked; the card is the item drawn last
bool card(ImVec2 const &Cell, float const Side, std::uint64_t const Texture, char const *Placeholder, char const *Label, bool const Selected)
{
	auto const &style{ImGui::GetStyle()};
	auto const position{ImGui::GetCursorScreenPos()};
	auto const clicked{ImGui::InvisibleButton("##card", Cell)};
	auto const hovered{ImGui::IsItemHovered()};
	auto *list{ImGui::GetWindowDrawList()};
	ImVec2 const end{position.x + Cell.x, position.y + Cell.y};
	ImGuiCol background{ImGuiCol_FrameBg};
	if (Selected)
		background = ImGuiCol_Header;
	else if (hovered)
		background = ImGuiCol_HeaderHovered;
	list->AddRectFilled(position, end, ImGui::GetColorU32(background), style.FrameRounding);
	ImVec2 const imagemin{position.x + 2.0f, position.y + 2.0f};
	ImVec2 const imagemax{position.x + Side - 2.0f, position.y + Side - 2.0f};
	if (Texture != 0)
	{
		list->AddImage(static_cast<ImTextureID>(Texture), imagemin, imagemax);
	}
	else
	{
		list->AddRect(imagemin, imagemax, ImGui::GetColorU32(ImGuiCol_Border), style.FrameRounding);
		auto const size{ImGui::CalcTextSize(Placeholder)};
		list->PushClipRect(imagemin, imagemax, true);
		list->AddText(ImVec2(imagemin.x + std::max(0.0f, (imagemax.x - imagemin.x - size.x) * 0.5f), imagemin.y + (imagemax.y - imagemin.y - size.y) * 0.5f), ImGui::GetColorU32(ImGuiCol_TextDisabled), Placeholder);
		list->PopClipRect();
	}
	while (*Label == ' ')
	{
		++Label;
	}
	ImVec2 const labelmin{position.x + style.FramePadding.x, position.y + Side + style.FramePadding.y};
	ImVec2 const labelmax{end.x - style.FramePadding.x, end.y};
	ImGui::RenderTextEllipsis(list, labelmin, labelmax, labelmax.x, labelmax.x, Label, nullptr, nullptr);
	return clicked;
}

// cells of the cards of the side, and how many of them fit the width in a row
ImVec2 card_cell(float const Side)
{
	return ImVec2(Side, Side + ImGui::GetTextLineHeight() + ImGui::GetStyle().FramePadding.y * 2.0f);
}
int card_columns(ImVec2 const &Cell)
{
	auto const &style{ImGui::GetStyle()};
	return std::max(1, static_cast<int>((ImGui::GetContentRegionAvail().x + style.ItemSpacing.x) / (Cell.x + style.ItemSpacing.x)));
}
// three values of the brush under their name, as wide as the window: the name with the axes doesn't fit beside them
bool drag3_below(char const *Label, float *Values, float const Speed, float const Min, float const Max, char const *Format)
{
	ImGui::TextUnformatted(Label, ImGui::FindRenderedTextEnd(Label));
	ImGui::SetNextItemWidth(-FLT_MIN);
	auto const id{std::string{"##"} + Label};
	return ImGui::DragFloat3(id.c_str(), Values, Speed, Min, Max, Format, ImGuiSliderFlags_AlwaysClamp);
}
} // namespace

namespace
{

// the states of the lights of the model, in brackets
std::string lightStates(TAnimModel const &Model)
{
	if (Model.iNumLights <= 0)
		return STR_C("(none)");
	std::string lights{'['};
	for (int lightidx = 0; lightidx < Model.iNumLights; ++lightidx)
	{
		if (lightidx > 0)
			lights += ", ";
		lights += std::to_string(Model.lsLights[lightidx]);
	}
	lights += ']';
	return lights;
}

// name of the material of a track, without the folder of the textures
std::string trackTexture(material_handle const Material)
{
	auto texturefile{(Material != null_handle ? GfxRenderer->Material(Material)->GetName() : std::string{STR_C("(none)")})};
	if (texturefile.find(paths::textures) == 0)
	{
		texturefile.erase(0, std::string{paths::textures}.size());
	}
	return texturefile;
}

// the events of the track, a line for each kind of them it has
std::string trackEvents(TTrack const &Track)
{
	std::string textline;
	std::vector<std::pair<std::string, TTrack::event_sequence const *>> const eventsequences{{"ev0", &Track.m_events0}, {"ev0all", &Track.m_events0all},
	                                                                                         {"ev1", &Track.m_events1}, {"ev1all", &Track.m_events1all},
	                                                                                         {"ev2", &Track.m_events2}, {"ev2all", &Track.m_events2all}};

	for (auto const &[eventkey, events] : eventsequences)
	{

		if (events->empty())
		{
			continue;
		}

		textline += (textline.empty() ? "" : "\n") + eventkey + ": [";
		for (auto const &[eventname, event] : *events)
		{
			if (textline.back() != '[')
			{
				textline += ", ";
			}
			textline += event != nullptr ? data_name_to_utf8(event->m_name) : eventname + STR_C(" (missing)");
		}
		textline += "] ";
	}
	return textline;
}

} // namespace

void itemproperties_panel::describeModel(TAnimModel const &Model)
{
	auto const textline{format(STR_C("Rotation (x, y, z): %.2f°, %.2f°, %.2f°"), clamp_circular(Model.vAngle.x, 360.f), clamp_circular(Model.vAngle.y, 360.f), clamp_circular(Model.vAngle.z, 360.f)) + "\n" +
	           format(STR_C("Lights: %s"), lightStates(Model).c_str())};
	text_lines.emplace_back(textline, Global.UITextColor);

	// 3d shape
	auto modelfile{(Model.pModel != nullptr ? Model.pModel->NameGet() : std::string{STR_C("(none)")})};
	if (modelfile.find(paths::models) == 0)
	{
		// don't include 'models/' in the path
		modelfile.erase(0, std::string{paths::models}.size());
	}
	// texture
	auto texturefile{(Model.Material()->replacable_skins[1] != null_handle ? GfxRenderer->Material(Model.Material()->replacable_skins[1])->GetName() : std::string{STR_C("(none)")})};
	if (texturefile.find(paths::textures) == 0)
	{
		// don't include 'textures/' in the path
		texturefile.erase(0, std::string{paths::textures}.size());
	}
	text_lines.emplace_back(format(STR_C("Model: %s"), modelfile.c_str()), Global.UITextColor);
	text_lines.emplace_back(format(STR_C("Texture: %s"), texturefile.c_str()), Global.UITextColor);
}

void itemproperties_panel::describeTrack(TTrack const &Track)
{
	std::string isolatedlist;
	for (const TIsolated *iso : Track.Isolated)
	{
		if (!isolatedlist.empty())
			isolatedlist += ", ";
		isolatedlist += iso->asName;
	}

	// basic attributes
	auto textline{format(STR_C("Track circuits: %s"), (!isolatedlist.empty() ? isolatedlist : std::string{STR_C("(none)")}).c_str()) + "\n" +
	           format(STR_C("Speed limit: %.0f km/h"), Track.SwitchExtension ? Track.SwitchExtension->fVelocity : Track.fVelocity) + "\n" +
	           format(STR_C("Track gauge: %.0f mm"), Track.fTrackWidth * 1000.0) + "\n" + format(STR_C("Friction: %.2f"), static_cast<double>(Track.fFriction)) + "\n" +
	           format(STR_C("Quality: %d"), Track.iQualityFlag)};
	text_lines.emplace_back(textline, Global.UITextColor);
	// textures
	textline = format(STR_C("Textures: %s, %s"), trackTexture(Track.m_material1).c_str(), trackTexture(Track.m_material2).c_str());
	text_lines.emplace_back(textline, Global.UITextColor);
	// paths
	textline = STR_C("Geometry:");
	for (auto const &path : Track.m_paths)
	{
		textline += "\n [" + to_string(path.points[segment_data::point::start].x, 3) + ", " + to_string(path.points[segment_data::point::start].y, 3) + ", " +
		            to_string(path.points[segment_data::point::start].z, 3) + "]->" + " [" + to_string(path.points[segment_data::point::end].x, 3) + ", " +
		            to_string(path.points[segment_data::point::end].y, 3) + ", " + to_string(path.points[segment_data::point::end].z, 3) + "] ";
	}
	text_lines.emplace_back(textline, Global.UITextColor);
	text_lines.emplace_back(trackEvents(Track), Global.UITextColor);
}

void itemproperties_panel::describeMemCell(TMemCell const &Cell)
{
	text_lines.emplace_back(format(STR_C("Data: [%s] [%.2f] [%.2f]"), Cell.Text().c_str(), Cell.Value1(), Cell.Value2()), Global.UITextColor);
	text_lines.emplace_back(format(STR_C("Track: %s"), (Cell.asTrackName.empty() ? std::string{STR_C("(none)")} : data_name_to_utf8(Cell.asTrackName)).c_str()), Global.UITextColor);
}

void itemproperties_panel::update(scene::basic_node *Node)
{
	m_node = Node;

	if (false == is_open)
	{
		return;
	}

	text_lines.clear();
	m_grouplines.clear();

	std::string textline;

	// scenario inspector
	auto const *node{Node};
	auto const &camera{Global.pCamera};

	if (node == nullptr)
	{
		auto const mouseposition{camera.Pos + GfxRenderer->Mouse_Position()};
		textline = format(STR_C("Cursor: %.2f, %.2f, %.2f"), mouseposition.x, mouseposition.y, mouseposition.z);
		text_lines.emplace_back(textline, Global.UITextColor);
		return;
	}
	textline = format(STR_C("Name: %s"), (node->name().empty() ? std::string{STR_C("(no name)")} : data_name_to_utf8(node->name())).c_str()) + "\n" + format(STR_C("Type: %s"), node->node_type.c_str());
	text_lines.emplace_back(textline, Global.UITextColor);
	textline = format(STR_C("Location: %.2f, %.2f, %.2f (distance %.1f m)"), node->location().x, node->location().y, node->location().z,
	                  glm::length(glm::dvec3{node->location().x, 0.0, node->location().z} - glm::dvec3{camera.Pos.x, 0.0, camera.Pos.z})) +
	           "\nUUID: " + node->uuid.to_string();
	if (scene::Layers.valid(node->layer()))
	{
		textline += "\n" + format(STR_C("Layer: %s"), data_name_to_utf8(scene::Layers.layer(node->layer()).name).c_str());
	}
	text_lines.emplace_back(textline, Global.UITextColor);

	// subclass-specific data
	if (typeid(*node) == typeid(TAnimModel))
		describeModel(*static_cast<TAnimModel const *>(node));
	else if (typeid(*node) == typeid(TTrack))
		describeTrack(*static_cast<TTrack const *>(node));
	else if (typeid(*node) == typeid(TMemCell))
		describeMemCell(*static_cast<TMemCell const *>(node));

	update_group();
}

namespace
{

// the name put to the ones the common start is looked for in, unless there's none
void add_given_name(std::string const &Name, std::vector<std::reference_wrapper<std::string const>> &Names)
{
	if (false == Name.empty() && Name != "none")
	{
		Names.emplace_back(Name);
	}
}

// the common start of the names, empty for less than two of them
std::string common_start(std::vector<std::reference_wrapper<std::string const>> const &Names)
{
	if (Names.size() < 2)
	{
		// less than two names to compare means no prefix
		return {};
	}
	std::string start{Names.front().get()};
	for (auto const &name : Names)
	{
		// NOTE: first calculation runs over two instances of the same name, but, eh
		auto const prefixlength{len_common_prefix(start, name.get())};
		if (prefixlength <= 0)
		{
			return {};
		}
		start = start.substr(0, prefixlength);
	}
	return start;
}

} // namespace

void itemproperties_panel::update_group()
{

	auto const grouphandle{m_node->group()};

	if (grouphandle == null_handle)
	{
		m_grouphandle = null_handle;
		m_groupprefix.clear();
		return;
	}

	auto const &nodegroup{scene::Groups.group(grouphandle)};

	if (m_grouphandle != grouphandle)
	{
		// calculate group name from shared prefix of item names
		std::vector<std::reference_wrapper<std::string const>> names;
		// build list of custom item and event names
		for (auto const *node : nodegroup.nodes)
		{
			add_given_name(node->name(), names);
		}
		for (auto const *event : nodegroup.events)
		{
			add_given_name(event->m_name, names);
		}
		// find the common prefix
		m_groupprefix = common_start(names);
		m_grouphandle = grouphandle;
	}

	m_grouplines.emplace_back(format(STR_C("Objects: %zu, events: %zu"), nodegroup.nodes.size(), nodegroup.events.size()), Global.UITextColor);
	m_grouplines.emplace_back(format(STR_C("Common start of the names: %s"), (m_groupprefix.empty() ? std::string{STR_C("(none)")} : m_groupprefix).c_str()), Global.UITextColor);
}

void itemproperties_panel::render()
{

	if (false == is_open)
	{
		return;
	}
	if (true == text_lines.empty())
	{
		return;
	}

	auto flags = ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoCollapse | (size.x > 0 ? ImGuiWindowFlags_NoResize : 0);

	if (size.x > 0)
	{
		ImGui::SetNextWindowSize(ImVec2S(size.x, size.y));
	}
	if (size_min.x > 0)
	{
		ImGui::SetNextWindowSizeConstraints(ImVec2S(size_min.x, size_min.y), ImVec2(static_cast<float>(size_max.x), static_cast<float>(size_max.y)));
	}
	if (auto const panelname{(title.empty() ? std::string{STR_C(m_name.c_str())} : title) + "###" + m_name}; true == ImGui::Begin(panelname.c_str(), nullptr, flags))
	{
		render_body();
	}
	ImGui::End();
}

void itemproperties_panel::render_body()
{
	if (m_include != nullptr)
	{
		render_include();
		return;
	}
	// header section
	auto const model{m_node != nullptr && typeid(*m_node) == typeid(TAnimModel)};
	auto details{text_lines.begin()};
	if (false == model && details != text_lines.end())
	{
		ImGui::TextColored(ui_style::Ink(ImVec4(details->color.r, details->color.g, details->color.b, details->color.a)), "%s", details->data.c_str());
		++details;
	}
	// name of the node — TAnimModel only
	render_name_editor();
	// transform editor (position/rotation/scale) — TAnimModel only
	render_transform_editor();
	// group section
	render_group();
	ImGui::PushID("nodedetails");
	if (details != text_lines.end())
	{
		auto const expanded{ImGui::TreeNode(STR_C("More settings"))};
		item_tooltip("The rest of what is known of the node: its location, layer, files and the like, to read only");
		if (expanded)
		{
			for (; details != text_lines.end(); ++details)
			{
				ImGui::TextColored(ui_style::Ink(ImVec4(details->color.r, details->color.g, details->color.b, details->color.a)), "%s", details->data.c_str());
			}
			ImGui::TreePop();
		}
	}
	ImGui::PopID();
}

void itemproperties_panel::rename(TAnimModel &Picked)
{
	// names are lower case, like everything else the scenery parser hands over
	std::string name{m_namebuffer.data()};
	for (auto &character : name)
	{
		if (character >= 'A' && character <= 'Z')
		{
			character = static_cast<char>(character - 'A' + 'a');
		}
	}
	if (name == "none")
	{
		name.clear();
	}
	if (name == Picked.name())
	{
		m_nameissue.clear();
		return;
	}
	m_nameissue = node_name_issue(name);
	auto const before{Picked.name()};
	if (m_nameissue.empty() && false == simulation::State.rename_model(&Picked, name))
	{
		m_nameissue = STR_C("another model instance goes by this name");
	}
	else if (m_nameissue.empty() && onChange)
	{
		onChange(Picked, before);
	}
}

// Name of a picked TAnimModel. The editor places decorations without names, as each name takes its share of the time
// the scenery needs to load; this is where an instance gets one, for the events to refer to it.
void itemproperties_panel::render_name_editor()
{
	if (m_node == nullptr) { return; }
	if (typeid(*m_node) != typeid(TAnimModel)) { return; }
	auto *picked = static_cast<TAnimModel *>(m_node);
	// the name of an instance defined by a template, or by a file which can't be rewritten, wouldn't make it to the scenery files
	if (false == scene::Layers.editable(picked)) { return; }

	// the field is drawn twice with the card open; the one typed in keeps the buffer
	auto const field{ImGui::GetID(STR_C("name"))};
	if (m_namednode != m_node || nameField != field)
	{
		// the field shows the name of the node unless it's being typed in
		if (m_namednode != m_node)
		{
			m_nameissue.clear();
		}
		m_namednode = m_node;
		*std::format_to_n(m_namebuffer.data(), m_namebuffer.size() - 1, "{}", picked->name()).out = '\0';
	}
	auto const entered{ImGui::InputTextWithHint(STR_C("name"), STR_C("(none)"), m_namebuffer.data(), m_namebuffer.size(), ImGuiInputTextFlags_EnterReturnsTrue)};
	if (ImGui::IsItemActive())
	{
		nameField = field;
	}
	else if (nameField == field)
	{
		nameField = 0;
	}
	if (ImGui::IsItemHovered())
	{
		ImGui::SetTooltip("%s", STR_C("Name the events can refer to the node by.\nNodes without a name load quicker, leave it empty unless something needs it"));
	}
	if (entered || ImGui::IsItemDeactivatedAfterEdit())
	{
		rename(*picked);
		if (nameField == field)
		{
			nameField = 0;
		}
	}
	if (false == m_nameissue.empty())
	{
		ImGui::TextColored(ui_style::Ink(ImVec4(1.0f, 0.35f, 0.3f, 1.0f)), "%s", m_nameissue.c_str());
	}
}

bool itemproperties_panel::edited(TAnimModel &Model, bool const Changed)
{
	// taken hold of, or typed in, anew: an edit of its own
	if (ImGui::IsItemActivated())
	{
		editTold = false;
	}
	if (Changed && false == editTold)
	{
		editTold = true;
		if (onChange)
		{
			onChange(Model, Model.name());
		}
	}
	return Changed;
}

// In-place editor for position (double precision), rotation (degrees, 0-360),
// and uniform scale (per-axis float, 1.000) of a picked TAnimModel.
// Other node subclasses don't expose these knobs through the same API, so the
// editor short-circuits when the bound node isn't a TAnimModel.
void itemproperties_panel::render_transform_editor()
{
	if (m_node == nullptr) { return; }
	if (typeid(*m_node) != typeid(TAnimModel)) { return; }
	auto *picked = static_cast<TAnimModel *>(m_node);

	auto const expanded{ImGui::CollapsingHeader(STR_C("Transform"), ImGuiTreeNodeFlags_DefaultOpen)};
	item_tooltip("The position, the angles and the scale of the picked model, changed at once as the fields are dragged or typed in");
	if (false == expanded)
	{
		return;
	}
	renderTransformFields(*picked);
}

void itemproperties_panel::renderTransformFields(TAnimModel &Model)
{
	auto *const picked{&Model};

	// Position — full double precision via DragScalarN. World coordinates can grow
	// large; %.6f gives sub-millimetre resolution at typical scenario distances.
	{
		glm::dvec3 location = picked->location();
		if (std::array coordinates{location.x, location.y, location.z}; edited(*picked, ImGui::DragScalarN(STR_C("position (m)"), ImGuiDataType_Double, coordinates.data(), 3, 0.05f, nullptr, nullptr, "%.6f")))
		{
			// into the cell of the new place, as a move with the mouse puts it
			scene::basic_editor::place(picked, glm::dvec3(coordinates[0], coordinates[1], coordinates[2]));
		}
		item_tooltip("Where the model stands, x y z in metres of the scenery; drag a field, or Ctrl+click it to type");
	}

	// Rotation — wrapped into [0,360) for display; slider clamps drags to that range.
	{
		if (glm::vec3 angles{
			clamp_circular(picked->Angles().x),
			clamp_circular(picked->Angles().y),
			clamp_circular(picked->Angles().z)};
		    edited(*picked, ImGui::DragFloat3(STR_C("rotation (deg)"), &angles.x, 0.5f, 0.0f, 360.0f, "%.3f")))
		{
			picked->Angles(angles);
		}
		item_tooltip("The angles of the model around x y z, in degrees from 0 to 360: x and z tilt it, y turns it round");
	}

	// Scale — per-axis float, 1.000 display. Clamped to a reasonable positive range.
	{
		if (glm::vec3 scale = picked->Scale(); edited(*picked, ImGui::DragFloat3(STR_C("scale (x,y,z)"), &scale.x, 0.01f, 0.001f, 100.0f, "%.3f")))
		{
			// into its cell again, which then encloses it at the new size
			scene::basic_editor::scale(picked, scale);
		}
		item_tooltip("The size of the model on each axis, as a factor (×): 1 is its own size, 2 twice as large");
	}

	if (edited(*picked, ImGui::Button(STR_C("reset rotation")) && picked->Angles() != glm::vec3(0.0f))) { picked->Angles(glm::vec3(0.0f)); }
	item_tooltip("Sets all three angles of the model back to 0°");
	ImGui::SameLine();
	if (edited(*picked, ImGui::Button(STR_C("reset scale")) && picked->Scale() != glm::vec3(1.0f))) { scene::basic_editor::scale(picked, glm::vec3(1.0f)); }
	item_tooltip("Sets the scale of the model back to 1× on every axis");
}

bool itemproperties_panel::RenderCardFields()
{
	if (m_include != nullptr)
	{
		render_include();
		return true;
	}
	if (m_node == nullptr || typeid(*m_node) != typeid(TAnimModel))
		return false;
	render_name_editor();
	renderTransformFields(*static_cast<TAnimModel *>(m_node));
	return true;
}

bool itemproperties_panel::render_group() const
{

	if (m_node == nullptr)
	{
		return false;
	}
	if (m_grouplines.empty())
	{
		return false;
	}

	auto const expanded{ImGui::CollapsingHeader(STR_C("Parent Group"))};
	item_tooltip("The group the node belongs to: how many objects and events it holds, and the start their names share");
	if (false == expanded)
	{
		return false;
	}

	for (auto const &line : m_grouplines)
	{
		ImGui::TextColored(ui_style::Ink(ImVec4(line.color.r, line.color.g, line.color.b, line.color.a)), "%s", line.data.c_str());
	}

	return true;
}

std::string *brush_object_list::GetRandomObject()
{
	static std::string empty; // fallback

	if (Objects.empty())
		return &empty;

	std::uniform_int_distribution<size_t> dist(0, Objects.size() - 1);

	return &Objects[dist(Global.local_random_engine)];
}

void brush_object_list::render_options(nodebank_panel &Bank)
{
	// one model at a click, or many in the circle while the button is held
	auto many{way == kind::multi};
	if (ImGui::RadioButton(STR_C("Single model##brush"), false == many))
		way = kind::single;
	item_tooltip("Each click of LMB puts one model at the cross on the ground");
	ImGui::SameLine();
	if (ImGui::RadioButton(STR_C("Many models##brush"), many))
		way = kind::multi;
	item_tooltip("The brush puts many models at once: in a circle while LMB is held, or along a line of points");
	if (way == kind::single)
		ImGui::TextDisabled("%s", STR_C("LMB: one model at the cross on the ground"));
	else
		render_dab();
	render_look();
	ImGui::Separator();
	ImGui::Checkbox(STR_C("Random model from set"), &useRandom);
	item_tooltip("Each model the brush puts is picked at random from the set chosen below; off: the template selected in the node bank");
	if (false == useRandom)
	{
		ImGui::TextDisabled("%s", STR_C("Paints the template selected in the node bank"));
		return;
	}
	Bank.set_combo(STR_C("Preset"), source, STR_C("Manual list"));
	if (source.kind == model_set_ref::source::manual)
	{
		Bank.manual_list("brushset", Objects, idx);
	}
	else
	{
		auto const count{Bank.set_entries(source).size()};
		ImGui::TextDisabled(STR_C("%zu templates in set%s"), count, count == 0 ? STR_C(", the node bank selection is used") : "");
	}
}

void brush_object_list::render_dab()
{
	auto on_line{stroke == shape::along_line};
	if (ImGui::RadioButton(STR_C("In a circle##brushshape"), false == on_line))
		stroke = shape::circle;
	item_tooltip("Models in a circle around the cursor, along its path while LMB is held");
	ImGui::SameLine();
	if (ImGui::RadioButton(STR_C("Along a line##brushshape"), on_line))
		stroke = shape::along_line;
	item_tooltip("Models in a band along a line clicked point by point; Enter puts them");
	if (stroke == shape::along_line)
	{
		render_line();
		return;
	}
	ImGui::TextDisabled("%s", STR_C("Hold LMB: models in the circle along the cursor's path; one Ctrl+Z takes the whole stroke back"));
	if (auto radius{static_cast<float>(dab.radius)}; ImGui::SliderFloat(STR_C("Radius##brush"), &radius, 0.5f, 100.0f, "%.1f m", ImGuiSliderFlags_Logarithmic | ImGuiSliderFlags_AlwaysClamp))
		dab.radius = radius;
	item_tooltip("The radius of the circle the models are put in, in metres");
	std::array<char const *, 3> const fills{STR_C("Random, anywhere in the circle"), STR_C("Uniform (grid)"), STR_C("Feathered to the edge")};
	ImGui::SetNextItemWidth(220.0f);
	if (int fillmode{static_cast<int>(dab.mode)}; ImGui::Combo(STR_C("Fill##brush"), &fillmode, fills.data(), static_cast<int>(fills.size())))
		dab.mode = static_cast<scatter::fill>(fillmode);
	item_tooltip("How the models are spread in the circle: at random, on a grid, or at random and fewer towards the edge");
	if (auto spacing{static_cast<float>(dab.spacing)}; ImGui::SliderFloat(STR_C("Spacing##brush"), &spacing, 0.1f, 50.0f, "%.1f m", ImGuiSliderFlags_Logarithmic | ImGuiSliderFlags_AlwaysClamp))
		dab.spacing = spacing;
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", dab.mode == scatter::fill::uniform ? STR_C("The step of the grid the models stand on") : STR_C("The least distance between two models"));
	if (dab.mode == scatter::fill::uniform)
		return;
	if (auto density{static_cast<float>(dab.density)}; ImGui::SliderFloat(STR_C("Density##brush"), &density, 0.1f, 200.0f, STR_C("%.1f per 100 m²"), ImGuiSliderFlags_Logarithmic | ImGuiSliderFlags_AlwaysClamp))
		dab.density = density;
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", dab.mode == scatter::fill::feathered ? STR_C("How many models a 100 m² the middle of the stroke gets, fewer and fewer towards its edge, as many as the spacing lets in.\nGround the stroke has gone over gets no more when the cursor comes back over it") :
		                                                             STR_C("How many models a 100 m² the ground under the stroke gets, as many as the spacing lets in.\nGround the stroke has gone over gets no more when the cursor comes back over it"));
}

void brush_object_list::render_line()
{
	ImGui::TextDisabled("%s", STR_C("LMB: the points of the line; Enter puts the models, Backspace takes the last point back, Esc drops the line"));
	if (auto width{static_cast<float>(line.width)}; ImGui::SliderFloat(STR_C("Width each side##brushline"), &width, 0.0f, 100.0f, "%.1f m", ImGuiSliderFlags_AlwaysClamp))
		line.width = width;
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", STR_C("How far to each side of the line the models go; 0: one row on the line itself"));
	std::array<char const *, 2> const fills{STR_C("Regular, in rows"), STR_C("Irregular, anywhere in the band")};
	ImGui::SetNextItemWidth(220.0f);
	if (int fillmode{static_cast<int>(line.mode)}; ImGui::Combo(STR_C("Fill##brushline"), &fillmode, fills.data(), static_cast<int>(fills.size())))
		line.mode = static_cast<scatter::line_fill>(fillmode);
	item_tooltip("How the models are spread in the band: in rows along the line, or at random anywhere in it");
	auto const regular{line.mode == scatter::line_fill::regular};
	if (auto spacing{static_cast<float>(line.spacing)}; ImGui::SliderFloat(STR_C("Spacing##brushline"), &spacing, 0.1f, 50.0f, "%.1f m", ImGuiSliderFlags_Logarithmic | ImGuiSliderFlags_AlwaysClamp))
		line.spacing = spacing;
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", regular ? STR_C("The step along the line and between the rows") : STR_C("The least distance between two models"));
	if (regular)
	{
		if (auto jitter{static_cast<float>(line.jitter * 100.0)}; ImGui::SliderFloat(STR_C("Irregularity##brushline"), &jitter, 0.0f, 50.0f, "%.0f%%", ImGuiSliderFlags_AlwaysClamp))
			line.jitter = jitter / 100.0;
		if (ImGui::IsItemHovered())
			ImGui::SetTooltip("%s", STR_C("Each model moved off its place in the rows by up to this share of the spacing each way; 0: exactly in rows"));
	}
	else
	{
		// a line of no width takes the density per spacing of its length, not per area (scatter::irregular_line)
		auto const no_width{line.width <= 0.0};
		if (auto density{static_cast<float>(line.density)}; ImGui::SliderFloat(STR_C("Density##brushline"), &density, 0.1f, 200.0f, no_width ? STR_C("%.1f per spacing") : STR_C("%.1f per 100 m²"), ImGuiSliderFlags_Logarithmic | ImGuiSliderFlags_AlwaysClamp))
			line.density = density;
		if (ImGui::IsItemHovered())
			ImGui::SetTooltip("%s", no_width ? STR_C("With no width: how many models each spacing of the line's length gets, as many as the spacing lets in") : STR_C("How many models a 100 m² of the band gets, as many as the spacing lets in"));
		ImGui::Checkbox(STR_C("Fewer towards the edges##brushline"), &line.thin_out);
		item_tooltip("The models thin out from the line towards the edges of the band; off: as many everywhere");
	}
	if (auto edge{static_cast<float>(line.edge_scale)}; ImGui::SliderFloat(STR_C("Size at the edges##brushline"), &edge, 1.0f, 200.0f, "%.0f%%", ImGuiSliderFlags_AlwaysClamp))
		line.edge_scale = edge;
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", STR_C("The size of the models at the edges of the band, as a share of their size on the line; between, it goes evenly from one to the other"));
}

void brush_object_list::render_look()
{
	using enum scatter::vary;
	ImGui::SeparatorText(STR_C("Turn##brush"));
	auto turn_random{look.turn == random};
	if (ImGui::RadioButton(STR_C("Fixed##brushturn"), false == turn_random))
		look.turn = fixed;
	item_tooltip("Every model turned by the same angles, set below");
	ImGui::SameLine();
	if (ImGui::RadioButton(STR_C("Random##brushturn"), turn_random))
		look.turn = random;
	item_tooltip("Each model turned by its own random angles, within the range set below");
	if (look.turn == fixed)
	{
		drag3_below(STR_C("Angles x y z##brush"), &look.angles.x, 0.5f, -180.0f, 180.0f, "%.1f°");
		item_tooltip("The angles every model is turned by, in degrees: x and z tilt it, y turns it round");
	}
	else
	{
		drag3_below(STR_C("Each way x y z##brushturn"), &look.angle_range.x, 0.5f, 0.0f, 180.0f, "±%.1f°");
		if (ImGui::IsItemHovered())
			ImGui::SetTooltip("%s", STR_C("Each model turned by a random angle up to this much each way: x and z tilt it, y turns it round (180: any way)"));
	}
	ImGui::SeparatorText(STR_C("Scale##brush"));
	auto size_random{look.size == random};
	if (ImGui::RadioButton(STR_C("Fixed##brushscale"), false == size_random))
		look.size = fixed;
	item_tooltip("Every model scaled the same, as set below");
	ImGui::SameLine();
	if (ImGui::RadioButton(STR_C("Random##brushscale"), size_random))
		look.size = random;
	item_tooltip("Each model scaled by its own random share, within the range set below");
	if (look.size == fixed)
	{
		drag3_below(STR_C("Percent x y z##brush"), &look.scale.x, 0.5f, 1.0f, 1000.0f, "%.0f%%");
		item_tooltip("The size of every model on each axis, in percent of its own size; 100: unchanged");
	}
	else
	{
		ImGui::Checkbox(STR_C("The same on every axis##brush"), &look.same_scale);
		item_tooltip("One random share for all three axes, so the models keep their proportions; off: a share of its own for each axis");
		if (look.same_scale)
			ImGui::DragFloat(STR_C("Each way##brushscale"), &look.scale_range.x, 0.5f, 0.0f, 99.0f, "±%.0f%%", ImGuiSliderFlags_AlwaysClamp);
		else
			drag3_below(STR_C("Each way x y z##brushscale"), &look.scale_range.x, 0.5f, 0.0f, 99.0f, "±%.0f%%");
		if (ImGui::IsItemHovered())
			ImGui::SetTooltip("%s", STR_C("Each model scaled by a random share up to this much each way from its own size (100%); the fixed percent isn't used"));
	}
}

nodebank_panel::nodebank_panel(std::string const &Name, bool const Isopen) : ui_panel(Name, Isopen)
{
	size_min = {100, 50};
	size_max = {1000, 1000};

	m_nodesearch.fill('\0');

	std::ifstream file;
	file.open("nodebank.txt", std::ios_base::in | std::ios_base::binary);

	std::string line;
	while (std::getline(file, line))
	{
		if (line.size() < 4)
		{
			continue;
		}
		auto const labelend{line.find("node")};
		auto const nodedata{labelend == std::string::npos ? std::string{} : line.substr(labelend)};
		// a line without a node is a label as a whole
		auto const label{labelend == 0 ? generate_node_label(nodedata) : line.substr(0, labelend)};

		m_nodebank.emplace_back(label, std::make_shared<std::string>(nodedata));
	}
	index_previews();
	// sort alphabetically content of each group
	auto groupbegin{m_nodebank.begin()};
	auto groupend{groupbegin};
	while (groupbegin != m_nodebank.end())
	{
		groupbegin = std::find_if(groupend, m_nodebank.end(), [](auto const &Entry) { return false == Entry.second->empty(); });
		groupend = std::find_if(groupbegin, m_nodebank.end(), [](auto const &Entry) { return Entry.second->empty(); });
		std::sort(groupbegin, groupend, [](auto const &Left, auto const &Right) { return Left.first < Right.first; });
	}
}
void nodebank_panel::nodebank_reload()
{
	m_nodebank.clear();
	// images made since are read anew
	if (m_previews)
	{
		m_previews->clear();
	}
	if (m_largepreviews)
	{
		m_largepreviews->clear();
	}
	std::ifstream file;
	file.open("nodebank.txt", std::ios_base::in | std::ios_base::binary);
	std::string line;
	while (std::getline(file, line))
	{
		if (line.size() < 4)
		{
			continue;
		}
		auto const labelend{line.find("node")};
		auto const nodedata{labelend == std::string::npos ? std::string{} : line.substr(labelend)};
		// a line without a node is a label as a whole
		auto const label{labelend == 0 ? generate_node_label(nodedata) : line.substr(0, labelend)};

		m_nodebank.emplace_back(label, std::make_shared<std::string>(nodedata));
	}
	index_previews();
	// sort alphabetically content of each group
	auto groupbegin{m_nodebank.begin()};
	auto groupend{groupbegin};
	while (groupbegin != m_nodebank.end())
	{
		groupbegin = std::find_if(groupend, m_nodebank.end(), [](auto const &Entry) { return false == Entry.second->empty(); });
		groupend = std::find_if(groupbegin, m_nodebank.end(), [](auto const &Entry) { return Entry.second->empty(); });
		std::sort(groupbegin, groupend, [](auto const &Left, auto const &Right) { return Left.first < Right.first; });
	}
}

void nodebank_panel::index_previews()
{
	m_previewpaths.clear();
	m_templatepreviews.clear();
	std::error_code error;
	m_previewfolder = std::filesystem::is_directory(editor_previews::folder, error);
	// entries with the same model and skin are numbered in the order of the file, the way the generator numbers them
	std::set<std::string, std::less<>> taken;
	for (auto const &[label, definition] : m_nodebank)
	{
		if (definition->empty())
		{
			continue;
		}
		auto const path{editor_previews::entry_preview_path(*definition)};
		if (path.empty())
		{
			continue;
		}
		auto const name{editor_previews::variant(path, taken)};
		taken.insert(name);
		m_previewpaths[definition.get()] = name + ".png";
		m_templatepreviews.try_emplace(*definition, name + ".png");
	}
}

void nodebank_panel::preview_popup(std::pair<std::string, std::shared_ptr<std::string>> const &Entry)
{
	// not while something's dragged, the tooltip of the drag is there then
	if (false == ImGui::IsItemHovered(ImGuiHoveredFlags_DelayNormal | ImGuiHoveredFlags_NoSharedDelay) || ImGui::GetDragDropPayload() != nullptr)
	{
		return;
	}
	// the generator makes the images 1024 pixels big; they're shown half as big, as much as the window has room for
	auto const imagesize{std::clamp(static_cast<int>(512.0f * Global.ui_scale), 256, 1024)};
	if (m_largepreviews == nullptr)
	{
		m_largepreviews = std::make_unique<editor_previews::image_cache>(imagesize, 16);
	}
	auto const *label{Entry.first.c_str()};
	while (*label == ' ')
	{
		++label;
	}
	ImGui::BeginTooltip();
	ImGui::TextUnformatted(label);
	std::string model;
	if (std::string skin; editor_previews::entry_model(*Entry.second, model, skin))
	{
		ImGui::TextDisabled("%s%s%s", model.c_str(), (skin.empty() || skin == "none") ? "" : "  ", (skin.empty() || skin == "none") ? "" : skin.c_str());
	}
	if (auto const lookup{m_previewpaths.find(Entry.second.get())}; lookup != m_previewpaths.end())
	{
		auto const side{std::min(static_cast<float>(imagesize), ImGui::GetMainViewport()->WorkSize.y * 0.6f)};
		auto texture{m_largepreviews->image(lookup->second)};
		if (texture == 0 && m_previews)
		{
			// the small image, until the big one is read
			texture = m_previews->image(lookup->second);
		}
		if (texture != 0)
		{
			ImGui::Image(static_cast<ImTextureID>(texture), ImVec2(side, side));
		}
		else
		{
			ImGui::TextDisabled("%s", m_largepreviews->missing(lookup->second) ? STR_C("no preview") : "...");
		}
	}
	ImGui::EndTooltip();
}

std::uint64_t nodebank_panel::preview_texture(std::string const &Path, char const *&Placeholder)
{
	if (Path.empty() || m_previews == nullptr)
	{
		Placeholder = STR_C("not a model");
		return 0;
	}
	auto const texture{m_previews->image(Path)};
	Placeholder = (m_previews->missing(Path) ? STR_C("no preview") : "...");
	return texture;
}

std::string const &nodebank_panel::template_preview(std::string const &Template) const
{
	static std::string const none;
	auto const lookup{m_templatepreviews.find(Template)};
	return lookup != m_templatepreviews.end() ? lookup->second : none;
}

void nodebank_panel::drag_entry(std::pair<std::string, std::shared_ptr<std::string>> const &Entry)
{
	// the scenery templates are placed with include directives, the lists of the models have no use for them
	if (Entry.second->empty() || Entry.second->starts_with(editor_includes::directive_mark))
	{
		return;
	}
	if (false == ImGui::BeginDragDropSource())
	{
		return;
	}
	ImGui::SetDragDropPayload(template_payload, Entry.second->data(), Entry.second->size());
	if (auto const lookup{m_previewpaths.find(Entry.second.get())}; lookup != m_previewpaths.end() && m_previews != nullptr)
	{
		if (auto const texture{m_previews->image(lookup->second)}; texture != 0)
		{
			auto const side{64.0f * std::max(1.0f, Global.ui_scale)};
			ImGui::Image(static_cast<ImTextureID>(texture), ImVec2(side, side));
		}
	}
	auto const *label{Entry.first.c_str()};
	while (*label == ' ')
	{
		++label;
	}
	ImGui::TextUnformatted(label);
	ImGui::TextDisabled("%s", STR_C("Drop it on a model set, or on the list of the brush or the area fill"));
	ImGui::EndDragDropSource();
}

void nodebank_panel::render_card(std::pair<std::string, std::shared_ptr<std::string>> const &Entry, ImVec2 const &Cell, float const Side)
{
	ImGui::PushID(Entry.second.get());
	auto const lookup{m_previewpaths.find(Entry.second.get())};
	char const *placeholder{nullptr};
	if (auto const texture{preview_texture(lookup != m_previewpaths.end() ? lookup->second : std::string{}, placeholder)}; card(Cell, Side, texture, placeholder, Entry.first.c_str(), Entry.second == m_selectedtemplate))
	{
		m_selectedtemplate = Entry.second;
		m_picked = true;
	}
	drag_entry(Entry);
	if (ImGui::IsItemHovered())
	{
		preview_popup(Entry);
	}
	ImGui::PopID();
}

void nodebank_panel::render_cards(std::vector<std::pair<std::string, std::shared_ptr<std::string>> const *> const &Entries)
{
	auto const &style{ImGui::GetStyle()};
	auto const side{std::max(16.0f, EditorSettings.nodebank_card() * Global.ui_scale)};
	auto const cell{card_cell(side)};
	auto const columns{card_columns(cell)};
	auto const rows{(static_cast<int>(Entries.size()) + columns - 1) / columns};
	ImGuiListClipper clipper;
	clipper.Begin(rows, cell.y + style.ItemSpacing.y);
	while (clipper.Step())
	{
		auto const last{std::min(clipper.DisplayEnd * columns, static_cast<int>(Entries.size()))};
		for (int index = clipper.DisplayStart * columns; index < last; ++index)
		{
			if (index % columns > 0)
			{
				ImGui::SameLine();
			}
			render_card(*Entries[index], cell, side);
		}
	}
	clipper.End();
}

void nodebank_panel::render_list(std::vector<std::pair<std::string, std::shared_ptr<std::string>> const *> const &Entries)
{
	for (auto const *entry : Entries)
	{
		ImGui::PushID(entry->second.get());
		if (auto const label{" " + entry->first}; list_item(label.c_str(), entry->second == m_selectedtemplate))
		{
			m_selectedtemplate = entry->second;
			m_picked = true;
		}
		drag_entry(*entry);
		preview_popup(*entry);
		ImGui::PopID();
	}
}

void nodebank_panel::render_templates_list(std::string const &Filter)
{
	EditorIncludes.start();
	if (EditorIncludes.searching() && EditorIncludes.ready().empty())
	{
		ImGui::TextDisabled("%s", STR_C("Looking for the templates..."));
		return;
	}
	auto const &templates{EditorIncludes.entries()};
	std::string const *category{nullptr};
	auto listed{0};
	for (auto const entryidx : EditorIncludes.ready())
	{
		auto const &entry{templates[entryidx]};
		if (false == Filter.empty() && false == contains(entry.name, Filter) && false == contains(entry.file, Filter) && false == contains(entry.category, Filter))
		{
			continue;
		}
		if (false == entry.category.empty() && (category == nullptr || *category != entry.category))
		{
			ImGui::TextDisabled(" %s", entry.category.c_str());
		}
		category = &entry.category;
		if (auto const label{std::format("{}{}  ({})##inc{}", entry.category.empty() ? " " : "   ", entry.name, data_name_to_utf8(entry.file), entryidx)}; list_item(label.c_str(), entry.statement == m_selectedtemplate))
		{
			m_selectedtemplate = entry.statement;
			m_picked = true;
		}
		item_tooltip("Chooses this template for Insert: LMB in the view places it where the cursor points, with the rotation set for Insert");
		++listed;
	}
	if (listed == 0)
	{
		ImGui::TextDisabled("%s", EditorIncludes.ready().empty() ? STR_C(" (none yet, describe the templates in the Include database window)") : STR_C(" (no match)"));
	}
}

void nodebank_panel::render_set_cards(int const Setid)
{
	auto const *set{EditorModelSets.find(Setid)};
	if (set == nullptr)
	{
		return;
	}
	// a bit smaller than in the node bank, the window of the sets is the smaller one
	auto const side{std::max(48.0f, EditorSettings.nodebank_card() * Global.ui_scale * 0.75f)};
	auto const cell{card_cell(side)};
	auto const columns{card_columns(cell)};
	for (int index = 0; index < static_cast<int>(set->templates.size()); ++index)
	{
		if (index % columns != 0)
		{
			ImGui::SameLine();
		}
		ImGui::PushID(index);
		char const *placeholder{nullptr};
		auto const texture{preview_texture(template_preview(set->templates[index]), placeholder)};
		auto const &label{index < static_cast<int>(set->labels.size()) ? set->labels[index] : set->templates[index]};
		if (card(cell, side, texture, placeholder, label.c_str(), index == m_setsentry))
		{
			m_setsentry = index;
		}
		if (ImGui::IsItemHovered())
		{
			ImGui::SetTooltip("%s", label.c_str());
		}
		ImGui::PopID();
	}
}

int nodebank_panel::place_window(bool const Island) const
{
	auto flags{ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoCollapse | (size.x > 0 ? ImGuiWindowFlags_NoResize : 0)};
	if (Island)
	{
		editor_ui::place_island(editor_ui::island::bank);
		flags = editor_ui::island_flags() | ImGuiWindowFlags_NoFocusOnAppearing;
	}
	else if (size.x > 0)
	{
		ImGui::SetNextWindowSize(ImVec2S(size.x, size.y));
	}
	else
	{
		ImGui::SetNextWindowSize(ImVec2S(440, 400), ImGuiCond_FirstUseEver);
	}
	if (false == Island && size_min.x > 0)
	{
		ImGui::SetNextWindowSizeConstraints(ImVec2S(size_min.x, size_min.y), ImVec2S(size_max.x, size_max.y));
	}
	return flags;
}

void nodebank_panel::render_settings(bool const Previews)
{
	if (ImGui::Button(STR_C("Reload node bank")))
	{
		nodebank_reload();
	}
	item_tooltip("Reads nodebank.txt again, for the templates added or changed outside of the editor");
	if (Previews)
	{
		ImGui::SameLine();
		auto card{EditorSettings.nodebank_card()};
		ImGui::SetNextItemWidth(std::min(ImGui::GetContentRegionAvail().x, 120.0f * Global.ui_scale));
		if (ImGui::SliderInt("##cardsize", &card, 48, 256, STR_C("%d px")))
		{
			EditorSettings.nodebank_card(card);
		}
		if (ImGui::IsItemDeactivatedAfterEdit())
		{
			EditorSettings.save();
		}
		if (ImGui::IsItemHovered())
		{
			ImGui::SetTooltip("%s", STR_C("Size of the cards with the previews"));
		}
	}
}

void nodebank_panel::update_previews()
{
	if (m_previews == nullptr)
	{
		m_previews = std::make_unique<editor_previews::image_cache>();
	}
	m_previews->update();
	if (false == m_previewfolder)
	{
		ImGui::TextDisabled("%s", STR_C("No previews yet: they're made by eu07 -generate-nodebank-previews"));
	}
}

std::vector<nodebank_panel::bank_group> nodebank_panel::listed_groups(std::string const &Ungrouped, std::string const &Filter) const
{
	std::vector<bank_group> groups;
	for (auto const &entry : m_nodebank)
	{
		if (entry.second->empty())
		{
			groups.push_back({&entry.first, {}});
			continue;
		}
		if (groups.empty())
		{
			// templates listed before the first header, as group_names() has them
			groups.push_back({&Ungrouped, {}});
		}
		auto &group{groups.back()};
		group.entries.push_back(&entry);
		if (false == Filter.empty() && contains(entry.first, Filter))
		{
			++group.matches;
		}
	}
	return groups;
}

void nodebank_panel::render_groups(std::vector<bank_group> const &Groups, std::string_view const Filter)
{
	auto const searching{false == Filter.empty()};
	for (int index = 0; index < static_cast<int>(Groups.size()); ++index)
	{
		auto const &group{Groups[index]};
		auto const count{searching ? group.matches : static_cast<int>(group.entries.size())};
		auto const label{std::format("{} ({})##group{}", *group.name, count, index)};
		if (searching && count == 0)
		{
			ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
		}
		// a group chosen while searching is shown whole, the search is done
		if (list_item(label.c_str(), false == searching && index == m_category))
		{
			m_category = index;
			m_nodesearch[0] = '\0';
		}
		item_tooltip("Shows the templates of this group on the right; the number is how many it has, or how many match the search");
		if (searching && count == 0)
		{
			ImGui::PopStyleColor();
		}
	}
	if (Global.editor_session)
	{
		ImGui::Separator();
		if (list_item(STR_C("Scenery templates (.inc)"), m_category == scenery_templates))
		{
			m_category = scenery_templates;
		}
		item_tooltip("The templates of the scenery described in the Include database window, placed as include with their parameters");
	}
}

void nodebank_panel::render_group_entries(std::vector<std::pair<std::string, std::shared_ptr<std::string>> const *> const &Entries, bool const Previews)
{
	if (Previews)
		render_cards(Entries);
	else
		render_list(Entries);
}

void nodebank_panel::render_found(std::vector<bank_group> const &Groups, std::string const &Filter, bool const Previews)
{
	std::vector<std::pair<std::string, std::shared_ptr<std::string>> const *> found;
	for (auto const &group : Groups)
	{
		if (group.matches == 0)
		{
			continue;
		}
		found.clear();
		for (auto const *entry : group.entries)
		{
			if (contains(entry->first, Filter))
			{
				found.push_back(entry);
			}
		}
		ImGui::SeparatorText(group.name->c_str());
		render_group_entries(found, Previews);
	}
}

void nodebank_panel::render_entries(std::vector<bank_group> const &Groups, std::string const &Filter, bool const Previews)
{
	if (m_category == scenery_templates)
		render_templates_list(Filter);
	else if (false == Filter.empty())
		render_found(Groups, Filter, Previews);
	else if (false == Groups.empty())
		render_group_entries(Groups[m_category].entries, Previews);
}

void nodebank_panel::render_panes(bool const Previews)
{
	// the list takes the rest of the window, but keeps a usable height when the sections above are expanded (the window scrolls then)
	auto const listheight{std::max(ImGui::GetContentRegionAvail().y, ImGui::GetTextLineHeightWithSpacing() * 10.0f)};
	if (Previews)
		update_previews();
	// two panes: the groups of the node bank on the left, like folders, and the entries of the chosen one on the right.
	// a search goes through all of them
	std::string const ungrouped{STR_C("(ungrouped)")};
	auto const searchfilter{std::string(m_nodesearch.data())};
	auto const categories{listed_groups(ungrouped, searchfilter)};
	if (auto const templates{Global.editor_session};
	    m_category >= static_cast<int>(categories.size()) || (m_category == scenery_templates && false == templates) || m_category < scenery_templates)
	{
		m_category = 0;
	}
	// the panes of the height of the table, inside the padding of its cells
	auto const paneheight{listheight - 2.0f * ImGui::GetStyle().CellPadding.y - 1.0f};
	if (ImGui::BeginTable("##nodebankpanes", 2, ImGuiTableFlags_Resizable | ImGuiTableFlags_BordersInnerV, ImVec2(-1, listheight)))
	{
		ImGui::TableSetupColumn("##groups", ImGuiTableColumnFlags_WidthFixed, 170.0f * Global.ui_scale);
		ImGui::TableSetupColumn("##entries", ImGuiTableColumnFlags_WidthStretch);
		ImGui::TableNextRow();
		ImGui::TableSetColumnIndex(0);
		if (ImGui::BeginChild("##groups", ImVec2(0, paneheight)))
			render_groups(categories, searchfilter);
		ImGui::EndChild();
		ImGui::TableSetColumnIndex(1);
		if (ImGui::BeginChild("##entries", ImVec2(0, paneheight)))
			render_entries(categories, searchfilter, Previews);
		ImGui::EndChild();
		ImGui::EndTable();
	}
}

void nodebank_panel::render_stand_in(int const Flags, bool const Island) const
{
	// the same window, so it keeps its place in the dock
	if (ImGui::Begin((m_standintitle + "###" + name()).c_str(), nullptr, Flags))
	{
		if (Island)
			editor_ui::island_shadow();
		m_standin();
	}
	ImGui::End();
}

void nodebank_panel::render_bank()
{
	if (m_largepreviews)
	{
		m_largepreviews->update();
	}
	if (ImGui::Button(m_setsopen ? STR_C("Close model sets") : STR_C("Model sets...")))
	{
		m_setsopen = !m_setsopen;
	}
	item_tooltip("Opens or closes the window of the model sets: lists of templates the Insert, Brush and Area fill tools pick from at random");
	// cards with the previews of the models, or the list
	ImGui::SameLine();
	auto previews{EditorSettings.nodebank_previews()};
	if (ImGui::Checkbox(STR_C("Previews"), &previews))
	{
		EditorSettings.nodebank_previews(previews);
		EditorSettings.save();
	}
	item_tooltip("Shows the templates as cards with pictures of the models; off: as a list of names");
	auto const moresettings{ImGui::TreeNode(STR_C("More settings"))};
	item_tooltip("Reloading the node bank and the size of the cards");
	if (moresettings)
	{
		render_settings(previews);
		ImGui::TreePop();
	}

	// the edit modes are chosen in the toolbar and set up in the tool options window, the gizmo and the node
	// properties are in the inspector: what's left here is the node bank itself
	ImGui::Separator();
	ImGui::PushItemWidth(-1);
	ImGui::InputTextWithHint(STR_C("Search"), STR_C("Search node bank"), m_nodesearch.data(), m_nodesearch.size());
	item_tooltip("Shows the templates of all the groups whose names contain this text; clicking a group on the left ends the search");
	render_panes(previews);
	ImGui::PopItemWidth();
}

void nodebank_panel::render()
{
	auto const island{editor_ui::islands()};
	// with the islands the node bank is a tray at the bottom, for the modes which insert models or brought there from the rail
	editor_ui::sets_shown(island && m_setsopen && editor_ui::tray_shown() && false == suppressed);
	if (island ? false == editor_ui::tray_shown() || suppressed : false == is_open || suppressed)
	{
		return;
	}

	auto const flags{place_window(island)};
	if (m_standin)
	{
		render_stand_in(flags, island);
		return;
	}
	if (auto const panelname{(title.empty() ? std::string{STR_C(m_name.c_str())} : title) + "###" + name()}; true == ImGui::Begin(panelname.c_str(), nullptr, flags))
	{
		if (island)
		{
			editor_ui::island_shadow();
		}
		render_bank();
	}

	ImGui::End();

	if (m_setsopen)
	{
		render_sets_window();
	}
}

bool nodebank_panel::set_combo(char const *Label, model_set_ref &Ref, char const *Manuallabel) const
{
	auto changed{false};
	if (auto const preview{set_name(Ref, Manuallabel)}; false == ImGui::BeginCombo(Label, preview.c_str()))
	{
		if (Manuallabel != nullptr)
			item_tooltip("Where each model is picked from at random: the list of your own below, one of the model sets (Model sets... in the node bank) or a whole node bank group");
		else
			item_tooltip("Where each model is picked from at random: one of the model sets (Model sets... in the node bank) or a whole node bank group");
		return false;
	}
	if (Manuallabel != nullptr && ImGui::Selectable(Manuallabel, Ref.kind == model_set_ref::source::manual))
	{
		Ref = model_set_ref{};
		changed = true;
	}
	ImGui::TextDisabled("%s", STR_C("User sets"));
	auto const &sets{EditorModelSets.sets()};
	if (sets.empty())
	{
		ImGui::TextDisabled("%s", STR_C("  (none yet, see Model sets...)"));
	}
	for (auto const &set : sets)
	{
		if (auto const label{std::format("  {} ({})##userset{}", set.name, set.templates.size(), set.id)}; ImGui::Selectable(label.c_str(), Ref.kind == model_set_ref::source::user && Ref.id == set.id))
		{
			Ref = {model_set_ref::source::user, set.id};
			changed = true;
		}
	}
	ImGui::TextDisabled("%s", STR_C("Node bank groups"));
	auto const groups{group_names()};
	for (int idx = 0; idx < static_cast<int>(groups.size()); ++idx)
	{
		if (auto const label{std::format("  {}##bankgroup{}", groups[idx], idx)}; ImGui::Selectable(label.c_str(), Ref.kind == model_set_ref::source::nodebank && Ref.id == idx))
		{
			Ref = {model_set_ref::source::nodebank, idx};
			changed = true;
		}
	}
	ImGui::EndCombo();
	return changed;
}

void nodebank_panel::manual_list(char const *Id, std::vector<std::string> &List, int &Selected)
{
	ImGui::PushID(Id);
	if (ImGui::BeginListBox("##list", ImVec2(-1, ImGui::GetTextLineHeightWithSpacing() * 6.5f)))
	{
		for (int idx = 0; idx < static_cast<int>(List.size()); ++idx)
		{
			if (auto const label{std::format("{}##{}", generate_node_label(List[idx]), idx)}; list_item(label.c_str(), Selected == idx))
				Selected = idx;
			item_tooltip("Click to choose the template; Remove takes the chosen one off the list");
		}
		if (List.empty())
		{
			ImGui::TextDisabled("%s", STR_C("(empty)"));
		}
		ImGui::EndListBox();
	}
	// a model dragged from the node bank onto the list goes to its end
	if (std::string dropped; dropped_template(dropped))
	{
		List.push_back(dropped);
	}
	if (ImGui::Button(STR_C("Add selected")) && node_selected())
	{
		List.push_back(*m_selectedtemplate);
	}
	if (ImGui::IsItemHovered())
	{
		ImGui::SetTooltip("%s", STR_C("Adds the template selected in the node bank list"));
	}
	same_line_if_fits(STR_C("Remove"));
	if (ImGui::Button(STR_C("Remove")) && Selected >= 0 && Selected < static_cast<int>(List.size()))
	{
		List.erase(List.begin() + Selected);
		Selected = -1;
	}
	item_tooltip("Takes the template chosen on the list off it");
	same_line_if_fits(STR_C("Clear"));
	if (ImGui::Button(STR_C("Clear")))
	{
		List.clear();
		Selected = -1;
	}
	item_tooltip("Empties the list at once, without asking");
	same_line_if_fits(STR_C("Save as set"));
	if (ImGui::Button(STR_C("Save as set")) && false == List.empty())
	{
		open_sets_window(EditorModelSets.create(STR_C("New set"), List));
	}
	item_tooltip("Makes a new model set of the templates on the list and opens it in the Model sets window, to name it");
	ImGui::PopID();
}

std::vector<std::string const *> nodebank_panel::set_entries(model_set_ref const &Ref) const
{
	std::vector<std::string const *> entries;
	if (Ref.kind == model_set_ref::source::user)
	{
		if (auto const *set = EditorModelSets.find(Ref.id))
		{
			for (auto const &entry : set->templates)
				entries.push_back(&entry);
		}
		return entries;
	}
	if (Ref.kind != model_set_ref::source::nodebank || Ref.id < 0)
		return entries;
	// the templates grouped as group_names() lists the groups: a header opens the next group
	int group{0};
	bool started{false};
	for (auto const &[label, definition] : m_nodebank)
	{
		if (definition->empty())
		{
			group += (started ? 1 : 0);
			started = true;
			continue;
		}
		started = true;
		if (group == Ref.id)
			entries.push_back(definition.get());
		else if (group > Ref.id)
			break;
	}
	return entries;
}

std::string const *nodebank_panel::random_template(model_set_ref const &Ref) const
{
	auto const entries{set_entries(Ref)};
	if (entries.empty())
		return nullptr;

	std::uniform_int_distribution<std::size_t> dist(0, entries.size() - 1);
	return entries[dist(Global.local_random_engine)];
}

std::string nodebank_panel::set_name(model_set_ref const &Ref, char const *Manuallabel) const
{
	switch (Ref.kind)
	{
	case model_set_ref::source::user:
	{
		auto const *set = EditorModelSets.find(Ref.id);
		return set != nullptr ? set->name : std::string{STR_C("(deleted set)")};
	}
	case model_set_ref::source::nodebank:
	{
		auto const groups{group_names()};
		return Ref.id >= 0 && Ref.id < static_cast<int>(groups.size()) ? format(STR_C("Node bank: %s"), groups[Ref.id].c_str()) : std::string{STR_C("(missing node bank group)")};
	}
	default:
		return Manuallabel != nullptr ? Manuallabel : STR_C("(none)");
	}
}

void nodebank_panel::open_sets_window(int const Setid)
{
	m_setsopen = true;
	if (Setid != 0)
	{
		m_setsselected = Setid;
		m_setsentry = -1;
	}
}

void nodebank_panel::render_set_list(float const Buttonsheight)
{
	auto const &sets{EditorModelSets.sets()};
	// the list of the sets takes up to a part of a narrow window, the templates of the set need the room
	ImGui::BeginChild("##setlist", ImVec2(std::min(190.0f * Global.ui_scale, ImGui::GetContentRegionAvail().x * 0.4f), -Buttonsheight), true);
	for (auto const &set : sets)
	{
		if (auto const label{std::format("{} ({})##set{}", set.name, set.templates.size(), set.id)}; list_item(label.c_str(), set.id == m_setsselected))
		{
			m_setsselected = set.id;
			m_setsentry = -1;
		}
		// a model dragged from the node bank onto a set goes to its end
		if (std::string dropped; dropped_template(dropped))
		{
			EditorModelSets.add(set.id, {dropped});
			m_setsselected = set.id;
			m_setsentry = -1;
		}
		item_tooltip("Click to show the templates of the set on the right; a model dragged here from the node bank goes to the end of the set");
	}
	if (sets.empty())
	{
		ImGui::TextDisabled("%s", STR_C("No sets yet"));
	}
	ImGui::EndChild();
	if (ImGui::Button(STR_C("New")))
	{
		open_sets_window(EditorModelSets.create(STR_C("New set")));
	}
	if (ImGui::IsItemHovered())
	{
		ImGui::SetTooltip("%s", STR_C("Makes an empty set. \"Save as set\" on a brush or area fill list makes one too.\nThe sets are chosen in Insert (random model), Brush and Area fill"));
	}
}

editor_model_set const *nodebank_panel::render_set_buttons(editor_model_set const &Edited)
{
	auto const *edited{&Edited};
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Duplicate")))
	{
		open_sets_window(EditorModelSets.create(format(STR_C("%s copy"), edited->name.c_str()), edited->templates));
		edited = EditorModelSets.find(m_setsselected);
	}
	item_tooltip("Makes a copy of the chosen set, with the same templates");
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Delete")))
	{
		ImGui::OpenPopup("##deleteset");
	}
	item_tooltip("Deletes the chosen set, after asking");
	if (ImGui::BeginPopup("##deleteset"))
	{
		ImGui::Text(STR_C("Delete set \"%s\"?"), edited->name.c_str());
		if (ImGui::Button(STR_C("Delete##confirm")))
		{
			EditorModelSets.remove(edited->id);
			edited = nullptr;
			ImGui::CloseCurrentPopup();
		}
		item_tooltip("Deletes the set; the models already placed with it stay in the scenery");
		ImGui::SameLine();
		if (ImGui::Button(STR_C("Cancel")))
		{
			ImGui::CloseCurrentPopup();
		}
		item_tooltip("Keeps the set");
		ImGui::EndPopup();
	}
	return edited;
}

void nodebank_panel::render_set_name(editor_model_set const &Edited)
{
	if (m_setsnameid != Edited.id)
	{
		// selection changed, load its name into the edit buffer
		*std::format_to_n(m_setsname.data(), m_setsname.size() - 1, "{}", Edited.name).out = '\0';
		m_setsnameid = Edited.id;
	}
	ImGui::PushItemWidth(ImGui::GetContentRegionAvail().x - ImGui::CalcTextSize(STR_C("Rename")).x - ImGui::GetStyle().FramePadding.x * 2 - ImGui::GetStyle().ItemSpacing.x);
	auto const entered{ImGui::InputText("##setname", m_setsname.data(), m_setsname.size(), ImGuiInputTextFlags_EnterReturnsTrue)};
	item_tooltip("The name of the chosen set; Enter or Rename applies it");
	ImGui::PopItemWidth();
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Rename")) || entered)
	{
		EditorModelSets.rename(Edited.id, m_setsname.data());
		m_setsnameid = 0; // reload, the name could have been adjusted to stay unique
	}
	item_tooltip("Gives the set the name typed beside; if another set has that name, it is changed to stay unique");
}

void nodebank_panel::render_set_entries(editor_model_set const &Edited, float const Buttonsheight)
{
	ImGui::BeginChild("##setentries", ImVec2(0, -Buttonsheight * 2), true);
	// with the previews of the models, as in the node bank
	if (EditorSettings.nodebank_previews() && m_previews != nullptr)
	{
		render_set_cards(Edited.id);
	}
	else
	{
		for (int idx = 0; idx < static_cast<int>(Edited.labels.size()); ++idx)
		{
			if (auto const label{std::format("{}##entry{}", Edited.labels[idx], idx)}; list_item(label.c_str(), idx == m_setsentry))
				m_setsentry = idx;
			item_tooltip("Click to choose the template; Remove takes the chosen one out of the set");
		}
	}
	if (Edited.templates.empty())
	{
		ImGui::TextDisabled("%s", STR_C("(empty) select a template in the node bank and press \"Add selected\""));
		ImGui::TextDisabled("%s", STR_C("or drag models here from the node bank"));
	}
	ImGui::EndChild();
	if (std::string dropped; dropped_template(dropped))
	{
		EditorModelSets.add(Edited.id, {dropped});
	}
}

void nodebank_panel::render_set_changes(int const Setid)
{
	if (ImGui::Button(STR_C("Add selected")) && node_selected())
	{
		EditorModelSets.add(Setid, {*m_selectedtemplate});
	}
	if (ImGui::IsItemHovered())
	{
		ImGui::SetTooltip("%s", STR_C("Adds the template selected in the node bank list"));
	}
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Remove")) && m_setsentry >= 0)
	{
		EditorModelSets.erase(Setid, static_cast<std::size_t>(m_setsentry));
		m_setsentry = -1;
	}
	item_tooltip("Takes the template chosen in the set out of it");
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Clear")))
	{
		ImGui::OpenPopup("##clearset");
	}
	item_tooltip("Takes all the templates out of the set, after asking; the set itself stays");
	if (ImGui::BeginPopup("##clearset"))
	{
		ImGui::TextUnformatted(STR_C("Remove all templates from this set?"));
		if (ImGui::Button(STR_C("Clear##confirm")))
		{
			EditorModelSets.clear(Setid);
			m_setsentry = -1;
			ImGui::CloseCurrentPopup();
		}
		item_tooltip("Takes all the templates out of the set");
		ImGui::SameLine();
		if (ImGui::Button(STR_C("Cancel")))
		{
			ImGui::CloseCurrentPopup();
		}
		item_tooltip("Leaves the set as it is");
		ImGui::EndPopup();
	}
}

// whole node bank group at once
void nodebank_panel::render_set_group(int const Setid)
{
	ImGui::PushItemWidth(ImGui::GetContentRegionAvail().x - ImGui::CalcTextSize(STR_C("Add group")).x - ImGui::GetStyle().FramePadding.x * 2 - ImGui::GetStyle().ItemSpacing.x);
	auto const groups{group_names()};
	m_setsgroup.id = groups.empty() ? -1 : std::clamp(m_setsgroup.id, 0, static_cast<int>(groups.size()) - 1);
	if (ImGui::BeginCombo("##addgroup", m_setsgroup.id >= 0 ? groups[m_setsgroup.id].c_str() : STR_C("(no node bank groups)")))
	{
		for (int idx = 0; idx < static_cast<int>(groups.size()); ++idx)
		{
			if (auto const label{std::format("{}##addgroup{}", groups[idx], idx)}; ImGui::Selectable(label.c_str(), idx == m_setsgroup.id))
				m_setsgroup.id = idx;
		}
		ImGui::EndCombo();
	}
	else
	{
		item_tooltip("The node bank group Add group puts in the set");
	}
	ImGui::PopItemWidth();
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Add group")))
	{
		std::vector<std::string> templates;
		for (auto const *entry : set_entries(m_setsgroup))
			templates.push_back(*entry);
		EditorModelSets.add(Setid, templates);
	}
	item_tooltip("Adds every template of the node bank group chosen beside to the end of the set");
}

void nodebank_panel::render_sets_window()
{
	// with the islands the model sets share the tray with the node bank
	auto const island{editor_ui::place_island(editor_ui::island::sets)};
	if (false == island)
		ImGui::SetNextWindowSize(ImVec2S(600, 380), ImGuiCond_FirstUseEver);
	if (false == ImGui::Begin((std::string(STR_C("Model sets")) + "###modelsets").c_str(), &m_setsopen, island ? (editor_ui::island_flags() & ~ImGuiWindowFlags_NoTitleBar) : ImGuiWindowFlags_NoCollapse))
	{
		ImGui::End();
		return;
	}
	if (island)
		editor_ui::island_shadow();

	auto const &sets{EditorModelSets.sets()};
	if (EditorModelSets.find(m_setsselected) == nullptr)
	{
		m_setsselected = sets.empty() ? 0 : sets.front().id;
		m_setsentry = -1;
	}

	// left side: the sets
	auto const buttonsheight{ImGui::GetFrameHeightWithSpacing()};
	ImGui::BeginGroup();
	render_set_list(buttonsheight);
	auto const *edited{EditorModelSets.find(m_setsselected)};
	if (edited != nullptr)
	{
		edited = render_set_buttons(*edited);
	}
	ImGui::EndGroup();

	ImGui::SameLine();

	// right side: content of the selected set
	ImGui::BeginGroup();
	if (edited != nullptr)
	{
		render_set_name(*edited);
		render_set_entries(*edited, buttonsheight);
		auto const setid{edited->id};
		render_set_changes(setid);
		render_set_group(setid);
	}
	ImGui::EndGroup();

	ImGui::End();
}

void nodebank_panel::add_template(const std::string &desc)
{

	auto const label{generate_node_label(desc)};
	m_nodebank.emplace_back(label, std::make_shared<std::string>(desc));

	std::ofstream file;
	file.open("nodebank.txt", std::ios_base::out | std::ios_base::app | std::ios_base::binary);
	file << label << " " << desc;
}

bool nodebank_panel::pick(std::size_t const Index)
{
	std::size_t index{0};
	for (auto const &entry : m_nodebank)
	{
		// the headers of the groups have no definition
		if (entry.second->empty())
			continue;
		if (index == Index)
		{
			m_selectedtemplate = entry.second;
			m_picked = true;
			return true;
		}
		++index;
	}
	return false;
}

const std::string *nodebank_panel::get_active_template() const
{
	return m_selectedtemplate.get();
}

bool nodebank_panel::node_selected() const
{
	// scenery templates are placed with include directives, the tools which scatter nodes have no use for them
	return m_selectedtemplate && false == m_selectedtemplate->empty() && false == m_selectedtemplate->starts_with(editor_includes::directive_mark);
}

std::vector<std::string> nodebank_panel::group_names() const
{
	std::vector<std::string> names;
	for (auto const &[label, definition] : m_nodebank)
	{
		if (definition->empty())
			names.emplace_back(label);
		else if (names.empty())
			names.emplace_back(STR_C("(ungrouped)")); // templates listed before the first header
	}
	return names;
}

std::string nodebank_panel::generate_node_label(std::string const &Input) const
{

	auto tokenizer{cParser(Input)};
	tokenizer.getTokens(9, false); // skip leading tokens
	auto model{tokenizer.getToken<std::string>(false)};
	auto texture{tokenizer.getToken<std::string>(false)};
	replace_slashes(model);
	erase_extension(model);
	replace_slashes(texture);
	return texture == "none" ? model : model + " (" + texture + ")";
}

void functions_panel::update(scene::basic_node const *Node)
{
	m_node = Node;

	if (false == is_open)
	{
		return;
	}

	text_lines.clear();
	m_grouplines.clear();

	std::string textline;
}

void functions_panel::render()
{

	if (false == is_open)
	{
		return;
	}

	auto flags = ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoCollapse | (size.x > 0 ? ImGuiWindowFlags_NoResize : 0);

	if (size.x > 0)
	{
		ImGui::SetNextWindowSize(ImVec2S(size.x, size.y));
	}
	if (size_min.x > 0)
	{
		ImGui::SetNextWindowSizeConstraints(ImVec2S(size_min.x, size_min.y), ImVec2(static_cast<float>(size_max.x), static_cast<float>(size_max.y)));
	}
	if (auto const panelname{(title.empty() ? std::string{STR_C(m_name.c_str())} : title) + "###" + m_name}; true == ImGui::Begin(panelname.c_str(), nullptr, flags))
	{
		// header section
		render_controls();
		for (auto const &line : text_lines)
		{
			ImGui::TextColored(ui_style::Ink(ImVec4(line.color.r, line.color.g, line.color.b, line.color.a)), "%s", line.data.c_str());
		}
	}
	ImGui::End();
}

void functions_panel::render_controls()
{
	// order matches rotation_mode
	std::array const modes{STR_C("Random"), STR_C("Fixed"), STR_C("Default (from template)")};
	if (auto current{static_cast<int>(rot_mode)}; ImGui::Combo(STR_C("Rotation"), &current, modes.data(), static_cast<int>(modes.size())))
	{
		rot_mode = static_cast<rotation_mode>(current);
	}
	item_tooltip("How an inserted model is turned round: by a random angle, by the angle set below, or as its template has it");
	if (rot_mode == FIXED)
	{
		ImGui::SliderFloat(STR_C("Rotation value"), &rot_value, 0.0f, 360.0f, STR_C("%.1f deg"));
		item_tooltip("The angle every inserted model is turned round by, in degrees from 0 to 360; Ctrl+click to type it");
	}
}

namespace
{

auto const layer_itemlabels{std::to_array<std::pair<char const *, scene::layer_item>>({{"models", scene::layer_item::model},
                                                                       {"tracks", scene::layer_item::track},
                                                                       {"traction", scene::layer_item::traction},
                                                                       {"power sources", scene::layer_item::powersource},
                                                                       {"memory cells", scene::layer_item::memcell},
                                                                       {"event launchers", scene::layer_item::launcher},
                                                                       {"events", scene::layer_item::event},
                                                                       {"vehicles", scene::layer_item::vehicle},
                                                                       {"sounds", scene::layer_item::sound},
                                                                       {"terrain shapes", scene::layer_item::shape},
                                                                       {"lines", scene::layer_item::lines}})};

// what the layer holds, a line per kind of item
std::string layer_content(scene::basic_layer const &Layer)
{
	std::string content;
	for (auto const &[itemname, itemkind] : layer_itemlabels)
	{
		auto const count{Layer.items[static_cast<std::size_t>(itemkind)]};
		if (count > 0)
		{
			content += std::format("{}{}: {}", content.empty() ? "" : "\n", STR_C(itemname), count);
		}
	}
	return content;
}

// two names of a scenery file are the same file (separators, case)
bool same_scenery_file(std::filesystem::path const &A, std::filesystem::path const &B)
{
	auto a{A.lexically_normal().generic_string()};
	auto b{B.lexically_normal().generic_string()};
	std::ranges::transform(a, a.begin(), [](unsigned char const C) { return static_cast<char>(std::tolower(C)); });
	std::ranges::transform(b, b.begin(), [](unsigned char const C) { return static_cast<char>(std::tolower(C)); });
	return a == b;
}

std::string layer_name(scene::layer_handle const Layer)
{
	return scene::Layers.valid(Layer) ? data_name_to_utf8(scene::Layers.layer(Layer).name) : std::string{STR_C("(none)")};
}

// button which can be greyed out, with an explanation shown when it's hovered
bool action_button(char const *Label, bool const Enabled, std::string const &Reason = std::string())
{
	if (false == Enabled)
	{
		ImGui::PushStyleVar(ImGuiStyleVar_Alpha, ImGui::GetStyle().Alpha * 0.5f);
	}
	auto const clicked{ImGui::Button(Label) && Enabled};
	if (false == Enabled)
	{
		ImGui::PopStyleVar();
		if (false == Reason.empty() && ImGui::IsItemHovered())
		{
			ImGui::SetTooltip("%s", Reason.c_str());
		}
	}
	return clicked;
}

// text field bound to a string
bool input_text(char const *Label, std::string &Value)
{
	std::array<char, 256> buffer{};
	Value.copy(buffer.data(), buffer.size() - 1);
	if (false == ImGui::InputText(Label, buffer.data(), buffer.size()))
	{
		return false;
	}
	Value = buffer.data();
	return true;
}

ImVec4 const status_errorcolor{1.0f, 0.45f, 0.4f, 1.0f};

// the unit of a parameter which places the template, shown in its tooltip
char const *parameter_unit(std::string_view const Role)
{
	if (Role.starts_with("pos."))
		return " (m)";
	if (Role.starts_with("rot."))
		return " (°)";
	return "";
}

// the field of the value of a parameter: a number dragged for the roles which are one, else a text. returns: whether the value was
// changed, a text once its field is left
bool include_value_field(std::string const &Label, std::string_view const Role, std::string &Value)
{
	char *end{nullptr};
	auto number{std::strtod(Value.c_str(), &end)};
	if ((Role.starts_with("pos.") || Role.starts_with("rot.") || Role == "number") && false == Value.empty() && *end == '\0')
	{
		if (false == ImGui::DragScalar(Label.c_str(), ImGuiDataType_Double, &number, Role.starts_with("pos.") ? 0.05f : 0.5f, nullptr, nullptr, "%.3f"))
		{
			return false;
		}
		Value = editor_includes::number(number);
		return true;
	}
	// applied once the field is left, so the template isn't processed with a half-typed value
	input_text(Label.c_str(), Value);
	return ImGui::IsItemDeactivatedAfterEdit();
}

// a row of the list of the templates. returns: whether it was clicked
bool include_row(include_entry const &Entry, std::size_t const Index, bool const Chosen)
{
	std::string marker;
	if (Entry.complete)
	{
		marker = std::string{STR_C("[ready]")} + "  ";
	}
	else if (Entry.described)
	{
		marker = std::string{STR_C("[incomplete]")} + "  ";
	}
	auto const label{std::format("{}{}{}{}##{}", marker, data_name_to_utf8(Entry.file), Entry.name.empty() ? "" : "  -  ", Entry.name, Index)};
	if (false == Entry.described)
	{
		ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
	}
	auto const clicked{list_item(label.c_str(), Chosen)};
	if (false == Entry.described)
	{
		ImGui::PopStyleColor();
	}
	if (false == Entry.complete && false == Entry.issue.empty() && ImGui::IsItemHovered())
	{
		ImGui::SetTooltip(STR_C("Not in the node bank: %s"), Entry.issue.c_str());
	}
	return clicked;
}

// a row of the table of the parameters of a template which takes Used of them
void include_parameter_row(include_parameter &Parameter, int const Used)
{
	ImGui::PushID(Parameter.id);
	ImGui::AlignTextToFramePadding();
	// parameters which keep the template out of the node bank stand out
	if (Parameter.id <= Used && Parameter.value.empty() && false == editor_includes::automatic(Parameter.role))
	{
		ImGui::TextColored(ui_style::Ink(status_errorcolor), "(p%d)", Parameter.id);
	}
	else
	{
		ImGui::Text("(p%d)", Parameter.id);
	}
	ImGui::NextColumn();
	ImGui::PushItemWidth(-1.0f);
	if (ImGui::BeginCombo("##role", Parameter.role.c_str()))
	{
		for (auto const &role : editor_includes::roles)
		{
			if (ImGui::Selectable(role.c_str(), role == Parameter.role))
			{
				Parameter.role = role;
			}
		}
		ImGui::EndCombo();
	}
	ImGui::PopItemWidth();
	ImGui::NextColumn();
	ImGui::PushItemWidth(-1.0f);
	input_text("##label", Parameter.label);
	ImGui::PopItemWidth();
	ImGui::NextColumn();
	ImGui::PushItemWidth(-1.0f);
	input_text("##default", Parameter.value);
	ImGui::PopItemWidth();
	ImGui::NextColumn();
	ImGui::PopID();
}

// what the node bank is going to make of the description of a template which takes Used parameters
void include_completeness(include_info const &Info, int const Used)
{
	ImGui::PushTextWrapPos(0.0f);
	if (std::string issue; editor_includes::complete(Info, Used, &issue))
	{
		ImGui::TextUnformatted(STR_C("Complete: once saved, the template is offered by the node bank (Insert tab, Scenery templates)."));
	}
	else
	{
		ImGui::TextColored(ui_style::Ink(status_errorcolor), STR_C("Not for the node bank yet: %s."), issue.c_str());
	}
	ImGui::PopTextWrapPos();
	if (ImGui::IsItemHovered())
	{
		ImGui::SetTooltip("%s", STR_C("A template placed from the node bank gets the cursor location in the pos.* parameters, the rotation set in the\n"
		                  "Insert tab in rot.y, and a unique name (the default value followed by a random suffix) in the name parameter.\n"
		                  "The other parameters receive their default values."));
	}
}

} // namespace

void itemproperties_panel::render_include()
{
	auto &include{*m_include};
	include.active = false;

	ImGui::Text(STR_C("include: %s"), data_name_to_utf8(include.target).c_str());
	if (false == include.info.name.empty())
	{
		ImGui::TextDisabled("%s", include.info.name.c_str());
	}
	if (false == include.issue.empty())
	{
		ImGui::PushTextWrapPos(0.0f);
		ImGui::TextColored(ui_style::Ink(status_errorcolor), "%s", include.issue.c_str());
		ImGui::PopTextWrapPos();
		return;
	}
	if (include.values.empty())
	{
		ImGui::TextDisabled("%s", STR_C("The template takes no parameters."));
		return;
	}

	ImGui::PushItemWidth(ImGui::GetFontSize() * 14.0f);
	for (std::size_t idx = 0; idx < include.values.size(); ++idx)
	{
		auto const id{static_cast<int>(idx + 1)};
		auto const lookup{std::ranges::find_if(include.info.parameters, [id](include_parameter const &Parameter) { return Parameter.id == id; })};
		auto const described{lookup != std::end(include.info.parameters)};
		auto const role{described ? lookup->role : std::string{"free"}};
		// the label from the description, or what the description tells about the parameter
		auto label{role != "free" ? role : std::format("(p{})", id)};
		if (described && false == lookup->label.empty())
		{
			label = lookup->label;
		}
		auto &value{include.values[idx]};

		ImGui::PushID(id);
		if (include_value_field(label, role, value))
		{
			include.changed = true;
		}
		include.active |= ImGui::IsItemActive();
		if (ImGui::IsItemHovered())
		{
			ImGui::SetTooltip("(p%d), %s%s", id, role.c_str(), parameter_unit(role));
		}
		ImGui::PopID();
	}
	ImGui::PopItemWidth();

	ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(ImGuiCol_TextDisabled));
	ImGui::TextWrapped("%s", STR_C("Models of the template follow the changes at once, the rest of it once the scenery is saved and loaded again."));
	ImGui::PopStyleColor();
}

void layers_panel::report(std::string_view const Status, bool const Error)
{
	status = Status;
	status_error = Error;
}

// merges the selected layer into the one chosen in the popup it opens
void layers_panel::render_merge_button(bool const Selected, bool const Removed)
{
	// the scenario file is what holds the scenery together, it stays where it is
	if (auto const mergeable{Selected && false == Removed && (scene::Layers.layer(m_selected).created || false == scene::Layers.layer(m_selected).sites.empty())};
	    false == action_button(STR_C("Merge into..."), mergeable, Selected && false == Removed ? STR("The scenario file can't be merged into another layer") : STR("Select a layer first")))
	{
		return;
	}
	// the layer which includes the selected one is the most likely target
	m_mergetarget = scene::Layers.resolve(scene::Layers.layer(m_selected).parent);
	if (std::string reason; false == scene::Layers.can_merge(m_selected, m_mergetarget, reason))
	{
		m_mergetarget = null_handle;
	}
	ImGui::OpenPopup(STR_C("Merge layer"));
}

// the row of the buttons over the list
void layers_panel::render_buttons()
{
	auto const selected{m_selected != null_handle};
	auto const removed{selected && scene::Layers.layer(m_selected).removed};
	std::string reason{STR("Select a layer first")};

	if (ImGui::Button(STR_C("New...")))
	{
		m_newname[0] = '\0';
		m_newparent = (selected && false == removed && false == scene::Layers.layer(m_selected).binary ? m_selected : scene::layer_handle{1});
		m_popuperror.clear();
		ImGui::OpenPopup(STR_C("New layer"));
	}
	ImGui::SameLine();
	if (removed)
	{
		if (ImGui::Button(STR_C("Restore")))
		{
			scene::Layers.restore(m_selected);
			report(format(STR_C("Layer \"%s\" restored"), layer_name(m_selected).c_str()));
		}
	}
	else if (action_button(STR_C("Remove..."), selected && scene::Layers.can_remove(m_selected, reason), reason))
	{
		ImGui::OpenPopup(STR_C("Remove layer"));
	}
	ImGui::SameLine();
	render_merge_button(selected, removed);
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Save")) && save)
	{
		save();
	}
	if (ImGui::IsItemHovered())
	{
		ImGui::SetTooltip("%s", STR_C("Writes changed nodes and layers to the scenery files (Ctrl+S)"));
	}
}

// the outcome of the most recent operation
void layers_panel::render_status() const
{
	if (status.empty())
	{
		return;
	}
	ImGui::PushTextWrapPos(0.0f);
	if (status_error)
	{
		ImGui::TextColored(ui_style::Ink(status_errorcolor), "%s", status.c_str());
	}
	else
	{
		ImGui::TextUnformatted(status.c_str());
	}
	ImGui::PopTextWrapPos();
}

// the content of the window
void layers_panel::render_layers()
{
	if (scene::Layers.empty())
	{
		// layers are established only when the scenery is loaded for editing, regular load skips the bookkeeping
		ImGui::TextDisabled("%s", STR_C("Scenery layers are available in an edit session.\nStart the simulator with: -edit <scenery file>"));
		return;
	}
	if (false == scene::Layers.listed(m_selected))
	{
		m_selected = null_handle;
	}
	render_buttons();
	ImGui::Separator();

	render_list();

	render_status();

	render_popups();
}

void layers_panel::render()
{
	auto const island{editor_ui::islands()};
	if (island && focus)
	{
		// asked for (the orthophoto of the map menu, the layer of a node): its drawer is opened
		editor_ui::show_drawer(editor_ui::drawer::layers);
		focus = false;
	}
	// with the islands the layers are a drawer by the rail, shown from it
	if (island ? editor_ui::shown_drawer() != editor_ui::drawer::layers : false == is_open)
	{
		return;
	}

	auto const panelname{(title.empty() ? std::string{STR_C(m_name.c_str())} : title) + "###" + m_name};
	if (island)
	{
		editor_ui::place_island(editor_ui::island::drawer);
	}
	else
	{
		// initially next to the toolset window
		ImGui::SetNextWindowPos(ImVec2S(520, 60), ImGuiCond_FirstUseEver);
		ImGui::SetNextWindowSize(ImVec2S(440, 340), ImGuiCond_FirstUseEver);
	}
	if (focus)
	{
		ImGui::SetNextWindowFocus();
		focus = false;
	}
	if (auto const flags{island ? editor_ui::island_flags() : ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoCollapse}; ImGui::Begin(panelname.c_str(), island ? nullptr : &is_open, flags))
	{
		if (island)
		{
			editor_ui::island_shadow();
			ImGui::TextUnformatted(STR_C("Layers"));
			ImGui::Spacing();
		}
		render_layers();
	}
	ImGui::End();
}

namespace
{

// the layer a catenary file belongs to
scene::layer_handle catenaryFileLayer(std::string const &File)
{
	auto const owner{static_cast<scene::layer_handle>(catenary_scene_file_layer(File))};
	return owner == 0 ? scene::layer_handle{1} : scene::Layers.resolve(owner);
}

// the layer as listed: its name under the ones which include it, how much it has and what's special about it
std::string layerLabel(scene::layer_handle const Handle, bool const Removed, bool const Writable)
{
	auto const &layer{scene::Layers.layer(Handle)};
	// the catenary entries kept in the file of the layer itself (an inline catenary file) count among its nodes (the user 2026-12-19)
	auto items{layer.item_count()};
	for (auto const &file : catenary_scene_files())
	{
		if (catenary_scene_file_inline(file) && catenaryFileLayer(file) == Handle)
		{
			items += catenary_scene_file_entries(file);
		}
	}
	auto label{std::string(2 * scene::Layers.depth(Handle), ' ') + layer_name(Handle) + " (" + (layer.binary ? std::string{STR_C("binary terrain")} : std::to_string(items)) + ")"};
	if (layer.created)
	{
		label += std::string{"  "} + STR_C("[new]");
	}
	if (Removed)
	{
		label += std::string{"  "} + STR_C("[removed]");
	}
	else if (false == Writable)
	{
		label += std::string{"  "} + STR_C("[read-only]");
	}
	else if (layer.late)
	{
		label += std::string{"  "} + STR_C("[after FirstInit]");
	}
	// the catenary straight in the file of the layer, the new poles of the catenary editor go there
	if (auto const &target{catenary_scene_target()}; false == target.empty() && catenary_scene_file_inline(target) && same_scenery_file(layer.name, target))
	{
		label += std::string{"  "} + STR_C("[new catenary goes here]");
	}
	return label;
}

std::string layerTooltip(scene::layer_handle const Handle, bool const Removed, bool const Writable, std::string const &Readonly)
{
	auto const &layer{scene::Layers.layer(Handle)};
	std::string content;
	if (layer.created)
	{
		content = STR("New layer, its file is created on save");
	}
	else if (Removed)
	{
		content = STR("Dropped from the scenery on save");
	}
	else
	{
		content = STR("Scenery file");
	}
	if (scene::Layers.valid(layer.parent))
	{
		content += "\n" + format(STR_C("included by: %s"), layer_name(scene::Layers.resolve(layer.parent)).c_str());
	}
	if (false == Writable)
	{
		content += "\n" + format(STR_C("read-only: %s"), Readonly.c_str());
	}
	if (layer.late)
	{
		content += std::string{"\n"} + STR_C("loaded after the scenario initialization (FirstInit): takes no new nodes, only vehicles belong there");
	}
	if (auto const items{layer_content(layer)}; false == items.empty())
	{
		content += "\n" + items;
	}
	return content;
}

} // namespace

void layers_panel::render_layer_flags(scene::layer_handle const Handle, bool const Active, bool const Removed)
{
	auto const &layer{scene::Layers.layer(Handle)};
	// active layer receives new nodes, so it can't be hidden nor locked. removed layer is out of the picture altogether
	auto const fixed{Active || Removed};
	if (auto visible{layer.visible}; ImGui::Checkbox("##visible", &visible) && false == fixed)
	{
		scene::Layers.visible(Handle, visible);
	}
	if (ImGui::IsItemHovered())
	{
		ImGui::SetTooltip("%s", Active ? STR_C("Active layer is always visible") : STR_C("Show or hide models, tracks and traction of the layer"));
	}
	ImGui::SameLine();
	if (auto locked{layer.locked}; ImGui::Checkbox("##locked", &locked) && false == fixed)
	{
		scene::Layers.locked(Handle, locked);
	}
	if (ImGui::IsItemHovered())
	{
		ImGui::SetTooltip("%s", Active ? STR_C("Active layer can't be locked") : STR_C("Nodes of locked layer can't be selected in the viewport"));
	}
	ImGui::SameLine();
	if (ImGui::RadioButton("##active", Active) && false == Active)
	{
		if (std::string reason; false == scene::Layers.accepts(Handle, &reason))
		{
			report(format(STR_C("Layer \"%s\" can't take new nodes"), layer_name(Handle).c_str()) + (reason.empty() ? "" : ": " + reason), true);
		}
		else
		{
			scene::Layers.active(Handle);
		}
	}
	if (ImGui::IsItemHovered())
	{
		ImGui::SetTooltip("%s", STR_C("Active layer: nodes created in the editor are placed in it"));
	}
	ImGui::SameLine();
}

void layers_panel::render_catenary_files(scene::layer_handle const Handle)
{
	for (auto const &file : catenary_scene_files())
	{
		if (catenary_scene_file_inline(file) || catenaryFileLayer(file) != Handle)
		{
			continue;
		}
		auto const istarget{file == catenary_scene_target()};
		auto filelabel{std::format("{:{}}{} {} ({})", "", 2 * scene::Layers.depth(Handle) + 6, STR_C("catenary:"), Bezogonkow(file), catenary_scene_file_entries(file))};
		if (catenary_scene_file_changed(file))
		{
			filelabel += " *";
		}
		if (istarget)
		{
			filelabel += std::string{"  "} + STR_C("[new catenary goes here]");
		}
		if (ImGui::Selectable((filelabel + "##catenary_" + file).c_str(), istarget))
		{
			catenary_scene_target_request(file);
			report(format(STR_C("New catenary goes into \"%s\""), file.c_str()));
		}
		if (ImGui::IsItemHovered())
		{
			ImGui::SetTooltip("%s", STR_C("Catenary file included by this layer (* - changes to save). Click: the catenary editor puts new poles into it"));
		}
	}
}

void layers_panel::render_list()
{
	// the list takes the window except for the room left for the status
	ImGui::BeginChild("##layers", ImVec2(0.0f, -ImGui::GetTextLineHeightWithSpacing() * 2.5f));
	ImGui::TextDisabled("%s", STR_C("visible, locked, active, layer file"));

	for (auto const handle : scene::Layers.tree())
	{
		// NOTE: copies of the flags, as the calls below can change the layer
		auto const &layer{scene::Layers.layer(handle)};
		auto const isactive{handle == scene::Layers.active()};
		auto const isremoved{layer.removed};
		std::string readonly;
		auto const iswritable{scene::Layers.writable(handle, &readonly)};

		ImGui::PushID(static_cast<int>(handle));
		if (isremoved)
		{
			ImGui::PushStyleVar(ImGuiStyleVar_Alpha, ImGui::GetStyle().Alpha * 0.5f);
		}
		render_layer_flags(handle, isactive, isremoved);
		if (auto const label{layerLabel(handle, isremoved, iswritable)}; ImGui::Selectable(label.c_str(), handle == m_selected))
		{
			m_selected = handle;
		}
		if (ImGui::IsItemHovered())
		{
			ImGui::SetTooltip("%s", layerTooltip(handle, isremoved, iswritable, readonly).c_str());
		}
		if (isremoved)
		{
			ImGui::PopStyleVar();
		}
		// catenary files of the layer (catenary <file> endcatenary, also the ones made in the editor, written on save): the one the
		// new poles go into is marked, a click makes another one it
		if (false == isremoved)
		{
			render_catenary_files(handle);
		}
		ImGui::PopID();
	}
	// under the layers of the scenery what lies under it
	if (base_layers)
	{
		ImGui::Spacing();
		ImGui::Separator();
		ImGui::TextDisabled("%s", STR_C("Base layers, under the scenery"));
		base_layers();
	}
	ImGui::EndChild();
}

namespace
{

// how many layers go with the one which includes them
int includedLayers(scene::layer_handle const Layer)
{
	auto included{0};
	for (std::size_t idx = 1; idx <= scene::Layers.size(); ++idx)
	{
		auto const handle{static_cast<scene::layer_handle>(idx)};
		if (handle != Layer && scene::Layers.listed(handle) && scene::Layers.is_descendant(handle, Layer))
		{
			++included;
		}
	}
	return included;
}

} // namespace

void layers_panel::render_popups()
{
	renderNewLayer();
	renderRemoval();
	renderMerge();
}

void layers_panel::renderNewLayer()
{
	if (false == ImGui::BeginPopupModal(STR_C("New layer"), nullptr, ImGuiWindowFlags_AlwaysAutoResize))
	{
		return;
	}
	ImGui::TextUnformatted(STR_C("File of the new layer, in the scenery directory:"));
	ImGui::InputTextWithHint("##name", STR_C("name.scm"), m_newname.data(), m_newname.size());
	renderParentChoice();
	if (false == m_popuperror.empty())
	{
		ImGui::TextColored(ui_style::Ink(status_errorcolor), "%s", m_popuperror.c_str());
	}
	if (ImGui::Button(STR_C("Create")))
	{
		auto const created{scene::Layers.create(m_newname.data(), m_newparent, m_popuperror)};
		if (created != null_handle)
		{
			m_selected = created;
			report(format(STR_C("Layer \"%s\" created and made active. Its file is written on save."), layer_name(created).c_str()));
			ImGui::CloseCurrentPopup();
		}
	}
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Cancel")))
	{
		ImGui::CloseCurrentPopup();
	}
	ImGui::EndPopup();
}

void layers_panel::renderParentChoice()
{
	if (false == ImGui::BeginCombo(STR_C("Included by"), layer_name(m_newparent).c_str()))
	{
		return;
	}
	for (std::size_t idx = 1; idx <= scene::Layers.size(); ++idx)
	{
		auto const handle{static_cast<scene::layer_handle>(idx)};
		if (false == scene::Layers.listed(handle) || scene::Layers.layer(handle).removed || scene::Layers.layer(handle).binary)
		{
			continue;
		}
		if (ImGui::Selectable(std::format("{}##{}", layer_name(handle), idx).c_str(), handle == m_newparent))
		{
			m_newparent = handle;
		}
	}
	ImGui::EndCombo();
}

void layers_panel::renderRemoval()
{
	if (false == ImGui::BeginPopupModal(STR_C("Remove layer"), nullptr, ImGuiWindowFlags_AlwaysAutoResize))
	{
		return;
	}
	if (false == scene::Layers.listed(m_selected))
	{
		ImGui::CloseCurrentPopup();
	}
	else
	{
		auto const &layer{scene::Layers.layer(m_selected)};
		auto const included{includedLayers(m_selected)};
		ImGui::Text(STR_C("Remove layer \"%s\" from the scenery?"), layer_name(m_selected).c_str());
		ImGui::TextUnformatted(layer.created ? STR_C("The layer wasn't saved yet, so it leaves no file behind.") : STR_C("Its include directive is erased on save. The file itself stays on the disk."));
		if (included > 0)
		{
			ImGui::Text(STR_C("%d layer(s) it includes are removed with it."), included);
		}
		if (auto const items{layer_content(layer)}; false == items.empty())
		{
			ImGui::Separator();
			ImGui::TextUnformatted(STR_C("The layer holds:"));
			ImGui::TextUnformatted(items.c_str());
			ImGui::TextDisabled("%s", STR_C("Make sure the rest of the scenery doesn't refer to its tracks, events or memory cells."));
		}
		if (ImGui::Button(STR_C("Remove")))
		{
			auto const name{layer_name(m_selected)};
			if (scene::Layers.remove(m_selected))
			{
				report(format(STR_C("Layer \"%s\" removed. It can be restored until the scenery is saved."), name.c_str()));
			}
			ImGui::CloseCurrentPopup();
		}
		ImGui::SameLine();
		if (ImGui::Button(STR_C("Cancel")))
		{
			ImGui::CloseCurrentPopup();
		}
	}
	ImGui::EndPopup();
}

void layers_panel::renderMerge()
{
	if (false == ImGui::BeginPopupModal(STR_C("Merge layer"), nullptr, ImGuiWindowFlags_AlwaysAutoResize))
	{
		return;
	}
	if (false == scene::Layers.listed(m_selected))
	{
		ImGui::CloseCurrentPopup();
	}
	else
	{
		ImGui::Text(STR_C("Move content of layer \"%s\" to:"), layer_name(m_selected).c_str());
		std::string reason;
		renderTargetChoice(reason);
		auto const possible{m_mergetarget != null_handle && scene::Layers.can_merge(m_selected, m_mergetarget, reason)};
		auto const merged{action_button(STR_C("Merge"), possible, m_mergetarget != null_handle ? reason : STR("Pick the target layer"))};
		if (possible && ImGui::IsItemHovered())
		{
			ImGui::SetTooltip("%s", STR_C("The text of the file is moved on save, the emptied file stays on the disk.\n"
			                              "Merged into the layer which includes it, the content stays where the include was.\n"
			                              "Merged into any other layer it's placed at its end, which changes the load order."));
		}
		if (merged)
		{
			auto const name{layer_name(m_selected)};
			if (auto const target{m_mergetarget}; scene::Layers.merge(m_selected, target))
			{
				report(format(STR_C("Layer \"%s\" merged into \"%s\". The files are changed on save."), name.c_str(), layer_name(target).c_str()));
				m_selected = target;
			}
			ImGui::CloseCurrentPopup();
		}
		ImGui::SameLine();
		if (ImGui::Button(STR_C("Cancel")))
		{
			ImGui::CloseCurrentPopup();
		}
	}
	ImGui::EndPopup();
}

void layers_panel::renderTargetChoice(std::string &Reason)
{
	if (false == ImGui::BeginCombo("##target", layer_name(m_mergetarget).c_str()))
	{
		return;
	}
	auto targets{0};
	for (std::size_t idx = 1; idx <= scene::Layers.size(); ++idx)
	{
		auto const handle{static_cast<scene::layer_handle>(idx)};
		if (false == scene::Layers.listed(handle) || false == scene::Layers.can_merge(m_selected, handle, Reason))
		{
			continue;
		}
		++targets;
		if (ImGui::Selectable(std::format("{}##{}", layer_name(handle), idx).c_str(), handle == m_mergetarget))
		{
			m_mergetarget = handle;
		}
	}
	if (targets == 0)
	{
		ImGui::TextDisabled("%s", STR_C("no layer can take it"));
	}
	ImGui::EndCombo();
}

void includes_panel::open(std::string const &File)
{
	m_file = File;
	m_statuserror = false;
	m_parameters = 0;
	std::string error;
	m_loaded = editor_includes::load(File, m_info, error);
	if (false == m_loaded)
	{
		m_status = error;
		m_statuserror = true;
		return;
	}
	auto const described{false == m_info.name.empty() || false == m_info.parameters.empty()};
	// every parameter the template uses gets an entry, described or not
	m_parameters = editor_includes::parameter_count(File);
	for (auto id = 1; id <= m_parameters; ++id)
	{
		m_info.parameter(id);
	}
	m_status = format(STR_P("The template uses %d parameter.", "The template uses %d parameters.", m_parameters), m_parameters);
	if (false == described)
	{
		// starting point for a new description
		editor_includes::suggest(File, m_info);
		m_status += std::string{" "} + STR_C("It has no description yet; the roles are a suggestion based on how the template uses the parameters.");
	}
}

// what the list is narrowed down by. returns: whether it was changed
bool includes_panel::render_list_filter()
{
	ImGui::PushItemWidth(ImGui::GetFontSize() * 12.0f);
	auto changed{ImGui::InputTextWithHint("##filter", STR_C("Search templates"), m_filter.data(), m_filter.size())};
	ImGui::PopItemWidth();
	ImGui::SameLine();
	changed |= ImGui::Checkbox(STR_C("Described"), &m_describedonly);
	if (false == scene::Layers.templates().empty())
	{
		// known only for scenery opened for editing
		ImGui::SameLine();
		changed |= ImGui::Checkbox(STR_C("Used by the scenery"), &m_usedonly);
	}
	ImGui::SameLine();
	if (EditorIncludes.searching())
	{
		ImGui::TextDisabled("%s", STR_C("Looking for the templates..."));
	}
	else if (ImGui::Button(STR_C("Rescan")))
	{
		EditorIncludes.rescan();
	}
	if (ImGui::IsItemHovered())
	{
		ImGui::SetTooltip("%s", STR_C("Looks through the scenery directory again, for the templates added or changed outside of the editor"));
	}
	return changed;
}

// makes the list of the templates anew, of those which match the filter
void includes_panel::update_listed()
{
	auto const &entries{EditorIncludes.entries()};
	m_listrevision = EditorIncludes.revision();
	m_listed.clear();
	m_described = 0;
	std::string const filter{m_filter.data()};
	auto const &used{scene::Layers.templates()};
	for (std::size_t idx = 0; idx < entries.size(); ++idx)
	{
		auto const &entry{entries[idx]};
		m_described += (entry.described ? 1 : 0);
		if ((m_describedonly && false == entry.described) || (m_usedonly && false == used.empty() && false == used.contains(entry.file)))
		{
			continue;
		}
		if (false == filter.empty() && false == contains(entry.file, filter) && false == contains(entry.name, filter) && false == contains(entry.category, filter))
		{
			continue;
		}
		m_listed.emplace_back(idx);
	}
}

void includes_panel::render_list()
{
	EditorIncludes.start();
	auto const &entries{EditorIncludes.entries()};

	if (render_list_filter() || m_listrevision != EditorIncludes.revision())
	{
		update_listed();
	}
	ImGui::TextDisabled(STR_C("%d template(s) in the scenery directory, %d described, %d ready for the node bank"), static_cast<int>(entries.size()), m_described,
	                    static_cast<int>(EditorIncludes.ready().size()));

	ImGui::BeginChild("##templates", ImVec2(0.0f, ImGui::GetTextLineHeightWithSpacing() * 9.0f), true);
	ImGuiListClipper clipper;
	clipper.Begin(static_cast<int>(m_listed.size()));
	while (clipper.Step())
	{
		for (auto row = clipper.DisplayStart; row < clipper.DisplayEnd; ++row)
		{
			auto const &entry{entries[m_listed[row]]};
			if (include_row(entry, m_listed[row], entry.file == m_file))
			{
				open(entry.file);
			}
		}
	}
	if (m_listed.empty())
	{
		ImGui::TextDisabled("%s", entries.empty() ? STR_C("(no .inc files in the scenery directory)") : STR_C("(no match)"));
	}
	ImGui::EndChild();
}

void includes_panel::render_description()
{
	ImGui::Separator();
	ImGui::Text("%s", data_name_to_utf8(m_file).c_str());
	input_text(STR_C("Name"), m_info.name);
	input_text(STR_C("Category"), m_info.category);
	input_text(STR_C("Description"), m_info.description);

	ImGui::Columns(4, "##parameters", false);
	ImGui::SetColumnWidth(0, ImGui::CalcTextSize("(p000) ").x);
	ImGui::SetColumnWidth(1, ImGui::CalcTextSize("texture  ").x + ImGui::GetFrameHeight() * 2.0f);
	ImGui::TextDisabled("%s", STR_C("param"));
	ImGui::NextColumn();
	ImGui::TextDisabled("%s", STR_C("role"));
	ImGui::NextColumn();
	ImGui::TextDisabled("%s", STR_C("label"));
	ImGui::NextColumn();
	ImGui::TextDisabled("%s", STR_C("default"));
	ImGui::NextColumn();
	for (auto &parameter : m_info.parameters)
	{
		include_parameter_row(parameter, m_parameters);
	}
	ImGui::Columns(1);

	include_completeness(m_info, m_parameters);

	if (ImGui::Button(STR_C("Save to file")))
	{
		std::string error;
		m_statuserror = false == editor_includes::save(m_file, m_info, error);
		m_status = m_statuserror ? error : format(STR_C("Description saved in \"%s\""), data_name_to_utf8(m_file).c_str());
		if (false == m_statuserror)
		{
			EditorIncludes.update(m_file);
		}
	}
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Reload")))
	{
		open(m_file);
	}
	if (ImGui::TreeNode(STR_C("More settings")))
	{
		if (ImGui::Button(STR_C("Suggest roles")))
		{
			editor_includes::suggest(m_file, m_info);
		}
		if (ImGui::IsItemHovered())
		{
			ImGui::SetTooltip("%s", STR_C("Sets roles of the parameters still marked as free, where the way the template uses them tells what they are"));
		}
		ImGui::SameLine();
		if (ImGui::Button(STR_C("Add parameter")))
		{
			m_info.parameter(m_info.parameters.empty() ? 1 : m_info.parameters.back().id + 1);
		}
		ImGui::TreePop();
	}
}

void includes_panel::render()
{
	if (false == is_open)
	{
		return;
	}

	// placed the first time by editor_ui::place_new_windows()
	ImGui::SetNextWindowSize(ImVec2S(600, 600), ImGuiCond_FirstUseEver);
	if (auto const panelname{(title.empty() ? std::string{STR_C(m_name.c_str())} : title) + "###" + m_name}; ImGui::Begin(panelname.c_str(), &is_open, ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoCollapse))
	{
		ImGui::TextDisabled("%s", STR_C("Describe a template to add it to the node bank"));
		if (ImGui::IsItemHovered())
		{
			std::string about{STR_C("The .inc templates of the scenery directory. Describe a template and its parameters to add it to the node bank; "
			                        "the description is stored in the template file, as //$e comment lines.")};
			if (false == Global.editor_session)
			{
				about += std::string{"\n"} + STR_C("The node bank offers the templates in a scenery opened for editing (-edit).");
			}
			ImGui::SetTooltip("%s", about.c_str());
		}

		render_list();
		if (m_loaded)
		{
			render_description();
		}
		if (false == m_status.empty())
		{
			ImGui::PushTextWrapPos(0.0f);
			if (m_statuserror)
			{
				ImGui::TextColored(ui_style::Ink(status_errorcolor), "%s", m_status.c_str());
			}
			else
			{
				ImGui::TextUnformatted(m_status.c_str());
			}
			ImGui::PopTextWrapPos();
		}
	}
	ImGui::End();
}

// memory cells of the scenery
void memcells_panel::render()
{
	if (false == is_open)
	{
		return;
	}
	ImGui::SetNextWindowSize(ImVec2S(620, 560), ImGuiCond_FirstUseEver);
	if (auto const panelname{(title.empty() ? std::string{STR_C(m_name.c_str())} : title) + "###" + m_name}; ImGui::Begin(panelname.c_str(), &is_open, ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoCollapse))
	{
		render_body();
	}
	ImGui::End();
}

void memcells_panel::render_body()
{
	render_list();
	render_cell();
}

// puts the cells in the order of their names, when there are other ones
void memcells_panel::update_sorted()
{
	// the cells are never taken away, only added, so a change of the count is a change of the set
	auto const &cells{simulation::Memory.sequence()};
	if (m_sorted.size() == static_cast<std::size_t>(std::ranges::count_if(cells, [](TMemCell const *Cell) { return Cell != nullptr; })))
	{
		return;
	}
	m_sorted.clear();
	for (auto *cell : cells)
	{
		if (cell != nullptr)
		{
			m_sorted.emplace_back(cell);
		}
	}
	std::ranges::stable_sort(m_sorted, [](TMemCell const *Left, TMemCell const *Right) { return Left->name() < Right->name(); });
	m_listedtime = -1.0;
}

// makes the list of the cells which match the filter, when the filter was changed or the texts it's looked for in may have been
void memcells_panel::update_listed()
{
	std::string filter{m_filter.data()};
	std::ranges::transform(filter, filter.begin(), [](unsigned char Character) { return static_cast<char>(std::tolower(Character)); });
	auto const now{ImGui::GetTime()};
	auto const searchtext{m_searchtext && false == filter.empty()};
	if (filter == m_listedfilter && false == (m_listedtime < 0.0) && false == (searchtext && now - m_listedtime > 0.5))
	{
		return;
	}
	m_listedfilter = filter;
	m_listedtime = now;
	m_listed.clear();
	auto const matches = [&filter](std::string const &Text) {
		if (filter.empty())
		{
			return true;
		}
		std::string text{Text};
		std::ranges::transform(text, text.begin(), [](unsigned char Character) { return static_cast<char>(std::tolower(Character)); });
		return text.find(filter) != std::string::npos;
	};
	for (auto *cell : m_sorted)
	{
		if (matches(cell->name()) || (searchtext && matches(cell->Text())))
		{
			m_listed.emplace_back(cell);
		}
	}
}

void memcells_panel::render_list()
{
	update_sorted();
	ImGui::SetNextItemWidth(260.0f);
	ImGui::InputTextWithHint("##filter", STR_C("Search"), m_filter.data(), m_filter.size());
	ImGui::SameLine();
	ImGui::Checkbox(STR_C("In the texts too"), &m_searchtext);
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Log all")))
	{
		simulation::Memory.log_all();
	}
	if (ImGui::IsItemHovered())
	{
		ImGui::SetTooltip("%s", STR_C("Writes the content of all memory cells to the log"));
	}

	update_listed();
	ImGui::TextDisabled(STR_C("Memory cells: %d, shown: %d"), static_cast<int>(m_sorted.size()), static_cast<int>(m_listed.size()));

	auto const height{listheight > 0.0f ? listheight : std::max(120.0f, ImGui::GetContentRegionAvail().y - ImGui::GetFrameHeightWithSpacing() * 7.0f)};
	if (ImGui::BeginTable("##memcells", 5, ImGuiTableFlags_Resizable | ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY, ImVec2(-1.0f, height)))
	{
		ImGui::TableSetupScrollFreeze(0, 1);
		ImGui::TableSetupColumn(STR_C("Name"), ImGuiTableColumnFlags_WidthStretch, 2.0f);
		ImGui::TableSetupColumn(STR_C("Text"), ImGuiTableColumnFlags_WidthStretch, 1.5f);
		ImGui::TableSetupColumn(STR_C("Value 1"), ImGuiTableColumnFlags_WidthStretch, 0.7f);
		ImGui::TableSetupColumn(STR_C("Value 2"), ImGuiTableColumnFlags_WidthStretch, 0.7f);
		ImGui::TableSetupColumn(STR_C("Track"), ImGuiTableColumnFlags_WidthStretch, 1.0f);
		ImGui::TableHeadersRow();
		ImGuiListClipper clipper;
		clipper.Begin(static_cast<int>(m_listed.size()));
		while (clipper.Step())
		{
			for (int row = clipper.DisplayStart; row < clipper.DisplayEnd; ++row)
			{
				renderListRow(m_listed[row]);
			}
		}
		ImGui::EndTable();
	}
}

void memcells_panel::renderListRow(TMemCell *Cell)
{
	ImGui::PushID(Cell);
	ImGui::TableNextRow();
	ImGui::TableNextColumn();
	if (auto const name{Cell->name().empty() ? std::string{STR_C("(no name)")} : Cell->name()}; ImGui::Selectable(name.c_str(), Cell == m_selected, ImGuiSelectableFlags_SpanAllColumns | ImGuiSelectableFlags_AllowDoubleClick))
	{
		select(Cell);
		if (ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left) && focus && Cell->location() != glm::dvec3{0.0})
		{
			focus(Cell);
		}
	}
	if (false == Cell->is_exportable && ImGui::IsItemHovered())
	{
		ImGui::SetTooltip("%s", STR_C("Made by the simulator, it isn't saved with the scenery"));
	}
	ImGui::TableNextColumn();
	ImGui::TextUnformatted(Cell->Text().c_str());
	ImGui::TableNextColumn();
	ImGui::Text("%g", Cell->Value1());
	ImGui::TableNextColumn();
	ImGui::Text("%g", Cell->Value2());
	ImGui::TableNextColumn();
	ImGui::TextUnformatted(Cell->Track != nullptr ? Cell->Track->name().c_str() : Cell->asTrackName.c_str());
	ImGui::PopID();
}

void memcells_panel::select(TMemCell *Cell)
{
	m_selected = Cell;
	if (Cell == nullptr)
	{
		return;
	}
	auto const &text{Cell->Text()};
	auto const length{std::min(text.size(), m_text.size() - 1)};
	std::memcpy(m_text.data(), text.data(), length);
	m_text[length] = 0;
	m_value1 = Cell->Value1();
	m_value2 = Cell->Value2();
}

void memcells_panel::render_cell()
{
	ImGui::Separator();
	if (m_selected == nullptr)
	{
		ImGui::TextDisabled("%s", focus ? STR_C("Pick a memory cell from the list to set what's in it. A double click shows where it is") : STR_C("Pick a memory cell from the list to set what's in it"));
		return;
	}
	auto *cell{m_selected};
	auto const &location{cell->location()};
	ImGui::Text(STR_C("\"%s\": %s %g %g"), cell->name().c_str(), cell->Text().c_str(), cell->Value1(), cell->Value2());
	ImGui::SameLine();
	ImGui::BeginDisabled(false == static_cast<bool>(focus) || location == glm::dvec3{0.0});
	if (ImGui::SmallButton(STR_C("Show")))
	{
		focus(cell);
	}
	ImGui::EndDisabled();
	ImGui::TextDisabled(STR_C("At %.1f %.1f %.1f"), location.x, location.y, location.z);

	ImGui::Checkbox("##settext", &m_settext);
	ImGui::SameLine();
	ImGui::SetNextItemWidth(260.0f);
	ImGui::InputText(STR_C("Text"), m_text.data(), m_text.size());
	ImGui::Checkbox("##setvalue1", &m_setvalue1);
	ImGui::SameLine();
	ImGui::SetNextItemWidth(160.0f);
	ImGui::InputDouble(STR_C("Value 1"), &m_value1, 1.0, 10.0, "%g");
	ImGui::Checkbox("##setvalue2", &m_setvalue2);
	ImGui::SameLine();
	ImGui::SetNextItemWidth(160.0f);
	ImGui::InputDouble(STR_C("Value 2"), &m_value2, 1.0, 10.0, "%g");
	ImGui::BeginDisabled(false == (m_settext || m_setvalue1 || m_setvalue2));
	if (ImGui::Button(STR_C("Set")))
	{
		auto const mask{(m_settext ? basic_event::flags::text : 0) | (m_setvalue1 ? basic_event::flags::value1 : 0) | (m_setvalue2 ? basic_event::flags::value2 : 0) |
		                (m_add ? basic_event::flags::mode_add : 0)};
		cell->UpdateValues(m_text.data(), m_value1, m_value2, mask);
		WriteLog(std::format(R"(Memory cell "{}" set by hand to: {} {:f} {:f})", cell->name(), cell->Text(), cell->Value1(), cell->Value2()));
	}
	ImGui::EndDisabled();
	if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
	{
		ImGui::SetTooltip("%s", STR_C("Puts the ticked fields in the cell, the way an UpdateValues event does. The scenery files aren't changed"));
	}
	ImGui::SameLine();
	ImGui::Checkbox(STR_C("Add to the values"), &m_add);
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Read again")))
	{
		select(cell);
	}
}
