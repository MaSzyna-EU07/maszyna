#include "stdafx.h"
#include "scenery_list.h"
#include "utilities/Globals.h"
#include "imgui/imgui.h"
#include "utilities/utilities.h"
#include "rendering/renderer.h"
#include "application/application.h"
#include "utilities/Logs.h"
#include "utilities/translation.h"

#include <filesystem>
#include <format>

namespace
{

// the skin of the bank of vehicles as it's shared, the one a skin dragged out of the bank points at; none for one gone since
std::shared_ptr<ui::skin_set> shared_skin(ui::skin_set const *Skin)
{
	auto const vehicle{Skin->vehicle.lock()};
	if (vehicle == nullptr)
		return {};
	auto const found{std::ranges::find_if(vehicle->matching_skinsets, [Skin](std::shared_ptr<ui::skin_set> const &Set) { return Set.get() == Skin; })};
	return found != vehicle->matching_skinsets.end() ? *found : nullptr;
}

// the name of a vehicle put in a trainset, with a number of its own
std::string numbered(std::string const &Name)
{
	return std::format("{}_{}", Name, static_cast<int>(LocalRandom(0.0, 10000000.0)));
}

// the list of the skins of the vehicle to choose from
void drawSkinCombo(dynamic_desc &Dynamic)
{
	if (ImGui::BeginCombo(STR_C("Skin"), Dynamic.skin->skin.c_str(), ImGuiComboFlags_HeightLargest))
	{
		for (auto const &skin : Dynamic.vehicle->matching_skinsets) {
			bool is_selected = skin == Dynamic.skin;
			if (ImGui::Selectable(skin->skin.c_str(), is_selected))
				Dynamic.skin = skin;
			if (is_selected)
				ImGui::SetItemDefaultFocus();
		}
		ImGui::EndCombo();
	}
}

// the list of who sits in the vehicle to choose from
void drawOccupancyCombo(dynamic_desc &Dynamic)
{
	static std::vector<std::string> occupancy_names = {
	    STRN("headdriver"),
	    STRN("reardriver"),
	    STRN("passenger"),
	    STRN("nobody")
	};

	if (ImGui::BeginCombo(STR_C("Occupancy"), Translations.lookup_c(Dynamic.drivertype.c_str())))
	{
		for (auto const &str : occupancy_names) {
			bool is_selected = str == Dynamic.drivertype;
			if (ImGui::Selectable(Translations.lookup_c(str.c_str()), is_selected))
				Dynamic.drivertype = str;
			if (is_selected)
				ImGui::SetItemDefaultFocus();
		}
		ImGui::EndCombo();
	}
}

} // namespace

ui::scenerylist_panel::scenerylist_panel(scenery_scanner &scanner)
    : ui_panel(STR("Scenario list"), false), scanner(scanner)
{
}

bool ui::scenerylist_panel::on_key(int key, int /*action*/)
{
	if (!is_open)
		return false;

	// any other key is left to the interface: F9 shows the log, F10 asks to quit
	if (key != GLFW_KEY_DELETE || false == Global.ctrlState || selected_trainset == nullptr)
		return false;

	// in a text field the keys delete a word of it
	if (ImGui::GetIO().WantTextInput)
		return false;

	purge_selected_trainset();
	return true;
}

void ui::scenerylist_panel::draw_scenery_list()
{
	// Draw all the scenarios which are not assigned to any category.
	for (auto &desc : scanner.scenarios) {
		std::string name = desc.path.stem().string();
		std::string prefix = desc.category;
		if (prefix.empty() && ImGui::Selectable(name.c_str(), &desc == selected_scenery)) {
			selected_scenery = &desc;
			selected_trainset = nullptr;
		}
	}

	// Render all aggregated scenarios inside categories.
	bool collapse_open = false;
	for (auto const &[category, sceneries] : scanner.categories)
	{
		collapse_open = ImGui::CollapsingHeader(category.c_str());
		if (!collapse_open)
			continue;
		for (auto desc : sceneries)
		{
			std::string name = desc->path.stem().string();

			ImGui::Indent(10.0f);
			if (ImGui::Selectable(name.c_str(), desc == selected_scenery)) {
				selected_scenery = desc;
				selected_trainset = nullptr;
			}
			ImGui::Unindent(10.0f);
		}
	}
}

void ui::scenerylist_panel::draw_scenery_info() const
{
	if (selected_scenery) {
		ImGui::TextWrapped("%s", selected_scenery->name.c_str());
		ImGui::TextWrapped("%s", selected_scenery->description.c_str());

		ImGui::Separator();

		for (auto const &[target, label] : selected_scenery->links) {
			if (ImGui::Button(label.c_str(), ImVec2(-1, 0)))
				open_link(target);
		}
	}
}

void ui::scenerylist_panel::open_link(const std::string &link) const
{
	std::string file = ToLower(link);
#ifdef _WIN32
	std::string const command{"start \"eu07_link\" \"" + file + "\""};
#elif __linux__
	std::string const command{"xdg-open \"" + file + "\""};
#elif __APPLE__
	std::string const command{"open \"" + file + "\""};
#endif
#if defined(_WIN32) || defined(__linux__) || defined(__APPLE__)
	if (std::system(command.c_str()) != 0)
		ErrorLog("Can't open the link " + file);
#endif
}

void ui::scenerylist_panel::draw_scenery_image()
{
	if (!selected_scenery->image_path.empty()) {
		scenery_desc *desc = selected_scenery;
        desc->image = GfxRenderer->Fetch_Texture(selected_scenery->image_path, true);
		desc->image_path.clear();
	}

	if (selected_scenery->image != null_handle) {
        auto &tex = GfxRenderer->Texture(selected_scenery->image);
		tex.create();

		if (tex.get_is_ready()) {
			float avail_width = ImGui::GetContentRegionAvail().x;
			float height = avail_width / static_cast<float>(tex.get_width()) * static_cast<float>(tex.get_height());

			ImGui::Image((ImTextureID)(intptr_t)(tex.get_id()), ImVec2(avail_width, height), ImVec2(0, 1), ImVec2(1, 0));
		}
	}
}

void ui::scenerylist_panel::draw_launch_box()
{
	ImGui::NextColumn();

	ImGui::TextWrapped("%s", selected_trainset->description.c_str());

	ImGui::Checkbox(STR_C("Trainset turned around"), &selected_trainset->reversed);
	if (ImGui::IsItemHovered())
		ImGui::SetTooltip("%s", STR_C("The first vehicle stays where the trainset starts and leads the other way,\nthe rest of the trainset stands behind it"));

	if (ImGui::Button(STR_C("Launch"), ImVec2(-1, 0)) && !launch_simulation())
		ImGui::OpenPopup("missing_driver");

	if (ImGui::BeginPopup("missing_driver")) {
		ImGui::TextUnformatted(STR_C("Trainset not occupied"));
		if (ImGui::Button(STR_C("OK"), ImVec2(-1, 0)))
			ImGui::CloseCurrentPopup();
		ImGui::EndPopup();
	}
}

bool ui::scenerylist_panel::launch_simulation() const
{
	bool found = false;
	for (auto const &veh : selected_trainset->vehicles) {
		if (veh.drivertype.size() > 0 && veh.drivertype != "nobody") {
			Global.local_start_vehicle = ToLower(veh.name);
			Global.SceneryFile = selected_scenery->path.generic_string();

			Application.pop_mode();
			Application.push_mode(eu07_application::mode::scenarioloader);

			found = true;
			break;
		}
	}

	if (!found)
		return false;

	for (auto const &desc : selected_scenery->trainsets)
		add_replace_entry(desc);

	return true;
}

void ui::scenerylist_panel::add_replace_entry(const trainset_desc &trainset) const
{
	std::string set = "trainset ";
	set += trainset.name + " ";
	set += trainset.track + " ";
	set += std::format("{:f} ", trainset.offset);
	set += std::format("{:f}{}", trainset.velocity, trainset.reversed ? " reversed\n" : "\n");
	for (const auto &veh : trainset.vehicles) {
		if (!veh.skin) {
			ErrorLog("trainset contains invalid vehicle " + veh.name);
			continue;
		}

		set += "node -1 0 " + veh.name + " dynamic ";
		set += veh.vehicle->path.parent_path().generic_string() + " ";
		set += veh.skin->skin + " ";
		set += veh.vehicle->path.stem().generic_string() + " ";
		set += std::format("{:f} {} ", veh.offset, veh.drivertype);
		set += std::to_string(veh.coupling);
		if (veh.params.size() > 0)
			set += "." + veh.params;
		set += std::format(" {} ", veh.loadcount);
		if (veh.loadcount > 0)
			set += veh.loadtype + " ";
		set += "enddynamic\n";
	}
	set += "endtrainset\n";

	Global.trainset_overrides.try_emplace(trainset.file_bounds.first, set);
}

void ui::scenerylist_panel::draw_trainset_box()
{
	ImGuiListClipper clipper;
	clipper.Begin(static_cast<int>(selected_scenery->trainsets.size()));
	while (clipper.Step()) for (int i = clipper.DisplayStart; i < clipper.DisplayEnd; i++)
		draw_trainset(selected_scenery->trainsets[i]);
}

void ui::scenerylist_panel::render_contents()
{
	ImGui::Columns(3);

	if (ImGui::BeginChild("child1", ImVec2(0, -200)))
		draw_scenery_list();
	ImGui::EndChild();

	ImGui::NextColumn();

	if (ImGui::BeginChild("child2", ImVec2(0, -200)))
		draw_scenery_info();
	ImGui::EndChild();

	ImGui::NextColumn();

	if (selected_scenery) {
		if (ImGui::BeginChild("child3", ImVec2(0, -200), false, ImGuiWindowFlags_NoScrollbar))
			draw_scenery_image();
		ImGui::EndChild();
	}
	ImGui::Columns();
	ImGui::Separator();

	if (ImGui::BeginChild("child4") && selected_scenery) {
		if (selected_trainset)
			ImGui::Columns(2);

		if (ImGui::BeginChild("child5", ImVec2(0, 0), false, ImGuiWindowFlags_HorizontalScrollbar))
			draw_trainset_box();
		ImGui::EndChild();

		if (selected_trainset)
			draw_launch_box();
	} ImGui::EndChild();
}

void ui::scenerylist_panel::draw_summary_tooltip(const dynamic_desc &dyn_desc) const
{
	if (dyn_desc.vehicle && dyn_desc.skin)
	{
		std::string name = (dyn_desc.vehicle->path.parent_path() / dyn_desc.vehicle->path.stem()).string();
		std::string skin = dyn_desc.skin->skin;
		ImGui::Text(STR_C("ID: %s"), dyn_desc.name.c_str());
		ImGui::NewLine();

		ImGui::Text(STR_C("Type: %s"), name.c_str());
		ImGui::Text(STR_C("Skin: %s"), skin.c_str());
		ImGui::NewLine();
	}

	if (dyn_desc.drivertype != "nobody")
		ImGui::Text(STR_C("Occupied: %s"), dyn_desc.drivertype.c_str());
	if (dyn_desc.loadcount > 0)
		ImGui::Text(STR_C("Load: %s: %d"), dyn_desc.loadtype.c_str(), dyn_desc.loadcount);
	if (!dyn_desc.params.empty())
		ImGui::Text(STR_C("Parameters: %s"), dyn_desc.params.c_str());
	ImGui::NewLine();

	ImGui::TextUnformatted(STR_C("Coupling:"));

    for (int i = 1; i <= 0x100; i <<= 1) {
		if (dyn_desc.coupling & i)
            ImGui::Text("+ %s", Translations.coupling_name(i).c_str());
	}
}

void ui::scenerylist_panel::draw_trainset(trainset_desc &trainset)
{
	ImGui::PushID(&trainset);
	if (ImGui::Selectable("##set", selected_trainset == &trainset, 0, ImVec2(0, 30)))
		selected_trainset = &trainset;
	ImGui::SameLine();

	ImGui::SetItemAllowOverlap();

	int position = 0;

	draw_droptarget(trainset, position++);
	ImGui::SameLine(15.0f);

	// a vehicle dropped between them goes in once they're all drawn, so they're gone through unchanged
	for (auto &dyn_desc : trainset.vehicles) {
		deferred_image *mini = nullptr;

		if (dyn_desc.skin && dyn_desc.skin->mini.get() != deferred_image::invalid_id)
			mini = &dyn_desc.skin->mini;
		else
			mini = &placeholder_mini;

		ImGui::PushID(static_cast<const void*>(&dyn_desc));

		glm::ivec2 innerSize = mini->size();
		float width = 30.0f / static_cast<float>(innerSize.y) * static_cast<float>(innerSize.x);
		float beforeX = ImGui::GetCursorPosX();
		ImGui::Image((ImTextureID)(intptr_t)mini->get(), ImVec2(width, 30), ImVec2(0, 1), ImVec2(1, 0));
		float afterX = ImGui::GetCursorPosX();

		ImGui::SameLine(beforeX);
		ImGui::InvisibleButton(dyn_desc.name.c_str(), ImVec2(width, 30));
		if (ImGui::BeginDragDropSource(ImGuiDragDropFlags_SourceAutoExpirePayload)) {
			vehicle_moved data(trainset, dyn_desc, position - 1);

			ImGui::Image((ImTextureID)(intptr_t)mini->get(), ImVec2(width, 30), ImVec2(0, 1), ImVec2(1, 0));

			ImGui::SetDragDropPayload("vehicle_set", &data, sizeof(vehicle_moved));
			ImGui::EndDragDropSource();
		}
		ImGui::SameLine(afterX);

		if (ImGui::IsItemDeactivated() && ImGui::IsItemHovered()) {
			selected_trainset = &trainset;
		}
		else if (ImGui::IsItemClicked(1)) {
			register_popup(std::make_unique<ui::dynamic_edit_popup>(*this, dyn_desc));
		}
		else if (ImGui::IsItemHovered()) {
			ImGui::BeginTooltip();
			draw_summary_tooltip(dyn_desc);
			ImGui::EndTooltip();
		}

		ImGui::SameLine(0, 0);
		float originX = ImGui::GetCursorPosX();

		ImGui::SameLine(originX - 7.5f);
		draw_droptarget(trainset, position++);
		ImGui::SameLine(originX);

		ImGui::PopID();
	}
	if (m_drop) {
		m_drop();
		m_drop = nullptr;
	}

	ImGui::NewLine();
	ImGui::PopID();
}

void ui::scenerylist_panel::draw_droptarget(trainset_desc &trainset, int position)
{
	ImGui::Dummy(ImVec2(15, 30));
	if (false == ImGui::BeginDragDropTarget())
		return;
	if (auto const *payload{ImGui::AcceptDragDropPayload("vehicle_pure")})
		drop_new_vehicle(trainset, position, *static_cast<skin_set *const *>(payload->Data));
	if (auto const *payload{ImGui::AcceptDragDropPayload("vehicle_set")})
		drop_moved_vehicle(trainset, position, *static_cast<vehicle_moved const *>(payload->Data));
	ImGui::EndDragDropTarget();
}

// a vehicle of the bank dropped on a gap of a trainset, put in there as a new one of it
void ui::scenerylist_panel::drop_new_vehicle(trainset_desc &trainset, int const position, skin_set const *Skin)
{
	auto skin{shared_skin(Skin)};
	if (skin == nullptr)
		return;
	m_drop = [&trainset, position, skin] {
		auto &desc{*trainset.vehicles.emplace(trainset.vehicles.begin() + position)};
		desc.name = numbered(skin->skin);
		desc.vehicle = skin->vehicle.lock();
		desc.skin = skin;
	};
}

// a vehicle of a trainset dropped on a gap of it or of another one: moved there within it, from another one copied in with a
// name of its own
void ui::scenerylist_panel::drop_moved_vehicle(trainset_desc &trainset, int const position, vehicle_moved const &Moved)
{
	auto copy{Moved.dynamic};
	auto const &source{Moved.source};
	auto const from{Moved.position};
	if (&trainset != &source)
		copy.name = numbered(copy.skin ? copy.skin->skin : copy.name);
	m_drop = [&trainset, &source, from, position, copy] {
		auto offset{0};
		if (&trainset == &source) {
			trainset.vehicles.erase(trainset.vehicles.begin() + from);
			if (from < position)
				offset = -1;
		}
		trainset.vehicles.insert(trainset.vehicles.begin() + position + offset, copy);
	};
}

void ui::scenerylist_panel::purge_selected_trainset()
{
	// a popup open edits one of the vehicles, by a reference to it
	popups.clear();
	selected_trainset->vehicles.clear();
}

ui::dynamic_edit_popup::dynamic_edit_popup(ui_panel &panel, dynamic_desc &dynamic)
    : popup(panel), dynamic(dynamic)
{
	prepare_str(dynamic.name, name_buf);
	prepare_str(dynamic.loadtype, load_buf);
	prepare_str(dynamic.params, param_buf);
}

void ui::dynamic_edit_popup::render_content()
{
	if (ImGui::InputText(STR_C("Name"), name_buf.data(), name_buf.size()))
		dynamic.name = name_buf.data();

	if (dynamic.vehicle && dynamic.skin)
	{
		std::string name = (dynamic.vehicle->path.parent_path() / dynamic.vehicle->path.stem()).string();

		ImGui::Text(STR_C("Type: %s"), name.c_str());

		drawSkinCombo(dynamic);
	}

	drawOccupancyCombo(dynamic);

	if (ImGui::InputText(STR_C("Load type"), load_buf.data(), load_buf.size())) {
		dynamic.loadtype = load_buf.data();
		if (!load_buf[0])
			dynamic.loadtype = "none";
	}

	if (dynamic.loadtype != "none")
		ImGui::InputInt(STR_C("Load count"), &dynamic.loadcount, 1, 10);
	else
		dynamic.loadcount = 0;

	if (dynamic.loadcount < 0)
		dynamic.loadcount = 0;

	if (ImGui::InputText(STR_C("Parameters"), param_buf.data(), param_buf.size()))
		dynamic.params = param_buf.data();

	ImGui::NewLine();
	ImGui::TextUnformatted(STR_C("Coupling:"));

	for (int i = 1; i <= 0x100; i <<= 1) {
		bool selected = dynamic.coupling & i;

		if (ImGui::Checkbox(Translations.coupling_name(i).c_str(), &selected))
			dynamic.coupling ^= i;
	}
}
