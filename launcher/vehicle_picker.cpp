#include "stdafx.h"
#include "launcher/vehicle_picker.h"
#include "utilities/utilities.h"

ui::vehiclepicker_panel::vehiclepicker_panel()
    : ui_panel(STR("Select vehicle"), false)
{
	bank.scan_textures();
}

namespace
{

// what is known of the skin under the cursor
void skinTooltip(ui::skin_set const &Skin)
{
	ImGui::BeginTooltip();
	ImGui::Text(STR_C("Skin: %s\nType: %s\nCarrier code: %s\nDepot: %s\nMaintenance: %s, by %s\nSkin author: %s\nPhoto author: %s"),
	            Skin.skin.c_str(),
	            Skin.vehicle.lock()->path.string().c_str(),
	            Skin.meta->short_id.c_str(),
	            Skin.meta->location.c_str(),
	            Skin.meta->rev_date.c_str(),
	            Skin.meta->rev_company.c_str(),
	            Skin.meta->texture_author.c_str(),
	            Skin.meta->photo_author.c_str());
	ImGui::EndTooltip();
}

} // namespace

void ui::vehiclepicker_panel::render_contents()
{
	ImGui::Columns(3);

	ImGui::PushStyleVar(ImGuiStyleVar_SelectableTextAlign, ImVec2(0.0f, 0.5f));

	if (ImGui::BeginChild("box1"))
		typeRows();
	ImGui::EndChild();
	ImGui::NextColumn();

	ImGui::TextUnformatted(STR_C("Group by: "));
	ImGui::SameLine();
	if (ImGui::RadioButton(STR_C("type"), !display_by_groups))
		display_by_groups = false;
	ImGui::SameLine();
	if (ImGui::RadioButton(STR_C("texture group"), display_by_groups))
		display_by_groups = true;

	std::vector<skin_set*> skinset_list;

	if (display_by_groups) {
		auto const model_list = groupModels(skinset_list);
		if (ImGui::BeginChild("box2"))
			groupRows(model_list);
	}
	else {
		auto const model_list = vehicleModels(skinset_list);
		if (ImGui::BeginChild("box2"))
			vehicleRows(model_list);
	}

	ImGui::EndChild();
	ImGui::NextColumn();

	ImGui::SetNextItemWidth(-1);
	ImGui::InputText("##search", search_query.data(), search_query.size());
	if (auto query_info = parse_search_query(search_query.data()); !query_info.empty())
		std::erase_if(skinset_list, [this, &query_info](skin_set const *Skin) { return skin_filter(Skin, query_info); });

	if (ImGui::BeginChild("box3"))
		skinRows(skinset_list);
	ImGui::EndChild();

	ImGui::PopStyleVar();
}

void ui::vehiclepicker_panel::typeRows()
{
	for (auto const &[type, name] : type_names) {
		deferred_image *image = nullptr;
		if (auto it = bank.category_icons.find(type); it != bank.category_icons.end())
			image = &it->second;

		if (selectable_image(Translations.lookup_s(name).c_str(), type == selected_type, image))
			selected_type = type;
	}
}

bool ui::vehiclepicker_panel::groupSkins(std::string const &Group, std::set<std::shared_ptr<vehicle_desc>> const &Vehicles, std::vector<skin_set *> &Skins) const
{
	bool model_added = false;
	bool const map_sel_eq = selected_group && Group == *selected_group;

	for (auto const &vehicle : Vehicles) {
		if (vehicle->type != selected_type)
			continue;

		for (auto const &skinset : vehicle->matching_skinsets) {
			if (skinset->group == Group)
				model_added = true;

			if (map_sel_eq && skinset->group == *selected_group)
				Skins.push_back(skinset.get());
			else if (!map_sel_eq && model_added)
				return true;
		}
	}
	return model_added;
}

std::vector<const std::string *> ui::vehiclepicker_panel::groupModels(std::vector<skin_set *> &Skins) const
{
	std::vector<const std::string *> model_list;
	for (auto const &[group, vehicles] : bank.group_map)
		if (groupSkins(group, vehicles, Skins))
			model_list.push_back(&group);
	return model_list;
}

void ui::vehiclepicker_panel::groupRows(std::vector<const std::string *> const &Models)
{
	ImGuiListClipper clipper;
	clipper.Begin(static_cast<int>(Models.size()));
	while (clipper.Step())
		for (int i = clipper.DisplayStart; i < clipper.DisplayEnd; i++) {
			auto group = Models[i];

			deferred_image *image = nullptr;
			if (auto it = bank.group_icons.find(*group); it != bank.group_icons.end())
				image = &it->second;

			if (selectable_image(group->c_str(), group == selected_group, image))
				selected_group = group;
		}
}

std::vector<std::shared_ptr<const ui::vehicle_desc>> ui::vehiclepicker_panel::vehicleModels(std::vector<skin_set *> &Skins) const
{
	std::vector<std::shared_ptr<const vehicle_desc>> model_list;
	for (auto const &[path, desc] : bank.vehicles) {
		if (selected_type == desc->type && !desc->matching_skinsets.empty())
			model_list.push_back(desc);

		if (selected_vehicle == desc && selected_type == desc->type) {
			for (auto const &skin : desc->matching_skinsets)
				Skins.push_back(skin.get());
		}
	}
	return model_list;
}

void ui::vehiclepicker_panel::vehicleRows(std::vector<std::shared_ptr<const vehicle_desc>> const &Models)
{
	ImGuiListClipper clipper;
	clipper.Begin(static_cast<int>(Models.size()));
	while (clipper.Step())
		for (int i = clipper.DisplayStart; i < clipper.DisplayEnd; i++) {
			auto const &desc = Models[i];

			auto const mini = std::ranges::find_if(desc->matching_skinsets, [](std::shared_ptr<skin_set> const &Skin) { return static_cast<bool>(Skin->mini); });
			deferred_image *image = mini != desc->matching_skinsets.end() ? &(*mini)->mini : nullptr;

			std::string const label = desc->path.stem().string();
			if (selectable_image(label.c_str(), desc == selected_vehicle, image))
				selected_vehicle = desc;
		}
}

void ui::vehiclepicker_panel::skinRows(std::vector<skin_set *> const &Skins)
{
	ImGuiListClipper clipper;
	clipper.Begin(static_cast<int>(Skins.size()));
	while (clipper.Step())
		for (int i = clipper.DisplayStart; i < clipper.DisplayEnd; i++) {
			auto skin = Skins[i];

			std::string label = skin->skin;
			if (skin->meta && !skin->meta->name.empty() && skin->meta->name != "?")
				label = skin->meta->name;

			if (auto mini = skin->mini ? &skin->mini : &placeholder_mini; selectable_image(label.c_str(), skin == selected_skinset, mini, skin))
				selected_skinset = skin;

			if (skin->meta && ImGui::IsItemHovered())
				skinTooltip(*skin);
		}
}

std::vector<ui::vehiclepicker_panel::search_info> ui::vehiclepicker_panel::parse_search_query(const std::string &str) const
{
	std::vector<search_info> info_list;
	std::istringstream query_stream(ToLower(str));

	std::string term;
	while (std::getline(query_stream, term, ' ')) {
		size_t offset = 0;
		search_info info;
		if (offset < term.size() && term[offset] == '|') {
			info.alternative = true;
			offset++;
		}
		if (offset < term.size() && term[offset] == '!') {
			info.negation = true;
			offset++;
		}
		if (offset < term.size() && term[offset] == '<') {
			info.mode = search_info::YEAR_MAX;
			offset++;
		}
		if (offset < term.size() && term[offset] == '>') {
			info.mode = search_info::YEAR_MIN;
			offset++;
		}

		term = term.substr(offset);
		if (term.empty())
			continue;

		if (info.mode == search_info::TEXT) {
			info.text = term;
		}
		else {
			std::istringstream num_parser(term);
			num_parser >> info.number;
		}

		info_list.push_back(info);
	}

	return info_list;
}

bool ui::vehiclepicker_panel::term_found(const skin_set *skin, const search_info &term)
{
	bool found = false;

	if (term.mode == search_info::TEXT) {
		if (skin->skin.find(term.text) != -1)
			found = true;
		else if (skin->meta && skin->meta->search_lowered.find(term.text) != -1)
			found = true;
	} else if (skin->meta && skin->meta->rev_year != -1) {
		if (term.mode == search_info::YEAR_MIN && skin->meta->rev_year >= term.number)
			found = true;
		else if (term.mode == search_info::YEAR_MAX && skin->meta->rev_year <= term.number)
			found = true;
	}

	return found;
}

bool ui::vehiclepicker_panel::skin_filter(const skin_set *skin, std::vector<search_info> const &info_list) const
{
	bool any = false;
	bool alternative_present = false;

	for (auto const &term : info_list) {
		alternative_present |= term.alternative;
		bool found = term_found(skin, term);

		if (term.negation)
			found = !found;

		if (found && term.alternative)
			any = true;

		if (!found && !term.alternative)
			return true;
	}

	return alternative_present ? !any : false;
}

bool ui::vehiclepicker_panel::selectable_image(const char *desc, bool selected, deferred_image *image, const skin_set *pickable) const
{
	ImGui::PushID(pickable);

	bool ret = ImGui::Selectable(desc, selected, 0, ImVec2(0, 30));
	if (pickable)
		ImGui::SetItemAllowOverlap();

	if (!image) {
		ImGui::PopID();
		return ret;
	}

	if (GLuint tex = image->get(); tex != deferred_image::invalid_id) {
		glm::ivec2 innerSize = image->size();
		float width = 30.0f / static_cast<float>(innerSize.y) * static_cast<float>(innerSize.x);
		ImGui::SameLine(ImGui::GetContentRegionAvail().x - width);
		ImGui::Image((ImTextureID)(intptr_t)tex, ImVec2(width, 30), ImVec2(0, 1), ImVec2(1, 0));

		if (pickable) {
			ImGui::PushID((void*)image);
			ImGui::SameLine(ImGui::GetContentRegionAvail().x - width);
			ImGui::InvisibleButton(desc, ImVec2(width, 30));

			if (ImGui::BeginDragDropSource(ImGuiDragDropFlags_SourceAutoExpirePayload)) {
				ImGui::Image((ImTextureID)(intptr_t)tex, ImVec2(width, 30), ImVec2(0, 1), ImVec2(1, 0));

				ImGui::SetDragDropPayload("vehicle_pure", &pickable, sizeof(skin_set*));
				ImGui::EndDragDropSource();
			}

			ImGui::PopID();
		}
	}

	ImGui::PopID();
	return ret;
}
