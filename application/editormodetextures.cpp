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
#include "application/editormodeshared.h"
#include "rendering/renderer.h"
#include "utilities/globalsession.h"
#include "utilities/utilities.h"
#include "utilities/translation.h"
#include "imgui/imgui.h"
#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <format>
#include <map>
#include <string_view>
#include <system_error>

namespace
{

// payload of a material dragged from the texture browser: its name, with the terminating zero
char const *const material_payload{"EU07_MATERIAL"};

// files the browser shows: textures, and the materials, which are kept with them
bool texture_file(std::string_view const Extension)
{
	return Extension == ".dds" || Extension == ".ktx2" || Extension == ".tga" || Extension == ".png" || Extension == ".bmp" || Extension == ".jpg" || Extension == ".tex";
}

std::string lowercase(std::string Text)
{
	std::ranges::transform(Text, Text.begin(), [](unsigned char const Character) { return static_cast<char>(std::tolower(Character)); });
	return Text;
}

// the text cut to fit the width, with an ellipsis
std::string fitted(std::string const &Text, float const Width)
{
	if (ImGui::CalcTextSize(Text.c_str()).x <= Width)
		return Text;
	auto result{Text};
	while (false == result.empty() && ImGui::CalcTextSize((result + "...").c_str()).x > Width)
		result.pop_back();
	return result + "...";
}

} // namespace

bool editor_mode::material_drop(std::string &Name)
{
	if (false == ImGui::BeginDragDropTarget())
		return false;
	auto dropped{false};
	if (auto const *payload{ImGui::AcceptDragDropPayload(material_payload)})
	{
		auto const *data{static_cast<char const *>(payload->Data)};
		Name.assign(data, std::find(data, data + payload->DataSize, '\0'));
		dropped = false == Name.empty();
	}
	ImGui::EndDragDropTarget();
	return dropped;
}

bool editor_mode::material_drop(char *Buffer, std::size_t const Size)
{
	std::string name;
	if (Size == 0 || false == material_drop(name))
		return false;
	auto const length{std::min(name.size(), Size - 1)};
	std::memcpy(Buffer, name.data(), length);
	Buffer[length] = '\0';
	return true;
}

std::uint64_t editor_mode::texture_thumbnail(texture_browser::item const &Item)
{
	auto &browser{m_textures};
	auto lookup{browser.thumbnails.find(Item.name)};
	if (lookup == browser.thumbnails.end())
	{
		// reading a texture takes a moment, a few of them go in a frame
		if (browser.loadsframe != ImGui::GetFrameCount())
		{
			browser.loadsframe = ImGui::GetFrameCount();
			browser.loads = 0;
		}
		if (browser.loads >= 2)
			return 0;
		++browser.loads;
		texture_browser::thumbnail thumbnail;
		if (Item.material)
		{
			// a material reads all its textures, the normal maps and the rest with the one shown
			thumbnail.material = GfxRenderer->Fetch_Material(Item.name);
			if (auto const *data{GfxRenderer->Material(thumbnail.material)}; thumbnail.material != null_handle && data != nullptr)
				thumbnail.texture = data->GetTexture(0);
		}
		else
			thumbnail.texture = GfxRenderer->Fetch_Texture(Item.name, true);
		lookup = browser.thumbnails.try_emplace(Item.name, thumbnail).first;
	}
	lookup->second.shown = ImGui::GetTime();
	if (lookup->second.texture == null_handle)
		return 0;
	auto &texture{GfxRenderer->Texture(lookup->second.texture)};
	if (false == texture.get_is_ready())
		texture.create();
	return texture.get_is_ready() ? static_cast<std::uint64_t>(texture.get_id()) : 0;
}

void editor_mode::thumbnails_trim()
{
	// a few seconds out of sight, so scrolling back and forth doesn't read them over and over
	// all of them after the browser's Refresh, here before any image is drawn: not while the panels drawn earlier in the
	// frame still refer to them
	auto constexpr kept{3.0};
	auto const now{ImGui::GetTime()};
	auto &browser{m_textures};
	for (auto entry{browser.thumbnails.begin()}; entry != browser.thumbnails.end();)
	{
		auto const &thumbnail{entry->second};
		if (false == browser.refresh && ((thumbnail.texture == null_handle && thumbnail.material == null_handle) || now - thumbnail.shown < kept))
		{
			++entry;
			continue;
		}
		// the scene's own textures stay; shown again, the image is read anew within the few a frame
		if (thumbnail.material != null_handle)
			GfxRenderer->Unload_Material(thumbnail.material);
		else
			GfxRenderer->Unload_Texture(thumbnail.texture);
		entry = browser.thumbnails.erase(entry);
	}
	browser.refresh = false;
}

namespace
{

// the folders and the textures and materials of the browser's folder, read anew (Browser: editor_mode::texture_browser)
template <typename Browser> void list_textures(Browser &browser)
{
	browser.listed = true;
	browser.folders.clear();
	browser.items.clear();
	std::map<std::string, typename Browser::item, std::less<>> items;
	std::error_code error;
	std::filesystem::directory_iterator const end;
	for (std::filesystem::directory_iterator entry{std::string{paths::textures} + browser.folder, error}; false == static_cast<bool>(error) && entry != end; entry.increment(error))
	{
		auto const path{entry->path()};
		std::string name;
		std::string extension;
		std::string stem;
		try
		{
			name = path.filename().string();
			extension = lowercase(path.extension().string());
			stem = path.stem().string();
		}
		catch (std::system_error const &)
		{
			continue;
		}
		if (std::error_code status; entry->is_directory(status))
		{
			browser.folders.push_back(name);
			continue;
		}
		auto const material{extension == ".mat"};
		if (false == material && false == texture_file(extension))
			continue;
		auto &item{items[stem]};
		item.name = browser.folder + stem;
		item.label = stem;
		item.material = item.material || material;
	}
	for (auto &item : items)
		browser.items.push_back(std::move(item.second));
	std::ranges::sort(browser.folders);
}

// the folder above Folder, which ends with a slash or is empty
std::string folder_above(std::string Folder)
{
	if (false == Folder.empty())
		Folder.pop_back();
	auto const slash{Folder.rfind('/')};
	return (slash == std::string::npos ? std::string{} : Folder.substr(0, slash + 1));
}

// the buttons of the folders under the browser's one, flowing along the width of the window
template <typename Browser> void folder_buttons(Browser &browser)
{
	auto const right{ImGui::GetCursorScreenPos().x + ImGui::GetContentRegionAvail().x};
	auto const count{browser.folders.size()};
	for (std::size_t index = 0; index < count; ++index)
	{
		auto const label{"[" + browser.folders[index] + "]"};
		auto const width{ImGui::CalcTextSize(label.c_str()).x + ImGui::GetStyle().FramePadding.x * 2.0f};
		if (index > 0)
		{
			ImGui::SameLine();
			if (ImGui::GetCursorScreenPos().x + width > right)
				ImGui::NewLine();
		}
		ImGui::PushID(static_cast<int>(index));
		if (ImGui::SmallButton(label.c_str()))
		{
			browser.folder += browser.folders[index] + "/";
			browser.listed = false;
		}
		item_tooltip("Opens this folder");
		ImGui::PopID();
	}
}

// the items of the browser whose labels hold its filter, in any case
template <typename Browser> auto shown_items(Browser const &browser)
{
	std::vector<typename Browser::item const *> shown;
	auto const filter{lowercase(browser.filter.data())};
	for (auto const &item : browser.items)
		if (filter.empty() || lowercase(item.label).find(filter) != std::string::npos)
			shown.push_back(&item);
	return shown;
}

// where a card of the browser is drawn
struct card_place
{
	ImDrawList *drawlist;
	ImVec2 corner; // the upper left one of the image
	float side; // of the image
};

// a card of the browser past its button: the source of a drag, the image or its placeholder, the marks and the tooltip
template <typename Item> void card_face(Item const &item, std::string_view const Selected, std::uint64_t const texture, card_place const &Place, bool const hovered)
{
	auto const &style{ImGui::GetStyle()};
	auto *drawlist{Place.drawlist};
	auto const side{Place.side};
	auto const corner{Place.corner};
	if (ImGui::BeginDragDropSource())
	{
		ImGui::SetDragDropPayload(material_payload, item.name.c_str(), item.name.size() + 1);
		if (texture != 0)
			ImGui::Image(static_cast<ImTextureID>(texture), ImVec2(64.0f, 64.0f), ImVec2(0, 1), ImVec2(1, 0));
		ImGui::TextUnformatted(item.name.c_str());
		ImGui::EndDragDropSource();
	}
	ImVec2 const low{corner.x, corner.y};
	ImVec2 const high{corner.x + side, corner.y + side};
	if (texture != 0)
		drawlist->AddImage(static_cast<ImTextureID>(texture), low, high, ImVec2(0, 1), ImVec2(1, 0));
	else
	{
		drawlist->AddRectFilled(low, high, ImGui::GetColorU32(ImGuiCol_FrameBg));
		drawlist->AddText(ImVec2(low.x + style.FramePadding.x, low.y + style.FramePadding.y), ImGui::GetColorU32(ImGuiCol_TextDisabled), "...");
	}
	if (item.material)
		drawlist->AddText(ImVec2(low.x + style.FramePadding.x, high.y - ImGui::GetTextLineHeight() - style.FramePadding.y), IM_COL32(255, 220, 120, 255), "mat");
	if (Selected == item.name || hovered)
		drawlist->AddRect(low, high, ImGui::GetColorU32(Selected == item.name ? ImGuiCol_ButtonActive : ImGuiCol_ButtonHovered), 0.0f, 0, 2.0f);
	drawlist->AddText(ImVec2(low.x, high.y + style.ItemInnerSpacing.y), ImGui::GetColorU32(ImGuiCol_Text), fitted(item.label, side).c_str());
	if (hovered)
	{
		ImGui::BeginTooltip();
		ImGui::TextUnformatted(item.name.c_str());
		ImGui::TextDisabled("%s", item.material ? STR_C("material") : STR_C("texture"));
		ImGui::EndTooltip();
	}
}

} // namespace

void editor_mode::render_texture_browser()
{
	auto &browser{m_textures};
	if (false == browser.listed)
		list_textures(browser);

	// where the browser is, and the folders under it
	ImGui::BeginDisabled(browser.folder.empty());
	if (ImGui::Button(STR_C("Up")))
	{
		browser.folder = folder_above(browser.folder);
		browser.listed = false;
	}
	ImGui::EndDisabled();
	item_tooltip("Goes up to the folder above this one");
	ImGui::SameLine();
	if (ImGui::Button(STR_C("Refresh")))
	{
		browser.listed = false;
		// the images let go of at the start of the next frame, see thumbnails_trim()
		browser.refresh = true;
	}
	item_tooltip("Reads the files of this folder again and lets go of the images read, so a texture changed on the disk shows as it is now");
	ImGui::SameLine();
	ImGui::TextUnformatted((std::string{paths::textures} + browser.folder).c_str());
	ImGui::SetNextItemWidth(std::max(80.0f, ImGui::GetContentRegionAvail().x * 0.5f));
	ImGui::InputTextWithHint("##texturefilter", STR_C("Filter"), browser.filter.data(), browser.filter.size());
	item_tooltip("Shows only the textures and materials whose names hold this text, in any case");
	ImGui::SameLine();
	ImGui::SetNextItemWidth(std::max(60.0f, ImGui::GetContentRegionAvail().x));
	ImGui::SliderFloat("##texturesize", &browser.size, 48.0f, 256.0f, "%.0f px");
	item_tooltip("The size of the previews, in px");
	if (false == browser.folders.empty())
	{
		folder_buttons(browser);
		if (false == browser.listed)
		{
			// the list is made anew in the next frame
			return;
		}
	}
	ImGui::Separator();

	auto const shown{shown_items(browser)};
	if (shown.empty())
	{
		ImGui::TextDisabled("%s", STR_C("No textures here"));
		return;
	}
	ImGui::TextDisabled("%s", STR_C("Drag a texture onto a field of a material; double click: add it to the palette of the terrain"));

	ImGui::BeginChild("##texturecards");
	auto const &style{ImGui::GetStyle()};
	auto const side{std::max(16.0f, browser.size * std::max(1.0f, Global.ui_scale))};
	auto const cellheight{side + ImGui::GetTextLineHeight() + style.ItemInnerSpacing.y};
	auto const columns{std::max(1, static_cast<int>((ImGui::GetContentRegionAvail().x + style.ItemSpacing.x) / (side + style.ItemSpacing.x)))};
	auto const rows{(static_cast<int>(shown.size()) + columns - 1) / columns};
	auto *drawlist{ImGui::GetWindowDrawList()};
	ImGuiListClipper clipper;
	clipper.Begin(rows, cellheight + style.ItemSpacing.y);
	while (clipper.Step())
	{
		// the cards of the rows shown, row by row; the last row may be short
		auto const perrow{static_cast<std::size_t>(columns)};
		auto const first{static_cast<std::size_t>(clipper.DisplayStart) * perrow};
		auto const last{std::min(static_cast<std::size_t>(clipper.DisplayEnd) * perrow, shown.size())};
		for (auto index{first}; index < last; ++index)
		{
			auto const &item{*shown[index]};
			if (index % perrow > 0)
				ImGui::SameLine();
			ImGui::PushID(item.name.c_str());
			ImGui::BeginGroup();
			auto const corner{ImGui::GetCursorScreenPos()};
			ImGui::InvisibleButton("##card", ImVec2(side, cellheight));
			auto const hovered{ImGui::IsItemHovered()};
			if (ImGui::IsItemClicked(ImGuiMouseButton_Left))
			{
				browser.selected = item.name;
				*std::format_to_n(m_terrain_material.data(), static_cast<std::ptrdiff_t>(m_terrain_material.size()) - 1, "{}", item.name).out = '\0';
			}
			if (hovered && ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left) && m_streamer.active())
				m_terrain_layer = m_streamer.layer(item.name, m_terrain_material_size);
			auto const texture{texture_thumbnail(item)};
			card_face(item, browser.selected, texture, {drawlist, corner, side}, hovered);
			ImGui::EndGroup();
			ImGui::PopID();
		}
	}
	ImGui::EndChild();
}
