/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// eu07 -model: a model opened from Explorer, shown alone in the editor

#include "stdafx.h"
#include "application/editormode.h"
#include "application/editoruilayer.h"
#include "application/modelview.h"
#include "model/AnimModel.h"
#include "model/MdlMngr.h"
#include "model/defaultskin.h"
#include "rendering/renderer.h"
#include "simulation/simulation.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/translation.h"
#include "utilities/utilities.h"
#include "editor/editorFormat.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <format>
#include <filesystem>
#include <numbers>
#include <string>
#include <utility>
#include <vector>

namespace
{

// of the box of the model: it takes two thirds of the height of the view
constexpr double view_share{2.0 / 3.0};
// radians a second, while the camera goes round the model by itself
constexpr double orbit_speed{0.2};
// seconds after the model is framed before the mouse can stop the camera going round it
constexpr double settle_time{1.0};

// the skin a scenery model most likely wears, from the names of the textures beside it (default_skin::Guess()), as SkinFile() gives it
std::string guessedSkin(std::filesystem::path const &Model)
{
	auto const folder{std::filesystem::path{model_view::TextureFolder(Model)}};
	std::vector<std::string> textures;
	std::error_code error;
	for (std::filesystem::directory_iterator entry{folder, error}, end; false == static_cast<bool>(error) && entry != end; entry.increment(error))
		textures.push_back(entry->path().filename().string());
	auto const name{model_view::SceneryName(Model)};
	auto const skin{default_skin::Guess(name + ".t3d", textures)};
	if (skin.empty())
		return {};
	auto const root{model_view::DataRoot(Model)};
	return root.has_value() ? model_view::SkinFile(*root, skin) : (folder / std::filesystem::path{skin}.filename()).generic_string();
}

// the skins of a vehicle: the materials <name>,1.mat of its folder, each as its <name>, whole
std::vector<std::string> vehicleSkins(std::filesystem::path const &Folder)
{
	std::vector<std::string> skins;
	std::error_code error;
	for (std::filesystem::directory_iterator entry{Folder, error}, end; false == static_cast<bool>(error) && entry != end; entry.increment(error))
	{
		if (auto const name{entry->path().filename().string()}; name.size() > 6 && name.ends_with(",1.mat"))
			skins.push_back((Folder / name.substr(0, name.size() - 6)).generic_string());
	}
	std::ranges::sort(skins);
	return skins;
}

// the skin put on the model: for a vehicle's, each of its materials <skin>,1 to <skin>,4 there are on its replaceable textures
void applySkin(TAnimModel &Model, std::string const &Skin)
{
	// the textures a material names are looked for from the folder of the textures of the model, as for a vehicle the game loads
	struct texture_path
	{
		std::string kept{Global.asCurrentTexturePath};
		~texture_path() { Global.asCurrentTexturePath = kept; }
	} const restored;
	Global.asCurrentTexturePath = model_view::TextureFolder(std::filesystem::path{Global.model_view});
	std::error_code error;
	if (false == std::filesystem::exists(Skin + ",1.mat", error))
	{
		Model.SkinSet(1, GfxRenderer->Fetch_Material(Skin));
		return;
	}
	for (int index = 1; index <= 4; ++index)
	{
		if (auto const material{std::format("{},{}", Skin, index)}; std::filesystem::exists(material + ".mat", error))
			Model.SkinSet(index, GfxRenderer->Fetch_Material(material));
	}
}

// a light grey, for a replaceable skin none is found for
material_handle neutralSkin()
{
	auto const name{std::string{"internal_src:model_view/grey"}};
	auto const material{GfxRenderer->Fetch_Material(name)};
	if (auto const texture{GfxRenderer->Fetch_Texture(name, true)}; texture != null_handle)
	{
		std::array<std::uint8_t, 4> const grey{200, 200, 200, 255};
		GfxRenderer->Texture(texture).update_from_memory(1, 1, grey.data());
	}
	return material;
}

ImVec4 const failed_colour{1.0f, 0.45f, 0.35f, 1.0f};

// a panel in the middle of the view saying that the model couldn't be read: the file and what its loading said, the line of the
// file among it where the parser knew it
void renderModelFailure(std::vector<std::string> const &Problems)
{
	auto const low{editor_ui::view_min()};
	auto const high{editor_ui::view_max()};
	ImGui::SetNextWindowPos(ImVec2((low.x + high.x) * 0.5f, (low.y + high.y) * 0.5f), ImGuiCond_Always, ImVec2(0.5f, 0.5f));
	ImGui::SetNextWindowBgAlpha(0.92f);
	auto const flags{ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings |
	                 ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoNav};
	if (ImGui::Begin("##modelfailure", nullptr, flags))
	{
		std::filesystem::path const file{Global.model_view};
		ImGui::PushTextWrapPos(ImGui::GetFontSize() * 36.f);
		ImGui::TextColored(failed_colour, "%s", format(STR_C("The model %s couldn't be read"), data_text_to_utf8(file.filename().string()).c_str()).c_str());
		ImGui::TextDisabled("%s", data_text_to_utf8(file.parent_path().string()).c_str());
		ImGui::Separator();
		for (auto const &problem : Problems)
			ImGui::TextWrapped("%s", problem.c_str());
		ImGui::PopTextWrapPos();
	}
	ImGui::End();
}

} // namespace

void editor_mode::open_model_view()
{
	std::filesystem::path const file{Global.model_view};
	auto const vehicle{vehicleSkins(model_view::TextureFolder(file))};
	auto const skin{vehicle.empty() ? guessedSkin(file) : vehicle.front()};
	// what the loading logs as errors (a file not found, a texture missing, a line it can't read) is shown with the model
	std::vector<RecordedLog> lines;
	TAnimModel *placed{nullptr};
	{
		LogRecording const recording{&lines};
		placed = simulation::State.create_model(std::format("node -1 0 none model 0 0 0 0 \"{}\" none endmodel", Global.model_view), "model", glm::dvec3{0.0});
	}
	LogRecorded(lines);
	for (auto const &line : lines)
	{
		if (false == (line.error || line.shownAsError))
			continue;
		// the log is in the code page of the data, the interface in utf-8
		if (auto text{data_text_to_utf8(line.text)}; std::ranges::find(m_model_view.problems, text) == m_model_view.problems.end())
			m_model_view.problems.push_back(std::move(text));
	}
	choose_work_area(work_area::models);
	ui()->ShowModelOnly();
	if (placed == nullptr || placed->Model() == nullptr || placed->Model()->GetSMRoot() == nullptr)
	{
		m_model_view.failed = true;
		ui()->set_status(format(STR_C("The model %s couldn't be read, the log says why"), data_text_to_utf8(Global.model_view).c_str()), true);
		WriteLog("Editor: the model " + Global.model_view + " couldn't be read");
		return;
	}
	m_model_view.model = placed;
	if (skin.empty())
	{
		placed->SkinSet(1, neutralSkin());
		m_model_view.neutral = true;
	}
	else
	{
		// put on whole: the text of a node would split a whole path at its colon
		applySkin(*placed, skin);
		m_model_view.skins = vehicle.empty() ? std::vector{skin} : vehicle;
	}
	// the sceneries of its data give the skins it is used with, found on a thread of their own
	if (auto const root{model_view::DataRoot(file)}; root.has_value())
	{
		m_model_view.scan = std::async(std::launch::async, [root = *root, name = model_view::SceneryName(file)]() {
			auto skins{model_view::SceneSkins(root, name)};
			std::ranges::transform(skins, skins.begin(), [&root](std::string const &Skin) { return model_view::SkinFile(root, Skin); });
			return skins;
		});
	}
	m_node = placed;
	ui()->set_node(m_node);
	Camera.m_owner = nullptr;
	FreeFlyModeFlag = true;
	// the windows of the scenery closed after the field of work, which opens the window of the node bank
	ui()->ShowModelOnly();
	WriteLog("Editor: the model " + Global.model_view + " shown alone");
}

void editor_mode::update_model_view(double const Delta)
{
	auto &view{m_model_view};
	if (view.scan.valid() && view.scan.wait_for(std::chrono::seconds{0}) == std::future_status::ready)
	{
		for (auto &skin : view.scan.get())
		{
			if (std::ranges::find(view.skins, skin) == view.skins.end())
				view.skins.push_back(std::move(skin));
		}
		WriteLog(std::format("Editor: {} skins found for the model shown", view.skins.size()));
		// the grey of a model no texture beside it was guessed for gives way to the first skin the sceneries put on it
		if (view.model != nullptr && false == view.skins.empty() && view.neutral)
		{
			view.neutral = false;
			applySkin(*view.model, view.skins.front());
		}
	}
	if (false == view.framed)
	{
		if (view.model == nullptr)
			return;
		// a model which gives nothing to draw, a second after it was put in, couldn't be read
		view.shown += Delta;
		auto const facts{ui()->model_panel().Facts()};
		if (false == facts.has_value() || facts->triangles == 0)
		{
			if (view.shown > settle_time && false == view.failed)
			{
				view.failed = true;
				WriteLog("Editor: the model " + Global.model_view + " has nothing to draw");
			}
			return;
		}
		view.shown = 0.0;
		view.framed = true;
		view.centre = view.model->location() + 0.5 * (facts->low + facts->high);
		auto const radius{std::max(0.1, 0.5 * glm::length(facts->high - facts->low))};
		auto const fovy{glm::radians(static_cast<double>(Global.FieldOfView) / std::max(0.01, static_cast<double>(Global.ZoomFactor)))};
		view.distance = radius / std::tan(fovy * 0.5) / view_share;
		view.turn = std::numbers::pi / 4.0;
		WriteLog(std::format("Editor: the model framed from {:.1f} m", view.distance));
	}
	if (view.orbit)
	{
		// the mouse used in the window stops it; what comes in before the window has settled (where the cursor was) doesn't
		view.shown += Delta;
		auto const &io{ImGui::GetIO()};
		if (view.shown > settle_time && (io.MouseDelta.x != 0.f || io.MouseDelta.y != 0.f || io.MouseWheel != 0.f || ImGui::IsAnyMouseDown()))
		{
			view.orbit = false;
			WriteLog("Editor: the camera stops going round the model");
			return;
		}
		view.turn += orbit_speed * Delta;
		// from a little above, three quarters round at the start
		glm::dvec3 const from{std::sin(view.turn), 0.35, std::cos(view.turn)};
		Camera.Pos = view.centre + glm::normalize(from) * view.distance;
		auto const look{glm::normalize(view.centre - Camera.Pos)};
		Camera.Angle = glm::vec3(static_cast<float>(std::asin(std::clamp(look.y, -1.0, 1.0))), static_cast<float>(std::atan2(-look.x, -look.z)), 0.0f);
		Global.pCamera = Camera;
	}
}

bool editor_mode::render_model_view()
{
	auto &view{m_model_view};
	if (Global.model_view.empty())
		return true;
	ImGui::TextUnformatted(data_text_to_utf8(std::filesystem::path{Global.model_view}.filename().string()).c_str());
	// what its loading couldn't find or read: all of it, and in a panel over the view too, when the model couldn't be read
	if (view.failed)
	{
		ImGui::TextColored(failed_colour, "%s", STR_C("The model couldn't be read:"));
		for (auto const &problem : view.problems)
			ImGui::TextWrapped("%s", problem.c_str());
		renderModelFailure(view.problems);
		return false;
	}
	if (false == view.problems.empty())
	{
		if (ImGui::TreeNode("##problems", "%s", format(STR_C("Problems while loading (%zu)"), view.problems.size()).c_str()))
		{
			for (auto const &problem : view.problems)
				ImGui::TextWrapped("%s", problem.c_str());
			ImGui::TreePop();
		}
	}
	if (view.model == nullptr)
		return true;
	if (auto const facts{ui()->model_panel().Facts()}; facts.has_value())
	{
		auto const size{facts->high - facts->low};
		ImGui::TextDisabled("%s", format(STR_C("%.2f x %.2f x %.2f m, %zu triangles close up"), size.x, size.z, size.y, facts->triangles).c_str());
	}
	auto const current{view.skin < view.skins.size() ? std::filesystem::path{view.skins[view.skin]}.filename().string() : std::string{STR("none found")}};
	if (ImGui::BeginCombo(STR_C("Texture"), current.c_str()))
	{
		for (std::size_t index = 0; index < view.skins.size(); ++index)
		{
			if (ImGui::Selectable(view.skins[index].c_str(), index == view.skin))
			{
				view.skin = index;
				view.neutral = false;
				applySkin(*view.model, view.skins[index]);
			}
		}
		ImGui::EndCombo();
	}
	if (view.scan.valid())
	{
		ImGui::SameLine();
		ImGui::TextDisabled("%s", STR_C("looking in the sceneries..."));
	}
	if (ImGui::InputTextWithHint("##ownskin", STR_C("own: a texture of the data, as a scenery names it"), view.own.data(), view.own.size(), ImGuiInputTextFlags_EnterReturnsTrue) && view.own[0] != '\0')
	{
		std::string const own{view.own.data()};
		auto const root{model_view::DataRoot(std::filesystem::path{Global.model_view})};
		view.skins.push_back(root.has_value() ? model_view::SkinFile(*root, own) : own);
		view.skin = view.skins.size() - 1;
		applySkin(*view.model, view.skins.back());
	}
	ImGui::Separator();
	return true;
}
