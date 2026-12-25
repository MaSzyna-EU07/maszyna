/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "application/scenarioloaderuilayer.h"

#include "utilities/Globals.h"
#include "rendering/renderer.h"
#include "utilities/translation.h"
#include "application/uifonts.h"
#include "application/loadingconsist.h"
#include <algorithm>
#include <cmath>
#include <format>
#include <nlohmann/json.hpp>
#include "utilities/Logs.h"
#include "utilities/utilities.h"
#include "world/scenarioindex.h"
#include "world/worldsource.h"
#include <sstream>

using json = nlohmann::json;

namespace
{

// how long the loading screen takes to fade, in seconds
constexpr float fadeTime{0.6f};
// the first frames of the simulation take long, up to minutes together: the textures are made with them, compressed on the way where
// they aren't in their files. the train leaves after so many quick ones in a row, or once it has waited long for them
constexpr int quickFramesBeforeDeparture{8};
constexpr float quickFrame{0.15f};
constexpr int slowFramesBeforeDeparture{200};
// the bit of Global.iPause for the loading
constexpr int loadingPause{1 << 4};

std::string readFile(std::string const &name)
{
	std::ifstream file(FileOnDisk(name), std::ios::binary);
	return {std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
}

ImVec2 screenSize()
{
	return {static_cast<float>(Global.window_size.x), static_cast<float>(Global.window_size.y)};
}

// the picture of the vehicle itself, of its kind, or the one of an unknown vehicle, as the launcher shows
LoadingPicture miniaturePicture(std::string const &own, std::string const &kind)
{
	for (std::string const &name : {own, kind, std::string{"other"}})
	{
		if (auto const file{"textures/mini/" + name + ".bmp"}; false == name.empty() && FileExists(file))
			return ReadLoadingPicture(file);
	}
	return {};
}

LoadingPicture backgroundPicture(std::string const &name)
{
	for (auto const *extension : {".png", ".jpg"})
	{
		if (auto const file{name + extension}; FileExists(file))
			return ReadLoadingPicture(file);
	}
	return {};
}

} // namespace

scenarioloader_ui::scenarioloader_ui()
{
	m_suppress_menu = true;
	load_wheel_frames();

	m_trivia = get_random_trivia();
}

scenarioloader_ui::~scenarioloader_ui() = default;

// Helper function to count UTF-8 characters (not bytes)
size_t utf8_char_count(const std::string& str)
{
	size_t count = 0;
	for (size_t i = 0; i < str.length(); )
	{
		if (auto const c = static_cast<unsigned char>(str[i]); (c & 0x80) == 0x00)
		{
			// ASCII, one byte
			i += 1;
		}
		else if ((c & 0xE0) == 0xC0)
		{
			// 2-byte character
			i += 2;
		}
		else if ((c & 0xF0) == 0xE0)
		{
			// 3-byte character (most Chinese characters)
			i += 3;
		}
		else if ((c & 0xF8) == 0xF0)
		{
			// 4-byte character
			i += 4;
		}
		else
		{
			// Invalid UTF-8, skip
			i += 1;
		}
		count++;
	}
	return count;
}

namespace {

// byte position corresponding to character count
size_t byte_pos_for_char_count(std::string const &Text, size_t const Characters)
{
	size_t byte_pos = 0;
	size_t current_chars = 0;
	for (size_t pos = 0; pos < Text.length() && current_chars < Characters; )
	{
		if (auto const c = static_cast<unsigned char>(Text[pos]); (c & 0x80) == 0x00)
		{
			pos += 1;
		}
		else if ((c & 0xE0) == 0xC0)
		{
			pos += 2;
		}
		else if ((c & 0xF0) == 0xE0)
		{
			pos += 3;
		}
		else if ((c & 0xF8) == 0xF0)
		{
			pos += 4;
		}
		else
		{
			pos += 1;
		}
		current_chars++;
		byte_pos = pos;
	}
	return byte_pos;
}

// UTF-8 safe find space within character limit
size_t space_before_char_count(std::string const &Text, size_t const Characters)
{
	size_t const byte_limit = byte_pos_for_char_count(Text, Characters);
	size_t const search_limit = std::min(Text.length(), byte_limit);

	// Search backwards for a space that's not in the middle of a UTF-8 sequence
	for (auto idx = static_cast<int>(search_limit); idx >= 0; idx--) {
		// Check if this position is a valid place to split (not in middle of UTF-8 char)
		// A UTF-8 continuation byte has the form 10xxxxxx (0x80-0xBF)
		if (idx > 0 && (static_cast<unsigned char>(Text[idx - 1]) & 0xC0) != 0x80 && Text[idx - 1] == ' ') {
			// The character before it is a space
			return idx - 1;  // Position of the space
		}
	}
	return std::string::npos;  // No suitable space found
}

// divides the text into lines of so many characters at most, at the spaces where it can
std::vector<std::string> wrap_text(std::string Text, size_t const Characters)
{
	std::vector<std::string> lines;
	// Use character count for proper UTF-8 text wrapping
	while (utf8_char_count(Text) > Characters)
	{
		size_t split_pos = space_before_char_count(Text, Characters);
		if (split_pos == std::string::npos)
		{
			// No space found, split at max character count
			split_pos = byte_pos_for_char_count(Text, Characters);
		}
		lines.push_back(Text.substr(0, split_pos));
		Text = Text.substr(split_pos);
		// Skip leading whitespace in the next line
		while (!Text.empty() && Text[0] == ' ')
		{
			Text = Text.substr(1);
		}
	}

	// if the text is not empty add this as last line
	if (!Text.empty())
		lines.push_back(Text);

	return lines;
}

} // namespace

std::vector<std::string> scenarioloader_ui::get_random_trivia()
{
	WriteLog("Loading random trivia...");
	auto trivia = std::vector<std::string>();

	if (!FileExists("lang/trivia_" + Global.asLang + ".json") 
		&& !FileExists("lang/trivia_en.json"))
	{
		ErrorLog("Trivia file not found!");
		return trivia;
	}

	std::string triviaFile = FileExists("lang/trivia_" + Global.asLang + ".json") ? "lang/trivia_" + Global.asLang + ".json" : "lang/trivia_en.json";

	WriteLog("Selected language: " + Global.asLang);
	// Read file in binary mode to preserve UTF-8 encoding
	std::ifstream f(triviaFile, std::ios::binary);
	std::stringstream buffer;
	buffer << f.rdbuf();
	std::string fileContent = buffer.str();
	json triviaData = json::parse(fileContent);

	// select random
	int i = RandomInt(0, static_cast<int>(triviaData.size()) - 1);
	std::string const triviaStr = triviaData[i]["text"];
	std::string background = triviaData[i]["background"];
	if (triviaData[i].contains("scenery"))
		sceneryName = triviaData[i]["scenery"];

	// divide trivia into multiple lines - UTF-8 safe implementation
	// Different languages need different character limits due to character width differences
	int max_line_length = 80;  // Default for Latin languages, clear of the text of the progress on the left
	if (ui_fonts::language_uses_cjk(Global.asLang))
	{
		max_line_length = 40;  // Reduced for Chinese
	}

	trivia = wrap_text(triviaStr, static_cast<size_t>(max_line_length));

	// now override background if trivia is set
	if (!trivia.empty())
	{
		m_backgroundname = "textures/ui/backgrounds/" + background;
		set_background(m_backgroundname);
	}

	return trivia;
}

void scenarioloader_ui::render_()
{
	// one bar for all the stages of the loading: it never goes back
	m_status.progress = std::max(m_status.progress, std::lerp(m_stagestart, m_stageend, std::clamp(m_progress, 0.f, 1.f)));
	m_status.text = m_progresstext;
	if (m_thread != nullptr)
	{
		m_thread->Show(m_status);
		return;
	}
	draw(nullptr);
}

void scenarioloader_ui::draw( ImDrawList *const List )
{
	LoadingScene::OpenWindow(screenSize());
	m_scene.Draw(List != nullptr ? *List : *ImGui::GetWindowDrawList(), screenSize(), font_loading, m_status);
	ImGui::End();
}

void scenarioloader_ui::set_stage( float const Start, float const End )
{
	m_stagestart = Start;
	m_stageend = End;
	m_progress = 0.f;
}

void scenarioloader_ui::begin()
{
	m_status = {};
	m_simulationframes = 0;
	m_quickframes = 0;
	m_fade = Global.test.enabled ? 0.f : 1.f;
	if (Global.test.enabled)
		return;
	auto &icon{m_loading_wheel_frames[38]};
	icon.get(); // loads the texture on first use, its size is known from then on
	m_scene = LoadingScene{{STR("Did you know?"), m_trivia, sceneryName, player_train(), static_cast<float>(icon.size().y)}};
	m_thread = LoadingThread::Start(m_scene, backgroundPicture(m_backgroundname));
	if (auto *const renderer{GfxRenderer->GetImguiRenderer()}; renderer != nullptr)
	{
		for (auto const image : m_images)
			renderer->Release_Image(image);
		m_images.clear();
		m_scene.MakeImages([this, renderer](LoadingPicture const &picture, bool const srgb) {
			imgui_renderer::image_options options;
			options.srgb = srgb;
			options.nearest = false == srgb;
			return m_images.emplace_back(renderer->Create_Image(picture.rgba.data(), picture.width, picture.height, options));
		});
	}
}

void scenarioloader_ui::close()
{
	Global.iPause &= ~loadingPause;
	m_thread.reset();
}

void scenarioloader_ui::keep()
{
	if (m_thread != nullptr)
		m_thread->Show(m_status);
}

bool scenarioloader_ui::depart()
{
	// with a thread of its own it leaves once the frames of the simulation come quickly (fade_out())
	if (m_thread != nullptr)
	{
		// its first frame takes long as well
		m_status.preparing = true;
		m_thread->Show(m_status);
		return true;
	}
	m_status.departing = true;
	return m_scene.HasDeparted();
}

void scenarioloader_ui::hold_simulation() const
{
	if (m_fade > 0.f)
		Global.iPause |= loadingPause;
}

void scenarioloader_ui::fade_out()
{
	if (m_fade <= 0.f)
		return;
	if (m_thread != nullptr)
	{
		++m_simulationframes;
		m_quickframes = ImGui::GetIO().DeltaTime < quickFrame ? m_quickframes + 1 : 0;
		m_status.departing = m_status.departing || m_quickframes >= quickFramesBeforeDeparture || m_simulationframes >= slowFramesBeforeDeparture;
		m_status.preparing = m_status.preparing && false == m_status.departing;
		if (m_status.departing)
			m_status.progress = 1.f; // the editor starts before the last steps
		m_thread->Show(m_status);
		if (false == m_thread->HasDeparted())
			return;
		// the renderer has its window back, and shows the same picture first
		m_scene.ContinueFrom(m_thread->Stop());
		m_thread.reset();
	}
	auto *const list{ImGui::GetForegroundDrawList(ImGui::GetMainViewport())};
	auto const first{list->VtxBuffer.Size};
	draw_background(*list);
	draw(list);
	for (int vertex{first}; vertex < list->VtxBuffer.Size; ++vertex)
	{
		auto &colour{list->VtxBuffer[vertex].col};
		auto const alpha{static_cast<float>(colour >> IM_COL32_A_SHIFT) * m_fade};
		colour = (colour & ~IM_COL32_A_MASK) | (static_cast<ImU32>(alpha) << IM_COL32_A_SHIFT);
	}
	m_fade -= std::min(ImGui::GetIO().DeltaTime, 0.05f) / fadeTime;
	if (m_fade <= 0.f)
		Global.iPause &= ~loadingPause;
}

std::vector<LoadingScene::Vehicle> scenarioloader_ui::player_train()
{
	std::vector<LoadingScene::Vehicle> result;
	std::string bytes;
	if (false == world_source::ScenarioText(Global.asCurrentSceneryPath, Global.SceneryFile, [](std::string const &file) { return FileOnDisk(file); }, bytes))
		return result;
	auto const textures{[](std::string const &folder) {
		auto path{"dynamic/" + folder + "/textures.txt"};
		replace_slashes(path);
		return readFile(path);
	}};
	for (auto const &[own, kind, drive] : MiniaturesOf(scenario_index::ReadText(bytes, Global.SceneryFile), Global.local_start_vehicle, textures))
	{
		auto picture{miniaturePicture(own, kind)};
		if (picture.rgba.empty())
			continue;
		CutOutMiniature(picture.rgba, picture.width);
		result.push_back({std::move(picture), drive});
	}
	return result;
}

void scenarioloader_ui::load_wheel_frames()
{
	for (int i = 0; i < 60; i++)
		m_loading_wheel_frames[i] = deferred_image(std::format("ui/loading_wheel/{}", i + 1));
}
