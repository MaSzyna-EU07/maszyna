/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "application/scenarioloaderuilayer.h"
#include "application/jumploading.h"

#include "utilities/globalsession.h"
#include "rendering/renderer.h"
#include "utilities/translation.h"
#include "application/uifonts.h"
#include <algorithm>
#include <cmath>
#include <format>
#include <nlohmann/json.hpp>
#include "utilities/Logs.h"
#include "utilities/utilities.h"
#include <sstream>
#include <utility>

using json = nlohmann::json;

namespace
{

// how long the loading screen takes to fade, in seconds
constexpr float fadeTime{0.6f};
// the first frames of the simulation take long, up to minutes together: the textures are made with them, compressed on the way where
// they aren't in their files. the loading screen goes after so many quick ones in a row, or once it has waited long for them
constexpr int quickFramesBeforeFade{8};
constexpr float quickFrame{0.15f};
constexpr int slowFramesBeforeFade{200};
// the bit of Global.iPause for the loading
constexpr int loadingPause{1 << 4};

ImVec2 screenSize()
{
	return {static_cast<float>(Global.window_size.x), static_cast<float>(Global.window_size.y)};
}

LoadingPicture uiPicture(std::string const &name)
{
	for (auto const *extension : {".png", ".jpg"})
	{
		if (auto const file{name + extension}; FileExists(file))
			return ReadLoadingPicture(file);
	}
	return {};
}

// one turn of the wheel
std::vector<LoadingPicture> wheelPictures()
{
	constexpr int frames{60};
	std::vector<LoadingPicture> result;
	for (int frame{1}; frame <= frames; ++frame)
	{
		if (auto picture{uiPicture(std::format("textures/ui/loading_wheel/{}", frame))}; false == picture.rgba.empty())
			result.push_back(std::move(picture));
	}
	return result;
}

} // namespace

scenarioloader_ui::scenarioloader_ui()
{
	m_suppress_menu = true;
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
	int max_line_length = 100;  // Default for Latin languages
	if (ui_fonts::language_uses_cjk(Global.asLang))
	{
		max_line_length = 60;  // Reduced for Chinese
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
	m_status.progress = std::max(m_status.progress, std::lerp(m_stagestart, m_stageend, std::clamp(progress(), 0.f, 1.f)));
	m_status.text = progress_text();
	if (m_thread != nullptr)
	{
		m_thread->Show(m_status);
		return;
	}
	draw(nullptr);
}

void scenarioloader_ui::draw( ImDrawList *const List ) const
{
	LoadingScene::OpenWindow(screenSize());
	m_scene.Draw(List != nullptr ? *List : *ImGui::GetWindowDrawList(), screenSize(), font_loading, m_status);
	ImGui::End();
}

void scenarioloader_ui::set_stage( float const Start, float const End )
{
	m_stagestart = Start;
	m_stageend = End;
	set_progress(0.f, 0.f);
}

void scenarioloader_ui::begin()
{
	m_status = {};
	m_simulationframes = 0;
	m_quickframes = 0;
	m_fade = Global.test.enabled ? 0.f : 1.f;
	if (Global.test.enabled)
		return;
	m_scene = LoadingScene{{STR("Did you know?"), m_trivia, sceneryName, wheelPictures()}};
	m_thread = LoadingThread::Start(m_scene, uiPicture(m_backgroundname));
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
		m_status.progress = 1.f; // the editor starts before the last steps
		m_thread->Show(m_status);
		if (m_quickframes < quickFramesBeforeFade && m_simulationframes < slowFramesBeforeFade)
			return;
		// the renderer has its window back, and shows the same picture first
		m_thread.reset();
	}
	draw_over(m_fade);
	m_fade -= std::min(ImGui::GetIO().DeltaTime, 0.05f) / fadeTime;
	if (m_fade <= 0.f)
		Global.iPause &= ~loadingPause;
}

void scenarioloader_ui::cover_jump()
{
	auto const &loading{jump_loading::instance()};
	if (loading.Active())
	{
		m_jumpfade = 1.f;
		m_simulationframes = 0;
		m_quickframes = 0;
		m_status.progress = loading.Progress();
		m_status.text = STR("Loading the surroundings");
		m_status.notice.clear();
	}
	// the thread of the loading screen still has the window
	if (m_jumpfade <= 0.f || m_thread != nullptr)
		return;
	draw_over(m_jumpfade);
	if (loading.Active())
		return;
	// the first frames of the place are slow and miss some of its textures, and are drawn under the screen still whole
	if (m_jumpfade >= 1.f)
	{
		++m_simulationframes;
		auto const late{std::exchange(m_latetextures, GfxRenderer->Textures_Drawn_Late())};
		auto const complete{late == m_latetextures && ImGui::GetIO().DeltaTime < quickFrame};
		m_quickframes = complete ? m_quickframes + 1 : 0;
		if (m_quickframes < quickFramesBeforeFade && m_simulationframes < slowFramesBeforeFade)
			return;
	}
	m_jumpfade -= std::min(ImGui::GetIO().DeltaTime, 0.05f) / fadeTime;
}

void scenarioloader_ui::draw_over(float const Opacity) const
{
	auto *const list{ImGui::GetForegroundDrawList(ImGui::GetMainViewport())};
	auto const first{list->VtxBuffer.Size};
	draw_background(*list);
	draw(list);
	for (int vertex{first}; vertex < list->VtxBuffer.Size; ++vertex)
	{
		auto &colour{list->VtxBuffer[vertex].col};
		auto const alpha{static_cast<float>(colour >> IM_COL32_A_SHIFT) * Opacity};
		colour = (colour & ~IM_COL32_A_MASK) | (static_cast<ImU32>(alpha) << IM_COL32_A_SHIFT);
	}
}
