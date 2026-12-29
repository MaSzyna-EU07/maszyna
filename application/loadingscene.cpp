/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "application/loadingscene.h"

#include "stb/stb_image.h"
#include "utilities/utilities.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <future>
#include <iterator>
#include <thread>
#include <utility>

namespace
{

// the frame of the wheel to show now, one turn a second: by the clock, so that it turns on from one thread to the other
std::size_t wheelFrame(std::size_t const frames)
{
	auto const now{std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now().time_since_epoch()).count()};
	return static_cast<std::size_t>(now % 1000) * frames / 1000;
}

LoadingPicture decode(std::string const &name)
{
	stbi_set_flip_vertically_on_load_thread(0);
	std::ifstream file(FileOnDisk(name), std::ios::binary);
	std::string const bytes{std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
	LoadingPicture result;
	int components{0};
	auto *const pixels{stbi_load_from_memory(reinterpret_cast<stbi_uc const *>(bytes.data()), static_cast<int>(bytes.size()), &result.width, &result.height, &components, 4)};
	if (pixels != nullptr)
		result.rgba.assign(pixels, pixels + static_cast<std::size_t>(result.width) * static_cast<std::size_t>(result.height) * 4);
	stbi_image_free(pixels);
	return result;
}

// black, from clear at the top to full at the bottom
LoadingPicture gradientPicture()
{
	LoadingPicture result;
	result.width = 1;
	result.height = 1024;
	result.rgba.assign(static_cast<std::size_t>(result.height) * 4, 0);
	for (int row{0}; row < result.height; ++row)
		result.rgba[static_cast<std::size_t>(row) * 4 + 3] = static_cast<std::uint8_t>(std::clamp(static_cast<int>(std::pow(static_cast<double>(row) / 1023.0, 0.7) * 255), 0, 255));
	return result;
}

} // namespace

LoadingPicture ReadLoadingPicture(std::string const &name)
{
	// on a thread of its own, waited for
	std::packaged_task<LoadingPicture()> reading{[&name] { return decode(name); }};
	auto picture{reading.get_future()};
	std::jthread const reader{std::move(reading)};
	return picture.get();
}

void LoadingScene::MakeImages(ImageMaker const maker)
{
	gradient = maker(gradientPicture(), false);
	wheel.clear();
	for (auto const &picture : contents.wheel)
	{
		if (auto const image{maker(picture, true)}; image != 0)
			wheel.push_back(image);
	}
}

void LoadingScene::OpenWindow(ImVec2 const size)
{
	ImGui::SetNextWindowPos(ImVec2(0.f, 0.f));
	ImGui::SetNextWindowSize(size);
	// kept in the main window, with the panels able to leave it as well
	ImGui::SetNextWindowViewport(ImGui::GetMainViewport()->ID);
	// with a border the picture would be clipped short of the edges of the screen
	ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.f);
	ImGui::Begin("Neo Loading Screen", nullptr, ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoInputs | ImGuiWindowFlags_NoBackground);
	ImGui::PopStyleVar();
}

void LoadingScene::Draw(ImDrawList &list, ImVec2 const size, ImFont *const font, LoadingStatus const &status) const
{
	ImGui::PushFont(font);
	ImGui::SetWindowFontScale(1);
	auto const scale{size.x / 1920.f};
	auto const fontScale{48.f / ImGui::GetFontSize() * scale};

	// Gradient at the lower half of the screen
	list.AddImage(static_cast<ImTextureID>(gradient), ImVec2(0.f, std::floor(size.y / 2.f)), size, ImVec2(0, 0), ImVec2(1, 1));

	// the wheel, and what is being done beside it
	auto const wheelSize{contents.wheel.empty() ? ImVec2{} : ImVec2{static_cast<float>(contents.wheel.front().width) * scale, static_cast<float>(contents.wheel.front().height) * scale}};
	ImVec2 const corner{35.f * scale, size.y - 80.f * scale - wheelSize.y};
	if (false == wheel.empty())
		list.AddImage(static_cast<ImTextureID>(wheel[wheelFrame(wheel.size())]), corner, ImVec2(corner.x + wheelSize.x, corner.y + wheelSize.y));
	ImGui::SetWindowFontScale(fontScale * 0.8f);
	auto const textHeight{ImGui::CalcTextSize(status.text.c_str()).y};
	list.AddText(ImVec2(corner.x + wheelSize.x + 10.f * scale, corner.y + (wheelSize.y - textHeight) * 0.5f), IM_COL32_WHITE, status.text.c_str());

	drawTrivia(list, size, fontScale);
	drawNotice(list, size, fontScale, status.notice);
	// Progress bar at the bottom of the screen
	list.AddRectFilled(ImVec2(0.f, size.y - 2.f), ImVec2(size.x * status.progress, size.y), IM_COL32(40, 210, 60, 255));
	ImGui::PopFont();
}

void LoadingScene::drawTrivia(ImDrawList &list, ImVec2 const size, float const fontScale) const
{
	auto const scale{size.x / 1920.f};
	auto const lineSpacing{25.f * scale};
	auto const headerGap{10.f * scale};
	auto const &header{contents.triviaHeader};
	if (false == contents.trivia.empty())
	{
		// the lines and their header centred in a block
		ImGui::SetWindowFontScale(fontScale);
		auto const headerSize{ImGui::CalcTextSize(header.c_str())};
		auto width{headerSize.x};
		ImGui::SetWindowFontScale(fontScale * 0.6f);
		for (auto const &line : contents.trivia)
			width = std::max(width, ImGui::CalcTextSize(line.c_str()).x);
		auto const middle{size.x - 80.f * scale - width * 0.5f};
		auto const top{size.y - 80.f * scale - headerSize.y - headerGap - static_cast<float>(contents.trivia.size()) * lineSpacing};

		ImGui::SetWindowFontScale(fontScale);
		list.AddText(ImVec2(middle - headerSize.x * 0.5f, top), IM_COL32_WHITE, header.c_str());
		ImGui::SetWindowFontScale(fontScale * 0.6f);
		auto lineTop{top + headerSize.y + headerGap};
		for (auto const &line : contents.trivia)
		{
			list.AddText(ImVec2(middle - ImGui::CalcTextSize(line.c_str()).x * 0.5f, lineTop), IM_COL32_WHITE, line.c_str());
			lineTop += lineSpacing;
		}
	}
	if (auto const &name{contents.sceneryName}; false == name.empty())
		list.AddText(ImVec2(size.x - 16.f * scale - ImGui::CalcTextSize(name.c_str()).x, 16.f * scale), IM_COL32_WHITE, name.c_str());
}

// the notice centred at the top of the screen on a dark plate, so it reads on any background. the bottom of the screen
// is taken by the trivia and by the texts some backgrounds carry
void LoadingScene::drawNotice(ImDrawList &list, ImVec2 const size, float const fontScale, std::string const &notice) const
{
	if (notice.empty())
		return;

	auto const scale{size.x / 1920.f};
	ImGui::SetWindowFontScale(fontScale * 0.6f);
	auto const textSize{ImGui::CalcTextSize(notice.c_str())};
	auto const padding{16.f * scale};
	auto const top{48.f * scale};
	ImVec2 const place{(size.x - textSize.x) * 0.5f, top + padding};
	list.AddRectFilled(ImVec2{place.x - padding, top}, ImVec2{place.x + textSize.x + padding, place.y + textSize.y + padding}, IM_COL32(0, 0, 0, 170), 8.f * scale);
	list.AddText(place, IM_COL32_WHITE, notice.c_str());
}
