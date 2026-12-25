/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "application/loadingscene.h"

#include "application/loadingconsist.h"
#include "stb/stb_image.h"
#include "utilities/utilities.h"

#include <algorithm>
#include <cmath>
#include <format>
#include <fstream>
#include <future>
#include <iterator>
#include <utility>

namespace
{

// the train, the signal and the ammeters against the rest of the loading screen
constexpr float trackScale{1.35f};
// how long the train takes to leave the screen, in seconds
constexpr float departureTime{1.5f};
// how fast the train may go, in widths of the screen a second: on the way, and past the substitute signal
constexpr float fullSpeed{0.35f};
constexpr float slowSpeed{0.02f};
// how fast it gains and loses speed, in widths of the screen a second squared, and how long before its aim it starts to slow down
constexpr float acceleration{0.3f};
constexpr float brakingTime{0.7f};
// where the level crossing is, and where the train waits for its barrier
constexpr float crossingPlace{0.345f};
constexpr float crossingStop{crossingPlace - 0.06f};
// the same of the signal at the end of the track, which the train passes once all is loaded
constexpr float signalPlace{1.f - 40.f / 1920.f};
constexpr float signalStop{signalPlace - 0.015f};

// the time since the last frame. a long frame counts as a short one, so that nothing is skipped over it
float frameTime()
{
	return std::min(ImGui::GetIO().DeltaTime, 0.05f);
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
	return std::async(std::launch::async, &decode, name).get();
}

void LoadingScene::MakeImages(ImageMaker const &maker)
{
	gradient = maker(gradientPicture(), false);
	cars.clear();
	for (auto const &[picture, drive] : contents.train)
	{
		if (auto const image{maker({EnlargedMiniature(picture.rgba, picture.width), picture.width * 2, picture.height * 2}, true)}; image != 0)
			cars.push_back({image, ImVec2{static_cast<float>(picture.width), static_cast<float>(picture.height)}, drive, TopOfPicture(picture.rgba, picture.width)});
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

void LoadingScene::Draw(ImDrawList &list, ImVec2 const size, ImFont *const font, LoadingStatus const &status)
{
	ImGui::PushFont(font);
	ImGui::SetWindowFontScale(1);
	auto const scale{size.x / 1920.f};
	auto const fontScale{48.f / ImGui::GetFontSize() * scale};

	// Gradient at the lower half of the screen
	list.AddImage(static_cast<ImTextureID>(gradient), ImVec2(0.f, std::floor(size.y / 2.f)), size, ImVec2(0, 0), ImVec2(1, 1));

	motion.load.Update();
	// the ammeters above the train, and what is being done beside them
	auto const left{35.f * scale};
	auto const middle{size.y - 104.f * scale - contents.iconHeight * scale * 0.5f};
	auto const meterScale{scale * trackScale};
	auto const meterStep{(LoadingAmmeter::size.x + 6.f) * meterScale};
	auto const meterTop{middle - LoadingAmmeter::size.y * meterScale * 0.5f};
	motion.processorMeter.Draw(list, ImVec2(left, meterTop), meterScale, motion.load.Processor(), "I1");
	motion.diskMeter.Draw(list, ImVec2(left + meterStep, meterTop), meterScale, ReadingShare(motion.load.DiskHistory(), 0), "I2");
	ImGui::SetWindowFontScale(fontScale * 0.8f);
	auto const text{std::format("{}{}{:.0f}%", status.text, status.text.empty() ? "" : "  ", std::floor(status.progress * 100.f))};
	auto const textSize{ImGui::CalcTextSize(text.c_str())};
	list.AddText(ImVec2(left + meterStep + LoadingAmmeter::size.x * meterScale + 20.f * scale, middle - textSize.y * 0.5f), IM_COL32_WHITE, text.c_str());

	drawTrivia(list, size, fontScale);
	drawNotice(list, size, fontScale, status.notice);
	drawTrack(list, size, status);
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
		// the lines and their header centred in a block, above the train and the signals beside it
		ImGui::SetWindowFontScale(fontScale);
		auto const headerSize{ImGui::CalcTextSize(header.c_str())};
		auto width{headerSize.x};
		ImGui::SetWindowFontScale(fontScale * 0.6f);
		for (auto const &line : contents.trivia)
			width = std::max(width, ImGui::CalcTextSize(line.c_str()).x);
		auto const middle{size.x - 80.f * scale - width * 0.5f};
		auto const top{size.y - 115.f * scale - headerSize.y - headerGap - static_cast<float>(contents.trivia.size()) * lineSpacing};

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

// the progress comes in jumps, the train doesn't: it gains speed towards the place the progress gives it and brakes ahead of it
void LoadingScene::moveTrain(LoadingStatus const &status)
{
	auto const time{frameTime()};
	// it waits for the barrier of the crossing, unless all is loaded before it's down
	auto const waits{false == status.departing && false == motion.crossing.IsClosed()};
	auto const aim{std::min(status.progress, waits ? crossingStop : signalStop)};
	auto const wanted{std::clamp((aim - motion.train) / brakingTime, 0.f, status.preparing ? slowSpeed : fullSpeed)};
	motion.speed += std::clamp(wanted - motion.speed, -2.f * acceleration * time, acceleration * time);
	motion.train = std::clamp(motion.train + motion.speed * time, motion.train, std::max(motion.train, aim));
	if (status.departing)
		motion.departure = std::min(1.f, motion.departure + time / departureTime);
}

// the bar along the bottom edge of the screen is a track the train runs along; the dark part is what's left
void LoadingScene::drawTrack(ImDrawList &list, ImVec2 const size, LoadingStatus const &status)
{
	auto const scale{size.x / 1920.f};
	auto const top{size.y - std::max(3.f, 5.f * scale)};
	auto const trackSize{scale * trackScale};
	moveTrain(status);
	LoadingTrain train{size.x * motion.train, top, trackSize, motion.load.Processor(), cars};
	// faster and faster out of the screen, its last coach too
	train.front = std::lerp(train.front, size.x + train.Length() + 20.f * trackSize, motion.departure * motion.departure);
	list.AddRectFilled(ImVec2{0.f, top}, size, IM_COL32(110, 114, 120, 160));
	list.AddRectFilled(ImVec2{0.f, top}, ImVec2{std::min(size.x, train.front), size.y}, IM_COL32(58, 176, 84, 255));
	DrawLoadingTrain(list, train);
	motion.crossing.Draw(list, {size.x * crossingPlace, top}, train);
	// the signals stand on the right of the track, on this side of the train
	constexpr int boards{3};
	for (int board{0}; board < boards; ++board)
		DrawWarningBoard(list, {size.x * (0.45f + 0.05f * static_cast<float>(board)), top}, trackSize, boards - board);
	// back to stop behind the front of the train
	auto const passed{train.front > size.x * signalPlace};
	auto const &aspect{status.preparing && false == passed ? SubstituteAspect() : AspectOf(passed ? 0.f : status.progress)};
	DrawDistantSignal(list, {size.x * 0.62f, top}, trackSize, DistantAspectOf(aspect));
	DrawLoadingSignal(list, {size.x * signalPlace, top}, trackSize, aspect);
}
