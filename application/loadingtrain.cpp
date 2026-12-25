/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/loadingtrain.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <numeric>
#include <span>

namespace
{

// the sizes at a window 1920 wide
constexpr float bodyBottom{8.f};
constexpr float bodyTop{36.f};
constexpr float wireHeight{54.f};
constexpr float locomotiveLength{118.f};
constexpr float coachLength{150.f};
constexpr float coupling{5.f};
constexpr int coaches{5};
constexpr int windowsPerCoach{10};
// as many MB a second light a window in full, unless more was read lately
constexpr float fullReading{50.f};
// the miniatures are 30 pixels high
constexpr float carScale{1.5f};
constexpr float carGap{1.f};

// places on the train: along it, back from its front, and up from the rail
struct Placement
{
	LoadingTrain const &train;

	ImVec2 At(float const back, float const up) const { return {train.front - back * train.scale, train.rail - up * train.scale}; }
};

void drawWheels(ImDrawList &list, Placement const &place, std::array<float, 4> const &wheels)
{
	for (auto const back : wheels)
	{
		list.AddCircleFilled(place.At(back, 5.f), 5.f * place.train.scale, IM_COL32(24, 26, 30, 255));
		list.AddCircle(place.At(back, 5.f), 4.f * place.train.scale, IM_COL32(120, 126, 134, 255));
	}
}

void drawLocomotive(ImDrawList &list, Placement const &place)
{
	auto const scale{place.train.scale};
	drawWheels(list, place, {18.f, 36.f, locomotiveLength - 36.f, locomotiveLength - 18.f});
	std::array const body{place.At(3.f, bodyBottom), place.At(0.f, bodyBottom + 12.f), place.At(8.f, bodyTop),
	                      place.At(locomotiveLength - 8.f, bodyTop), place.At(locomotiveLength, bodyBottom + 12.f), place.At(locomotiveLength - 3.f, bodyBottom)};
	list.AddConvexPolyFilled(body.data(), static_cast<int>(body.size()), IM_COL32(36, 104, 62, 255));
	list.AddRectFilled(place.At(locomotiveLength - 1.f, bodyBottom + 11.f), place.At(1.f, bodyBottom + 8.f), IM_COL32(232, 206, 92, 255));
	list.AddRectFilled(place.At(locomotiveLength - 10.f, bodyTop + 3.f), place.At(10.f, bodyTop), IM_COL32(58, 62, 68, 255));
	// the windows of both cabs and of the engine room
	auto const glass{IM_COL32(176, 206, 220, 255)};
	list.AddRectFilled(place.At(17.f, bodyTop - 4.f), place.At(8.f, bodyTop - 13.f), glass, scale);
	list.AddRectFilled(place.At(locomotiveLength - 8.f, bodyTop - 4.f), place.At(locomotiveLength - 17.f, bodyTop - 13.f), glass, scale);
	for (float back{36.f}; back < locomotiveLength - 30.f; back += 16.f) // NOSONAR: whole numbers, exact in a float
		list.AddRectFilled(place.At(back + 8.f, bodyTop - 5.f), place.At(back, bodyTop - 11.f), IM_COL32(20, 58, 36, 255), scale);
}

// the arc where the pantograph takes the current, brighter and with more sparks the harder the processor works
void drawArc(ImDrawList &list, ImVec2 const contact, LoadingTrain const &train)
{
	auto const scale{train.scale};
	auto const load{train.load};
	list.AddCircleFilled(contact, (2.f + 7.f * load) * scale, IM_COL32(150, 200, 255, static_cast<int>(110.f * load)));
	list.AddCircleFilled(contact, (1.f + 2.f * load) * scale, IM_COL32(235, 245, 255, static_cast<int>(255.f * load)));
	auto const sparks{static_cast<int>(std::lround(load * 8.f))};
	for (int spark{0}; spark < sparks; ++spark)
	{
		// another direction in each frame. not from the random numbers of the simulation, whose order would change with the frames drawn
		auto const seed{std::abs(std::sin(static_cast<float>(ImGui::GetFrameCount() % 1000) * 12.9898f + static_cast<float>(spark) * 78.233f))};
		auto const angle{std::numbers::pi_v<float> * seed};
		auto const reach{(5.f + 9.f * std::abs(std::cos(seed * 91.f))) * scale};
		list.AddLine(contact, {contact.x + std::cos(angle) * reach, contact.y + std::sin(angle) * reach * 0.8f}, IM_COL32(190, 220, 255, 220), scale);
	}
}

// the smoke of a diesel or a steam locomotive, thicker the harder the processor works
void drawSmoke(ImDrawList &list, ImVec2 const chimney, LoadingTrain const &train)
{
	constexpr int puffs{7};
	auto const passed{static_cast<float>(std::fmod(ImGui::GetTime(), 1000.0))};
	for (int puff{0}; puff < puffs; ++puff)
	{
		auto const age{std::fmod(passed * 0.7f + static_cast<float>(puff) / static_cast<float>(puffs), 1.f)};
		ImVec2 const centre{chimney.x - age * 46.f * train.scale, chimney.y - (2.f + 22.f * std::sqrt(age)) * train.scale};
		list.AddCircleFilled(centre, (2.f + 7.f * age) * train.scale, IM_COL32(150, 150, 154, static_cast<int>((30.f + 130.f * train.load) * (1.f - age))));
	}
}

// a raised pantograph, from its foot on the roof to the wire
void drawPantograph(ImDrawList &list, LoadingTrain const &train, ImVec2 const foot)
{
	auto const scale{train.scale};
	auto const steel{IM_COL32(196, 200, 206, 255)};
	ImVec2 const contact{foot.x + 3.f * scale, train.rail - wireHeight * scale};
	ImVec2 const knee{foot.x - 11.f * scale, std::lerp(foot.y, contact.y, 0.45f)};
	drawArc(list, contact, train);
	list.AddLine(foot, knee, steel, 1.5f * scale);
	list.AddLine(knee, contact, steel, 1.5f * scale);
	list.AddLine({contact.x - 6.f * scale, contact.y}, {contact.x + 6.f * scale, contact.y}, steel, 2.f * scale);
}

// a headlight and its cone
void drawHeadlight(ImDrawList &list, LoadingTrain const &train, ImVec2 const &lamp)
{
	auto const scale{train.scale};
	auto const reach{140.f * scale};
	auto const light{IM_COL32(255, 240, 190, 60)};
	auto const dark{IM_COL32(255, 240, 190, 0)};
	// a cone which widens and fades away from the lamp
	auto const white{ImGui::GetFontTexUvWhitePixel()};
	list.PrimReserve(6, 4);
	auto const first{list._VtxCurrentIdx};
	for (auto const corner : {0u, 1u, 2u, 0u, 2u, 3u})
		list.PrimWriteIdx(static_cast<ImDrawIdx>(first + corner));
	list.PrimWriteVtx({lamp.x, lamp.y - 2.f * scale}, white, light);
	list.PrimWriteVtx({lamp.x + reach, lamp.y - 22.f * scale}, white, dark);
	list.PrimWriteVtx({lamp.x + reach, train.rail}, white, dark);
	list.PrimWriteVtx({lamp.x, lamp.y + 2.f * scale}, white, light);
	list.AddCircleFilled(lamp, 2.5f * scale, IM_COL32(255, 248, 220, 255));
}

void drawCoach(ImDrawList &list, Placement const &place, int const coach)
{
	auto const scale{place.train.scale};
	auto const start{locomotiveLength + coupling + static_cast<float>(coach) * (coachLength + coupling)};
	drawWheels(list, place, {start + 14.f, start + 28.f, start + coachLength - 28.f, start + coachLength - 14.f});
	list.AddLine(place.At(start, bodyBottom + 2.f), place.At(start - coupling, bodyBottom + 2.f), IM_COL32(24, 26, 30, 255), 2.f * scale);
	list.AddRectFilled(place.At(start + coachLength, bodyTop), place.At(start, bodyBottom), IM_COL32(44, 74, 62, 255), 3.f * scale);
	list.AddRectFilled(place.At(start + coachLength, bodyTop - 3.f), place.At(start, bodyTop - 14.f), IM_COL32(222, 212, 178, 255));
	for (int window{0}; window < windowsPerCoach; ++window)
	{
		auto const back{start + 7.f + static_cast<float>(window) * 14.f};
		list.AddRectFilled(place.At(back + 9.f, bodyTop - 5.f), place.At(back, bodyTop - 12.f), IM_COL32(24, 30, 40, 255), scale);
	}
}

void drawWire(ImDrawList &list, LoadingTrain const &train)
{
	auto const height{train.rail - wireHeight * train.scale};
	list.AddLine({0.f, height}, {ImGui::GetMainViewport()->Size.x, height}, IM_COL32(210, 214, 220, 130), std::max(1.f, train.scale));
}

// the vehicles as their pictures
void drawCars(ImDrawList &list, LoadingTrain const &train)
{
	auto const scale{train.scale * carScale};
	auto right{train.front};
	LoadingCar const *driven{nullptr};
	ImVec2 top;
	for (auto const &car : train.cars)
	{
		ImVec2 const corner{right - car.size.x * scale, train.rail - car.size.y * scale};
		list.AddImage(static_cast<ImTextureID>(car.image), corner, {right, train.rail});
		// the first one driven, or a car of the same unit with its pantograph higher
		if (ImVec2 const highest{corner.x + car.top.x * scale, corner.y + car.top.y * scale};
		    car.drive != LoadingDrive::none && (driven == nullptr || (car.drive == LoadingDrive::electric && highest.y < top.y)))
		{
			driven = &car;
			top = highest;
		}
		right = corner.x - carGap * scale;
	}
	if (driven == nullptr)
		return;
	if (driven->drive == LoadingDrive::combustion)
	{
		drawSmoke(list, top, train);
		return;
	}
	drawWire(list, train);
	drawPantograph(list, train, top);
}

// the lights of the signals
struct Lamp
{
	ImVec4 colour;
	SignalLight light;
};
constexpr ImVec4 greenLamp{0.24f, 1.f, 0.47f, 1.f};
constexpr ImVec4 orangeLamp{1.f, 0.67f, 0.12f, 1.f};
constexpr float lampSpacing{16.f};

void drawHead(ImDrawList &list, ImVec2 const foot, float const scale, float const bottom, float const top)
{
	ImVec2 const corner{foot.x - 11.f * scale, foot.y - top * scale};
	ImVec2 const opposite{foot.x + 11.f * scale, foot.y - bottom * scale};
	list.AddRectFilled(corner, opposite, IM_COL32(16, 17, 20, 255), 9.f * scale);
	list.AddRect(corner, opposite, IM_COL32(150, 154, 160, 255), 9.f * scale);
}

// one under another, the first one with its middle at the height
void drawLamps(ImDrawList &list, ImVec2 const foot, float const scale, float height, std::span<Lamp const> const lamps)
{
	// about once a second, as long dark as lit
	auto const blinkLit{std::fmod(ImGui::GetTime(), 1.0) < 0.5};
	for (auto const &[colour, light] : lamps)
	{
		auto const lit{light == SignalLight::steady || (light == SignalLight::blinking && blinkLit)};
		ImVec2 const centre{foot.x, foot.y - height * scale};
		list.AddCircleFilled(centre, 5.5f * scale, lit ? ImGui::ColorConvertFloat4ToU32(colour) : IM_COL32(46, 48, 54, 255));
		if (lit)
		{
			list.AddCircleFilled(centre, 11.f * scale, ImGui::ColorConvertFloat4ToU32({colour.x, colour.y, colour.z, 0.25f}));
			list.AddCircleFilled(centre, 20.f * scale, ImGui::ColorConvertFloat4ToU32({colour.x, colour.y, colour.z, 0.12f}));
		}
		height -= lampSpacing;
	}
}

} // namespace

float ReadingShare(std::deque<float> const &disk, std::size_t const age)
{
	if (age >= disk.size())
		return 0.f;
	return std::clamp(disk[disk.size() - 1 - age] / std::max(fullReading, std::ranges::max(disk)), 0.f, 1.f);
}

float LoadingTrain::Length() const
{
	if (cars.empty())
		return (locomotiveLength + static_cast<float>(coaches) * (coupling + coachLength)) * scale;
	return std::accumulate(cars.begin(), cars.end(), 0.f, [this](float const length, LoadingCar const &car) { return length + (car.size.x + carGap) * carScale * scale; });
}

void LoadingAmmeter::Draw(ImDrawList &list, ImVec2 const corner, float const scale, float const load, char const *const name)
{
	constexpr float settling{0.3f}; // seconds, as the ammeters of the cab have it
	needle = std::lerp(needle, std::clamp(load, 0.f, 1.f), 1.f - std::exp(-ImGui::GetIO().DeltaTime / settling));

	auto const at{[&corner, scale](float const x, float const y) { return ImVec2{corner.x + x * scale, corner.y + y * scale}; }};
	// the black frame, its slanted sides catching the light, and the face
	constexpr float left{13.f};
	constexpr float right{size.x - 11.f};
	constexpr float top{16.f};
	constexpr float bottom{size.y - 16.f};
	list.AddRectFilled(corner, at(size.x, size.y), IM_COL32(20, 21, 26, 255), scale);
	list.AddQuadFilled(at(4.f, 8.f), at(left, top), at(left, bottom), at(4.f, size.y - 8.f), IM_COL32(74, 80, 96, 255));
	list.AddQuadFilled(at(size.x - 4.f, 8.f), at(right, top), at(right, bottom), at(size.x - 4.f, size.y - 8.f), IM_COL32(44, 48, 58, 255));
	list.AddRect(corner, at(size.x, size.y), IM_COL32(112, 118, 132, 255), scale);
	list.AddRectFilled(at(left, top), at(right, bottom), IM_COL32(206, 214, 204, 255));

	auto *const font{ImGui::GetFont()};
	auto const ink{IM_COL32(30, 32, 34, 255)};
	constexpr float zero{bottom - 7.f};
	constexpr float full{top + 6.f};
	constexpr int marks{16};
	constexpr std::array numbers{"0", "2", "4", "6", "8"}; // hundreds of amperes
	for (int mark{0}; mark <= marks; ++mark)
	{
		auto const height{std::lerp(zero, full, static_cast<float>(mark) / static_cast<float>(marks))};
		list.AddLine(at(mark % 2 == 0 ? left + 9.f : left + 11.f, height), at(left + 15.f, height), ink, (mark % 4 == 0 ? 1.4f : 0.8f) * scale);
		if (mark % 4 == 0)
			list.AddText(font, 9.f * scale, at(left + 2.f, height - 4.5f), ink, numbers[static_cast<std::size_t>(mark / 4)]);
	}
	list.AddText(font, 9.f * scale, at(right - 9.f, (zero + full) * 0.5f - 5.f), ink, "A");
	list.AddText(font, 8.f * scale, at(right - 9.f, zero - 13.f), IM_COL32(190, 36, 30, 255), name);
	auto const height{std::lerp(zero, full, needle)};
	list.AddTriangleFilled(at(left + 11.f, height), at(right, height + 2.6f), at(right, height - 2.6f), IM_COL32(8, 8, 10, 255));
}

void LoadingCrossing::Draw(ImDrawList &list, ImVec2 const foot, LoadingTrain const &train)
{
	auto const scale{train.scale};
	constexpr float warningTime{3.f}; // seconds
	constexpr float loweringTime{1.5f};
	auto const passed{train.front - train.Length() > foot.x + 20.f * scale};
	auto const warning{train.front > 0.f && false == passed};
	// a long frame of the loading counts as a short one, so that the barrier doesn't jump
	auto const elapsed{std::min(ImGui::GetIO().DeltaTime, 0.25f)};
	if (warning)
		warned += elapsed;
	if (passed || warned > warningTime)
		lowered = std::clamp(lowered + (passed ? -elapsed : elapsed) / loweringTime, 0.f, 1.f);

	// the barrier, white with red, over the road on the left of its post
	constexpr float boomLength{84.f};
	constexpr int stripes{7};
	auto const angle{(1.f - lowered) * 0.5f * std::numbers::pi_v<float>};
	ImVec2 const along{-std::cos(angle) * boomLength / static_cast<float>(stripes) * scale, -std::sin(angle) * boomLength / static_cast<float>(stripes) * scale};
	ImVec2 const hinge{foot.x, foot.y - 16.f * scale};
	for (int stripe{0}; stripe < stripes; ++stripe)
	{
		auto const start{static_cast<float>(stripe)};
		list.AddLine({hinge.x + along.x * start, hinge.y + along.y * start}, {hinge.x + along.x * (start + 1.f), hinge.y + along.y * (start + 1.f)},
		             stripe % 2 == 0 ? IM_COL32(222, 40, 34, 255) : IM_COL32(245, 245, 245, 255), 4.f * scale);
	}
	list.AddRectFilled({foot.x - 4.f * scale, foot.y - 22.f * scale}, {foot.x + 6.f * scale, foot.y}, IM_COL32(226, 190, 60, 255), scale);

	// the two lights by the road, in turns. one turn a frame at most: the frames of the loading may be far apart
	blink = std::fmod(blink + std::min(1.f, ImGui::GetIO().DeltaTime * (2.f + 6.f * train.load)), 2.f);
	auto const working{warning || lowered > 0.f};
	auto const drawLight{[&list, scale](ImVec2 const &centre, float const radius, bool const lit) {
		list.AddCircleFilled(centre, radius * scale, lit ? IM_COL32(255, 46, 36, 255) : IM_COL32(74, 24, 24, 255));
		if (lit)
			list.AddCircleFilled(centre, radius * 2.4f * scale, IM_COL32(255, 46, 36, 70));
	}};
	// those on the barrier: the one at its end is steady, the others blink together
	drawLight({hinge.x + along.x * 2.5f, hinge.y + along.y * 2.5f}, 3.f, working && static_cast<int>(blink) == 0);
	drawLight({hinge.x + along.x * 4.7f, hinge.y + along.y * 4.7f}, 3.f, working && static_cast<int>(blink) == 0);
	drawLight({hinge.x + along.x * 6.8f, hinge.y + along.y * 6.8f}, 3.f, working);
	ImVec2 const board{foot.x + 18.f * scale, foot.y - 50.f * scale};
	list.AddRectFilled({board.x - 1.5f * scale, board.y}, {board.x + 1.5f * scale, foot.y}, IM_COL32(150, 154, 160, 255));
	list.AddRectFilled({board.x - 15.f * scale, board.y - 8.f * scale}, {board.x + 15.f * scale, board.y + 8.f * scale}, IM_COL32(16, 17, 20, 255), 4.f * scale);
	for (int light{0}; light < 2; ++light)
		drawLight({board.x + (light == 0 ? -7.f : 7.f) * scale, board.y}, 5.f, working && static_cast<int>(blink) == light);
}

void DrawLoadingSignal(ImDrawList &list, ImVec2 const foot, float const scale, SignalAspect const &aspect)
{
	// from the top, as on a signal of PKP: green, orange, red, orange, white
	std::array const lamps{Lamp{greenLamp, aspect.green}, Lamp{orangeLamp, aspect.upperOrange}, Lamp{{1.f, 0.18f, 0.14f, 1.f}, aspect.red},
	                       Lamp{orangeLamp, aspect.lowerOrange}, Lamp{{1.f, 1.f, 1.f, 1.f}, aspect.white}};
	constexpr float headBottom{64.f};
	auto const headTop{headBottom + lampSpacing * static_cast<float>(lamps.size()) + 4.f};

	// the mast in red and white bands, red at the foot
	constexpr int bands{5};
	for (int band{0}; band < bands; ++band)
	{
		auto const lower{headBottom / static_cast<float>(bands) * static_cast<float>(band)};
		list.AddRectFilled({foot.x - 3.f * scale, foot.y - (lower + headBottom / static_cast<float>(bands)) * scale}, {foot.x + 3.f * scale, foot.y - lower * scale},
		                   band % 2 == 0 ? IM_COL32(206, 38, 32, 255) : IM_COL32(240, 240, 240, 255));
	}
	drawHead(list, foot, scale, headBottom, headTop);
	drawLamps(list, foot, scale, headTop - 2.f - lampSpacing * 0.5f, lamps);
}

void DrawDistantSignal(ImDrawList &list, ImVec2 const foot, float const scale, SignalAspect const &aspect)
{
	std::array const lamps{Lamp{greenLamp, aspect.green}, Lamp{orangeLamp, aspect.upperOrange}};
	constexpr float headBottom{22.f};
	auto const headTop{headBottom + lampSpacing * static_cast<float>(lamps.size()) + 4.f};
	list.AddRectFilled({foot.x - 2.5f * scale, foot.y - headBottom * scale}, {foot.x + 2.5f * scale, foot.y}, IM_COL32(132, 136, 142, 255));
	drawHead(list, foot, scale, headBottom, headTop);
	drawLamps(list, foot, scale, headTop - 2.f - lampSpacing * 0.5f, lamps);
}

void DrawWarningBoard(ImDrawList &list, ImVec2 const foot, float const scale, int const stripes)
{
	constexpr float halfWidth{7.f};
	constexpr float bottom{6.f};
	constexpr float top{44.f};
	constexpr float stripeHeight{4.f};
	auto const at{[&foot, scale](float const x, float const up) { return ImVec2{foot.x + x * scale, foot.y - up * scale}; }};
	list.AddRectFilled(at(-1.5f, bottom), at(1.5f, 0.f), IM_COL32(132, 136, 142, 255));
	list.AddRectFilled(at(-halfWidth, top), at(halfWidth, bottom), IM_COL32(236, 236, 230, 255));
	// rising from the left to the right by 30 degrees
	auto const rise{2.f * halfWidth * std::numbers::inv_sqrt3_v<float>};
	auto const middle{(top + bottom) * 0.5f};
	for (int stripe{0}; stripe < stripes; ++stripe)
	{
		auto const centre{middle + (static_cast<float>(stripe) - static_cast<float>(stripes - 1) * 0.5f) * 9.f};
		auto const left{centre - rise * 0.5f};
		auto const right{centre + rise * 0.5f};
		list.AddQuadFilled(at(-halfWidth, left + stripeHeight * 0.5f), at(halfWidth, right + stripeHeight * 0.5f), at(halfWidth, right - stripeHeight * 0.5f),
		                   at(-halfWidth, left - stripeHeight * 0.5f), IM_COL32(24, 26, 30, 255));
	}
	list.AddRect(at(-halfWidth, top), at(halfWidth, bottom), IM_COL32(60, 62, 66, 255), 0.f, 0, 0.8f * scale);
}

void DrawLoadingTrain(ImDrawList &list, LoadingTrain const &train)
{
	Placement const place{train};
	drawHeadlight(list, train, place.At(1.f, bodyBottom + 6.f));
	if (false == train.cars.empty())
	{
		// the upper one, over the windows of the cab
		auto const carscale{train.scale * carScale};
		drawHeadlight(list, train, {train.front - 5.f * carscale, train.rail - train.cars.front().size.y * 0.74f * carscale});
		drawCars(list, train);
		return;
	}
	drawHeadlight(list, train, place.At(3.f, bodyBottom + 24.f));
	drawWire(list, train);
	for (int coach{0}; coach < coaches; ++coach)
		drawCoach(list, place, coach);
	drawLocomotive(list, place);
	drawPantograph(list, train, place.At(locomotiveLength - 34.f, bodyTop + 3.f));
}
