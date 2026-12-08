#include "stdafx.h"
#include "widgets/map_icons.h"

#include "rendering/renderer.h"
#include "stb/stb_image.h"
#include "utilities/Globals.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <thread>
#include <vector>

namespace map_icons
{

namespace
{

std::vector<unsigned char> const png{
#include "map_icons_png.inc"
};

int constexpr cell = 64;
int constexpr columns = 8;
int constexpr rows = 1;

struct atlas
{
	std::uint64_t texture { 0 };
	bool failed { false };
};

atlas &icon_atlas()
{
	static atlas state;
	return state;
}

// the pixels of the png, rgba, empty if it couldn't be read. read in a thread of its own: the texture loader turns the images upside
// down for the threads which don't say otherwise, and what a thread says stays with it (as editor/editorIcons.cpp reads its icons)
std::vector<unsigned char> decode_png()
{
	std::vector<unsigned char> pixels;
	std::jthread reader([&pixels]() {
		stbi_set_flip_vertically_on_load_thread(0);
		int width = 0;
		int height = 0;
		int components = 0;
		auto *rgba = stbi_load_from_memory(png.data(), static_cast<int>(png.size()), &width, &height, &components, 4);
		if (rgba == nullptr)
			return;
		if (width == columns * cell && height == rows * cell)
			pixels.assign(rgba, rgba + static_cast<std::size_t>(width) * height * 4);
		stbi_image_free(rgba);
	});
	reader.join();
	return pixels;
}

bool prepare()
{
	atlas &state = icon_atlas();
	if (state.texture != 0)
		return true;
	if (state.failed)
		return false;

	auto *renderer = GfxRenderer ? GfxRenderer->GetImguiRenderer() : nullptr;
	if (renderer == nullptr)
		return false;

	std::vector<unsigned char> const rgba = decode_png();
	if (rgba.empty())
	{
		state.failed = true;
		return false;
	}

	state.texture = renderer->Create_Image(rgba.data(), columns * cell, rows * cell);
	state.failed = state.texture == 0;
	return !state.failed;
}

} // namespace

bool draw(ImDrawList *List, icon const Icon, ImVec2 const &Center, ImU32 const Color)
{
	if (List == nullptr || Icon >= icon::count || !prepare())
		return false;

	int const index = static_cast<int>(Icon);
	float constexpr padding = 1.0f;
	float constexpr atlas_width = static_cast<float>(columns * cell);
	float constexpr atlas_height = static_cast<float>(rows * cell);
	auto const uv0 = ImVec2(
		(static_cast<float>(index * cell) + padding) / atlas_width,
		padding / atlas_height);
	auto const uv1 = ImVec2(
		(static_cast<float>((index + 1) * cell) - padding) / atlas_width,
		(static_cast<float>(cell) - padding) / atlas_height);
	float const size = std::round(20.0f * std::max(1.0f, Global.ui_scale));
	auto const minimum = ImVec2(std::round(Center.x - size * 0.5f), std::round(Center.y - size * 0.5f));
	List->AddImage(
		static_cast<ImTextureID>(icon_atlas().texture),
		minimum,
		ImVec2(minimum.x + size, minimum.y + size),
		uv0,
		uv1,
		Color);
	return true;
}

} // namespace map_icons
