/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "world/trees/treetexture.h"
#include "world/trees/treemath.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <format>
#include <fstream>
#include <system_error>

namespace trees
{

namespace
{

std::uint32_t hash(std::uint32_t X, std::uint32_t Y, std::uint32_t Seed)
{
	auto h{X * 0x8da6b343u ^ Y * 0xd8163841u ^ Seed * 0xcb1ab31fu};
	h ^= h >> 13;
	h *= 0x5bd1e995u;
	h ^= h >> 15;
	return h;
}

// 0..1 at a corner of the lattice, the lattice repeating every Period cells across and up
float corner(int X, int Y, glm::ivec2 const &Period, std::uint32_t const Seed)
{
	X = ((X % Period.x) + Period.x) % Period.x;
	Y = ((Y % Period.y) + Period.y) % Period.y;
	return static_cast<float>(hash(static_cast<std::uint32_t>(X), static_cast<std::uint32_t>(Y), Seed) & 0xffffu) / 65535.f;
}

float smooth(float const T)
{
	return T * T * (3.f - 2.f * T);
}

// value noise 0..1 over the texture (0..1 both ways), Cells across and up, tiling at the edges of the texture
float noise(glm::vec2 const &At, glm::ivec2 const &Cells, std::uint32_t const Seed)
{
	auto const p{At * glm::vec2{Cells}};
	auto const cell{glm::floor(p)};
	auto const f{p - cell};
	auto const x{static_cast<int>(cell.x)};
	auto const y{static_cast<int>(cell.y)};
	auto const a{corner(x, y, Cells, Seed)};
	auto const b{corner(x + 1, y, Cells, Seed)};
	auto const c{corner(x, y + 1, Cells, Seed)};
	auto const d{corner(x + 1, y + 1, Cells, Seed)};
	auto const u{smooth(f.x)};
	auto const v{smooth(f.y)};
	return lerp(lerp(a, b, u), lerp(c, d, u), v);
}

// a few octaves of it, 0..1
float layered(glm::vec2 const &At, glm::ivec2 const &Cells, std::uint32_t const Seed, int const Octaves = 4)
{
	float sum{0.f};
	float weight{0.f};
	float amplitude{1.f};
	auto cells{Cells};
	for (int octave = 0; octave < Octaves; ++octave)
	{
		sum += noise(At, cells, Seed + static_cast<std::uint32_t>(octave) * 101u) * amplitude;
		weight += amplitude;
		amplitude *= 0.5f;
		cells *= 2;
	}
	return sum / weight;
}

std::uint32_t seed_of(std::string_view const Id)
{
	std::uint32_t seed{2166136261u};
	for (auto const letter : Id)
		seed = (seed ^ static_cast<std::uint8_t>(letter)) * 16777619u;
	return seed;
}

// how much lighter than the colour of the profile the bark and the leaves are painted: the colours of the profiles are the ones of
// a photograph in the shade, and painted as they are the leaves reflect a third of what real ones do (some 5% of the green as
// against 10 to 15%), so a crown in the shadow of its own leaves, lit by the sky alone, went black
constexpr float bark_albedo{1.3f};
constexpr float leaf_albedo{1.45f};

void put(image &Image, int const X, int const Y, glm::vec3 const &Colour)
{
	auto const index{(static_cast<std::size_t>(Y) * static_cast<std::size_t>(Image.width) + static_cast<std::size_t>(X)) * 3};
	auto const clamped{glm::clamp(Colour, glm::vec3{0.f}, glm::vec3{255.f})};
	Image.rgb[index] = static_cast<std::uint8_t>(clamped.r + 0.5f);
	Image.rgb[index + 1] = static_cast<std::uint8_t>(clamped.g + 0.5f);
	Image.rgb[index + 2] = static_cast<std::uint8_t>(clamped.b + 0.5f);
}

image blank(int const Size)
{
	image made;
	made.width = std::max(Size, 8);
	made.height = made.width;
	made.rgb.resize(static_cast<std::size_t>(made.width) * static_cast<std::size_t>(made.height) * 3);
	return made;
}

// how light the bark is at a place of its texture, about 1 on average; At: across the branch (u) and up it (v)
float bark_shade(bark_look const Look, glm::vec2 const &At, std::uint32_t const Seed, bool const Twig)
{
	auto const fine{Twig ? 2 : 1};
	switch (Look)
	{
	case bark_look::plated:
	{
		// plates a little longer than wide, split by dark cracks
		auto const plates{noise(At, glm::ivec2{6, 4} * fine, Seed)};
		auto const cracks{std::abs(layered(At, glm::ivec2{8, 3} * fine, Seed + 7u, 3) - 0.5f) * 2.f};
		auto const crack{1.f - std::clamp((0.18f - cracks) * 6.f, 0.f, 1.f) * 0.6f};
		return (0.75f + 0.5f * plates) * crack * (0.9f + 0.2f * layered(At, glm::ivec2{32, 32}, Seed + 9u, 2));
	}
	case bark_look::smooth:
		return 0.88f + 0.22f * layered(At, glm::ivec2{4, 4} * fine, Seed, 4) + 0.06f * (noise(At, glm::ivec2{64, 64}, Seed + 3u) - 0.5f);
	case bark_look::birch:
	{
		if (Twig)
			return 0.9f + 0.15f * layered(At, glm::ivec2{4, 8}, Seed, 3);
		// the white bark, its dark dashes (lenticels) across the trunk and a few dark patches
		auto const dash{noise(glm::vec2{At.x, At.y}, glm::ivec2{6, 48}, Seed + 5u)};
		auto const stretched{noise(glm::vec2{At.x * 1.f, At.y}, glm::ivec2{3, 48}, Seed + 6u)};
		auto const lenticel{std::clamp((dash * stretched - 0.42f) * 8.f, 0.f, 1.f)};
		auto const patch{std::clamp((layered(At, glm::ivec2{3, 2}, Seed + 8u, 3) - 0.66f) * 5.f, 0.f, 1.f)};
		return (1.f - 0.75f * lenticel) * (1.f - 0.65f * patch) * (0.95f + 0.08f * layered(At, glm::ivec2{16, 16}, Seed + 4u, 2));
	}
	case bark_look::furrowed:
	default:
	{
		// ridges up the trunk, wandering and joining: the furrows dark between them
		auto const wander{layered(At, glm::ivec2{3, 2}, Seed + 2u, 3) - 0.5f};
		auto const across{At.x + wander * 0.08f};
		// the ridges: long up the trunk, a dozen round it, the furrows narrow and dark between them
		auto const ridges{layered(glm::vec2{across, At.y}, glm::ivec2{12, 1} * fine, Seed, 2)};
		auto const furrow{std::clamp((std::abs(ridges - 0.5f) * 2.f - 0.08f) * 3.f, 0.f, 1.f)};
		// the fine fibres up the ridges and their cracks across now and then
		auto const fibres{noise(At, glm::ivec2{48, 4} * fine, Seed + 11u)};
		auto const cracks{std::clamp((noise(At, glm::ivec2{8, 12} * fine, Seed + 13u) - 0.8f) * 6.f, 0.f, 1.f)};
		return (0.4f + 0.75f * std::sqrt(furrow) * (0.85f + 0.3f * fibres)) * (1.f - 0.35f * cracks);
	}
	}
}

} // namespace

bark_look look_of_bark(species const &Species)
{
	using enum bark_look;
	auto const &id{Species.id};
	if (id.starts_with("brzoza"))
		return birch;
	if (id.starts_with("sosna") || id.starts_with("swierk") || id.starts_with("modrzew") || id.starts_with("jodla"))
		return plated;
	if (id.starts_with("buk") || id.starts_with("grab") || id.starts_with("mirabelka") || id.starts_with("tarnina") || id.starts_with("jarzab"))
		return smooth;
	return furrowed;
}

image bark_image(species const &Species, glm::ivec3 const &Colour, bool const Twig, int const Size)
{
	auto made{blank(Size)};
	auto const look{look_of_bark(Species)};
	auto const seed{seed_of(Species.id) + (Twig ? 17u : 0u)};
	glm::vec3 const colour{glm::vec3{Colour} * bark_albedo};
	for (int y = 0; y < made.height; ++y)
	{
		for (int x = 0; x < made.width; ++x)
		{
			glm::vec2 const at{(static_cast<float>(x) + 0.5f) / static_cast<float>(made.width), (static_cast<float>(y) + 0.5f) / static_cast<float>(made.height)};
			auto const shade{bark_shade(look, at, seed, Twig)};
			// the darker parts a little greyer, the lighter a little warmer
			auto const tint{glm::mix(glm::vec3{0.92f, 0.94f, 1.f}, glm::vec3{1.04f, 1.f, 0.95f}, std::clamp(shade - 0.5f, 0.f, 1.f))};
			put(made, x, y, colour * shade * tint);
		}
	}
	return made;
}

image BarkNormals(species const &profile, int const size)
{
	// the relief of the bark: its shade taken for its height, the furrows dark and deep, the ridges light, as bark_image() paints
	// them; tiling both ways as the bark does, the slopes taken across the edges
	auto const look{look_of_bark(profile)};
	auto const seed{seed_of(profile.id)};
	std::vector<float> height(static_cast<std::size_t>(size) * static_cast<std::size_t>(size));
	for (int y = 0; y < size; ++y)
	{
		for (int x = 0; x < size; ++x)
		{
			glm::vec2 const at{(static_cast<float>(x) + 0.5f) / static_cast<float>(size), (static_cast<float>(y) + 0.5f) / static_cast<float>(size)};
			height[static_cast<std::size_t>(y * size + x)] = bark_shade(look, at, seed, false);
		}
	}
	// how deep the relief looks: the furrows and the plates deep, the smooth barks hardly any
	// (the shade changes by a few hundredths a texel, so the depth is large to tilt the furrows' sides by tens of degrees)
	auto depth{12.f};
	if (look == bark_look::smooth)
		depth = 3.f;
	else if (look == bark_look::birch)
		depth = 2.5f;
	else if (look == bark_look::plated)
		depth = 10.f;
	auto const at{[&height, size](int const X, int const Y) { return height[static_cast<std::size_t>(((Y + size) % size) * size + (X + size) % size)]; }};
	auto made{blank(size)};
	for (int y = 0; y < size; ++y)
	{
		for (int x = 0; x < size; ++x)
		{
			// the rows go from the top and v up the texture from the bottom: the slope up v is the one down the rows, turned
			auto const acrossU{(at(x + 1, y) - at(x - 1, y)) * 0.5f};
			auto const acrossV{(at(x, y - 1) - at(x, y + 1)) * 0.5f};
			auto const normal{glm::normalize(glm::vec3{-acrossU * depth, -acrossV * depth, 1.f})};
			auto const encoded{(normal * 0.5f + 0.5f) * 255.f + 0.5f};
			auto const texel{static_cast<std::size_t>(y * size + x) * 3};
			made.rgb[texel] = static_cast<std::uint8_t>(encoded.x);
			made.rgb[texel + 1] = static_cast<std::uint8_t>(encoded.y);
			made.rgb[texel + 2] = static_cast<std::uint8_t>(encoded.z);
		}
	}
	return made;
}

image leaf_image(species const &Species, glm::ivec3 const &Colour, int const Size)
{
	auto made{blank(Size)};
	auto const seed{seed_of(Species.id) + 31u};
	auto const needles{Species.leaves == foliage::needle_tuft || Species.leaves == foliage::needle_brush || Species.leaves == foliage::needle_flat};
	glm::vec3 const colour{glm::vec3{Colour} * leaf_albedo};
	for (int y = 0; y < made.height; ++y)
	{
		for (int x = 0; x < made.width; ++x)
		{
			// u across the leaf (the midrib at 0.5), v from its stalk to its tip; the rows of the image are from the top, v = 0 at the
			// bottom row as the texture is read
			glm::vec2 const at{(static_cast<float>(x) + 0.5f) / static_cast<float>(made.width), 1.f - (static_cast<float>(y) + 0.5f) / static_cast<float>(made.height)};
			auto const mottle{layered(at, glm::ivec2{6, 6}, seed, 3)};
			float shade{0.9f + 0.2f * mottle};
			if (needles)
			{
				// a spray of needles: the shoot up the middle, lighter, and the needles off it at a slant, light and dark in turn
				auto const side{std::abs(at.x - 0.5f) * 2.f};
				auto const slant{std::fmod(at.y * 18.f - side * 4.f + 40.f, 1.f)};
				auto const needle{std::clamp(1.f - std::abs(slant - 0.5f) * 3.f, 0.f, 1.f)};
				auto const shoot{std::clamp(1.f - side * 12.f, 0.f, 1.f)};
				shade *= 0.72f + 0.42f * needle - 0.12f * side;
				put(made, x, y, colour * shade * (1.f + 0.25f * shoot));
				continue;
			}
			auto const side{std::abs(at.x - 0.5f)};
			// the midrib, lighter, thinning to the tip
			auto const rib{std::clamp(1.f - side / (0.018f + 0.012f * (1.f - at.y)), 0.f, 1.f)};
			// the side veins: from the midrib out and up to the edge
			auto const vein_place{std::fmod(at.y - side * 0.9f + 10.f, 0.11f) / 0.11f};
			auto const vein{std::clamp(1.f - std::abs(vein_place - 0.5f) * 14.f, 0.f, 1.f) * (side > 0.02f ? 1.f : 0.f) * (1.f - side * 1.2f)};
			// a little darker towards the edge, lighter near the stalk
			shade *= 1.f - 0.18f * side * 2.f + 0.06f * (1.f - at.y);
			auto const lighter{1.f + 0.35f * rib + 0.16f * vein};
			auto const yellower{glm::mix(glm::vec3{1.f}, glm::vec3{1.08f, 1.1f, 0.85f}, std::max(rib, vein * 0.6f))};
			put(made, x, y, colour * shade * lighter * yellower);
		}
	}
	return made;
}

image leaf_atlas(species const &Species, glm::ivec3 const &First, glm::ivec3 const &Last, int const Cell)
{
	image made;
	made.width = Cell * 2;
	made.height = Cell * 2;
	made.rgb.assign(static_cast<std::size_t>(made.width) * static_cast<std::size_t>(made.height) * 3u, 0);
	glm::vec3 const first{First};
	glm::vec3 const last{Last};
	for (int cell = 0; cell < 4; ++cell)
	{
		auto const share{(static_cast<float>(cell) + 0.5f) / 4.f};
		auto const colour{glm::ivec3{glm::mix(first, last, share) + 0.5f}};
		auto const leaf{leaf_image(Species, colour, Cell)};
		// the cells of the texture as it's read, v up: the first two in the bottom rows of the image
		auto const left{(cell % 2) * Cell};
		auto const top{(1 - cell / 2) * Cell};
		for (int y = 0; y < Cell; ++y)
		{
			auto const from{leaf.rgb.begin() + static_cast<std::ptrdiff_t>(y) * Cell * 3};
			auto const to{made.rgb.begin() + (static_cast<std::ptrdiff_t>(top + y) * made.width + left) * 3};
			std::copy(from, from + static_cast<std::ptrdiff_t>(Cell) * 3, to);
		}
	}
	return made;
}

std::string texture_name(species const &Species, std::string_view const Part)
{
	return std::format("{}_{}", Species.id, Part);
}

bool write_tga(image const &Image, std::filesystem::path const &Path, std::string &Error)
{
	if ((Image.width <= 0) || (Image.height <= 0) || (Image.rgb.size() != static_cast<std::size_t>(Image.width) * static_cast<std::size_t>(Image.height) * 3))
	{
		Error = std::format("no picture to write to {}", Path.string());
		return false;
	}
	std::error_code made;
	std::filesystem::create_directories(Path.parent_path(), made);
	auto const part{std::filesystem::path{Path}.concat(".part")};
	{
		std::ofstream out{part, std::ios::binary | std::ios::trunc};
		if (false == out.good())
		{
			Error = std::format("can't write {}", part.string());
			return false;
		}
		// uncompressed true colour, the first row at the top
		std::array<std::uint8_t, 18> header{};
		header[2] = 2;
		header[12] = static_cast<std::uint8_t>(Image.width & 0xff);
		header[13] = static_cast<std::uint8_t>((Image.width >> 8) & 0xff);
		header[14] = static_cast<std::uint8_t>(Image.height & 0xff);
		header[15] = static_cast<std::uint8_t>((Image.height >> 8) & 0xff);
		header[16] = 24;
		header[17] = 0x20;
		out.write(reinterpret_cast<char const *>(header.data()), static_cast<std::streamsize>(header.size()));
		std::vector<std::uint8_t> bgr(Image.rgb.size());
		for (std::size_t index = 0; index + 2 < Image.rgb.size(); index += 3)
		{
			bgr[index] = Image.rgb[index + 2];
			bgr[index + 1] = Image.rgb[index + 1];
			bgr[index + 2] = Image.rgb[index];
		}
		out.write(reinterpret_cast<char const *>(bgr.data()), static_cast<std::streamsize>(bgr.size()));
		if (false == out.good())
		{
			Error = std::format("can't write {}", part.string());
			return false;
		}
	}
	std::filesystem::rename(part, Path, made);
	if (made)
	{
		Error = std::format("can't put {} in place: {}", Path.string(), made.message());
		return false;
	}
	return true;
}

} // namespace trees
