/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "doctest.h"

#include "model/e3dtext.h"

#include <array>
#include <bit>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace
{

using Bytes = std::vector<std::byte>;

void putU32(Bytes &Data, std::uint32_t const Value)
{
	for (int shift = 0; shift < 32; shift += 8)
		Data.push_back(static_cast<std::byte>((Value >> shift) & 0xFFu));
}

void putI32(Bytes &Data, std::int32_t const Value)
{
	putU32(Data, std::bit_cast<std::uint32_t>(Value));
}

void putF32(Bytes &Data, float const Value)
{
	putU32(Data, std::bit_cast<std::uint32_t>(Value));
}

void putTag(Bytes &Data, std::string_view const Tag)
{
	for (auto const letter : Tag)
		Data.push_back(static_cast<std::byte>(letter));
}

void putChunk(Bytes &Data, std::string_view const Tag, Bytes const &Body)
{
	putTag(Data, Tag);
	putU32(Data, static_cast<std::uint32_t>(Body.size() + 8));
	Data.insert(Data.end(), Body.begin(), Body.end());
}

// a submodel's record as the game writes it (TSubModel::serialize), 256 bytes
struct Record
{
	std::int32_t next{-1};
	std::int32_t child{-1};
	std::int32_t kind{4};
	std::int32_t name{-1};
	std::uint32_t flags{0x10};
	std::int32_t matrix{-1};
	std::int32_t vertexCount{0};
	std::int32_t vertexOffset{0};
	std::int32_t texture{0};
	std::int32_t indexCount{0};
	std::int32_t indexOffset{0};
};

void putRecord(Bytes &Data, Record const &Sub)
{
	auto const start{Data.size()};
	putI32(Data, Sub.next);
	putI32(Data, Sub.child);
	putI32(Data, Sub.kind);
	putI32(Data, Sub.name);
	putI32(Data, 0); // no animation
	putU32(Data, Sub.flags);
	putI32(Data, Sub.matrix);
	putI32(Data, Sub.vertexCount);
	putI32(Data, Sub.vertexOffset);
	putI32(Data, Sub.texture);
	putF32(Data, 1.f); // visible
	putF32(Data, -1.f); // never lit
	for (int colour = 0; colour < 4; ++colour)
	{
		for (int part = 0; part < 4; ++part)
			putF32(Data, colour < 2 ? 1.f : 0.f);
	}
	putF32(Data, 1.f); // wire size
	putF32(Data, 1000.f * 1000.f);
	putF32(Data, 0.f);
	for (int value = 0; value < 8; ++value)
		putU32(Data, 0); // the light: attenuation, decay, cones, view
	putI32(Data, Sub.indexCount);
	putI32(Data, Sub.indexOffset);
	for (int value = 0; value < 4; ++value)
		putU32(Data, 0); // the light's power, radius, flags
	Data.resize(start + 256);
}

void putVertex(Bytes &Data, std::array<float, 3> const &Position, std::array<float, 3> const &Normal, std::array<float, 2> const &Uv)
{
	for (auto const value : Position)
		putF32(Data, value);
	for (auto const value : Normal)
		putF32(Data, value);
	for (auto const value : Uv)
		putF32(Data, value);
}

void putStrings(Bytes &Data, std::vector<std::string_view> const &Strings)
{
	for (auto const &text : Strings)
	{
		putTag(Data, text);
		Data.push_back(std::byte{0});
	}
}

Bytes model(Bytes const &Chunks)
{
	Bytes data;
	putTag(data, "E3D0");
	putU32(data, static_cast<std::uint32_t>(Chunks.size() + 8));
	data.insert(data.end(), Chunks.begin(), Chunks.end());
	return data;
}

std::optional<std::string> text(Bytes const &Data, std::string &Error)
{
	return e3d::AsText(std::span<std::byte const>{Data}, "(p1)", Error);
}

} // namespace

TEST_CASE("e3d text: a module's root with a transform of its own takes back the turn of the axes and its (p2)")
{
	Bytes chunks;
	Bytes subs;
	putRecord(subs, {.child = 1, .name = 0, .flags = 0x8010, .matrix = 0, .vertexCount = 3, .texture = 1});
	putRecord(subs, {.kind = 258, .name = 1, .vertexCount = 1, .vertexOffset = 3});
	putChunk(chunks, "SUB0", subs);
	// the transform as the game turned it: the mirroring (p2) read as 0, at (1, 2, 3) in the axes of the text
	Bytes matrices;
	for (auto const value : {-0.f, 0.f, 0.f, 0.f, -0.f, 0.f, 0.f, 0.f, -0.f, 1.f, 0.f, 0.f, -1.f, 3.f, 2.f, 1.f})
		putF32(matrices, value);
	putChunk(chunks, "TRA0", matrices);
	Bytes vertices;
	putVertex(vertices, {1.f, 2.f, 3.f}, {0.f, 0.f, 1.f}, {0.5f, 0.25f});
	putVertex(vertices, {2.f, 2.f, 3.f}, {0.f, 0.f, 1.f}, {1.f, 0.25f});
	putVertex(vertices, {2.f, 3.f, 3.f}, {0.f, 0.f, 1.f}, {1.f, 1.f});
	putVertex(vertices, {0.5f, 0.f, -0.1f}, {1.f, 0.f, 0.f}, {0.f, 0.f}); // the star, red
	putChunk(chunks, "VNT0", vertices);
	Bytes textures;
	putStrings(textures, {"", "oprawa"});
	putChunk(chunks, "TEX0", textures);
	Bytes names;
	putStrings(names, {"Oprawa_(p1)", "lamp"});
	putChunk(chunks, "NAM0", names);

	std::string error;
	auto const written{text(model(chunks), error)};
	REQUIRE(written.has_value());
	CHECK(error.empty());
	CHECK(written->starts_with("Parent: (p1)\nType: Mesh\nName: Oprawa_(p1)\nAnim: false\n"));
	CHECK(written->find("Map: oprawa\n") != std::string::npos);
	CHECK(written->find("MaxDistance: 1000\n") != std::string::npos);
	CHECK(written->find("Transform:\n (p2) 0 0 0\n 0 (p2) 0 0\n 0 0 1 0\n 1 2 3 1\nNumVerts: 3\n-1\n1 2 3 0 0 1 0.5 0.25\n") != std::string::npos);
	// under a root with a transform, the points aren't turned: the star as it is, its colour in place of its normal
	CHECK(written->find("Parent: Oprawa_(p1)\nType: Stars\nName: lamp\n") != std::string::npos);
	CHECK(written->find("NumVerts: 1\n1\n0.5 0 -0.1 255 0\n") != std::string::npos);
}

TEST_CASE("e3d text: a root without a transform has its points turned back, the indexed triangles written out")
{
	Bytes chunks;
	Bytes subs;
	putRecord(subs, {.name = 0, .vertexCount = 4, .indexCount = 6});
	putChunk(chunks, "SUB0", subs);
	Bytes vertices;
	putVertex(vertices, {-1.f, 3.f, 2.f}, {0.f, 1.f, 0.f}, {0.f, 0.f});
	putVertex(vertices, {-2.f, 3.f, 2.f}, {0.f, 1.f, 0.f}, {1.f, 0.f});
	putVertex(vertices, {-2.f, 3.f, 3.f}, {0.f, 1.f, 0.f}, {1.f, 1.f});
	putVertex(vertices, {-1.f, 3.f, 3.f}, {0.f, 1.f, 0.f}, {0.f, 1.f});
	putChunk(chunks, "VNT0", vertices);
	Bytes indices;
	for (int const value : {0, 1, 2, 0, 2, 3})
	{
		auto const index = static_cast<std::uint16_t>(value);
		indices.push_back(static_cast<std::byte>(index & 0xFF));
		indices.push_back(static_cast<std::byte>(index >> 8));
	}
	putChunk(chunks, "IDX2", indices);
	Bytes names;
	putStrings(names, {"plate"});
	putChunk(chunks, "NAM0", names);

	std::string error;
	auto const written{text(model(chunks), error)};
	REQUIRE(written.has_value());
	CHECK(written->find("Map: none\n") != std::string::npos);
	CHECK(written->find("Transform:\n 1 0 0 0\n 0 1 0 0\n 0 0 1 0\n 0 0 0 1\n") != std::string::npos);
	// the x the other way, the y and z swapped: (1, 2, 3) in the text, its normal up its z
	CHECK(written->find("NumVerts: 6\n-1\n1 2 3 0 0 1 0 0\n2 2 3 0 0 1 1 0\n2 3 3 0 0 1 1 1\n-1\n1 2 3 0 0 1 0 0\n2 3 3 0 0 1 1 1\n1 3 3 0 0 1 0 1\n") != std::string::npos);
}

TEST_CASE("e3d text: what isn't a binary model, or can't be written as text, is refused")
{
	std::string error;
	CHECK_FALSE(text(Bytes{}, error).has_value());
	CHECK_FALSE(error.empty());

	Bytes packed;
	Bytes subs;
	putRecord(subs, {.name = -1});
	putChunk(packed, "SUB0", subs);
	putChunk(packed, "VNT1", Bytes(16));
	error.clear();
	CHECK_FALSE(text(model(packed), error).has_value());
	CHECK(error.find("VNT1") != std::string::npos);

	// a chunk longer than the file
	Bytes broken{model(Bytes{})};
	putTag(broken, "SUB0");
	putU32(broken, 4096);
	broken[4] = std::byte{static_cast<unsigned char>(broken.size())};
	error.clear();
	CHECK_FALSE(text(broken, error).has_value());

	// indices past the points of their submodel
	Bytes chunks;
	Bytes one;
	putRecord(one, {.vertexCount = 3, .indexCount = 3});
	putChunk(chunks, "SUB0", one);
	Bytes vertices;
	for (int i = 0; i < 3; ++i)
		putVertex(vertices, {0.f, 0.f, static_cast<float>(i)}, {0.f, 1.f, 0.f}, {0.f, 0.f});
	putChunk(chunks, "VNT0", vertices);
	Bytes indices;
	for (int const value : {0, 1, 7})
	{
		auto const index = static_cast<std::uint16_t>(value);
		indices.push_back(static_cast<std::byte>(index & 0xFF));
		indices.push_back(static_cast<std::byte>(index >> 8));
	}
	putChunk(chunks, "IDX2", indices);
	error.clear();
	CHECK_FALSE(text(model(chunks), error).has_value());
	CHECK(error.find("index") != std::string::npos);
}
