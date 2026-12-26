/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "model/e3dtext.h"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <format>
#include <utility>
#include <vector>

namespace e3d
{

namespace
{

// the kinds of submodels, as the game numbers them (TSubModel::eType)
int constexpr kindTriangles{4}; // GL_TRIANGLES
int constexpr kindRotator{256}; // a mesh with no points, a transform only
int constexpr kindSpotLight{257};
int constexpr kindStars{258};
// the flags of a submodel: a transform of its own (or an animation, which keeps it), and the pass it's drawn in
std::uint32_t constexpr flagsTransform{0xC000};
std::uint32_t constexpr flagOpaque{0x10};
std::uint32_t constexpr flagTranslucent{0x20};
// the flags of a light point
std::uint32_t constexpr lightShadeSelf{0x1};
std::uint32_t constexpr lightNoShadows{0x2};
std::uint32_t constexpr lightSoftFalloff{0x4};
std::uint32_t constexpr lightOnly{0x8};
// the animations the text names, as the game numbers them (TAnimType); the ones the game sets as it runs, and its
// "undefined", are written as "true", which the text reads as undefined
std::array<std::string_view, 18> constexpr animations{"false",        "true",         "true",      "true",    "seconds_jump", "minutes_jump", "hours_jump", "hours24_jump", "seconds",
                                                     "minutes",      "hours",        "hours24",   "billboard", "wind",         "sky",          "digital",    "digiclk",      "true"};

struct Vertex
{
	std::array<float, 3> position{};
	std::array<float, 3> normal{};
	std::array<float, 2> uv{};
};

// a submodel's record, the fields the text has
struct Submodel
{
	std::int32_t next{-1};
	std::int32_t child{-1};
	std::int32_t kind{kindRotator};
	std::int32_t name{-1};
	std::int32_t animation{0};
	std::uint32_t flags{0};
	std::int32_t matrix{-1};
	std::int32_t vertexCount{0};
	std::int32_t vertexOffset{0};
	std::int32_t texture{0};
	float light{-1.f};
	std::array<float, 4> ambient{};
	std::array<float, 4> diffuse{};
	std::array<float, 4> specular{};
	float wireSize{1.f};
	float squareMaxDistance{0.f};
	float squareMinDistance{0.f};
	float nearAttenStart{0.f};
	float nearAttenEnd{0.f};
	std::uint32_t useNearAtten{0};
	std::int32_t farAttenDecay{0};
	float farDecayRadius{0.f};
	float cosFalloff{0.f};
	float cosHotspot{0.f};
	std::int32_t indexCount{0};
	std::int32_t indexOffset{0};
	float hotspotPower{1.f};
	float radius{0.f};
	std::uint32_t lightFlags{0};
};

// the data read field by field from where it starts; what runs past its end reads as noughts
class Cursor
{
  public:
	Cursor(std::span<std::byte const> Data, std::size_t At) : data{Data}, at{At} {}
	std::uint32_t U32()
	{
		std::uint32_t value{0};
		if (at <= data.size() && data.size() - at >= sizeof(value))
		{
			std::memcpy(&value, data.data() + at, sizeof(value));
		}
		at += sizeof(value);
		return value;
	}
	std::int32_t I32()
	{
		return std::bit_cast<std::int32_t>(U32());
	}
	float F32()
	{
		return std::bit_cast<float>(U32());
	}
	double F64()
	{
		std::uint64_t value{0};
		if (at <= data.size() && data.size() - at >= sizeof(value))
		{
			std::memcpy(&value, data.data() + at, sizeof(value));
		}
		at += sizeof(value);
		return std::bit_cast<double>(value);
	}
	std::array<float, 4> Colour()
	{
		std::array<float, 4> colour{};
		for (auto &part : colour)
		{
			part = F32();
		}
		return colour;
	}

  private:
	std::span<std::byte const> data;
	std::size_t at{0};
};

Submodel readSubmodel(std::span<std::byte const> Data, std::size_t const At)
{
	Cursor read{Data, At};
	Submodel sub;
	sub.next = read.I32();
	sub.child = read.I32();
	sub.kind = read.I32();
	sub.name = read.I32();
	sub.animation = read.I32();
	sub.flags = read.U32();
	sub.matrix = read.I32();
	sub.vertexCount = read.I32();
	sub.vertexOffset = read.I32();
	sub.texture = read.I32();
	(void)read.F32(); // the visibility, which the game sets as it runs
	sub.light = read.F32();
	sub.ambient = read.Colour();
	sub.diffuse = read.Colour();
	sub.specular = read.Colour();
	(void)read.Colour(); // the emission, which the text hasn't
	sub.wireSize = read.F32();
	sub.squareMaxDistance = read.F32();
	sub.squareMinDistance = read.F32();
	sub.nearAttenStart = read.F32();
	sub.nearAttenEnd = read.F32();
	sub.useNearAtten = read.U32();
	sub.farAttenDecay = read.I32();
	sub.farDecayRadius = read.F32();
	sub.cosFalloff = read.F32();
	sub.cosHotspot = read.F32();
	(void)read.F32(); // the cosine of the view angle, which the text hasn't
	sub.indexCount = read.I32();
	sub.indexOffset = read.I32();
	auto const diffuseMultiplier{read.F32()};
	sub.hotspotPower = read.F32();
	sub.radius = read.F32();
	sub.lightFlags = read.U32();
	// as the game reads it: a file with no power of its own has it in the diffuse colour of a light, or has none
	if (sub.hotspotPower <= 0.f)
	{
		sub.hotspotPower = diffuseMultiplier > 0.f ? diffuseMultiplier : 1.f;
		if (sub.kind == kindSpotLight)
		{
			for (auto &part : sub.diffuse)
				part /= sub.hotspotPower;
		}
	}
	return sub;
}

// the strings of a chunk, each ended by a nought
std::vector<std::string> readStrings(std::span<std::byte const> Data)
{
	std::vector<std::string> strings;
	std::string current;
	for (auto const byte : Data)
	{
		if (byte == std::byte{0})
		{
			strings.push_back(std::move(current));
			current.clear();
			continue;
		}
		current.push_back(static_cast<char>(byte));
	}
	if (false == current.empty())
		strings.push_back(std::move(current));
	return strings;
}

// a number of the text: the shortest that reads back the same, never a negative nought
std::string number(float const Value)
{
	return std::format("{}", Value + 0.f);
}

std::string colourText(std::array<float, 4> const &Colour)
{
	return std::format("{} {} {}", std::lround(Colour[0] * 255.f), std::lround(Colour[1] * 255.f), std::lround(Colour[2] * 255.f));
}

// the game's turn of the axes, made on the roots of a model as it's read from the text (float4x4::InitialRotate()): the
// x the other way, the y and z swapped. Made twice, it's undone
void turnColumns(std::array<float, 16> &Matrix)
{
	for (std::size_t column = 0; column < 16; column += 4)
	{
		Matrix[column] = -Matrix[column];
		std::swap(Matrix[column + 1], Matrix[column + 2]);
	}
}

void turnPoint(std::array<float, 3> &Point)
{
	Point = {-Point[0], Point[2], Point[1]};
}

// the binary model as it's read, and its text as it's written
class Model
{
  public:
	explicit Model(std::span<std::byte const> Data) : data{Data} {}

	bool Read(std::string &Error);
	std::optional<std::string> Text(std::string_view Root, bool Module, std::string &Error);

  private:
	struct Geometry
	{
		std::size_t start{0};
		std::size_t length{0};
		int version{-1};
	};

	bool readChunk(std::string_view Tag, std::size_t Start, std::size_t Length, std::string &Error);
	bool vertices(Submodel const &Sub, std::vector<Vertex> &Vertices, std::string &Error) const;
	bool triangles(Submodel const &Sub, std::vector<Vertex> &Points, std::string &Error) const;
	std::string nameOf(std::size_t Index) const;
	std::string materialOf(Submodel const &Sub) const;
	std::string transformText(Submodel const &Sub, bool Turned, bool IsRoot) const;
	bool writeChain(std::int32_t First, std::string_view Parent, bool Turned, bool IsRoot, std::string &Error);
	bool writeOne(std::size_t Index, std::string_view Parent, bool Turned, bool IsRoot, std::string &Error);
	bool writeMesh(Submodel const &Sub, std::string_view Transform, bool TurnPoints, std::string &Error);
	bool writeStars(Submodel const &Sub, std::string_view Transform, bool TurnPoints, std::string &Error);
	void writeLight(Submodel const &Sub, std::string_view Transform);

	std::span<std::byte const> data;
	std::vector<Submodel> submodels;
	std::vector<std::array<float, 16>> matrices;
	std::vector<std::string> textures;
	std::vector<std::string> names;
	Geometry vertexChunk;
	Geometry indexChunk;
	std::vector<bool> written;
	std::string text;
	bool takenIn{true}; // a module made to be taken in: a nought on the diagonal of a root's transform is its (p2)
};

bool Model::Read(std::string &Error)
{
	Cursor head{data, 0};
	if (data.size() < 8 || head.U32() != 0x30443345u) // "E3D0"
	{
		Error = "not a binary model (E3D0)";
		return false;
	}
	auto const end{std::min<std::size_t>(head.U32(), data.size())};
	std::size_t at{8};
	while (at + 8 <= end)
	{
		Cursor chunk{data, at};
		auto const tagBytes{chunk.U32()};
		auto const size{chunk.U32()};
		if (size < 8 || size > end - at)
		{
			Error = std::format("a chunk at {} runs past the end of the file", at);
			return false;
		}
		std::array<char, 4> tag{};
		std::memcpy(tag.data(), &tagBytes, tag.size());
		if (false == readChunk(std::string_view{tag.data(), tag.size()}, at + 8, size - 8, Error))
			return false;
		at += size;
	}
	if (submodels.empty())
	{
		Error = "no submodels";
		return false;
	}
	return true;
}

bool Model::readChunk(std::string_view const Tag, std::size_t const Start, std::size_t const Length, std::string &Error)
{
	auto const version{Tag[3] - '0'};
	auto const body{data.subspan(Start, Length)};
	if (Tag.starts_with("SUB"))
	{
		auto const size{256 + 64 * static_cast<std::size_t>(std::max(version, 0))};
		for (std::size_t at = 0; at + size <= Length; at += size)
			submodels.push_back(readSubmodel(data, Start + at));
	}
	else if (Tag.starts_with("VNT"))
	{
		if ((version & 3) == 1)
		{
			Error = "the vertices are packed (VNT1), which isn't written as text";
			return false;
		}
		vertexChunk = {Start, Length, version};
	}
	else if (Tag.starts_with("IDX"))
	{
		indexChunk = {Start, Length, version};
	}
	else if (Tag == "TRA0" || Tag == "TRA1")
	{
		auto const doubles{Tag == "TRA1"};
		auto const size{doubles ? 128U : 64U};
		for (std::size_t at = 0; at + size <= Length; at += size)
		{
			Cursor read{data, Start + at};
			auto &matrix{matrices.emplace_back()};
			for (auto &value : matrix)
				value = doubles ? static_cast<float>(read.F64()) : read.F32();
		}
	}
	else if (Tag == "TEX0")
	{
		textures = readStrings(body);
	}
	else if (Tag == "NAM0")
	{
		names = readStrings(body);
	}
	return true;
}

// the points of the submodel as the file has them
bool Model::vertices(Submodel const &Sub, std::vector<Vertex> &Vertices, std::string &Error) const
{
	Vertices.clear();
	if (Sub.vertexCount <= 0)
		return true;
	auto const version{vertexChunk.version};
	auto floats{std::size_t{8}};
	if ((version & 3) > 0)
		floats += 4; // the tangents
	if ((version & 4) != 0)
		floats += 4; // the user's data
	auto const size{floats * sizeof(float)};
	auto const start{vertexChunk.start + static_cast<std::size_t>(std::max(Sub.vertexOffset, 0)) * size};
	auto const count{static_cast<std::size_t>(Sub.vertexCount)};
	if (version < 0 || start + count * size > vertexChunk.start + vertexChunk.length)
	{
		Error = "the vertices of a submodel lie past their chunk";
		return false;
	}
	for (std::size_t i = 0; i < count; ++i)
	{
		Cursor read{data, start + i * size};
		auto &vertex{Vertices.emplace_back()};
		for (auto &value : vertex.position)
			value = read.F32();
		for (auto &value : vertex.normal)
			value = read.F32();
		for (auto &value : vertex.uv)
			value = read.F32();
	}
	return true;
}

// the triangles of a mesh, three points each, as its indices make them of its points
bool Model::triangles(Submodel const &Sub, std::vector<Vertex> &Points, std::string &Error) const
{
	std::vector<Vertex> own;
	if (false == vertices(Sub, own, Error))
		return false;
	if (Sub.indexCount <= 0)
	{
		Points = std::move(own);
		Points.resize(Points.size() - Points.size() % 3);
		return true;
	}
	auto const size{static_cast<std::size_t>(std::max(indexChunk.version, 0))};
	auto const start{indexChunk.start + static_cast<std::size_t>(std::max(Sub.indexOffset, 0)) * size};
	auto const count{static_cast<std::size_t>(Sub.indexCount)};
	if ((size != 1 && size != 2 && size != 4) || start + count * size > indexChunk.start + indexChunk.length)
	{
		Error = "the indices of a submodel lie past their chunk";
		return false;
	}
	Points.clear();
	auto const whole{count - count % 3};
	for (std::size_t i = 0; i < whole; ++i)
	{
		std::uint32_t index{0};
		std::memcpy(&index, data.data() + start + i * size, size); // little-endian, as the game writes it
		if (index >= own.size())
		{
			Error = "an index of a submodel is past its points";
			return false;
		}
		Points.push_back(own[index]);
	}
	return true;
}

std::string Model::nameOf(std::size_t const Index) const
{
	if (auto const &sub{submodels[Index]}; sub.name >= 0 && static_cast<std::size_t>(sub.name) < names.size() && false == names[sub.name].empty())
		return names[sub.name];
	return std::format("e3d_{}", Index);
}

std::string Model::materialOf(Submodel const &Sub) const
{
	if (Sub.texture < 0)
		return std::to_string(Sub.texture); // a skin the instance gives, -1 to -4
	if (Sub.texture == 0 || static_cast<std::size_t>(Sub.texture) >= textures.size())
		return "none";
	auto const &name{textures[Sub.texture]};
	return (name.empty() || name == "colored") ? std::string{"none"} : name;
}

// the transform of the submodel in the axes of the text; a nought on the diagonal of a root's is its mirroring, (p2)
std::string Model::transformText(Submodel const &Sub, bool const Turned, bool const IsRoot) const
{
	std::array<float, 16> matrix{1.f, 0.f, 0.f, 0.f, 0.f, 1.f, 0.f, 0.f, 0.f, 0.f, 1.f, 0.f, 0.f, 0.f, 0.f, 1.f};
	auto const own{(Sub.flags & flagsTransform) != 0};
	if (own && Sub.matrix >= 0 && static_cast<std::size_t>(Sub.matrix) < matrices.size())
		matrix = matrices[Sub.matrix];
	if (own && Turned)
		turnColumns(matrix);
	std::string out{"Transform:\n"};
	for (std::size_t row = 0; row < 4; ++row)
	{
		for (std::size_t column = 0; column < 4; ++column)
		{
			auto const index{row * 4 + column};
			auto const mirroring{takenIn && IsRoot && row == column && row < 3 && std::abs(matrix[index]) < 1e-6f};
			out += " " + (mirroring ? std::string{"(p2)"} : number(matrix[index]));
		}
		out += "\n";
	}
	return out;
}

bool Model::writeChain(std::int32_t const First, std::string_view const Parent, bool const Turned, bool const IsRoot, std::string &Error)
{
	// the first submodel can't be another's next or child: 0 ends a chain as -1 does
	auto index{First};
	while (index >= 0)
	{
		if (static_cast<std::size_t>(index) >= submodels.size() || written[index])
		{
			Error = "the submodels don't make a tree";
			return false;
		}
		if (false == writeOne(static_cast<std::size_t>(index), Parent, Turned, IsRoot, Error))
			return false;
		auto const next{submodels[index].next};
		index = next > 0 ? next : -1;
	}
	return true;
}

bool Model::writeOne(std::size_t const Index, std::string_view const Parent, bool const Turned, bool const IsRoot, std::string &Error)
{
	written[Index] = true;
	auto const &sub{submodels[Index]};
	auto const name{nameOf(Index)};
	auto const animation{sub.animation >= 0 && static_cast<std::size_t>(sub.animation) < animations.size() ? animations[sub.animation] : std::string_view{"true"}};
	std::string_view kind{"Mesh"};
	if (sub.kind == kindStars)
		kind = "Stars";
	else if (sub.kind == kindSpotLight)
		kind = "FreeSpotLight";
	else if (sub.kind != kindTriangles && sub.kind != kindRotator)
	{
		Error = std::format(R"(the submodel "{}" is of a kind ({}) the text isn't written of)", name, sub.kind);
		return false;
	}
	text += std::format("Parent: {}\nType: {}\nName: {}\nAnim: {}\n", Parent, kind, name, animation);
	// a transform of its own takes the turn of the axes, its points don't; with none, they do and so do its children's
	auto const own{(sub.flags & flagsTransform) != 0};
	auto const turnPoints{Turned && false == own};
	auto const transform{transformText(sub, Turned, IsRoot)};
	auto done{true};
	if (sub.kind == kindStars)
		done = writeStars(sub, transform, turnPoints, Error);
	else if (sub.kind == kindSpotLight)
		writeLight(sub, transform);
	else
		done = writeMesh(sub, transform, turnPoints, Error);
	return done && (sub.child <= 0 || writeChain(sub.child, name, turnPoints, false, Error));
}

std::string selfIllumText(float const Light)
{
	if (Light >= 2.f)
		return "true";
	if (Light <= -1.f)
		return "false";
	return number(Light);
}

bool Model::writeMesh(Submodel const &Sub, std::string_view const Transform, bool const TurnPoints, std::string &Error)
{
	std::vector<Vertex> points;
	if (Sub.kind == kindTriangles && false == triangles(Sub, points, Error))
		return false;
	auto const opaque{Sub.texture < 0 ? (Sub.flags & flagOpaque) != 0 : (Sub.flags & flagTranslucent) == 0};
	text += std::format("Ambient: {}\nDiffuse: {}\nSpecular: {}\nSelfIllum: {}\n", colourText(Sub.ambient), colourText(Sub.diffuse), colourText(Sub.specular), selfIllumText(Sub.light));
	text += std::format("Wire: false\nWireSize: {}\nOpacity: {}\nMap: {}\n", number(Sub.wireSize), opaque ? 100 : 0, materialOf(Sub));
	text += std::format("MaxDistance: {}\nMinDistance: {}\n", number(std::sqrt(Sub.squareMaxDistance)), number(std::sqrt(Sub.squareMinDistance)));
	text += Transform;
	text += std::format("NumVerts: {}\n", points.size());
	for (std::size_t i = 0; i < points.size(); ++i)
	{
		auto point{points[i]};
		if (TurnPoints)
		{
			turnPoint(point.position);
			turnPoint(point.normal);
		}
		if (i % 3 == 0)
			text += "-1\n"; // the normals follow
		text += std::format("{} {} {} {} {} {} {} {}\n", number(point.position[0]), number(point.position[1]), number(point.position[2]), number(point.normal[0]), number(point.normal[1]),
		                    number(point.normal[2]), number(point.uv[0]), number(point.uv[1]));
	}
	return true;
}

bool Model::writeStars(Submodel const &Sub, std::string_view const Transform, bool const TurnPoints, std::string &Error)
{
	std::vector<Vertex> points;
	if (false == vertices(Sub, points, Error))
		return false;
	text += std::format("Diffuse: {}\nSelfIllum: {}\n", colourText(Sub.diffuse), selfIllumText(Sub.light));
	text += std::format("MaxDistance: {}\nMinDistance: {}\n", number(std::sqrt(Sub.squareMaxDistance)), number(std::sqrt(Sub.squareMinDistance)));
	text += Transform;
	text += std::format("NumVerts: {}\n", points.size());
	for (std::size_t i = 0; i < points.size(); ++i)
	{
		auto point{points[i]};
		if (TurnPoints)
			turnPoint(point.position); // a star has its colour in place of its normal
		if (i % 3 == 0)
			text += "1\n";
		auto const channel = [&point](std::size_t const Index) { return static_cast<std::uint32_t>(std::lround(std::clamp(point.normal[Index], 0.f, 1.f) * 255.f)); };
		auto const colour{channel(0) | (channel(1) << 8) | (channel(2) << 16)};
		text += std::format("{} {} {} {} 0\n", number(point.position[0]), number(point.position[1]), number(point.position[2]), colour);
	}
	return true;
}

void Model::writeLight(Submodel const &Sub, std::string_view const Transform)
{
	text += std::format("Diffuse: {}\nSelfIllum: {}\n", colourText(Sub.diffuse), selfIllumText(Sub.light));
	text += std::format("NearAttenStart: {}\nNearAttenEnd: {}\nUseNearAtten: {}\nFarAttenDecayType: {}\nFarDecayRadius: {}\n", number(Sub.nearAttenStart), number(Sub.nearAttenEnd),
	                    Sub.useNearAtten != 0 ? "true" : "false", Sub.farAttenDecay, number(Sub.farDecayRadius));
	text += std::format("FalloffAngle: {}\nHotspotAngle: {}\nHotspotPower: {}\n", number(Sub.cosFalloff), number(Sub.cosHotspot), number(Sub.hotspotPower * 100.f));
	if (Sub.radius > 0.f)
		text += std::format("Radius: {}\n", number(Sub.radius));
	if ((Sub.lightFlags & lightShadeSelf) != 0)
		text += "ShadeSelf: true\n";
	if ((Sub.lightFlags & lightNoShadows) != 0)
		text += "CastShadows: false\n";
	if ((Sub.lightFlags & lightSoftFalloff) != 0)
		text += "SoftFalloff: true\n";
	if ((Sub.lightFlags & lightOnly) != 0)
		text += "LightOnly: true\n";
	text += std::format("MaxDistance: {}\nMinDistance: {}\n", number(std::sqrt(Sub.squareMaxDistance)), number(std::sqrt(Sub.squareMinDistance)));
	text += Transform;
}

std::optional<std::string> Model::Text(std::string_view const Root, bool const Module, std::string &Error)
{
	takenIn = Module;
	written.assign(submodels.size(), false);
	text.clear();
	if (false == writeChain(0, Root, true, true, Error))
		return std::nullopt;
	return text;
}

} // namespace

std::optional<std::string> AsText(std::span<std::byte const> const Data, std::string_view const Root, std::string &Error, bool const Module)
{
	Model model{Data};
	if (false == model.Read(Error))
		return std::nullopt;
	return model.Text(Root, Module, Error);
}

} // namespace e3d
