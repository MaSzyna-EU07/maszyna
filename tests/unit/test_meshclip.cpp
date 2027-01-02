#include "stdafx.h"
#include "doctest.h"

#include "model/meshclip.h"

#include <algorithm>
#include <cmath>
#include <iterator>

// a mesh cut by a plane (model/meshclip.cpp), as the blinds of the cab are

namespace {

glm::vec3 const down{0.f, 0.f, -1.f};

gfx::basic_vertex corner(float const X, float const Z)
{
	// the texture runs along the sheet: u = x, v = the distance from the top
	gfx::basic_vertex vertex{glm::vec3{X, 0.f, Z}, glm::vec3{0.f, 1.f, 0.f}, glm::vec2{X, -Z}};
	vertex.tangent = glm::vec4{1.f, 0.f, 0.f, -1.f};
	return vertex;
}

// a sheet a metre wide, hanging two metres down from the origin
gfx::vertex_array const sheet{corner(0.f, 0.f), corner(1.f, 0.f), corner(1.f, -2.f), corner(0.f, -2.f)};
gfx::index_array const sheetIndices{0, 1, 2, 0, 2, 3};

float area(gfx::ClippedMesh const &Mesh)
{
	auto sum{0.f};
	for (std::size_t i{0}; i + 2 < Mesh.indices.size(); i += 3)
	{
		auto const &a{Mesh.vertices[Mesh.indices[i]].position};
		sum += 0.5f * glm::cross(Mesh.vertices[Mesh.indices[i + 1]].position - a, Mesh.vertices[Mesh.indices[i + 2]].position - a).y;
	}
	return sum;
}

} // namespace

TEST_CASE("mesh clip: what is further than the distance is cut off, the rest stays where it was")
{
	auto const whole{area(gfx::ClipTriangles(sheetIndices, sheet, {}, down, 2.f))};
	CHECK(std::abs(whole) == doctest::Approx(2.0));
	for (auto const distance : {0.25f, 0.5f, 1.f, 1.7f})
	{
		CAPTURE(distance);
		auto const cut{gfx::ClipTriangles(sheetIndices, sheet, {}, down, distance)};
		// the same way round as the whole one: the sign is the side it's seen from
		CHECK(area(cut) / whole == doctest::Approx(distance / 2.f));
		CHECK(std::ranges::all_of(cut.vertices, [distance](auto const &Vertex) { return -Vertex.position.z <= distance + 1e-5f; }));
		// neither moved nor scaled: the texture is where it was on the sheet
		CHECK(std::ranges::all_of(cut.vertices, [](auto const &Vertex) {
			return std::abs(Vertex.texture.x - Vertex.position.x) < 1e-5f && std::abs(Vertex.texture.y + Vertex.position.z) < 1e-5f && Vertex.tangent.w == -1.f;
		}));
	}
}

TEST_CASE("mesh clip: cut at the origin only what is behind it is left")
{
	CHECK(area(gfx::ClipTriangles(sheetIndices, sheet, {}, down, 0.f)) == doctest::Approx(0.0));
	// with a roller 10 cm high above the origin
	auto with_roller{sheet};
	with_roller[0].position.z = 0.1f;
	with_roller[1].position.z = 0.1f;
	CHECK(std::abs(area(gfx::ClipTriangles(sheetIndices, with_roller, {}, down, 0.f))) == doctest::Approx(0.1));
}

TEST_CASE("mesh clip: every cut of a mesh takes the same room, with indices and without, with the user data")
{
	gfx::vertex_array plain;
	std::ranges::transform(sheetIndices, std::back_inserter(plain), [](gfx::basic_index const Index) { return sheet[Index]; });
	gfx::userdata_array userdata(sheet.size());
	for (std::size_t i{0}; i < sheet.size(); ++i)
		userdata[i].data = glm::vec4{sheet[i].position, 1.f};
	for (auto const distance : {-1.f, 0.f, 0.7f, 2.f, 5.f})
	{
		CAPTURE(distance);
		auto const indexed{gfx::ClipTriangles(sheetIndices, sheet, userdata, down, distance)};
		CHECK(indexed.vertices.size() == 12);
		CHECK(indexed.indices.size() == 12);
		REQUIRE(indexed.userdata.size() == 12);
		for (std::size_t i{0}; i < 12; ++i)
			CHECK(glm::distance(glm::vec3{indexed.userdata[i].data}, indexed.vertices[i].position) < 1e-5f);
		auto const unindexed{gfx::ClipTriangles({}, plain, {}, down, distance)};
		CHECK(unindexed.vertices.size() == 12);
		CHECK(unindexed.userdata.empty());
		CHECK(area(unindexed) == doctest::Approx(area(indexed)));
	}
	CHECK(gfx::ClipTriangles({}, {}, {}, down, 1.f).vertices.empty());
}
