#include "stdafx.h"
#include "doctest.h"
#include "light_stubs.h"

#include "rendering/common/texturelevels.h"
#include "rendering/geometrybank.h"

#include <cmath>
#include <limits>

// the largest levels of a texture left out where nothing can show them: a level is left out only when the next one still has twice
// the texels the screen has pixels
namespace
{

// a rectangle of Width x Height metres, over Repeats of the texture along each axis
gfx::vertex_array rectangle(float const Width, float const Height, glm::vec2 const Repeats)
{
	glm::vec3 const normal{0.f, 0.f, 1.f};
	return {{{0.f, 0.f, 0.f}, normal, {0.f, 0.f}}, {{Width, 0.f, 0.f}, normal, {Repeats.x, 0.f}}, {{Width, Height, 0.f}, normal, Repeats}, {{0.f, Height, 0.f}, normal, {0.f, Repeats.y}}};
}

// the same for the longer side of a texture
gfx::TextureSpan evenly(float const U, float const V)
{
	return {.u = U, .v = V, .longu = U, .longv = V};
}

gfx::index_array const twoTriangles{0, 1, 2, 0, 2, 3};

} // namespace

TEST_CASE("texture levels: as many go as leave twice the texels of the pixels")
{
	// 1024 pixels want 2048 texels
	CHECK(gfx::SpareTextureLevels(8192, 8192, evenly(1024.f, 1024.f)) == 2);
	CHECK(gfx::SpareTextureLevels(8192, 8192, evenly(1025.f, 1025.f)) == 1);
	CHECK(gfx::SpareTextureLevels(2048, 2048, evenly(1024.f, 1024.f)) == 0);
	CHECK(gfx::SpareTextureLevels(1024, 1024, evenly(1024.f, 1024.f)) == 0);
}

TEST_CASE("texture levels: the axis which needs the more decides")
{
	CHECK(gfx::SpareTextureLevels(4096, 4096, evenly(16.f, 1024.f)) == 1);
	CHECK(gfx::SpareTextureLevels(4096, 4096, evenly(1024.f, 16.f)) == 1);
	// fewer texels along v for as many pixels
	CHECK(gfx::SpareTextureLevels(4096, 512, evenly(256.f, 256.f)) == 0);
}

TEST_CASE("texture levels: a small texture stays, and a large one doesn't go below the smallest size")
{
	CHECK(gfx::SpareTextureLevels(128, 128, evenly(0.f, 0.f)) == 0);
	CHECK(gfx::SpareTextureLevels(256, 256, evenly(0.f, 0.f)) == 1);
	CHECK(gfx::SpareTextureLevels(4096, 4096, evenly(0.f, 0.f)) == 5);
}

TEST_CASE("texture levels: whole where the need has no end or isn't a number, and for a texture of no size")
{
	auto constexpr endless{std::numeric_limits<float>::infinity()};
	auto constexpr unknown{std::numeric_limits<float>::quiet_NaN()};
	CHECK(gfx::SpareTextureLevels(4096, 4096, evenly(endless, endless)) == 0);
	CHECK(gfx::SpareTextureLevels(4096, 4096, evenly(unknown, unknown)) == 0);
	CHECK(gfx::SpareTextureLevels(0, 0, evenly(1.f, 1.f)) == 0);
}

TEST_CASE("texture span: the metres of a repeat along each axis")
{
	auto const span{gfx::SpanOf(twoTriangles, rectangle(6.f, 2.f, {3.f, 4.f}), GL_TRIANGLES)};
	CHECK(span.u == doctest::Approx(2.f));
	CHECK(span.v == doctest::Approx(0.5f));
	// the same of the compact streams
	gfx::position_array positions;
	gfx::compact_array attributes;
	for (auto const &vertex : rectangle(6.f, 2.f, {3.f, 4.f}))
	{
		positions.push_back(vertex.position);
		attributes.push_back({.texture = vertex.texture});
	}
	auto const compact{gfx::SpanOf(twoTriangles, positions, attributes, GL_TRIANGLES)};
	CHECK(compact.u == doctest::Approx(2.f));
	CHECK(compact.v == doctest::Approx(0.5f));
}

TEST_CASE("texture span: of strips and fans, with indices or without")
{
	auto const corners{rectangle(6.f, 2.f, {3.f, 4.f})};
	auto const fan{gfx::SpanOf({}, corners, GL_TRIANGLE_FAN)};
	CHECK(fan.u == doctest::Approx(2.f));
	CHECK(fan.v == doctest::Approx(0.5f));
	auto const strip{gfx::SpanOf({1, 2, 0, 3}, corners, GL_TRIANGLE_STRIP)};
	CHECK(strip.u == doctest::Approx(2.f));
	CHECK(strip.v == doctest::Approx(0.5f));
}

TEST_CASE("texture span: the widest part decides, but for a few faces which show a spot of the texture")
{
	auto vertices{rectangle(1.f, 1.f, {1.f, 1.f})};
	auto indices{twoTriangles};
	auto const add = [&vertices, &indices](gfx::vertex_array const &Part) {
		auto const first{static_cast<gfx::basic_index>(vertices.size())};
		vertices.insert(vertices.end(), Part.begin(), Part.end());
		for (auto const index : twoTriangles)
		{
			indices.push_back(first + index);
		}
	};
	// a tenth of the whole, where the texture is stretched over 4 m
	add(rectangle(0.4f, 0.275f, {0.1f, 0.275f}));
	CHECK(gfx::SpanOf(indices, vertices, GL_TRIANGLES).u == doctest::Approx(4.f));
	// less than a hundredth, stretched over a hundred
	add(rectangle(0.1f, 0.05f, {0.001f, 0.05f}));
	CHECK(gfx::SpanOf(indices, vertices, GL_TRIANGLES).u == doctest::Approx(4.f));
}

TEST_CASE("texture span: faces of no area or of one spot of the texture show no detail, points and lines need it whole")
{
	auto const spot{gfx::SpanOf(twoTriangles, rectangle(1.f, 1.f, {0.f, 0.f}), GL_TRIANGLES)};
	CHECK(spot.u == 0.f);
	CHECK(spot.v == 0.f);
	auto const line{gfx::SpanOf(twoTriangles, rectangle(1.f, 0.f, {1.f, 1.f}), GL_TRIANGLES)};
	CHECK(line.u == 0.f);
	CHECK(std::isinf(gfx::SpanOf({}, rectangle(1.f, 1.f, {1.f, 1.f}), GL_LINES).u));
	CHECK(std::isinf(gfx::SpanOf({}, gfx::vertex_array{}, GL_TRIANGLES).v));
	// an index past the vertices (the restart of a strip) is passed over
	CHECK(gfx::SpanOf({0, 1, 2, 0xffffffffu, 0, 2, 3}, rectangle(1.f, 1.f, {1.f, 1.f}), GL_TRIANGLE_STRIP).u == doctest::Approx(1.f));
}

TEST_CASE("texture span: a wire, stretched along and narrow across, takes no more than the filtering shows of it")
{
	// 50 m for a tenth of the texture, a centimetre for a fiftieth: 500 m and half a metre a repeat
	auto const wire{gfx::SpanOf(twoTriangles, rectangle(50.f, 0.01f, {0.1f, 0.02f}), GL_TRIANGLES)};
	CHECK(wire.u == doctest::Approx(8.f));
	CHECK(wire.v == doctest::Approx(0.5f));
	CHECK(wire.longu == doctest::Approx(64.f));
	CHECK(wire.longv == doctest::Approx(0.5f));
}

TEST_CASE("texture levels: the longer side of a texture goes by the span for it, one too long stays whole")
{
	gfx::TextureSpan const span{.u = 8.f, .v = 8.f, .longu = 64.f, .longv = 128.f};
	CHECK(gfx::SpareTextureLevels(4096, 4096, span) == 5);
	CHECK(gfx::SpareTextureLevels(4096, 1024, {.u = 8.f, .v = 8.f, .longu = 1024.f, .longv = 8.f}) == 1);
	CHECK(gfx::SpareTextureLevels(1024, 4096, {.u = 8.f, .v = 8.f, .longu = 8.f, .longv = 1024.f}) == 1);
	CHECK(gfx::SpareTextureLevels(4096, 256, span) == 0);
}

TEST_CASE("texture span: widened by another one, at its scale")
{
	gfx::TextureSpan span{.u = 1.f, .v = 4.f, .longu = 1.f, .longv = 4.f};
	span.Widen({.u = 2.f, .v = 1.f, .longu = 3.f, .longv = 1.f}, 2.f);
	CHECK(span.u == 4.f);
	CHECK(span.v == 4.f);
	CHECK(span.longu == 6.f);
	CHECK(span.longv == 4.f);
	CHECK(span.Scaled(0.5f).longu == 3.f);
}

TEST_CASE("distance to a box: nothing inside it, turned and scaled as the model is")
{
	glm::vec3 const low{-30.f, 5.f, -1.f};
	glm::vec3 const high{30.f, 6.f, 1.f};
	glm::mat3 const plain{1.f};
	CHECK(gfx::DistanceToBox({0.f, 5.5f, 0.f}, low, high, plain) == 0.f);
	CHECK(gfx::DistanceToBox({0.f, 1.f, 0.f}, low, high, plain) == doctest::Approx(4.f));
	CHECK(gfx::DistanceToBox({33.f, 10.f, 0.f}, low, high, plain) == doctest::Approx(5.f));
	CHECK(gfx::DistanceToBox({0.f, 1.f, 0.f}, low, high, glm::mat3{2.f}) == doctest::Approx(8.f));
	// stretched unevenly it's no more than it may be
	CHECK(gfx::DistanceToBox({0.f, 1.f, 0.f}, low, high, glm::mat3{{1.f, 0.f, 0.f}, {0.f, 2.f, 0.f}, {0.f, 0.f, 1.f}}) == doctest::Approx(4.f));
	CHECK(gfx::DistanceToBox({0.f, 1.f, 0.f}, low, high, glm::mat3{0.f}) == 0.f);
}

TEST_CASE("mesh span: the box around the vertices beside what they show of the texture")
{
	auto const mesh{gfx::MeshSpanOf(twoTriangles, rectangle(6.f, 2.f, {3.f, 4.f}), GL_TRIANGLES)};
	CHECK(mesh.texture.u == doctest::Approx(2.f));
	CHECK(mesh.low == glm::vec3{0.f, 0.f, 0.f});
	CHECK(mesh.high == glm::vec3{6.f, 2.f, 0.f});
}
