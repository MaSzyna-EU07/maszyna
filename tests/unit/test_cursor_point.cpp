#include "stdafx.h"
#include "doctest.h"
#include "light_stubs.h"

#include "rendering/common/cursorpoint.h"
#include "rendering/common/passprojection.h"
#include "utilities/Globals.h"

// the point of the scene under the cursor of the editor, worked out from the depths read back (rendering/common/cursorpoint.cpp)

TEST_CASE("cursor point: the pixel under the cursor, the rows from the bottom up, inside the image") {
	test::setting<glm::ivec2> const window{Global.window_size, glm::ivec2{800, 600}};
	test::setting<glm::ivec2> const cursor{Global.cursor_pos, glm::ivec2{400, 150}};
	CHECK(gfx::CursorPixel({1600, 1200}) == glm::ivec2{800, 900});
	Global.cursor_pos = {5000, 5000};
	CHECK(gfx::CursorPixel({1600, 1200}) == glm::ivec2{1599, 0});
	Global.cursor_pos = {-5, -5};
	CHECK(gfx::CursorPixel({1600, 1200}) == glm::ivec2{0, 1199});
	// a minimised window
	Global.window_size = {0, 0};
	auto const pixel{gfx::CursorPixel({1600, 1200})};
	CHECK(pixel.x >= 0);
	CHECK(pixel.x < 1600);
}

TEST_CASE("cursor point: the block around the cursor stays in the image") {
	test::setting<glm::ivec2> const window{Global.window_size, glm::ivec2{800, 600}};
	test::setting<glm::ivec2> const cursor{Global.cursor_pos, glm::ivec2{0, 600}};
	auto const corner{gfx::CursorBlock::Around({800, 600})};
	CHECK(corner.position == glm::ivec2{0, 0});
	CHECK(corner.corner == glm::ivec2{0, 0});
	CHECK(corner.size == glm::ivec2{3, 3});
	Global.cursor_pos = {400, 300};
	auto const middle{gfx::CursorBlock::Around({800, 600})};
	CHECK(middle.corner == middle.position - 1);
	auto const tiny{gfx::CursorBlock::Around({2, 1})};
	CHECK(tiny.size == glm::ivec2{2, 1});
	CHECK(tiny.corner == glm::ivec2{0, 0});
}

TEST_CASE("cursor point: the depth gives the point back, the bias of the depth pass taken off") {
	test::setting<glm::ivec2> const window{Global.window_size, glm::ivec2{800, 600}};
	test::setting<glm::ivec2> const cursor{Global.cursor_pos, glm::ivec2{400, 300}};
	auto block{gfx::CursorBlock::Around({800, 600})};
	glm::mat4 frustum;
	block.projection = gfx::PerspectiveProjection(gfx::WindowScreen({800, 600}, 1.f), 0.1f, 2000.f, frustum);
	block.camera = {600000.0, 100.0, -300000.0};
	gfx::CursorDepths depths{{}, block.size};
	CHECK_FALSE(block.Point(depths).has_value());
	// a wall 20 m ahead
	depths.depths.fill(0.1f / 20.f);
	auto const point{block.Point(depths)};
	REQUIRE(point.has_value());
	CHECK(point->z - block.camera.z == doctest::Approx(-20.0).epsilon(0.001));
	CHECK(std::abs(point->x - block.camera.x) < 0.05);
	// a slope, drawn as far behind where it lies as the colour pass of a renderer (not at all), the depth pass of opengl and that of
	// vulkan draw it
	auto const slope{1e-5f};
	for (auto const &bias : {gfx::DepthBias{}, gfx::DepthBias{-1.f, -1.f}, gfx::prepassBias}) {
		CAPTURE(bias.slope);
		for (int y = 0; y < 3; ++y) {
			for (int x = 0; x < 3; ++x) {
				depths.depths[static_cast<std::size_t>(y * 3 + x)] = 0.1f / 20.f + static_cast<float>(y - 1) * slope + bias.slope * slope;
			}
		}
		block.bias = bias;
		auto const unbiased{block.Point(depths)};
		REQUIRE(unbiased.has_value());
		CHECK(unbiased->z - block.camera.z == doctest::Approx(-20.0).epsilon(0.0005));
	}
}
