// what sways in the wind (tree_sway.glsl): the trees of TreeGenX only, told by the model they're drawn from, never by the userdata of
// the vertices. the blending of the tracks writes the distances from their ends there, which at a switch met the old mark of a tree

#include "stdafx.h"
#include "doctest.h"

#include "gl/ubo.h"
#include "world/trees/treepool.h"
#include "world/TrackBlend.h"

#include <cmath>

namespace
{

// the old test of the shader, a mark in the userdata: w about 2 and some swaying (x + y) above nothing
bool old_mark_sways(glm::vec4 const &Userdata)
{
	return (std::abs(Userdata.w - 2.f) <= 0.5f) && (Userdata.x + Userdata.y > 0.f);
}

} // namespace

TEST_CASE("tree sway: a switch blended at its third end gets userdata the old mark of a tree took, and no sway")
{
	// a switch whose first end isn't blended (y: none_mark) and whose third one is, 10 m long, the track joined there blending back
	track_blend::blending blending;
	blending.ends[2].active = true;
	blending.ends[2].point = glm::dvec3{0.0};
	blending.ends[2].inward = glm::dvec3{1.0, 0.0, 0.0};
	blending.ends[2].length = 10.0;
	blending.ends[2].peak = 0.5f;

	gfx::vertex_array vertices(3);
	vertices[0].position = glm::vec3{0.f, 0.f, 0.f};
	vertices[1].position = glm::vec3{20.f, 0.f, 0.f};
	vertices[2].position = glm::vec3{40.f, 0.f, 0.f};
	gfx::userdata_array userdata;
	blending.weigh(vertices, userdata);

	REQUIRE(userdata.size() == 3);
	// 20 m into the track from its third end: w is 2, y is none_mark. this is what flew kilometres across the view
	CHECK(userdata[1].data.y == doctest::Approx(track_blend::blending::none_mark));
	CHECK(userdata[1].data.w == doctest::Approx(2.f));
	CHECK(old_mark_sways(userdata[1].data));

	// the draw of a track never sways: the flag of a draw is 0 unless a tree of TreeGenX is drawn
	gl::model_ubs const draw{};
	CHECK(draw.swaying == 0.f);
}

TEST_CASE("tree sway: only the models the generator made are trees")
{
	CHECK(trees::is_tree_model("models/treegenx/summer_40/dab_szypulkowy_h14_o_v2"));
	CHECK(trees::is_tree_model("models/treegenx/winter_40_g4_t/sosna_zwyczajna_h22_o_v1"));
	CHECK(trees::is_tree_model("treegenx/dab_szypulkowy_h14_o_v2"));
	CHECK(trees::is_tree_model("Models\\TreeGenX\\summer_40\\brzoza_h12_o_v1"));

	// the models of the scenery, the vehicles and the tracks, a tree of an author, a folder only named like it
	CHECK_FALSE(trees::is_tree_model("models/tory/rozjazd_l60"));
	CHECK_FALSE(trees::is_tree_model("dynamic/pkp/et42_v2/112e-a"));
	CHECK_FALSE(trees::is_tree_model("models/drzewa/dab01"));
	CHECK_FALSE(trees::is_tree_model("models/moje/treegenx/dab"));
	CHECK_FALSE(trees::is_tree_model(""));
}

TEST_CASE("tree sway: the flag of the draw takes the padding of the model block, the block keeps its size")
{
	CHECK(sizeof(gl::model_ubs) == 208 + 16 * gl::MAX_PARAMS);
}

TEST_CASE("tree sway: a pass without a past gets the gusts of now as its past, so they give the trees no velocity (gfx.wind.gusts)")
{
	glm::vec4 const now{gl::WindGust(true, glm::dvec2{12.5, 40.25})};
	// the main view: the gusts of the frame before
	CHECK(gl::WindGustPast(now, glm::vec4{11.f, 39.f, 11.f, 39.f}) == glm::vec4{12.5f, 40.25f, 11.f, 39.f});
	// a viewport without the temporal anti-aliasing, after the main view wrote its past into the block
	CHECK(gl::WindGustPast(glm::vec4{now.x, now.y, 11.f, 39.f}, glm::vec4{-1.f}) == glm::vec4{12.5f, 40.25f, 12.5f, 40.25f});
	// the gusts off: as they were
	CHECK(gl::WindGustPast(gl::WindGust(false, glm::dvec2{0.0}), glm::vec4{11.f}) == glm::vec4{-1.f});
}
