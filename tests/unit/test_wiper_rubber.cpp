#include "stdafx.h"
#include "doctest.h"

#include <array>
#include <cmath>
#include <memory>
#include <vector>

#include <glm/gtc/matrix_transform.hpp>

#include "model/Model3d.h"
#include "rendering/common/shadersource.h"
#include "rendering/common/wiperrubber.h"

// the masks of the wipers worked out from the rubbers of the blades (gfx::wiper_rubber): a place the rubber
// goes over at a turn of the arm gets the place of the blade the model shows at that turn, outside its sweep nothing

namespace {

// an arm at Pivot turned by Turn (its local y the axis of the sweep), and a rubber along it at rest: points from 0.2 to 0.6 m
// out along its local -z, a little off the axis line and 0.05 m down its local y (towards the glass)
struct arm
{
	glm::dmat4 transform;
	std::vector<glm::dvec3> rubber;
};

arm make_arm(glm::dvec3 const &Pivot, glm::dmat4 const &Turn)
{
	arm result;
	result.transform = glm::translate(glm::dmat4{1.0}, Pivot) * Turn;
	for (int step = 0; step <= 8; ++step)
	{
		auto const along{0.2 + 0.05 * step};
		for (double const side : {-0.004, 0.004})
			result.rubber.emplace_back(result.transform * glm::dvec4{0.03 + side, -0.05, -along, 1.0});
	}
	return result;
}

// the rubber of Arm turned by Degrees, as the model turns it
std::vector<glm::dvec3> turned(arm const &Arm, double const Degrees)
{
	auto const turn{glm::rotate(glm::dmat4{1.0}, glm::radians(Degrees), glm::dvec3{0.0, 1.0, 0.0})};
	std::vector<glm::dvec3> points;
	for (auto const &point : Arm.rubber)
		points.emplace_back(Arm.transform * turn * glm::inverse(Arm.transform) * glm::dvec4{point, 1.0});
	return points;
}

// the middle of the rubber turned by the share of the sweep gets the place of the blade at that turn
void checkPlaceAt(arm const &wiper, gfx::wiper_rubber::Shape const &rubber, double const degrees, double const share)
{
	CAPTURE(share);
	auto const points{turned(wiper, degrees * share)};
	// the middle of the rubber at that turn, seen across the plane of the sweep
	auto const middle{(points[6] + points[7]) * 0.5};
	auto const value{gfx::wiper_rubber::Mask(rubber, middle, rubber.axis)};
	// the arm turns by the smoothstep of the place of the blade (TDynamicObject::UpdateWiper)
	auto const place{std::max(gfx::wiper_rubber::PlaceOfTurn(share), 0.004)};
	CHECK(value == doctest::Approx(place).epsilon(0.01));
	if (share > 0.0)
	{
		auto const shown{place * place * (3.0 - 2.0 * place)};
		CHECK(shown == doctest::Approx(share).epsilon(1e-6));
	}
}

} // namespace

TEST_CASE("wiper rubber: a place the rubber goes over at a turn of the arm gets the place of the blade at that turn")
{
	for (double const degrees : {-72.0, 72.0})
	{
		CAPTURE(degrees);
		// an arm turned and mirrored as the models have them (a transformation of either handedness)
		for (auto const &frame : {glm::rotate(glm::dmat4{1.0}, glm::radians(20.0), glm::dvec3{0.3, 0.2, 1.0}),
		                          glm::scale(glm::dmat4{1.0}, glm::dvec3{-1.0, 1.0, 1.0}) * glm::rotate(glm::dmat4{1.0}, glm::radians(-35.0), glm::dvec3{1.0, 0.1, 0.2})})
		{
			auto const wiper{make_arm(glm::dvec3{0.65, -7.5, 3.42}, frame)};
			auto const rubber{gfx::wiper_rubber::Measure(wiper.rubber, wiper.transform, degrees)};
			REQUIRE(rubber.valid);
			CHECK(rubber.angle == doctest::Approx(glm::radians(72.0)));
			for (double const share : {0.0, 0.1, 0.25, 0.5, 0.75, 0.9, 1.0})
				checkPlaceAt(wiper, rubber, degrees, share);
			// beyond the sweep, beyond the ends of the rubber: nothing
			auto const over{turned(wiper, degrees * 1.3)};
			CHECK(gfx::wiper_rubber::Mask(rubber, (over[6] + over[7]) * 0.5, rubber.axis) == 0.0);
			auto const before{turned(wiper, -degrees * 0.3)};
			CHECK(gfx::wiper_rubber::Mask(rubber, (before[6] + before[7]) * 0.5, rubber.axis) == 0.0);
			auto const half{turned(wiper, degrees * 0.5)};
			auto const pivot{rubber.pivot + rubber.axis * rubber.depth};
			CHECK(gfx::wiper_rubber::Mask(rubber, pivot + (half[0] - pivot) * 0.5, rubber.axis) == 0.0);
			CHECK(gfx::wiper_rubber::Mask(rubber, pivot + (half.back() - pivot) * 1.3, rubber.axis) == 0.0);
		}
	}
}

TEST_CASE("wiper rubber: the glass of the cab inside the rubber shows where the ray from the eye meets the rubber")
{
	auto const wiper{make_arm(glm::dvec3{0.0, 0.0, 0.0}, glm::dmat4{1.0})};
	auto const rubber{gfx::wiper_rubber::Measure(wiper.rubber, wiper.transform, -72.0)};
	REQUIRE(rubber.valid);
	auto const points{turned(wiper, -36.0)};
	auto const middle{(points[6] + points[7]) * 0.5};
	auto const value{gfx::wiper_rubber::Mask(rubber, middle, rubber.axis)};
	// a glass 0.03 m further along the axis, seen from an eye off to the side: the pixel on the ray from the eye to the rubber
	auto const eye{middle + rubber.axis * 0.8 + rubber.e2 * 0.8};
	auto const toward{glm::normalize(middle - eye)};
	auto const pixel{middle - toward * (0.03 / glm::dot(-toward, rubber.axis))};
	CHECK(gfx::wiper_rubber::Mask(rubber, pixel, toward) == doctest::Approx(value).epsilon(1e-6));
	// the same pixel seen straight across the plane is another place of the sweep
	CHECK(std::abs(gfx::wiper_rubber::Mask(rubber, pixel, rubber.axis) - value) > 0.02);
}

TEST_CASE("wiper rubber: no rubber is measured from too little, on the axis or for an arm which doesn't turn")
{
	auto const wiper{make_arm(glm::dvec3{0.0}, glm::dmat4{1.0})};
	CHECK_FALSE(gfx::wiper_rubber::Measure({}, wiper.transform, 72.0).valid);
	CHECK_FALSE(gfx::wiper_rubber::Measure({wiper.rubber.front()}, wiper.transform, 72.0).valid);
	CHECK_FALSE(gfx::wiper_rubber::Measure(wiper.rubber, wiper.transform, 0.0).valid);
	CHECK_FALSE(gfx::wiper_rubber::Measure({glm::dvec3{0.0, -0.05, 0.0}, glm::dvec3{0.0, -0.06, 0.0}}, wiper.transform, 72.0).valid);
	CHECK(gfx::wiper_rubber::Mask(gfx::wiper_rubber::Shape{}, glm::dvec3{0.0}, glm::dvec3{0.0, 1.0, 0.0}) == 0.0);
}

TEST_CASE("wiper rubber: a blade kept parallel by the arms goes round without turning, its rubber with it")
{
	for (double const degrees : {-83.0, 83.0})
	{
		CAPTURE(degrees);
		auto const transform{glm::translate(glm::dmat4{1.0}, glm::dvec3{-0.4, 7.9, 3.1}) * glm::rotate(glm::dmat4{1.0}, glm::radians(15.0), glm::dvec3{0.2, 1.0, 0.1})};
		// the blade hangs at the end of the arm, 0.5 m out, along it as it parks: the rubber from 0.3 m before the end to 0.25 m past
		// it, a strip of a triangle (three rows of points)
		auto const mount{glm::dvec3{transform * glm::dvec4{0.0, -0.05, -0.5, 1.0}}};
		std::vector<glm::dvec3> rest;
		for (int step = 0; step <= 10; ++step)
		{
			auto const along{-0.3 + 0.055 * step};
			for (double const side : {-0.003, 0.0, 0.003 * (1.0 - step / 10.0)})
				rest.emplace_back(transform * glm::dvec4{side, -0.06, -0.5 - along, 1.0});
		}
		auto const rubber{gfx::wiper_rubber::Measure(rest, transform, degrees, &mount)};
		REQUIRE(rubber.valid);
		CHECK(rubber.parallel);
		auto const at{[&transform, &mount, &rest](double const Degrees) {
			auto const turn{glm::rotate(glm::dmat4{1.0}, glm::radians(Degrees), glm::dvec3{0.0, 1.0, 0.0})};
			auto const moved{glm::dvec3{transform * turn * glm::inverse(transform) * glm::dvec4{mount, 1.0}} - mount};
			std::vector<glm::dvec3> points;
			for (auto const &point : rest)
				points.push_back(point + moved);
			return points;
		}};
		for (double const share : {0.1, 0.3, 0.5, 0.8, 1.0})
		{
			CAPTURE(share);
			auto const points{at(degrees * share)};
			auto const place{std::max(gfx::wiper_rubber::PlaceOfTurn(share), 0.004)};
			// the middle and both ends of the rubber at that turn
			// the turn of the arm the place gives back (a little off where the blade goes nearly along itself, near the end of the
			// sweep: the place of the blade, back from the smoothstep, changes fast there)
			for (std::size_t const index : {std::size_t{1}, std::size_t{16}, std::size_t{31}})
			{
				auto const value{gfx::wiper_rubber::Mask(rubber, points[index], rubber.axis)};
				CHECK(value * value * (3.0 - 2.0 * value) == doctest::Approx(share).epsilon(0.01));
			}
			CHECK(gfx::wiper_rubber::Mask(rubber, points[16], rubber.axis) == doctest::Approx(place).epsilon(0.05));
		}
		// beyond the ends of the rubber and past the sweep: nothing
		auto const half{at(degrees * 0.5)};
		auto const along{(half[31] - half[1]) / glm::length(half[31] - half[1])};
		CHECK(gfx::wiper_rubber::Mask(rubber, half[31] + along * 0.05, rubber.axis) == 0.0);
		CHECK(gfx::wiper_rubber::Mask(rubber, half[1] - along * 0.05, rubber.axis) == 0.0);
		auto const over{at(degrees * 1.3)};
		CHECK(gfx::wiper_rubber::Mask(rubber, over[16], rubber.axis) == 0.0);
	}
}

TEST_CASE("wiper rubber: a rubber wipes only the glass it falls on, not the side glasses nor the glass of the other end")
{
	// one cab with wipers at both ends (SP32): the arm turns around the y of the model, the glass it sweeps 0.05 m before it, the
	// glass of the other end 1.9 m behind, a side glass along y
	auto const wiper{make_arm(glm::dvec3{0.9, 3.98, 2.65}, glm::rotate(glm::dmat4{1.0}, glm::radians(-90.0), glm::dvec3{1.0, 0.0, 0.0}))};
	auto const rubber{gfx::wiper_rubber::Measure(wiper.rubber, wiper.transform, 72.0)};
	REQUIRE(rubber.valid);
	auto const points{turned(wiper, 36.0)};
	auto const middle{(points[6] + points[7]) * 0.5};
	auto const glassFront{middle - rubber.axis * 0.01};
	auto const glassBack{middle - rubber.axis * 1.9};
	glm::dvec3 const glassSide{1.45, 3.9, middle.z};
	glm::dvec3 const side{1.0, 0.0, 0.0};
	std::vector<gfx::wiper_rubber::GlassPoint> const places{{glassFront, rubber.axis, true}, {glassBack, -rubber.axis, true}, {glassSide, side, true}};
	auto const claim{gfx::wiper_rubber::ClaimOf(rubber, places)};
	REQUIRE(claim.any);
	CHECK(gfx::wiper_rubber::Claims(claim, rubber, glassFront, rubber.axis));
	CHECK_FALSE(gfx::wiper_rubber::Claims(claim, rubber, glassBack, -rubber.axis));
	CHECK_FALSE(gfx::wiper_rubber::Claims(claim, rubber, glassSide, side));
	// seen from the eye: the blade is past the glass, never behind the eye
	auto const eye{glassFront - rubber.axis * 0.6 + glm::dvec3{0.1, 0.0, -0.1}};
	CHECK(gfx::wiper_rubber::Mask(rubber, glassFront, glm::normalize(glassFront - eye), true) > 0.0);
	auto const behind{eye - (glassFront - eye) * 0.5};
	CHECK(gfx::wiper_rubber::Mask(rubber, behind, glm::normalize(behind - eye), true) == 0.0);
}

TEST_CASE("wiper rubber: the materials of a cab are looked at again when the weather changes them or their shaders")
{
	// the shaders of the glass in the rain and in the summer, and of a material of the cab without a glass
	gfx::shader_program const rain;
	gfx::shader_program const bugs;
	gfx::shader_program const plain;
	std::array<gfx::shader_program const *, 4> shaders{nullptr, &rain, &plain, &plain};
	gfx::wiper_rubber::ShaderAccess const access{[&shaders](std::size_t const Material) { return Material < shaders.size() ? shaders[Material] : nullptr; }};
	// the glass in two pieces, a wall, and a submodel not drawn as triangles (the root frees the ones after it)
	auto const root{std::make_unique<TSubModel>()};
	auto *glass{root.get()};
	glass->eType = GL_TRIANGLES;
	glass->m_material = 1;
	// a submodel after the one given, which frees it
	auto const follow{[](TSubModel &Before) {
		Before.Next = std::make_unique<TSubModel>().release();
		return Before.Next;
	}};
	auto *wall{follow(*glass)};
	wall->eType = GL_TRIANGLES;
	wall->m_material = 2;
	auto *piece{follow(*wall)};
	piece->eType = GL_TRIANGLES;
	piece->m_material = 1;
	auto *frame{follow(*piece)};
	frame->m_material = 3;

	auto const looks{gfx::wiper_rubber::LookAt(root.get(), access)};
	REQUIRE(looks.size() == 2);
	CHECK(looks[0].material == 1);
	CHECK(looks[0].shader == &rain);
	CHECK(looks[1].material == 2);
	CHECK(looks[1].shader == &plain);
	CHECK_FALSE(gfx::wiper_rubber::LooksChanged(looks, access));

	SUBCASE("the material filled anew in place with the shader of another weather")
	{
		shaders[1] = &bugs;
		CHECK(gfx::wiper_rubber::LooksChanged(looks, access));
	}
	SUBCASE("a submodel given another material")
	{
		glass->m_material = 3;
		CHECK(gfx::wiper_rubber::LooksChanged(looks, access));
	}
	SUBCASE("without the shaders of a renderer nothing is looked at")
	{
		CHECK(gfx::wiper_rubber::LookAt(root.get(), gfx::wiper_rubber::ShaderAccess{}).empty());
		CHECK_FALSE(gfx::wiper_rubber::LooksChanged(looks, gfx::wiper_rubber::ShaderAccess{}));
	}
}
