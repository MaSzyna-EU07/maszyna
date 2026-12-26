#include "stdafx.h"
#include "doctest.h"
#include "rendering/frustum.h"

#include <array>
#include <cmath>
#include <format>
#include <numbers>

// the frustum of a camera far from the zero of the world (world.planet: the scenery lies on the body, 6400 km from its centre)
// leaves out the same as the frustum of the same view at the zero. its planes were once worked out in float: D of the far plane
// came out kilometres off there, and the models in the farther part of the view came and went as the camera turned

namespace {

constexpr double nearPlane{0.1};
constexpr double farPlane{2500.0};
constexpr double halfHeight{0.0414}; // at the near plane: about 45 degrees of view
constexpr double halfWidth{halfHeight * 16.0 / 9.0};

// the projection of the frustum tests of the renderers (glm::frustum() in float)
glm::dmat4 projection() {
	return glm::dmat4{glm::frustum(static_cast<float>(-halfWidth), static_cast<float>(halfWidth), static_cast<float>(-halfHeight), static_cast<float>(halfHeight),
	                               static_cast<float>(nearPlane), static_cast<float>(farPlane))};
}

struct view_axes {
	glm::dvec3 forward;
	glm::dvec3 up;
	glm::dvec3 right;
};

// a camera at Eye looking across the vertical Up, turned by Yaw from Ahead about it
view_axes axes(glm::dvec3 const &Up, glm::dvec3 const &Ahead, double const Yaw) {
	auto const right0{glm::cross(Ahead, Up)};
	auto const forward{std::cos(Yaw) * Ahead + std::sin(Yaw) * right0};
	return {forward, Up, glm::cross(forward, Up)};
}

// the point at Offset in the axes of the camera: x right, y up, z ahead
glm::dvec3 point(glm::dvec3 const &Eye, view_axes const &Axes, glm::dvec3 const &Offset) {
	return Eye + Offset.x * Axes.right + Offset.y * Axes.up + Offset.z * Axes.forward;
}

// spheres in the view, at its sides, near its far end and past it, in the axes of the camera
std::array<glm::dvec4, 10> const spheres{{
    {0.0, 0.0, 5.0, 1.0},
    {0.0, -1.5, 300.0, 3.0},
    {0.0, 0.0, 2400.0, 3.0},
    {0.0, 0.0, 2490.0, 3.0},
    {0.0, 0.0, 2510.0, 3.0},
    {0.0, 0.0, 2520.0, 3.0},
    {halfWidth / nearPlane * 50.0 + 1.0, 0.0, 50.0, 2.0},
    {halfWidth / nearPlane * 50.0 + 3.0, 0.0, 50.0, 2.0},
    {-halfWidth / nearPlane * 1500.0 - 8.0, 0.0, 1500.0, 10.0},
    {0.0, halfHeight / nearPlane * 800.0 + 4.0, 800.0, 5.0},
}};

} // namespace

TEST_CASE("frustum: the same view leaves out the same far from the zero of the world") {
	// the zero of a scenery put onto the planet: its vertical is +x of the world
	glm::dvec3 const planetEye{6378137.0 + 302.5, 1234.5, -2345.6};
	glm::dvec3 const planetUp{1.0, 0.0, 0.0};
	glm::dvec3 const planetAhead{0.0, 0.0, 1.0};
	// the same view at the zero of a flat scenery
	glm::dvec3 const flatEye{0.0, 2.0, 0.0};
	glm::dvec3 const flatUp{0.0, 1.0, 0.0};
	glm::dvec3 const flatAhead{0.0, 0.0, -1.0};

	for (int degree = 0; degree < 360; degree += 7) {
		auto const yaw{degree * std::numbers::pi / 180.0};
		auto const planetAxes{axes(planetUp, planetAhead, yaw)};
		auto const flatAxes{axes(flatUp, flatAhead, yaw)};
		cFrustum planet;
		planet.calculate(projection(), glm::lookAt(planetEye, planetEye + planetAxes.forward, planetUp));
		cFrustum flat;
		flat.calculate(projection(), glm::lookAt(flatEye, flatEye + flatAxes.forward, flatUp));
		for (auto const &sphere : spheres) {
			auto const offset{glm::dvec3{sphere}};
			auto const radius{static_cast<float>(sphere.w)};
			auto const onPlanet{planet.sphere_inside(point(planetEye, planetAxes, offset), radius)};
			auto const onFlat{flat.sphere_inside(point(flatEye, flatAxes, offset), radius)};
			auto const where{std::format("{} {} {} r {}", offset.x, offset.y, offset.z, sphere.w)};
			CAPTURE(degree);
			CAPTURE(where);
			CHECK((onPlanet > 0.f) == (onFlat > 0.f));
			CHECK(onPlanet == doctest::Approx(onFlat).epsilon(1e-6));
		}
	}
}

TEST_CASE("frustum: the far plane far from the zero of the world") {
	glm::dvec3 const eye{6378137.0 + 302.5, 1234.5, -2345.6};
	glm::dvec3 const up{1.0, 0.0, 0.0};
	for (int degree = 0; degree < 360; degree += 3) {
		auto const viewAxes{axes(up, glm::dvec3{0.0, 0.0, 1.0}, degree * std::numbers::pi / 180.0)};
		cFrustum frustum;
		frustum.calculate(projection(), glm::lookAt(eye, eye + viewAxes.forward, up));
		CAPTURE(degree);
		// within the far end of the view and past it. the projection in float puts the far end a few metres off itself
		CHECK(frustum.sphere_inside(point(eye, viewAxes, {0.0, 0.0, farPlane - 20.0}), 1.f) > 0.f);
		CHECK(frustum.sphere_inside(point(eye, viewAxes, {0.0, 0.0, farPlane + 20.0}), 1.f) == 0.f);
		// the planes in world coordinates, as the culling of the gpu moves them to the camera
		auto const &farSide{frustum.planes()[4]};
		auto const ahead{point(eye, viewAxes, {0.0, 0.0, 1000.0})};
		CHECK(farSide[0] * ahead.x + farSide[1] * ahead.y + farSide[2] * ahead.z + farSide[3] == doctest::Approx(farPlane - 1000.0).epsilon(1e-2));
	}
}
