// characterisation of the matrix stacks which stand in for those of the old opengl (rendering/openglmatrixstack.h), and of the
// tests of a frustum made of them (rendering/frustum.h)

#include "stdafx.h"
#include "doctest.h"

#include "rendering/frustum.h"

#include <array>
#include <numbers>

namespace {

bool alike(glm::mat4 const &Left, glm::mat4 const &Right) {
	for (int column = 0; column < 4; ++column)
		if (glm::length(Left[column] - Right[column]) > 1e-5f)
			return false;
	return true;
}

glm::vec3 moved(opengl_matrices const &Matrices, glm::vec3 const &Point) {
	return glm::vec3{Matrices.data(GL_MODELVIEW) * glm::vec4{Point, 1.f}};
}

// a view from the zero along -z, 90 degrees high and wide, from 1 m to 100 m
cFrustum view() {
	cFrustum frustum;
	frustum.calculate(glm::perspective(std::numbers::pi_v<float> * 0.5f, 1.f, 1.f, 100.f), glm::mat4{1.f});
	return frustum;
}

} // namespace

TEST_CASE("matrix stack: each mode has a stack of its own, the projection is the one at the start") {
	opengl_matrices matrices;
	matrices.translate(1.f, 2.f, 3.f);
	auto const shifted{glm::translate(glm::mat4{1.f}, glm::vec3{1.f, 2.f, 3.f})};
	CHECK(matrices.data(GL_PROJECTION) == shifted);
	CHECK(matrices.data() == shifted);
	CHECK(matrices.data(GL_MODELVIEW) == glm::mat4{1.f});
	matrices.mode(GL_MODELVIEW);
	CHECK(matrices.data() == glm::mat4{1.f});
	matrices.mode(0x1234); // not a mode: the current one stays
	matrices.scale(2.f, 2.f, 2.f);
	CHECK(matrices.data(GL_MODELVIEW) == glm::scale(glm::mat4{1.f}, glm::vec3{2.f}));
	matrices.mode(GL_TEXTURE);
	CHECK(matrices.data() == glm::mat4{1.f});
	CHECK(matrices.data(GL_PROJECTION) == shifted);
}

TEST_CASE("matrix stack: what was pushed comes back, the last one can't be popped") {
	opengl_matrices matrices;
	matrices.mode(GL_MODELVIEW);
	matrices.translate(1.f, 0.f, 0.f);
	matrices.push_matrix();
	matrices.translate(0.f, 5.f, 0.f);
	CHECK(moved(matrices, {}) == glm::vec3{1.f, 5.f, 0.f});
	matrices.push_matrix();
	matrices.load_identity();
	CHECK(moved(matrices, {}) == glm::vec3{0.f});
	matrices.pop_matrix();
	matrices.pop_matrix();
	CHECK(moved(matrices, {}) == glm::vec3{1.f, 0.f, 0.f});
	matrices.pop_matrix();
	matrices.pop_matrix();
	CHECK(moved(matrices, {}) == glm::vec3{1.f, 0.f, 0.f});
	// deeper than the room made for it at the start
	for (int depth = 0; depth < 1000; ++depth)
	{
		matrices.push_matrix();
		matrices.translate(1.0, 0.0, 0.0);
	}
	CHECK(moved(matrices, {}) == glm::vec3{1001.f, 0.f, 0.f});
	for (int depth = 0; depth < 1000; ++depth)
		matrices.pop_matrix();
	CHECK(moved(matrices, {}) == glm::vec3{1.f, 0.f, 0.f});
}

TEST_CASE("matrix stack: the last transformation given is the first done, the angles are in degrees") {
	opengl_matrices matrices;
	matrices.mode(GL_MODELVIEW);
	matrices.translate(10.0, 0.0, 0.0);
	matrices.rotate(90.0, 0.0, 1.0, 0.0); // x to -z
	matrices.scale(2.0, 1.0, 1.0);
	CHECK(glm::length(moved(matrices, {1.f, 1.f, 0.f}) - glm::vec3{10.f, 1.f, -2.f}) < 1e-5f);

	std::array<double, 16> const shift{1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 7.0, 8.0, 9.0, 1.0};
	matrices.load_matrix(shift.data());
	CHECK(moved(matrices, {}) == glm::vec3{7.f, 8.f, 9.f});
	matrices.multiply(shift.data());
	CHECK(moved(matrices, {}) == glm::vec3{14.f, 16.f, 18.f});
	CHECK(matrices.data_array(GL_MODELVIEW)[12] == 14.f);
}

TEST_CASE("matrix stack: the projections and the camera are put onto what is there") {
	opengl_matrices matrices;
	matrices.ortho(-2.0, 2.0, -1.0, 1.0, 0.0, 10.0);
	CHECK(alike(matrices.data(), glm::ortho(-2.f, 2.f, -1.f, 1.f, 0.f, 10.f)));
	matrices.load_identity();
	matrices.perspective(90.0, 1.0, 1.0, 100.0);
	CHECK(alike(matrices.data(), glm::perspective(std::numbers::pi_v<float> * 0.5f, 1.f, 1.f, 100.f)));
	matrices.mode(GL_MODELVIEW);
	matrices.scale(2.f, 2.f, 2.f);
	matrices.look_at({5.f, 0.f, 0.f}, {5.f, 0.f, -1.f}, {0.f, 1.f, 0.f});
	CHECK(glm::length(moved(matrices, {6.f, 1.f, -3.f}) - glm::vec3{2.f, 2.f, -6.f}) < 1e-5f);
}

TEST_CASE("frustum: made of the current matrices of the stacks") {
	OpenGLMatrices.mode(GL_PROJECTION);
	OpenGLMatrices.push_matrix();
	OpenGLMatrices.load_identity();
	OpenGLMatrices.perspective(90.0, 1.0, 1.0, 100.0);
	OpenGLMatrices.mode(GL_MODELVIEW);
	OpenGLMatrices.push_matrix();
	OpenGLMatrices.load_identity();
	OpenGLMatrices.translate(-50.0, 0.0, 0.0); // the camera at x = 50
	cFrustum frustum;
	frustum.calculate();
	OpenGLMatrices.pop_matrix();
	OpenGLMatrices.mode(GL_PROJECTION);
	OpenGLMatrices.pop_matrix();
	CHECK(frustum.point_inside(50.f, 0.f, -10.f));
	CHECK_FALSE(frustum.point_inside(0.f, 0.f, -10.f));
}

TEST_CASE("frustum: points, spheres and cubes at its sides") {
	auto const frustum{view()};
	CHECK(frustum.point_inside(0.f, 0.f, -50.f));
	CHECK(frustum.point_inside(9.9f, -9.9f, -10.f));
	CHECK_FALSE(frustum.point_inside(10.1f, 0.f, -10.f));
	CHECK_FALSE(frustum.point_inside(0.f, 10.1f, -10.f));
	CHECK_FALSE(frustum.point_inside(0.f, 0.f, -0.9f));
	CHECK_FALSE(frustum.point_inside(0.f, 0.f, -101.f));
	CHECK_FALSE(frustum.point_inside(0.f, 0.f, 50.f));

	// how far the farthest point of the sphere is from the near plane
	CHECK(frustum.sphere_inside(glm::vec3{0.f, 0.f, -50.f}, 2.f) == doctest::Approx(51.f));
	// 2 m to the side of the edge of the view at 10 m: 1.41 m from its plane
	CHECK(frustum.sphere_inside(glm::vec3{12.f, 0.f, -10.f}, 1.5f) == doctest::Approx(10.5f));
	CHECK(frustum.sphere_inside(glm::vec3{12.f, 0.f, -10.f}, 1.4f) == 0.f);
	CHECK(frustum.sphere_inside(glm::vec3{0.f, 0.f, 1.f}, 1.9f) == 0.f);
	CHECK(frustum.sphere_inside(glm::vec3{0.f, 0.f, 1.f}, 2.1f) == doctest::Approx(0.1f).epsilon(1e-3));

	CHECK(frustum.cube_inside(12.f, 0.f, -10.f, 1.1f)); // its corner 10.9 m to the side is 11.1 m ahead
	CHECK_FALSE(frustum.cube_inside(12.f, 0.f, -10.f, 0.9f));
	CHECK(frustum.cube_inside(0.f, 0.f, 0.f, 1000.f)); // the whole of the view is within it
}

TEST_CASE("frustum: the sides along the light leave out more, until it is made anew") {
	auto frustum{view()};
	glm::vec3 const right{5.f, 0.f, -10.f};
	CHECK(frustum.sides().empty());
	// everything over x = 0 out, but for what reaches over it
	std::array<glm::vec4, 1> const side{glm::vec4{-1.f, 0.f, 0.f, 0.f}};
	frustum.set_sides(side);
	CHECK(frustum.sides().size() == 1);
	CHECK(frustum.sphere_inside(right, 5.f) == 0.f);
	CHECK(frustum.sphere_inside(right, 5.1f) == doctest::Approx(14.1f));
	CHECK(frustum.point_inside(right)); // the points and the cubes don't go by them
	CHECK(frustum.cube_inside(right, 0.1f));

	std::array<glm::vec4, 10> const many{};
	frustum.set_sides(many);
	CHECK(frustum.sides().size() == cFrustum::max_sides);
	frustum = view();
	frustum.set_sides(side);
	frustum.calculate(glm::perspective(std::numbers::pi_v<float> * 0.5f, 1.f, 1.f, 100.f), glm::mat4{1.f});
	CHECK(frustum.sides().empty());
	CHECK(frustum.sphere_inside(right, 0.1f) > 0.f);
}
