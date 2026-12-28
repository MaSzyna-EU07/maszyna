#include "stdafx.h"
#include "doctest.h"
#include "light_stubs.h"

#include "rendering/common/passcamera.h"
#include "rendering/common/passprojection.h"
#include "rendering/common/suncascades.h"
#include "rendering/openglcamera.h"
#include "utilities/Globals.h"

#include <array>
#include <bit>
#include <vector>

// the projections, the cameras and the cascades of the sun shadows the passes of both renderers draw with (rendering/common/
// passprojection.cpp, passcamera.cpp, suncascades.cpp)

namespace {

// a point of a view as the depth test and the shaders get it: x, y -1..1, z the depth
glm::vec3 projected(glm::mat4 const &Projection, glm::vec3 const &Point) {
	auto const clip{Projection * glm::vec4{Point, 1.f}};
	return glm::vec3{clip} / clip.w;
}

float const fov{glm::radians(60.f)};

// a camera looking along -z, with the corners of its view up to Far
opengl_camera view_to(glm::dvec3 const &Position, float const Near, float const Far) {
	opengl_camera camera;
	glm::mat4 frustum;
	camera.position() = Position;
	camera.projection() = gfx::PerspectiveProjection(gfx::WindowScreen({1600, 900}, fov), Near, Far, frustum);
	camera.modelview() = glm::mat4{1.f};
	camera.update_frustum(frustum, glm::dmat4{1.0});
	return camera;
}

// the camera of the next cascade of Cascades, for a view from Place
opengl_camera next_cascade(gfx::SunCascades &Cascades, glm::dvec3 const &Place) {
	auto view{view_to(Place, 12.f, 60.f)};
	auto receivers{view_to(Place, 0.1f, 63.f)};
	gfx::CascadeSlice slice;
	slice.Add(view, receivers);
	auto const cascade{Cascades.SetUp(slice, glm::normalize(glm::vec3{0.4f, -1.f, 0.3f}), 48.f, 2048.f)};
	opengl_camera camera;
	camera.position() = cascade.position;
	camera.projection() = cascade.projection;
	camera.modelview() = glm::mat4{cascade.modelview};
	camera.update_frustum(cascade.frustum, cascade.modelview);
	camera.set_frustum_sides(cascade.sides);
	return camera;
}

} // namespace

TEST_CASE("pass projection: the depth goes from 1 at the near plane to 0 far away, the distance is near / depth") {
	glm::mat4 frustum;
	auto const projection{gfx::PerspectiveProjection(gfx::WindowScreen({1600, 900}, fov), 0.5f, 2000.f, frustum)};
	CHECK(projected(projection, {0.f, 0.f, -0.5f}).z == doctest::Approx(1.f));
	CHECK(projected(projection, {0.f, 0.f, -50.f}).z == doctest::Approx(0.01f));
	CHECK(projected(projection, {0.f, 0.f, -1.0e7f}).z == doctest::Approx(0.f).epsilon(1e-6));
	CHECK(gfx::DepthGivesDistance(projection));
	// the top of the window at the half of the field of view, its side farther by the proportions
	CHECK(projected(projection, {0.f, 10.f * std::tan(fov / 2.f), -10.f}).y == doctest::Approx(1.f));
	CHECK(projected(projection, {10.f * std::tan(fov / 2.f) * 16.f / 9.f, 0.f, -10.f}).x == doctest::Approx(1.f));
	// the one for the frustum ends at its far plane, with the usual depth
	CHECK(projected(frustum, {0.f, 0.f, -0.5f}).z == doctest::Approx(-1.f));
	CHECK(projected(frustum, {0.f, 0.f, -2000.f}).z == doctest::Approx(1.f));
}

TEST_CASE("pass projection: straight ahead it's the one through the screen of the window") {
	glm::mat4 frustum;
	auto const screen{gfx::PerspectiveProjection(gfx::WindowScreen({900, 900}, fov), 0.5f, 2000.f, frustum)};
	auto const ahead{gfx::PerspectiveProjection(fov, 1.f, 0.5f)};
	glm::vec3 const point{3.f, -2.f, -17.f};
	auto const a{projected(screen, point)};
	auto const b{projected(ahead, point)};
	CHECK(a.x == doctest::Approx(b.x));
	CHECK(a.y == doctest::Approx(b.y));
	CHECK(a.z == doctest::Approx(b.z));
}

TEST_CASE("pass projection: a minimised window has a projection without NaN") {
	glm::mat4 frustum;
	auto const projection{gfx::PerspectiveProjection(gfx::WindowScreen({0, 0}, fov), 0.5f, 2000.f, frustum)};
	for (int column = 0; column < 4; ++column) {
		CHECK_FALSE(glm::any(glm::isnan(projection[column])));
		CHECK_FALSE(glm::any(glm::isnan(frustum[column])));
	}
}

TEST_CASE("pass projection: the orthographic view of the editor is for its main viewport only") {
	test::setting<bool> const editor{EditorModeFlag, true};
	test::setting<bool> const ortho{Global.EditorOrtho, true};
	test::setting const extent{Global.EditorOrthoExtent, 100.f};
	test::setting<glm::ivec2> const window{Global.window_size, glm::ivec2{1000, 500}};
	glm::mat4 projection{2.f};
	glm::mat4 frustum{2.f};
	gfx::EditorOrthoProjection(false, 1000.f, projection, frustum);
	CHECK(projection == glm::mat4{2.f});
	gfx::EditorOrthoProjection(true, 1000.f, projection, frustum);
	CHECK(projected(projection, {200.f, 100.f, 0.f}).x == doctest::Approx(1.f));
	CHECK(projected(projection, {200.f, 100.f, 0.f}).y == doctest::Approx(1.f));
	CHECK(projected(projection, {0.f, 0.f, -1000.f}).z == doctest::Approx(0.f));
	CHECK(projected(projection, {0.f, 0.f, 1000.f}).z == doctest::Approx(1.f));
	CHECK_FALSE(gfx::DepthGivesDistance(projection));
}

TEST_CASE("pass projection: a point seen by the camera falls on the shadow map where the light sees it") {
	auto const turn{glm::rotate(glm::mat4{1.f}, 0.7f, glm::normalize(glm::vec3{0.2f, 1.f, 0.1f}))};
	opengl_camera camera;
	camera.position() = {600000.0, 120.0, -300000.0};
	camera.modelview() = turn;
	glm::dvec3 const light{600010.0, 150.0, -300020.0};
	glm::mat3 const lightrotation{glm::lookAt(glm::vec3{0.f}, glm::vec3{-1.f, -3.f, 2.f}, glm::vec3{0.f, 1.f, 0.f})};
	auto const lightprojection{gfx::OrthoProjection(-50.f, 50.f, -50.f, 50.f, -100.f, 100.f)};
	auto const matrix{gfx::ShadowMapMatrix(lightprojection, lightrotation, light, camera)};
	glm::dvec3 const point{600004.0, 121.0, -300010.0};
	auto const seen{glm::mat3{turn} * glm::vec3{point - camera.position()}};
	auto const onmap{projected(matrix, seen)};
	auto const expected{projected(lightprojection, lightrotation * glm::vec3{point - light})};
	CHECK(onmap.x == doctest::Approx(expected.x * 0.5f + 0.5f));
	CHECK(onmap.y == doctest::Approx(expected.y * 0.5f + 0.5f));
	CHECK(onmap.z == doctest::Approx(expected.z));
}

TEST_CASE("pass camera: a colour pass draws no farther than the fog hides, and 2 km at least") {
	test::setting const zoom{Global.ZoomFactor, 2.f};
	auto const clear{gfx::ColourRange(5000.f, 10000.f, 0.f, 1.f)};
	CHECK(clear.range == 5000.f);
	CHECK(clear.farplane == 5000.f);
	CHECK(clear.nearplane == doctest::Approx(0.2f));
	CHECK(gfx::ColourRange(5000.f, 1500.f, 0.f, 1.f).range == 3000.f);
	CHECK(gfx::ColourRange(5000.f, 100.f, 0.f, 1.f).range == 2000.f);
	// a slice of the view: in metres, or in shares
	auto const slice{gfx::ColourRange(5000.f, 10000.f, 12.f, 60.f)};
	CHECK(slice.nearplane == 12.f);
	CHECK(slice.farplane == 60.f);
	auto const share{gfx::ColourRange(5000.f, 10000.f, 0.5f, 0.1f)};
	CHECK(share.farplane == doctest::Approx(500.f));
	CHECK(share.nearplane == doctest::Approx(250.f));
}

TEST_CASE("pass camera: the faces of the environment map look along the axes from the place the update began at") {
	std::array<glm::vec3, 6> const directions{{{1.f, 0.f, 0.f}, {-1.f, 0.f, 0.f}, {0.f, 1.f, 0.f}, {0.f, -1.f, 0.f}, {0.f, 0.f, 1.f}, {0.f, 0.f, -1.f}}};
	glm::dvec3 const place{1000.0, 20.0, -3000.0};
	for (int face = 0; face < 6; ++face) {
		CAPTURE(face);
		opengl_camera camera;
		glm::dmat4 view{1.0};
		glm::mat4 frustum;
		gfx::SetReflectionFace(camera, view, frustum, face, place, 1000.f);
		CHECK(camera.position() == place);
		auto const ahead{glm::vec3{view * glm::dvec4{place + glm::dvec3{directions[static_cast<std::size_t>(face)]}, 1.0}}};
		CHECK(ahead.z == doctest::Approx(-1.f));
		// 90 degrees across
		CHECK(projected(camera.projection(), {10.f, 0.f, -10.f}).x == doctest::Approx(1.f));
	}
}

TEST_CASE("sun cascades: the map holds the slice of the view, with whole texels where the light looks") {
	glm::dvec3 const place{600000.0, 120.0, -300000.0};
	auto view{view_to(place, 12.f, 60.f)};
	auto receivers{view_to(place, 0.1f, 63.f)};
	gfx::CascadeSlice slice;
	slice.Add(view, receivers);
	CHECK(slice.Camera() == place);
	auto const points{slice.points};
	gfx::SunCascades cascades;
	auto const sun{glm::normalize(glm::vec3{0.4f, -1.f, 0.3f})};
	auto const cascade{cascades.SetUp(slice, sun, 48.f, 2048.f)};
	for (auto const &point : points) {
		// around the camera of the view, the cascade is drawn around its own
		auto const seen{glm::mat3{cascade.modelview} * (glm::vec3{point} + glm::vec3{place - cascade.position})};
		auto const onmap{projected(cascade.projection, seen)};
		CHECK(std::abs(onmap.x) <= 1.001f);
		CHECK(std::abs(onmap.y) <= 1.001f);
		CHECK(onmap.z > 0.f);
		CHECK(onmap.z < 1.f);
	}
	CHECK_FALSE(cascade.sides.empty());
}

TEST_CASE("sun cascades: a far one keeps its map while it holds the slice, the nearest one never") {
	test::setting const interval{Global.gfx_shadow_cascade_interval, 3};
	gfx::SunCascades cascades;
	cascades.Begin({0.f, 12.f, 60.f, 150.f}, glm::dvec3{0.0}, {});
	auto const drawn{next_cascade(cascades, glm::dvec3{0.0})};
	// nothing drawn yet
	CHECK_FALSE(cascades.Keeps(1, 10, drawn));
	// the frames after it, one of which is its turn
	auto const kept{[&cascades, &drawn](std::size_t const Cascade, glm::dvec3 const &Place) {
		cascades.Drawn(Cascade, 10, true);
		int count{0};
		for (unsigned int frame = 11; frame <= 12; ++frame) {
			next_cascade(cascades, Place);
			count += (cascades.Keeps(Cascade, frame, drawn) ? 1 : 0);
		}
		next_cascade(cascades, glm::dvec3{0.0});
		return count;
	}};
	CHECK(kept(1, glm::dvec3{0.0}) > 0);
	CHECK(kept(0, glm::dvec3{0.0}) == 0);
	// the view moved out of the map
	CHECK(kept(1, glm::dvec3{100.0, 0.0, 0.0}) == 0);
	// a map without shadows, and one forgotten
	cascades.Drawn(1, 10, false);
	CHECK_FALSE(cascades.Keeps(1, 11, drawn));
	CHECK_FALSE(cascades.Keeps(1, 12, drawn));
	cascades.Drawn(1, 10, true);
	cascades.Forget();
	CHECK_FALSE(cascades.Keeps(1, 11, drawn));
	CHECK_FALSE(cascades.Keeps(1, 12, drawn));
	// the maps kept in a frame are those which weren't drawn
	cascades.Begin({0.f, 12.f, 60.f, 150.f}, glm::dvec3{0.0}, {});
	cascades.Drawn(0, 13, true);
	CHECK_FALSE(cascades.state.kept[0]);
	CHECK(cascades.state.kept[1]);
}

TEST_CASE("sun cascades: a map in parts is taken from its scenery where the vehicles are and were") {
	test::setting const interval{Global.gfx_shadow_cascade_interval, 2};
	CHECK_FALSE(gfx::SunCascades::InParts(0));
	CHECK(gfx::SunCascades::InParts(1));
	gfx::SunCascades cascades;
	cascades.Begin({0.f, 12.f, 60.f, 150.f}, glm::dvec3{0.0}, {});
	cascades.Drawn(1, 10, true);
	// the scenery drawn anew: all of the map
	auto const whole{cascades.Refresh(1, {{100, 200}, {10, 20}}, 2048)};
	CHECK(whole.corner == glm::ivec2{0});
	CHECK(whole.size == glm::ivec2{2048});
	// kept: from where the vehicles were to where they are
	cascades.Begin({0.f, 12.f, 60.f, 150.f}, glm::dvec3{2.0, 0.0, 0.0}, {});
	auto const moved{cascades.Refresh(1, {{130, 190}, {10, 20}}, 2048)};
	CHECK(moved.corner == glm::ivec2{100, 190});
	CHECK(moved.size == glm::ivec2{40, 30});
	// gone: the place they were at, and nothing after that
	CHECK(cascades.Refresh(1, {}, 2048).corner == glm::ivec2{130, 190});
	CHECK(cascades.Refresh(1, {}, 2048).Empty());
	// the casters are taken from as far out as the camera gets till the next turn
	CHECK(cascades.Reach() == doctest::Approx(5.f));
	cascades.Begin({0.f, 12.f, 60.f, 150.f}, glm::dvec3{500.0, 0.0, 0.0}, {});
	CHECK(cascades.Reach() == 0.f); // a jump
}

TEST_CASE("sun cascades: the place of a vehicle on the map") {
	// a map of 1000 texels 100 m across
	auto const light{glm::ortho(-50.f, 50.f, -50.f, 50.f, -100.f, 100.f)};
	auto const place{gfx::SphereArea(light, {10.03f, -20.02f, 0.f}, 5.f, 1000)};
	CHECK(place.corner == glm::ivec2{549, 248});
	CHECK(place.size == glm::ivec2{103, 103});
	// half out of the map, and out of it
	CHECK(gfx::SphereArea(light, {50.03f, 0.f, 0.f}, 5.f, 1000).size.x == 51);
	CHECK(gfx::SphereArea(light, {70.f, 0.f, 0.f}, 5.f, 1000).Empty());
}

TEST_CASE("sun cascades: the vehicles drawn over the kept scenery are those which moved when it was drawn") {
	// only their addresses count
	std::array<char, 2> places{};
	auto *first{std::bit_cast<TDynamicObject *>(&places[0])};
	auto *second{std::bit_cast<TDynamicObject *>(&places[1])};
	using vehicles = std::vector<TDynamicObject *>;
	gfx::SunCascades cascades;
	cascades.Begin({0.f, 12.f, 60.f, 150.f}, glm::dvec3{0.0}, {first});
	cascades.Drawn(1, 10, true);
	CHECK(cascades.Apart(1) == vehicles{first});
	CHECK(cascades.MovedOff(1).empty());
	// the first stopped, the second moved off
	cascades.Begin({0.f, 12.f, 60.f, 150.f}, glm::dvec3{0.0}, {second});
	CHECK(cascades.Apart(1) == vehicles{first});
	CHECK(cascades.MovedOff(1) == vehicles{second});
	cascades.Drawn(1, 11, true);
	CHECK(cascades.Apart(1) == vehicles{second});
	CHECK(cascades.MovedOff(1).empty());
}
