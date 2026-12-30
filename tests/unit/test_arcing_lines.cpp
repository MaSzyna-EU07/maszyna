#include "stdafx.h"
#include "doctest.h"

#include "light_stubs.h"
#include "rendering/common/arcinglines.h"

// the lines the arcing of the pantographs is drawn with (gfx::ArcingLines)

TEST_CASE("arcing lines: the sparks go into the groups by their heat, the hottest first") {
	CHECK(gfx::SparkGroup(1.f) == 0);
	CHECK(gfx::SparkGroup(0.8f) == 0);
	CHECK(gfx::SparkGroup(0.6f) == 1);
	CHECK(gfx::SparkGroup(0.4f) == 2);
	CHECK(gfx::SparkGroup(0.2f) == 3);
	// the coldest, and what goes out of the range
	CHECK(gfx::SparkGroup(0.f) == 3);
	CHECK(gfx::SparkGroup(-1.f) == 3);
	CHECK(gfx::SparkGroup(2.f) == 0);
}

TEST_CASE("arcing lines: the streak of a spark is its way in the last step, relative to the origin") {
	glm::dvec3 const origin{100000.0, 200.0, -50000.0};
	catenary_arcing::spark spark;
	spark.position = origin + glm::dvec3{3.0, 5.0, 1.0};
	spark.previous = origin + glm::dvec3{2.5, 5.0, 1.0};
	gfx::vertex_array vertices;
	gfx::AddSpark(vertices, spark, origin);
	REQUIRE(vertices.size() == 2);
	CHECK(vertices[0].position.x == doctest::Approx(2.5f));
	CHECK(vertices[1].position.x == doctest::Approx(3.f));
	CHECK(vertices[1].position.y == doctest::Approx(5.f));
}

TEST_CASE("arcing lines: a slow spark has a streak of 3 cm behind it, one standing still below it") {
	catenary_arcing::spark spark;
	spark.velocity = glm::vec3{0.f, 0.f, 0.5f};
	gfx::vertex_array vertices;
	gfx::AddSpark(vertices, spark, glm::dvec3{0.0});
	spark.velocity = glm::vec3{0.f};
	gfx::AddSpark(vertices, spark, glm::dvec3{0.0});
	REQUIRE(vertices.size() == 4);
	CHECK(vertices[0].position.z == doctest::Approx(-gfx::shortestStreak));
	CHECK(vertices[1].position.z == doctest::Approx(0.f));
	CHECK(vertices[2].position.y == doctest::Approx(-gfx::shortestStreak));
}

TEST_CASE("arcing lines: the core of an arc is five zigzags of four lines from the point of the contact") {
	catenary_arcing::arc arc;
	arc.position = glm::dvec3{10.0, 5.0, 0.0};
	gfx::vertex_array vertices;
	float const reach{0.3f};
	gfx::AddArc(vertices, arc, glm::dvec3{0.0}, reach);
	REQUIRE(vertices.size() == 5 * 4 * 2);
	for (std::size_t line = 0; line < vertices.size(); line += 2)
	{
		// a zigzag starts at the contact, each line of it where the one before ended
		auto const start{(line % 8 == 0) ? glm::vec3{arc.position} : vertices[line - 1].position};
		CHECK(vertices[line].position == start);
		auto const way{glm::abs(vertices[line + 1].position - vertices[line].position)};
		CHECK(glm::max(way.x, glm::max(way.y, way.z)) <= reach * 0.5f + 1e-5f);
	}
}

TEST_CASE("arcing lines: the lines stay as they are for another camera until the simulation moves them on") {
	test::catenary_sparks().clear();
	test::catenary_arcs().clear();
	gfx::ArcingLines lines;
	CHECK_FALSE(lines.Update(glm::dvec3{0.0}));

	glm::dvec3 const first{1000.0, 10.0, 0.0};
	glm::dvec3 const second{1500.0, 40.0, -300.0};
	catenary_arcing::arc arc;
	arc.position = first + glm::dvec3{0.0, 5.0, 0.0};
	test::catenary_arcs().push_back(arc);
	++test::catenary_revision();
	REQUIRE(lines.Update(first));
	CHECK(lines.Origin() == first);
	auto const drawn{lines.Vertices(gfx::sparkHeats)};
	REQUIRE(false == drawn.empty());
	auto const start{drawn.front().position};
	CHECK(start == glm::vec3{0.f, 5.f, 0.f});

	// another view of the frame, or an editor whose camera goes on: the lines and their origin still belong together
	REQUIRE(lines.Update(second));
	CHECK(lines.Origin() == first);
	CHECK(lines.Vertices(gfx::sparkHeats).front().position == start);

	++test::catenary_revision();
	REQUIRE(lines.Update(second));
	CHECK(lines.Origin() == second);
	CHECK(glm::dvec3{lines.Vertices(gfx::sparkHeats).front().position} + second == arc.position);
	test::catenary_arcs().clear();
}
