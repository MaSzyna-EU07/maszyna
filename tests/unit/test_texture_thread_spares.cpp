#include "stdafx.h"
#include "doctest.h"

#include "model/Texture.h"

#include <set>
#include <utility>

namespace {

texture_thread_upload texture(GLuint const Id) {
	texture_thread_upload result;
	result.id = Id;
	return result;
}

} // namespace

TEST_CASE("texture spares: the images of a script screen go around a few textures") {
	texture_thread_spares spares;
	std::set<GLuint> made;
	GLuint shown{0};
	for (auto image = 0; image < 1000; ++image) {
		CAPTURE(image);
		auto const spare{spares.Take()};
		auto const drawn{spare.has_value() ? spare->id : static_cast<GLuint>(made.size() + 1)};
		made.insert(drawn);
		// never the texture shown
		CHECK(drawn != shown);
		if (shown != 0)
			spares.Add(texture(shown));
		shown = drawn;
	}
	CHECK(made.size() == 3);
}

TEST_CASE("texture spares: the images the drawing thread doesn't take in time make no new textures either") {
	texture_thread_spares spares;
	std::set<GLuint> made;
	GLuint shown{0};
	GLuint waiting{0};
	for (auto image = 0; image < 1000; ++image) {
		CAPTURE(image);
		auto const spare{spares.Take()};
		auto const drawn{spare.has_value() ? spare->id : static_cast<GLuint>(made.size() + 1)};
		made.insert(drawn);
		CHECK(drawn != shown);
		CHECK(drawn != waiting);
		if (waiting != 0)
			spares.Add(texture(waiting));
		waiting = drawn;
		// two images of three are taken
		if (image % 3 != 0) {
			if (shown != 0)
				spares.Add(texture(shown));
			shown = std::exchange(waiting, 0);
		}
	}
	CHECK(made.size() <= 4);
}

TEST_CASE("texture spares: the last texture put away isn't given out until another one follows") {
	texture_thread_spares spares;
	CHECK_FALSE(spares.Take().has_value());
	spares.Add(texture(1));
	CHECK_FALSE(spares.Take().has_value());
	spares.Add(texture(2));
	auto const oldest{spares.Take()};
	REQUIRE(oldest.has_value());
	CHECK(oldest->id == 1);
	CHECK_FALSE(spares.Take().has_value());
	CHECK(spares.TakeAll().size() == 1);
	CHECK(spares.TakeAll().empty());
}
