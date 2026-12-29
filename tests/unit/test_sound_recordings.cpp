#include "stdafx.h"
#include "doctest.h"

#include "audio/soundrecordings.h"

#include <array>
#include <cstddef>
#include <vector>

// the recording a playing of a sound given as a set gets (GE#501)

TEST_CASE("sound recordings: only a sound played once draws a recording for each playing") {
	constexpr bool looping{true};
	constexpr bool with_beginning{true};
	CHECK(sound_recordings::drawn_anew(3, false == looping, false == with_beginning));
	// an engine or a compressor keeps its voice
	CHECK_FALSE(sound_recordings::drawn_anew(3, looping, false == with_beginning));
	// the opening bookend goes over into the main sound
	CHECK_FALSE(sound_recordings::drawn_anew(3, false == looping, with_beginning));
	// nothing to draw from
	CHECK_FALSE(sound_recordings::drawn_anew(1, false == looping, false == with_beginning));
	CHECK_FALSE(sound_recordings::drawn_anew(0, false == looping, false == with_beginning));
}

TEST_CASE("sound recordings: every recording of a set comes up equally often, none from outside of it") {
	std::array<int, 3> drawn{};
	for (int number{0}; number < 300; ++number) {
		auto const index{sound_recordings::index(drawn.size(), (number + 0.5) / 300.0)};
		REQUIRE(index < drawn.size());
		++drawn[index];
	}
	CHECK(drawn == std::array<int, 3>{100, 100, 100});
	CHECK(sound_recordings::index(3, 0.0) == 0);
	CHECK(sound_recordings::index(3, 1.0) == 2);
}

TEST_CASE("sound recordings: chunks of a sample table given the same set get the same recording for the same number") {
	constexpr int missing{0};
	// the same three files in the orders two loads could draw them in
	auto const slow{sound_recordings::to_draw_from(std::vector{7, 5, 9}, missing)};
	auto const fast{sound_recordings::to_draw_from(std::vector{9, 7, 5}, missing)};
	REQUIRE(slow.size() == 3);
	CHECK(slow == fast);
}

TEST_CASE("sound recordings: a sample table draws only from the recordings which were found") {
	constexpr int missing{0};
	CHECK(sound_recordings::to_draw_from(std::vector{8, missing, 3}, missing) == std::vector{3, 8});
	// a file given twice comes up twice as often, as in soundmain:
	CHECK(sound_recordings::to_draw_from(std::vector{4, 6, 4}, missing) == std::vector{4, 4, 6});
	// no choice left
	CHECK(sound_recordings::to_draw_from(std::vector{8, missing}, missing).empty());
	CHECK(sound_recordings::to_draw_from(std::vector{8}, missing).empty());
	CHECK(sound_recordings::to_draw_from(std::vector<int>{}, missing).empty());
}
