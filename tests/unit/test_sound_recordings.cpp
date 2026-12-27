#include "stdafx.h"
#include "doctest.h"

#include "audio/soundrecordings.h"

#include <array>
#include <cstddef>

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
