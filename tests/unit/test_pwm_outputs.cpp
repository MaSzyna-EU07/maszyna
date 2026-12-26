#include "stdafx.h"
#include "doctest.h"

// the channels of the PoKeys55 the readings of the desk go out on (utilities/pwmoutputs.h), as the key pwm of eu07.ini sets them

#include "utilities/pwmoutputs.h"

#include <array>
#include <limits>
#include <span>

TEST_CASE("pwm: a reading goes out on the channel it's given")
{
	std::array<int, 7> channels{0, 1, 2, 3, 4, 5, 6};
	CHECK(set_pwm_channel(channels, 0, 6));
	CHECK(set_pwm_channel(channels, 6, 0));
	CHECK(channels == std::array<int, 7>{6, 1, 2, 3, 4, 5, 0});
}

TEST_CASE("pwm: a reading or a channel which isn't there changes nothing, in the channels or beside them")
{
	// the seven channels in the middle, what lies beside them in memory around
	std::array<int, 27> memory;
	memory.fill(-7);
	auto const channels{std::span{memory}.subspan(10, 7)};
	for (auto index{0}; index < 7; ++index)
		channels[index] = index;
	auto const before{memory};
	for (auto const number : {-1, -10, 7, 16, std::numeric_limits<int>::min(), std::numeric_limits<int>::max()})
	{
		CAPTURE(number);
		CHECK_FALSE(set_pwm_channel(channels, number, 3));
		CHECK_FALSE(set_pwm_channel(channels, 3, number));
		CHECK(memory == before);
	}
}
