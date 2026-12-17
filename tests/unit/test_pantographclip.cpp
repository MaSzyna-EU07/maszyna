#include "stdafx.h"

#include "doctest.h"

#include "vehicle/pantographclip.h"

#include <limits>

// a pantograph of MinH 0.38 and MaxH 2.4, folded with its strip at 0.38, under a wire at 1.4
TEST_CASE("pantograph clip: folded at the start of the clip, MaxH at its end")
{
	PantographClip clip{0, 0.38, 2.4};
	CHECK(clip.Share(0.38, 0.38, 0.38) == doctest::Approx(0.f));
	CHECK(clip.Share(2.4, 2.4, 0.38) == doctest::Approx(1.f));
	CHECK(clip.MaxHeight() == doctest::Approx(2.4));
}

TEST_CASE("pantograph clip: eased on the way up, meeting the wire where the clip has it")
{
	PantographClip clip{0, 0.38, 2.4};
	auto const atWire{(1.4 - 0.38) / (2.4 - 0.38)};
	// a quarter of the way: less than the linear share, the start eased
	auto const quarter{clip.Share(0.38 + 0.25 * (1.4 - 0.38), 1.4, 0.38)};
	CHECK(quarter < doctest::Approx(0.25 * atWire));
	CHECK(quarter > 0.f);
	// half way: the ease is symmetric
	CHECK(clip.Share(0.38 + 0.5 * (1.4 - 0.38), 1.4, 0.38) == doctest::Approx(0.5 * atWire));
	// at the wire: the linear share, no jump
	CHECK(clip.Share(1.4, 1.4, 0.38) == doctest::Approx(atWire));
}

TEST_CASE("pantograph clip: after touching the wire it follows the height over the whole clip")
{
	PantographClip clip{0, 0.38, 2.4};
	clip.Share(1.4, 1.4, 0.38);
	// the wire goes up and the strip follows it: linear, no ease
	CHECK(clip.Share(1.6, 1.9, 0.38) == doctest::Approx((1.6 - 0.38) / (2.4 - 0.38)));
	// lowered: linear on the way down too
	CHECK(clip.Share(0.9, 0.9, 0.38) == doctest::Approx((0.9 - 0.38) / (2.4 - 0.38)));
	CHECK(clip.Share(0.5, 1.4, 0.38) == doctest::Approx((0.5 - 0.38) / (2.4 - 0.38)));
}

TEST_CASE("pantograph clip: folded again, the next raise eases again")
{
	PantographClip clip{0, 0.38, 2.4};
	clip.Share(1.4, 1.4, 0.38);
	CHECK(clip.Share(0.38, 1.4, 0.38) == doctest::Approx(0.f));
	auto const atWire{(1.4 - 0.38) / (2.4 - 0.38)};
	CHECK(clip.Share(0.38 + 0.25 * (1.4 - 0.38), 1.4, 0.38) < doctest::Approx(0.25 * atWire));
}

TEST_CASE("pantograph clip: kept within the clip")
{
	PantographClip clip{0, 0.38, 2.4};
	// the arms reaching a wire above MaxH: the clip held at its end
	CHECK(clip.Share(2.6, 2.6, 0.38) == doctest::Approx(1.f));
	// a broken pantograph (a negative height): the clip held at its start
	CHECK(clip.Share(-1.0, 1.4, 0.38) == doctest::Approx(0.f));
}

TEST_CASE("pantograph clip: folded when the arms give no height")
{
	// a model without its upper arm: the length of 0 makes the height of the strip not a number
	constexpr auto none{std::numeric_limits<double>::quiet_NaN()};
	PantographClip clip{0, 0.38, 2.4};
	CHECK(clip.Share(none, 1.4, 0.38) == 0.f);
	CHECK(clip.Share(0.9, none, 0.38) == 0.f);
	CHECK(clip.Share(0.9, 1.4, none) == 0.f);
	// after a contact with the wire too
	clip.Share(1.4, 1.4, 0.38);
	CHECK(clip.Share(none, 1.4, 0.38) == 0.f);
}
