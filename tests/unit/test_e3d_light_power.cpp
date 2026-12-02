#include "stdafx.h"
#include "doctest.h"
#include "model/e3dlightpower.h"

// the power of the light points of e3d files without the slot of its own for it (model/e3dlightpower.h): the slot of the former
// diffuse multiplier holds it, and the colour is divided by it only where it can have been multiplied by it

TEST_CASE("e3d light power: a file older than both slots keeps its colour at full power") {
	auto const legacy{e3d::LegacyLightPowerOf(0.f, 1.f, 0.f, 0.f)};
	CHECK(legacy.power == doctest::Approx(1.f));
	CHECK_FALSE(legacy.colourHoldsPower);
}

TEST_CASE("e3d light power: a colour multiplied by the power below 1 is divided by it") {
	// the nvrenderer converted a red lamp of HotspotPower 7: the colour 1 0 0 became 0.07 0 0
	auto const legacy{e3d::LegacyLightPowerOf(0.07f, 1.f * 0.07f, 0.f, 0.f)};
	CHECK(legacy.power == doctest::Approx(0.07f));
	CHECK(legacy.colourHoldsPower);
}

TEST_CASE("e3d light power: a colour left as the t3d gave it isn't divided by a power below 1") {
	// the lamps of the desk of the EP09 (HotspotPower 0.1): the colour 1 0 0 with 0.001 in the slot, a thousand times too
	// bright when divided
	auto const desk{e3d::LegacyLightPowerOf(0.001f, 1.f, 0.f, 0.f)};
	CHECK(desk.power == doctest::Approx(0.001f));
	CHECK_FALSE(desk.colourHoldsPower);
	// the lamp of the cab (HotspotPower 7) of the same file
	auto const cab{e3d::LegacyLightPowerOf(0.07f, 1.f, 0.9647f, 0.9301f)};
	CHECK(cab.power == doctest::Approx(0.07f));
	CHECK_FALSE(cab.colourHoldsPower);
}

TEST_CASE("e3d light power: with a power of 1 or more the colour is divided, as before") {
	// a multiplied colour and one left as it was can't be told apart there: both are divided, as the files were read before
	CHECK(e3d::LegacyLightPowerOf(1.f, 1.f, 1.f, 1.f).colourHoldsPower);
	CHECK(e3d::LegacyLightPowerOf(5.f, 0.5f, 1.f, 0.2f).colourHoldsPower);
	CHECK(e3d::LegacyLightPowerOf(5.f, 5.f, 2.5f, 0.f).colourHoldsPower);
}
