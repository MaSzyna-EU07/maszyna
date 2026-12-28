#include "stdafx.h"
#include "doctest.h"
#include "light_stubs.h"

#include "rendering/common/drawdistance.h"
#include "utilities/Globals.h"

// the draw ranges following the frame rate (gfx::AdjustDistanceFactor())

TEST_CASE("draw distance: with a target it goes down below it and up above it, within its bounds") {
	test::setting const target{Global.targetfps, 60.f};
	test::setting const most{Global.gfx_distance_factor_max, 2.f};
	test::setting const factor{Global.fDistanceFactor, 1.f};
	gfx::AdjustDistanceFactor(40.f);
	CHECK(Global.fDistanceFactor == doctest::Approx(0.95f));
	gfx::AdjustDistanceFactor(80.f);
	CHECK(Global.fDistanceFactor == doctest::Approx(1.f));
	for (int second = 0; second < 100; ++second)
		gfx::AdjustDistanceFactor(200.f);
	CHECK(Global.fDistanceFactor == 2.f);
	for (int second = 0; second < 100; ++second)
		gfx::AdjustDistanceFactor(10.f);
	CHECK(Global.fDistanceFactor == 0.5f);
}

TEST_CASE("draw distance: the older settings leave it alone within the deviation") {
	test::setting const target{Global.targetfps, 0.f};
	test::setting const average{Global.fFpsAverage, 50.f};
	test::setting const deviation{Global.fFpsDeviation, 5.f};
	test::setting const most{Global.gfx_distance_factor_max, 4.f};
	test::setting const factor{Global.fDistanceFactor, 2.f};
	gfx::AdjustDistanceFactor(52.f);
	CHECK(Global.fDistanceFactor == 2.f);
	gfx::AdjustDistanceFactor(40.f);
	CHECK(Global.fDistanceFactor == doctest::Approx(1.95f));
	for (int second = 0; second < 100; ++second)
		gfx::AdjustDistanceFactor(100.f);
	CHECK(Global.fDistanceFactor == 3.f);
}
