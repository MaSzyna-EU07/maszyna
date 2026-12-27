#include "stdafx.h"
#include "doctest.h"

#include "physics/vehicletypes.h"
#include "vehicle/pantographsounds.h"

#include <algorithm>
#include <array>
#include <vector>

// where the pantographs of a vehicle sound and which of them do (GE#377). the places are those the game reads from the models

namespace {

// the places ahead of the middle of the vehicle, of the pantographs which sound for the end
template <std::size_t Count>
std::vector<double> sounding(VehicleEnd const End, std::array<double, Count> const &Places, std::array<bool, Count> const &Shown)
{
	auto const anyshown{std::ranges::find(Shown, true) != Shown.end()};
	std::vector<double> places;
	for (std::size_t index = 0; index < Count; ++index)
	{
		if (pantograph_sound::heard(Shown[index], anyshown) && PantographEnd(static_cast<int>(index)) == End)
		{
			places.push_back(pantograph_sound::offset({Places[index], 4.0, 0.0}).z);
		}
	}
	return places;
}

} // namespace

TEST_CASE("the sound of a pantograph comes from its place in the vehicle") {
	// the offset of an emitter goes ahead with z, the place of a pantograph with x
	auto const offset{pantograph_sound::offset({-8.5, 4.25, 0.0})};
	CHECK(offset.x == 0.f);
	CHECK(offset.y == 4.25f);
	CHECK(offset.z == -8.5f);
}

TEST_CASE("each pantograph of a locomotive sounds for its own end") {
	CHECK(sounding<2>(VehicleEnd::front, {3.5, -3.5}, {true, true}) == std::vector<double>{3.5});
	CHECK(sounding<2>(VehicleEnd::rear, {3.5, -3.5}, {true, true}) == std::vector<double>{-3.5});
	// numbered from the rear
	CHECK(sounding<2>(VehicleEnd::front, {-4.5, 4.5}, {true, true}) == std::vector<double>{-4.5});
	CHECK(sounding<2>(VehicleEnd::rear, {-4.5, 4.5}, {true, true}) == std::vector<double>{4.5});
}

TEST_CASE("the only pantograph of a unit sounds wherever it stands") {
	// the end unit with the cab at the front and the pantograph at the rear
	CHECK(sounding<1>(VehicleEnd::front, {-9.0}, {true}) == std::vector<double>{-9.0});
	CHECK(sounding<1>(VehicleEnd::rear, {-9.0}, {true}).empty());
	CHECK(sounding<1>(VehicleEnd::front, {8.0}, {true}) == std::vector<double>{8.0});
}

TEST_CASE("a pantograph the model doesn't have makes no sound") {
	// the other end unit: the first pantograph stands only for the count, the second one is there, over the same half
	CHECK(sounding<2>(VehicleEnd::front, {3.75, 9.0}, {false, true}).empty());
	CHECK(sounding<2>(VehicleEnd::rear, {3.75, 9.0}, {false, true}) == std::vector<double>{9.0});
	CHECK(sounding<2>(VehicleEnd::rear, {0.0, -8.0}, {false, true}) == std::vector<double>{-8.0});
	// a model with none of them: they sound from the places the .mmd gives
	CHECK(sounding<2>(VehicleEnd::front, {3.5, -3.5}, {false, false}) == std::vector<double>{3.5});
}
