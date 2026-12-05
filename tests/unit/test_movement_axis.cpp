#include "stdafx.h"
#include "doctest.h"
#include "input/movementaxis.h"

#include <set>
#include <vector>

// a movement axis of the free camera from a pair of keys (keyboard_input::poll()): the value of the first key while it is held,
// else the value of the second one, else none. with both held the first one wins: left over right, forward over back, up over down
namespace
{

constexpr int first{65};
constexpr int second{68};

auto held_keys(std::set<int> const &Keys)
{
	return [Keys](int const Key) { return Keys.contains(Key); };
}

} // namespace

TEST_CASE("movement axis: no key held gives no movement")
{
	CHECK(input::movement_axis(held_keys({}), first, -1.f, second, 1.f) == 0.f);
	// another key held moves nothing either
	CHECK(input::movement_axis(held_keys({70}), first, -1.f, second, 1.f) == 0.f);
}

TEST_CASE("movement axis: one key held gives its value")
{
	CHECK(input::movement_axis(held_keys({first}), first, -1.f, second, 1.f) == -1.f);
	CHECK(input::movement_axis(held_keys({second}), first, -1.f, second, 1.f) == 1.f);
	CHECK(input::movement_axis(held_keys({first}), first, 1.f, second, -1.f) == 1.f);
	CHECK(input::movement_axis(held_keys({second}), first, 1.f, second, -1.f) == -1.f);
}

TEST_CASE("movement axis: with both keys held the first one wins")
{
	CHECK(input::movement_axis(held_keys({first, second}), first, -1.f, second, 1.f) == -1.f);
	CHECK(input::movement_axis(held_keys({first, second}), first, 1.f, second, -1.f) == 1.f);
}

TEST_CASE("movement axis: the second key is looked up only when the first one is not held")
{
	std::vector<int> lookedup;
	bool firstheld{true};
	auto const isheld{[&lookedup, &firstheld](int const Key) {
		lookedup.push_back(Key);
		return Key == first ? firstheld : true;
	}};
	CHECK(input::movement_axis(isheld, first, -1.f, second, 1.f) == -1.f);
	CHECK(lookedup == std::vector<int>{first});

	lookedup.clear();
	firstheld = false;
	CHECK(input::movement_axis(isheld, first, -1.f, second, 1.f) == 1.f);
	CHECK(lookedup == std::vector<int>{first, second});
}
