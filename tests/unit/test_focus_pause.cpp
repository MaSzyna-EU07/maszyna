#include "stdafx.h"
#include "doctest.h"

#include "application/focuspause.h"

#include <array>

// the pause of a game left in the background, inactivepause (application/focuspause.h)

namespace
{

// stand for the windows: the main one, and another one of the simulator (an extra view, a screen of the cab, a panel)
constexpr std::array<int, 2> windows{};
int const *const mainwindow{&windows[0]};
int const *const otherwindow{&windows[1]};

focus_pause<int> game_in_front()
{
	focus_pause<int> pause;
	pause.focus(mainwindow, true);
	CHECK_FALSE(pause.update(true, true).has_value());
	return pause;
}

} // namespace

TEST_CASE("inactive pause: set once when the game is left, and lifted once on the return")
{
	auto pause{game_in_front()};
	pause.focus(mainwindow, false);
	CHECK(pause.update(true, true) == true);
	CHECK_FALSE(pause.update(true, true).has_value());
	pause.focus(mainwindow, true);
	CHECK(pause.update(true, true) == false);
	CHECK_FALSE(pause.update(true, true).has_value());
}

TEST_CASE("inactive pause: with the setting off nothing is told, also on the return")
{
	auto pause{game_in_front()};
	pause.focus(mainwindow, false);
	CHECK_FALSE(pause.update(false, true).has_value());
	pause.focus(mainwindow, true);
	CHECK_FALSE(pause.update(false, true).has_value());
}

TEST_CASE("inactive pause: going from one window of the game to another doesn't leave it")
{
	auto pause{game_in_front()};
	SUBCASE("the old one loses the focus first")
	{
		pause.focus(mainwindow, false);
		pause.focus(otherwindow, true);
	}
	SUBCASE("the new one gets it first")
	{
		pause.focus(otherwindow, true);
		pause.focus(mainwindow, false);
	}
	CHECK_FALSE(pause.update(true, true).has_value());
	// and it's left from that window too
	pause.focus(otherwindow, false);
	CHECK(pause.update(true, true) == true);
	pause.focus(mainwindow, true);
	CHECK(pause.update(true, true) == false);
}

TEST_CASE("inactive pause: a game left while the scenery loads starts paused, one returned to by then doesn't")
{
	auto pause{game_in_front()};
	pause.focus(mainwindow, false);
	CHECK_FALSE(pause.update(true, false).has_value());
	SUBCASE("still away")
	{
		CHECK(pause.update(true, true) == true);
	}
	SUBCASE("back")
	{
		pause.focus(mainwindow, true);
		CHECK_FALSE(pause.update(true, true).has_value());
	}
}

TEST_CASE("inactive pause: a game which never had the focus isn't paused")
{
	focus_pause<int> pause;
	CHECK_FALSE(pause.update(true, true).has_value());
	pause.focus(mainwindow, false);
	CHECK_FALSE(pause.update(true, true).has_value());
}
