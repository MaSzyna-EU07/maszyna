// the head tracking (utilities/headtrack.cpp): how it finds the joystick named in eu07.ini, and what it logs when it isn't there

#include "stdafx.h"
#include "doctest.h"
#include "engine.h"
#include "fake_joystick.h"

#include "utilities/Globals.h"
#include "utilities/headtrack.h"

#include <string>
#include <string_view>

namespace {

// the headtrack entry of eu07.ini with the name of the joystick: its first three axes move the view, none turns it
class Settings
{
  public:
	explicit Settings(std::string_view const Joystick)
	{
		Global.headtrack_conf = {};
		Global.headtrack_conf.joy = Joystick;
		Global.headtrack_conf.move_axes = {0, 1, 2};
		Global.headtrack_conf.move_mul = {2.f, 1.f, 1.f};
		Global.headtrack_conf.rot_axes = {-1, -1, -1};
		Global.headtrack_conf.rot_mul = {1.f, 1.f, 1.f};
		Global.viewport_move = {};
		test::joystick() = {};
		test::takeJournal();
	}
	~Settings()
	{
		Global.headtrack_conf = m_before;
		Global.viewport_move = {};
		Global.viewport_rotate = glm::mat3{1.f};
		test::joystick() = {};
		test::takeJournal();
	}
	Settings(Settings const &) = delete;
	Settings &operator=(Settings const &) = delete;

  private:
	global_settings::headtrack_config m_before{Global.headtrack_conf};
};

void plug(std::string const &Name)
{
	test::joystick() = {Name, {0.5f, -0.25f, 1.f}, {}};
}

// the move of the view after the joystick is looked for and then read
glm::vec3 moved(headtrack &Tracking)
{
	Tracking.update();
	Tracking.update();
	return Global.viewport_move;
}

} // namespace

TEST_CASE("head tracking: the joystick is found whatever the case of its name")
{
	// a name written without quotes comes from eu07.ini in small letters
	for (std::string_view const written : {"freetrack", "FreeTrack", "FREETRACK"})
	{
		CAPTURE(written);
		Settings const settings{written};
		plug("FreeTrack");
		headtrack tracking;
		CHECK(moved(tracking) == glm::vec3{1.f, -0.25f, 1.f});
		CHECK(test::takeJournal().empty());
	}
}

TEST_CASE("head tracking: a joystick of another name isn't taken, and the log tells once which ones there are")
{
	Settings const settings{"freetrack"};
	headtrack tracking;
	CHECK(moved(tracking) == glm::vec3{0.f});
	auto const none{test::takeJournal()};
	CHECK(none.find("no joystick \"freetrack\"") != std::string::npos);
	CHECK(none.find("plugged in: none") != std::string::npos);
	// looked for with each frame, told once
	moved(tracking);
	CHECK(test::takeJournal().empty());

	// another one plugged in is told of anew
	plug("Wheel");
	CHECK(moved(tracking) == glm::vec3{0.f});
	CHECK(test::takeJournal().find("plugged in: \"Wheel\"") != std::string::npos);
	moved(tracking);
	CHECK(test::takeJournal().empty());
}

TEST_CASE("head tracking: a joystick pulled out leaves the view where it belongs, and is found again")
{
	Settings const settings{"freetrack"};
	plug("FreeTrack");
	headtrack tracking;
	CHECK(moved(tracking) == glm::vec3{1.f, -0.25f, 1.f});
	test::joystick() = {};
	tracking.update();
	CHECK(Global.viewport_move == glm::vec3{0.f});
	plug("FreeTrack");
	CHECK(moved(tracking) == glm::vec3{1.f, -0.25f, 1.f});
}
