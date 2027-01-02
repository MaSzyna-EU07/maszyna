// the controllers and the brake handles of the cab dragged with the mouse (input/drivermouseinput.cpp). the control under the cursor is
// found some frames after the button is pressed, and the button may be let go before that

#include "stdafx.h"
#include "doctest.h"
#include "engine.h"
#include "fake_cab.h"
#include "fake_renderer.h"

#include "input/drivermouseinput.h"
#include "utilities/Globals.h"
#include "utilities/utilities.h"

#include <algorithm>
#include <array>
#include <memory>
#include <new>
#include <string>
#include <string_view>
#include <vector>

namespace {

struct Handle
{
	std::string_view label;
	user_command command;
};

constexpr std::array<Handle, 5> handles{{{"jointctrl:", user_command::jointcontrollerset},
                                         {"mainctrl:", user_command::mastercontrollerset},
                                         {"scndctrl:", user_command::secondcontrollerset},
                                         {"brakectrl:", user_command::trainbrakeset},
                                         {"localbrake:", user_command::independentbrakeset}}};

// the mouse in the cab of the player, in a window 1000 pixels high, over the control given
class MouseInCab
{
  public:
	explicit MouseInCab(std::string_view const Control)
	{
		m_cab.physics().MainCtrlPosNo = 10;
		Global.window_size = {1000, 1000};
		Global.ControlPicking = true;
		FreeFlyModeFlag = false;
		test::controlUnderCursor() = Control;
		test::takeJournal();
	}
	~MouseInCab()
	{
		test::answerPicks();
		test::controlUnderCursor().clear();
		test::takeJournal();
		Global.window_size = m_window;
		Global.ControlPicking = m_picking;
		FreeFlyModeFlag = m_freefly;
	}
	MouseInCab(MouseInCab const &) = delete;
	MouseInCab &operator=(MouseInCab const &) = delete;

	void press() { m_input.button(GLFW_MOUSE_BUTTON_LEFT, GLFW_PRESS); }
	void release() { m_input.button(GLFW_MOUSE_BUTTON_LEFT, GLFW_RELEASE); }
	void move(double const X, double const Y) { m_input.move(X, Y); }
	void scroll(double const Notches) { m_input.scroll(0.0, Notches); }
	user_command command() const { return m_input.command(); }

  private:
	drivermouse_input m_input;
	[[no_unique_address]] test::Renderer m_renderer{std::vector<std::string>{}};
	test::Cab m_cab;
	glm::ivec2 m_window{Global.window_size};
	bool m_picking{Global.ControlPicking};
	bool m_freefly{FreeFlyModeFlag};
};

} // namespace

TEST_CASE("mouse in the cab: a controller let go before it was found under the cursor doesn't follow the mouse")
{
	for (auto const &handle : handles)
	{
		std::string const label{handle.label};
		CAPTURE(label);
		MouseInCab mouse{label};
		mouse.press();
		mouse.release();
		test::answerPicks();
		CHECK(mouse.command() == user_command::none);
		// the mouse moved with no button held
		mouse.move(500.0, 300.0);
		mouse.move(500.0, 700.0);
		CHECK(test::journal().empty());
	}
}

TEST_CASE("mouse in the cab: a controller held is dragged until the button is let go")
{
	for (auto const &handle : handles)
	{
		std::string const label{handle.label};
		CAPTURE(label);
		MouseInCab mouse{label};
		mouse.press();
		test::answerPicks();
		CHECK(mouse.command() == handle.command);
		mouse.release();
		CHECK(mouse.command() == user_command::none);
	}

	MouseInCab mouse{"mainctrl:"};
	mouse.press();
	test::answerPicks();
	mouse.move(500.0, 300.0);
	REQUIRE(test::journal().size() == 1);
	CHECK(test::journal().front().starts_with("mastercontrollerset "));
	mouse.release();
	test::takeJournal();
	mouse.move(500.0, 700.0);
	CHECK(test::journal().empty());
}

TEST_CASE("mouse in the cab: a controller can be dragged after a click too quick to take it")
{
	MouseInCab mouse{"mainctrl:"};
	mouse.press();
	mouse.release();
	test::answerPicks();
	mouse.press();
	test::answerPicks();
	CHECK(mouse.command() == user_command::mastercontrollerset);
	mouse.release();
	CHECK(mouse.command() == user_command::none);
}

TEST_CASE("mouse in the cab: a blind is dragged by its number and stays where it's let go")
{
	MouseInCab mouse{"blind:"};
	mouse.press();
	test::answerPicks();
	CHECK(mouse.command() == user_command::blindset);
	// where the drag starts from
	mouse.move(500.0, 300.0);
	CHECK(test::journal().empty());
	// half way down (fake_cab.cpp), 50 of its 200 pixels further, with something else under the cursor by then
	test::controlUnderCursor() = "horn_bt:";
	mouse.move(500.0, 350.0);
	REQUIRE(test::journal().size() == 1);
	CHECK(test::journal().front().starts_with("blindset "));
	CHECK(test::journal().front().find("0.75") != std::string::npos);
	mouse.release();
	CHECK(mouse.command() == user_command::none);
	test::takeJournal();
	mouse.move(500.0, 700.0);
	CHECK(test::journal().empty());
}

TEST_CASE("mouse in the cab: the cord of a blind is held till the button is let go, in whatever mode the mouse is then")
{
	for (auto const freefly : {false, true})
	{
		CAPTURE(freefly);
		MouseInCab mouse{"blindcord:"};
		mouse.press();
		test::answerPicks();
		REQUIRE(test::journal().size() == 1);
		CHECK(test::journal().front().starts_with("blindroll "));
		// not dragged
		mouse.move(500.0, 300.0);
		mouse.move(500.0, 700.0);
		CHECK(test::journal().size() == 1);
		FreeFlyModeFlag = freefly;
		mouse.release();
		REQUIRE(test::journal().size() == 2);
		CHECK(test::journal().back().starts_with("blindroll "));
	}
}

TEST_CASE("mouse in the cab: a blind or its cord let go before it was found under the cursor isn't taken")
{
	for (std::string_view const label : {"blind:", "blindcord:"})
	{
		MouseInCab mouse{label};
		mouse.press();
		mouse.release();
		test::answerPicks();
		mouse.move(500.0, 300.0);
		mouse.move(500.0, 700.0);
		CHECK(test::journal().empty());
	}
}

TEST_CASE("mouse in the cab: no button is pressed before the first one is")
{
	// the memory the game gives it holds what was there before, here a 1 (GLFW_PRESS) everywhere
	std::allocator<drivermouse_input> memory;
	auto *const place{memory.allocate(1)};
	std::fill_n(reinterpret_cast<int *>(place), sizeof(drivermouse_input) / sizeof(int), GLFW_PRESS);
	auto *const input{::new (static_cast<void *>(place)) drivermouse_input};
	for (auto button{0}; button <= GLFW_MOUSE_BUTTON_LAST; ++button)
	{
		CAPTURE(button);
		CHECK(input->button(button) == GLFW_RELEASE);
	}
	std::destroy_at(input);
	memory.deallocate(place, 1);
}

TEST_CASE("mouse in the cab: a notch of the wheel is a press no release follows, and tells the master controller so")
{
	// a control which springs back when let go goes by this (TTrain::noteHeldControls()); the commands don't read their param2
	MouseInCab mouse{""};
	auto const ctrl{Global.ctrlState};
	auto const shift{Global.shiftState};
	Global.ctrlState = false;
	Global.shiftState = false;
	mouse.scroll(1.0);
	CHECK(test::takeJournal() == "  mastercontrollerincrease 0 1 action 1 to 0\n");
	mouse.scroll(-1.0);
	CHECK(test::takeJournal() == "  mastercontrollerdecrease 0 1 action 1 to 0\n");
	Global.shiftState = true;
	mouse.scroll(1.0);
	CHECK(test::takeJournal() == "  mastercontrollerincreasefast 0 1 action 1 to 0\n");
	Global.ctrlState = ctrl;
	Global.shiftState = shift;
}
