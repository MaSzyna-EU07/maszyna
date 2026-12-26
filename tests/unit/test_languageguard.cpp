#include "stdafx.h"
#include "doctest.h"
#include "input/languageguard.h"

TEST_CASE("language guard: Alt+Shift alone switches the language") {
	language_guard guard;
	guard.KeyDown(true, false); // Alt
	guard.KeyDown(true, true);  // Shift
	CHECK_FALSE(guard.RefusesHotkeySwitch());
}

TEST_CASE("language guard: a shortcut with two modifiers doesn't switch it") {
	language_guard guard;
	guard.KeyDown(true, false);  // Ctrl
	guard.KeyDown(true, true);   // Shift
	guard.KeyDown(false, true);  // S
	CHECK(guard.RefusesHotkeySwitch());
	// once: the next switch asked for by the hot key goes through
	CHECK_FALSE(guard.RefusesHotkeySwitch());
}

TEST_CASE("language guard: a shortcut held long, then the modifiers alone again") {
	language_guard guard;
	guard.KeyDown(true, false);  // Alt
	guard.KeyDown(true, true);   // Shift
	guard.KeyDown(false, true);  // F
	guard.KeyDown(false, true);  // F repeated
	CHECK(guard.RefusesHotkeySwitch());
	// let go, then Alt+Shift alone
	guard.KeyDown(true, false);
	guard.KeyDown(true, true);
	CHECK_FALSE(guard.RefusesHotkeySwitch());
}

TEST_CASE("language guard: a shortcut with the switch never asked for leaves the next press alone") {
	language_guard guard;
	guard.KeyDown(true, false);  // Ctrl
	guard.KeyDown(false, true);  // C, Ctrl+C: Windows asks for nothing
	guard.KeyDown(true, false);  // a new press: Alt
	guard.KeyDown(true, true);   // Shift
	CHECK_FALSE(guard.RefusesHotkeySwitch());
}

TEST_CASE("language guard: keys typed without modifiers change nothing") {
	language_guard guard;
	guard.KeyDown(false, false);
	guard.KeyDown(false, false);
	CHECK_FALSE(guard.RefusesHotkeySwitch());
}
