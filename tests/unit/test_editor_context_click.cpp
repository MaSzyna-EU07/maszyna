#include "stdafx.h"
#include "doctest.h"
#include "editor/editorContextClick.hpp"

#include <chrono>

using editor_context::IsClick;
using editor_context::press;
using std::chrono::milliseconds;

TEST_CASE("editor context click: a short press with the camera at rest is a click") {
	CHECK(IsClick({milliseconds(0), 0.0f, 0.0}));
	CHECK(IsClick({milliseconds(120), 0.005f, 0.0}));
	CHECK(IsClick({milliseconds(349), 0.019f, 0.009}));
}

TEST_CASE("editor context click: a press held for 350 ms or longer is no click") {
	CHECK_FALSE(IsClick({milliseconds(350), 0.0f, 0.0}));
	CHECK_FALSE(IsClick({milliseconds(2000), 0.0f, 0.0}));
}

TEST_CASE("editor context click: a turn of the camera by 0.02 rad or more is no click") {
	CHECK_FALSE(IsClick({milliseconds(100), 0.02f, 0.0}));
	CHECK_FALSE(IsClick({milliseconds(100), 1.5f, 0.0}));
}

TEST_CASE("editor context click: a camera moved by a centimetre or more is no click") {
	CHECK_FALSE(IsClick({milliseconds(100), 0.0f, 0.01}));
	CHECK_FALSE(IsClick({milliseconds(100), 0.0f, 3.0}));
}

TEST_CASE("editor context click: the limits are those the menu of the tracks had") {
	CHECK(editor_context::clickTime == milliseconds(350));
	CHECK(editor_context::clickTurn == doctest::Approx(0.02f));
}
