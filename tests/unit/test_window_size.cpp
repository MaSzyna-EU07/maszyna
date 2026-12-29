#include "stdafx.h"
#include "doctest.h"

#include "application/windowsize.h"

// the size the main window is made with (application/windowsize.h)

TEST_CASE("main window: the size of the settings stays as it is") {
	CHECK(MainWindowSize({800, 600}, {1920, 1080}, false) == glm::ivec2{800, 600});
	CHECK(MainWindowSize({800, 600}, {1920, 1080}, true) == glm::ivec2{800, 600});
	// larger than the screen, or without one
	CHECK(MainWindowSize({3840, 2160}, {1920, 1080}, false) == glm::ivec2{3840, 2160});
	CHECK(MainWindowSize({1, 1}, {0, 0}, false) == glm::ivec2{1, 1});
}

TEST_CASE("main window: the default size without one in the settings, no larger than the screen") {
	CHECK(MainWindowSize({0, 0}, {1920, 1080}, false) == glm::ivec2{1280, 720});
	CHECK(MainWindowSize({-5, 600}, {1920, 1080}, false) == glm::ivec2{1280, 720});
	CHECK(MainWindowSize({800, 0}, {1920, 1080}, false) == glm::ivec2{1280, 720});
	CHECK(MainWindowSize({0, 0}, {1024, 600}, false) == glm::ivec2{1024, 600});
	CHECK(MainWindowSize({0, 0}, {0, 0}, false) == glm::ivec2{1280, 720});
}

TEST_CASE("main window: the size of the screen in full screen without one in the settings") {
	CHECK(MainWindowSize({0, 0}, {1920, 1080}, true) == glm::ivec2{1920, 1080});
	CHECK(MainWindowSize({0, 0}, {0, 0}, true) == glm::ivec2{1280, 720});
}
