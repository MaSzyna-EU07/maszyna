/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "application/macoswindow.h"

#define GLFW_EXPOSE_NATIVE_COCOA
#include <GLFW/glfw3.h>
#include <GLFW/glfw3native.h>

#import <AppKit/AppKit.h>

void macos::EnterFullScreen(GLFWwindow *Window)
{
	NSWindow *window{glfwGetCocoaWindow(Window)};
	if ((window != nil) && ((window.styleMask & NSWindowStyleMaskFullScreen) == 0))
	{
		[window toggleFullScreen:nil];
	}
}
