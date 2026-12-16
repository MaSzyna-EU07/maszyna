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
#import <QuartzCore/QuartzCore.h>

#include <cmath>

void macos::EnterFullScreen(GLFWwindow *Window)
{
	NSWindow *window{glfwGetCocoaWindow(Window)};
	if ((window != nil) && ((window.styleMask & NSWindowStyleMaskFullScreen) == 0))
	{
		[window toggleFullScreen:nil];
	}
}

namespace
{

// the scale of SetFramebufferScale(), 0 for glfw's
float framebufferScale{0.f}; // NOSONAR: set once at the start, before the windows are made, read by them

} // namespace

void macos::SetFramebufferScale(float const Scale)
{
	framebufferScale = Scale;
}

bool macos::HasFramebufferScale()
{
	return framebufferScale > 0.f;
}

void macos::ApplyFramebufferScale(GLFWwindow *Window)
{
	if (false == HasFramebufferScale())
	{
		return;
	}
	NSView *view{glfwGetCocoaView(Window)};
	if (view.layer != nil)
	{
		view.layer.contentsScale = framebufferScale;
	}
}

void macos::GetFramebufferSize(GLFWwindow *Window, int *Width, int *Height)
{
	if (false == HasFramebufferScale())
	{
		glfwGetFramebufferSize(Window, Width, Height);
		return;
	}
	// the layer backs the view, so its bounds are those of the view; computed as mvkVkExtent2DFromCGSize() does, the rounding
	// (nearbyint) half to even
	NSView *view{glfwGetCocoaView(Window)};
	CGSize const size{view.bounds.size};
	CGFloat const scale{framebufferScale};
	*Width = static_cast<int>(std::nearbyint(size.width * scale));
	*Height = static_cast<int>(std::nearbyint(size.height * scale));
}
