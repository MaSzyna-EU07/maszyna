/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/opengl46/opengl46loading.h"
#include "imgui/imgui.h"
#include "imgui/imgui_impl_opengl3.h"
#include "utilities/globalgraphics.h"

#include <GLFW/glfw3.h>

namespace
{

// the context glfw made for a window, and the window as the functions of opengl of the system know it
struct Target
{
#ifdef _WIN32
	HGLRC context{nullptr};
	HDC surface{nullptr};
#else
	void *context{nullptr};
	void *surface{nullptr}; // of egl
	unsigned long drawable{0}; // of glx
#endif
	bool operator==(Target const &) const = default;
};

// the functions of the system which put a context together with a window, those glfw uses itself: found by the main thread, used by the
// thread as well
#ifdef _WIN32

class Surfaces
{
  public:
	bool Find()
	{
		setInterval = reinterpret_cast<BOOL(WINAPI *)(int)>(glfwGetProcAddress("wglSwapIntervalEXT"));
		return true;
	}
	// those current now
	Target Current() const { return {wglGetCurrentContext(), wglGetCurrentDC()}; }
	bool Bind(Target const &context, Target const &window) const { return FALSE != wglMakeCurrent(window.surface, context.context); }
	void Release() const { wglMakeCurrent(nullptr, nullptr); }
	void Swap(Target const &window) const { ::SwapBuffers(window.surface); }
	void SetPace() const
	{
		if (setInterval != nullptr)
			setInterval(1);
	}

  private:
	BOOL(WINAPI *setInterval)(int){nullptr};
};

#elif defined(__linux__)

class Surfaces
{
  public:
	bool Find()
	{
		auto const wayland{glfwGetPlatform() == GLFW_PLATFORM_WAYLAND};
		if (false == wayland && glfwGetPlatform() != GLFW_PLATFORM_X11)
			return false;
		egl = wayland || glfwGetWindowAttrib(glfwGetCurrentContext(), GLFW_CONTEXT_CREATION_API) == GLFW_EGL_CONTEXT_API;
		if (egl)
		{
			if (false == (found(eglDisplay, "eglGetCurrentDisplay") && found(eglContext, "eglGetCurrentContext") && found(eglSurface, "eglGetCurrentSurface") && found(eglBind, "eglMakeCurrent") &&
			              found(eglSwap, "eglSwapBuffers") && found(eglInterval, "eglSwapInterval")))
				return false;
			display = eglDisplay();
			return display != nullptr;
		}
		// glfw calls XInitThreads(): its connection may be used by more threads than one
		if (false == (found(glxDisplay, "glXGetCurrentDisplay") && found(glxContext, "glXGetCurrentContext") && found(glxDrawable, "glXGetCurrentDrawable") && found(glxBind, "glXMakeCurrent") &&
		              found(glxSwap, "glXSwapBuffers")))
			return false;
		display = glxDisplay();
		return display != nullptr;
	}
	// those current now
	Target Current() const
	{
		constexpr int drawSurface{0x3059}; // EGL_DRAW
		if (egl)
			return {eglContext(), eglSurface(drawSurface), 0};
		return {glxContext(), nullptr, glxDrawable()};
	}
	bool Bind(Target const &context, Target const &window) const
	{
		if (egl)
			return 0 != eglBind(display, window.surface, window.surface, context.context);
		return 0 != glxBind(display, window.drawable, context.context);
	}
	void Release() const
	{
		if (egl)
			eglBind(display, nullptr, nullptr, nullptr);
		else
			glxBind(display, 0, nullptr);
	}
	void Swap(Target const &window) const
	{
		if (egl)
			eglSwap(display, window.surface);
		else
			glxSwap(display, window.drawable);
	}
	// the display isn't waited for with egl: under wayland a window nobody sees would hold the thread back, and with it the main one
	// which waits for its end. with glx the interval is of the window, as the renderer set it
	void SetPace() const
	{
		if (egl)
			eglInterval(display, 0);
	}

  private:
	template <typename Function_> static bool found(Function_ *&function, char const *const name)
	{
		function = reinterpret_cast<Function_ *>(glfwGetProcAddress(name));
		return function != nullptr;
	}

	// as in EGL/egl.h and GL/glx.h, whose types are pointers and numbers of the size of a long
	bool egl{false};
	void *display{nullptr};
	void *(*eglDisplay)(){nullptr};
	void *(*eglContext)(){nullptr};
	void *(*eglSurface)(int){nullptr};
	unsigned int (*eglBind)(void *, void *, void *, void *){nullptr};
	unsigned int (*eglSwap)(void *, void *){nullptr};
	unsigned int (*eglInterval)(void *, int){nullptr};
	void *(*glxDisplay)(){nullptr};
	void *(*glxContext)(){nullptr};
	unsigned long (*glxDrawable)(){nullptr};
	int (*glxBind)(void *, unsigned long, void *){nullptr};
	void (*glxSwap)(void *, unsigned long){nullptr};
};

#else

class Surfaces
{
  public:
	bool Find() const { return false; }
	Target Current() const { return {}; }
	bool Bind(Target const &, Target const &) const { return false; }
	void Release() const { /* nothing was bound */ }
	void Swap(Target const &) const { /* nothing was drawn */ }
	void SetPace() const { /* nothing is shown */ }
};

#endif

Surfaces &surfaces()
{
	static Surfaces functions;
	return functions;
}

// the window lent and the hidden one the renderer draws to instead; of the main thread
struct Lent
{
	GLFWwindow *window{nullptr};
	Target own;
	Target spare;
};

Lent &lent()
{
	static Lent state;
	return state;
}

class Canvas final : public gfx::loading_canvas
{
  public:
	Canvas(GLFWwindow *const mainWindow, GLFWwindow *const hiddenWindow) : window{mainWindow}, hidden{hiddenWindow} {}
	Canvas(Canvas const &) = delete;
	Canvas &operator=(Canvas const &) = delete;
	~Canvas() override
	{
		lent() = {};
		glfwMakeContextCurrent(window);
		glfwSwapInterval(Global.VSync ? 1 : 0);
		glfwDestroyWindow(hidden);
	}

	bool Begin() override
	{
		isBound = surfaces().Bind(spare, own);
		if (false == isBound)
			return false;
		surfaces().SetPace();
		isDrawing = ImGui_ImplOpenGL3_Init("#version 410 core");
		return isDrawing;
	}
	void End() override
	{
		if (isDrawing)
			ImGui_ImplOpenGL3_Shutdown();
		if (isBound)
			surfaces().Release();
	}
	std::uint64_t MakeImage(std::uint8_t const *Rgba, int Width, int Height, bool Srgb) override;
	glm::ivec2 BeginFrame() override
	{
		glm::ivec2 size{0};
		glfwGetFramebufferSize(window, &size.x, &size.y);
		if (size.x > 0 && size.y > 0)
			ImGui_ImplOpenGL3_NewFrame();
		return size;
	}
	void EndFrame(ImDrawData *Data) override
	{
		glBindFramebuffer(GL_FRAMEBUFFER, 0);
		ImGui_ImplOpenGL3_RenderDrawData(Data);
		surfaces().Swap(own);
	}

  private:
	GLFWwindow *window;
	GLFWwindow *hidden;
	Target own{lent().own};
	Target spare{lent().spare};
	bool isBound{false};
	bool isDrawing{false};
};

// they go with the context
std::uint64_t Canvas::MakeImage(std::uint8_t const *const Rgba, int const Width, int const Height, bool const Srgb)
{
	GLuint texture{0};
	glGenTextures(1, &texture);
	glBindTexture(GL_TEXTURE_2D, texture);
	glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
	glTexImage2D(GL_TEXTURE_2D, 0, Srgb ? GL_SRGB8_ALPHA8 : GL_RGBA8, Width, Height, 0, GL_RGBA, GL_UNSIGNED_BYTE, Rgba);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
	return texture;
}

} // namespace

std::unique_ptr<gfx::loading_canvas> gl46::LendWindow(GLFWwindow *const Window)
{
	if (false == surfaces().Find())
		return nullptr;
	// made with the hints the main window was made with, so that the contexts go with either window
	glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
	auto *const hidden{glfwCreateWindow(64, 64, "eu07 loading", nullptr, nullptr)};
	if (hidden == nullptr)
		return nullptr;
	auto const own{surfaces().Current()};
	glfwMakeContextCurrent(hidden);
	auto const spare{surfaces().Current()};
	glfwMakeContextCurrent(Window);
	if (false == surfaces().Bind(own, spare))
	{
		glfwMakeContextCurrent(Window);
		glfwDestroyWindow(hidden);
		return nullptr;
	}
	lent() = {Window, own, spare};
	return std::make_unique<Canvas>(Window, hidden);
}

bool gl46::IsLent(GLFWwindow const *const Window)
{
	return Window != nullptr && lent().window == Window;
}

void gl46::MakeContextCurrent(GLFWwindow *const Window)
{
	if (IsLent(Window))
		surfaces().Bind(lent().own, lent().spare);
	else
		glfwMakeContextCurrent(Window);
}

bool gl46::IsCurrent(GLFWwindow const *const Window)
{
	auto const &state{lent()};
	if (state.window == nullptr)
		return glfwGetCurrentContext() == Window;
	auto const current{surfaces().Current()};
	if (IsLent(Window))
	{
		auto bound{state.spare};
		bound.context = state.own.context;
		return current == bound;
	}
	return current.context != state.own.context && glfwGetCurrentContext() == Window;
}
