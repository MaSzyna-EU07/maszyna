// stand-ins for the application and its user interface: what the scripted input sends them goes to the journal of the test

#include "stdafx.h"
#include "engine.h"

#include "application/application.h"
#include "application/diagnosticserver.h"
#include "application/uilayer.h"
#include "imgui/imgui.h"

#include <format>

eu07_application Application; // NOSONAR(cpp:S5421) the engine's extern global, declared in the headers; it can't be const

void eu07_application::on_key(int const Key, int const Scancode, int const Action, int const Mods) { test::note(std::format("key {} {} action {} mods {}", Key, Scancode, Action, Mods)); } // NOSONAR(cpp:S5817) signature from application/application.h
void eu07_application::on_char(unsigned int const Char) { test::note(std::format("character {:x}", Char)); } // NOSONAR(cpp:S5817) signature from application/application.h
void eu07_application::on_cursor_pos(double const Horizontal, double const Vertical) { test::note(std::format("cursor at {} {}", Horizontal, Vertical)); } // NOSONAR(cpp:S5817) signature from application/application.h
void eu07_application::on_mouse_button(int const Button, int const Action, int const Mods) { test::note(std::format("button {} action {} mods {}", Button, Action, Mods)); } // NOSONAR(cpp:S5817) signature from application/application.h
void eu07_application::on_scroll(double const Xoffset, double const Yoffset) { test::note(std::format("wheel {} {}", Xoffset, Yoffset)); } // NOSONAR(cpp:S5817) signature from application/application.h
void eu07_application::set_cursor(int const) { /* no window */ } // NOSONAR(cpp:S5817) signature from application/application.h
void eu07_application::set_cursor_pos(double const, double const) { /* no window */ } // NOSONAR(cpp:S5817) signature from application/application.h
void eu07_application::queue_screenshot(bool const WithInterface) { test::note(std::format("screenshot, interface {}", WithInterface)); } // NOSONAR(cpp:S5817) signature from application/application.h
void eu07_application::queue_quit(bool const Direct) { test::note(std::format("quit, direct {}", Direct)); } // NOSONAR(cpp:S5817) signature from application/application.h

void ui_layer::cursor_enter_callback(int const Entered) { test::note(std::format("interface: cursor entered {}", Entered)); }
void ui_layer::cursor_pos_callback(double const X, double const Y) { test::note(std::format("interface: cursor at {} {}", X, Y)); }

// the interface of the frames (imgui) keeps only what it's told
ImGuiIO::ImGuiIO() : MouseDrawCursor{false} {}
void ImGuiIO::AddKeyEvent(ImGuiKey const Key, bool const Down) // NOSONAR(cpp:S5817) signature from imgui/imgui.h
{
	auto const *name{Key == ImGuiMod_Ctrl ? "ctrl" : "shift"};
	test::note(std::format("interface: {} {}", Key == ImGuiMod_Alt ? "alt" : name, Down));
}
void ImGui::MemFree(void *) { /* nothing was allocated */ } // NOSONAR(cpp:S5008) signature from imgui/imgui.h
ImGuiIO &ImGui::GetIO()
{
	static ImGuiIO io;
	return io;
}

// what the application is made of, never used
struct script_screen_queue::implementation
{
};
script_screen_queue::script_screen_queue() = default;
script_screen_queue::~script_screen_queue() = default;
struct DiagnosticServer::State
{
};
DiagnosticServer::~DiagnosticServer() = default;
