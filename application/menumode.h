/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "application/applicationmode.h"

#include <memory>
#include <utility>

// a mode which is only its interface: the keys go to it, the mouse is handled by imgui
class menu_mode : public application_mode
{
  public:
	bool init() override { return true; }
	void on_key(int const Key, int const /*Scancode*/, int const Action, int const /*Mods*/) override { m_userinterface->on_key(Key, Action); }
	void on_cursor_pos(double const /*Horizontal*/, double const /*Vertical*/) override { /* by imgui */ }
	void on_mouse_button(int const /*Button*/, int const /*Action*/, int const /*Mods*/) override { /* by imgui */ }
	void on_scroll(double const /*Xoffset*/, double const /*Yoffset*/) override { /* by imgui */ }
	void on_window_resize(int const w, int const h) override { m_userinterface->on_window_resize(w, h); }
	void on_event_poll() override { /* nothing to do */ }
	bool is_command_processor() const override { return false; }

  protected:
	explicit menu_mode(std::shared_ptr<ui_layer> Interface) { m_userinterface = std::move(Interface); }
};
