/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// what a multiplayer session (--ip) adds to the screen of the simulation

#pragma once

#include "application/textfield.h"

namespace ui
{

class SessionPanel
{
  public:
	void Render();
	// the item of the menu which shows the chat
	void RenderMenuItem();
	// Ctrl+T. returns: whether the key was for it
	bool OnKey(int key, int action);

  private:
	// asks for the password again, when the server didn't take the one it had
	void renderLogin();
	void renderChat();
	void renderChatInput();

	text_field<129> password;
	text_field<301> line;
	bool chatOpen{false};
	bool chatFocus{false}; // the next frame puts the keyboard in the line of the chat
};

} // namespace ui
