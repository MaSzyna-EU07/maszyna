/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// Windows switches the input language on Left Alt+Shift and the keyboard layout on Ctrl+Shift, and it does so when the modifiers
// are let go, also after they were held for a shortcut such as Ctrl+Shift+S or Alt+Shift+F. The simulator and the editor use such
// shortcuts, and a shortcut mustn't change the language. This tells a press of the modifiers alone, which is the user switching
// the language and goes through, from a shortcut with two modifiers, after which the switch the system asks for is refused.
// Kept apart from the window procedure so it can be tested without Windows.
class language_guard
{
  public:
	// a key went down. Modifier: Ctrl, Alt or Shift; Held: Ctrl, Alt or Shift were held already, before this key
	void KeyDown(bool Modifier, bool Held);
	// the system asks to switch the input language or the layout by its hot key. returns: true if the switch is to be refused,
	// as the modifiers were held for a shortcut. The answer is given once for a press of the modifiers
	bool RefusesHotkeySwitch();

  private:
	bool shortcut{false}; // a key other than a modifier went down while the modifiers were held
};
