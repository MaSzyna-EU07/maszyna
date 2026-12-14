/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "application/uilayer.h"

#include <array>

namespace ui
{
// the keyboard shortcuts of the scenery editor, shown by the launcher of an edit session in place of the keys of the simulator
class editor_shortcuts_panel : public ui_panel
{
  public:
	editor_shortcuts_panel();

	void render_contents() override;

  private:
	std::array<char, 64> m_filter{};
};
} // namespace ui
