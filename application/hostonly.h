/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "application/application.h"
#include "imgui/imgui.h"
#include "utilities/translation.h"

namespace ui
{

// greys out the items drawn while it lives when the player joined the network game of another one: what they do is the host's
// (input/commandrights.h), who doesn't take it from here
class host_only
{
  public:
	host_only()
	{
		if (m_joined)
			ImGui::BeginDisabled();
	}
	~host_only()
	{
		if (m_joined)
			ImGui::EndDisabled();
	}
	host_only(host_only const &) = delete;
	host_only &operator=(host_only const &) = delete;

	// why, in a line of a window
	void line() const
	{
		if (m_joined)
			ImGui::TextUnformatted(reason());
	}
	// or with the cursor over the item just drawn
	void tooltip() const
	{
		if (m_joined && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled))
			ImGui::SetTooltip("%s", reason());
	}

  private:
	static char const *reason() { return STR_C("Only the host of the network game can change this."); }

	bool const m_joined{Application.is_client()};
};

} // namespace ui
