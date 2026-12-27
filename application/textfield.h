/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "imgui/imgui.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <string>
#include <string_view>

// a line of text the player enters, with a hint shown while it's empty
template <std::size_t Size> class text_field
{
  public:
	// whether Enter was pressed in it, with ImGuiInputTextFlags_EnterReturnsTrue, or the text changed without
	bool Draw(char const *Label, char const *Hint, ImGuiInputTextFlags const Flags = 0) { return ImGui::InputTextWithHint(Label, Hint, buffer.data(), buffer.size(), Flags); }
	std::string Text() const { return buffer.data(); }
	bool Empty() const { return buffer.front() == '\0'; }
	void Set(std::string_view const Text)
	{
		Clear();
		std::ranges::copy(Text.substr(0, Size - 1), buffer.begin());
	}
	// nothing of a password stays in it
	void Clear() { std::ranges::fill(buffer, '\0'); }
	// the text, which is gone from here
	std::string Take()
	{
		auto text{Text()};
		Clear();
		return text;
	}

  private:
	std::array<char, Size> buffer{};
};
