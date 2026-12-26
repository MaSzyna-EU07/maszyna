/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <string>

#include "imgui/imgui.h"

// the text fields of eu07-package's window over a std::string, which grows as the text does
namespace package_tool {

inline int ResizeText(ImGuiInputTextCallbackData *data) {
	if (data->EventFlag == ImGuiInputTextFlags_CallbackResize) {
		auto *const text{static_cast<std::string *>(data->UserData)};
		text->resize(static_cast<std::size_t>(data->BufTextLen));
		data->Buf = text->data();
	}
	return 0;
}

inline bool InputText(char const *label, std::string &text, ImGuiInputTextFlags const flags) {
	return ImGui::InputText(label, text.data(), text.capacity() + 1, flags | ImGuiInputTextFlags_CallbackResize, ResizeText, &text);
}

// a field with a faint text in it while it is empty
inline bool InputTextHint(char const *label, char const *hint, std::string &text, ImGuiInputTextFlags const flags) {
	return ImGui::InputTextWithHint(label, hint, text.data(), text.capacity() + 1, flags | ImGuiInputTextFlags_CallbackResize, ResizeText, &text);
}

inline bool InputMultiline(char const *label, std::string &text, ImVec2 const size, ImGuiInputTextFlags const flags) {
	return ImGui::InputTextMultiline(label, text.data(), text.capacity() + 1, size, flags | ImGuiInputTextFlags_CallbackResize, ResizeText, &text);
}

} // namespace package_tool
