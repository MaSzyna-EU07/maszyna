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

// the texts of the Discord Rich Presence. the library is handed bare pointers and reads all of them at each update, so the texts are
// kept here from one update to the next, past the blocks which make them
struct discord_presence_texts {
	std::string state;
	std::string details;
	std::string large_image_key;
	std::string large_image_text{"MaSzyna"};
	std::string small_image_key;
	std::string small_image_text;

	// Presence: DiscordRichPresence. it is to be used before the texts change again
	template <typename Presence_> void show(Presence_ &Presence) const {
		Presence.state = state.c_str();
		Presence.details = details.c_str();
		Presence.largeImageKey = large_image_key.c_str();
		Presence.largeImageText = large_image_text.c_str();
		Presence.smallImageKey = small_image_key.c_str();
		Presence.smallImageText = small_image_text.c_str();
	}
};
