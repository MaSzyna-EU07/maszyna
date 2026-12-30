#include "stdafx.h"
#include "doctest.h"

#include "application/discordpresence.h"

#include <format>
#include <string_view>

// the texts of the Discord Rich Presence: the library reads them all at each update, also those a mode of the game before made and a
// text made in a block which has ended by then (the speed used to be one)

namespace {

// the fields of DiscordRichPresence the game fills in
struct presence {
	char const *state{nullptr};
	char const *details{nullptr};
	char const *largeImageKey{nullptr};
	char const *largeImageText{nullptr};
	char const *smallImageKey{nullptr};
	char const *smallImageText{nullptr};
};

} // namespace

TEST_CASE("discord presence: every text is one the presence keeps") {
	discord_presence_texts const texts;
	presence shown;
	texts.show(shown);
	CHECK(std::string_view{shown.largeImageText} == "MaSzyna");
	for (auto const *text : {shown.state, shown.details, shown.largeImageKey, shown.smallImageKey, shown.smallImageText}) {
		REQUIRE(text != nullptr);
		CHECK(std::string_view{text}.empty());
	}
}

TEST_CASE("discord presence: a text outlives the block which made it, and the modes after it") {
	discord_presence_texts texts;
	presence shown;
	{
		// longer than what a string holds within itself
		auto const speed{std::format("The speed of the train at this moment: {} km/h", 120)};
		texts.small_image_text = speed;
		texts.state = "Scenery: first";
	}
	texts.show(shown);
	CHECK(std::string_view{shown.smallImageText} == "The speed of the train at this moment: 120 km/h");
	CHECK(shown.smallImageText == texts.small_image_text.c_str());
	// back in the menu, then another scenery
	texts.state = "Scenery: another one, with a name longer than the first";
	texts.show(shown);
	CHECK(std::string_view{shown.state} == "Scenery: another one, with a name longer than the first");
	CHECK(std::string_view{shown.smallImageText} == "The speed of the train at this moment: 120 km/h");
}
