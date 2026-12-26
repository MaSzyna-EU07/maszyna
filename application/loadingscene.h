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
#include "utilities/functionref.h"

#include <cstdint>
#include <string>
#include <utility>
#include <vector>

struct LoadingPicture
{
	std::vector<std::uint8_t> rgba; // rows from the top. empty: there's no such picture
	int width{0};
	int height{0};
};

// the picture of the file, decoded on a thread of its own: the loader of the textures has the pictures flipped for the main one
LoadingPicture ReadLoadingPicture(std::string const &name);

// how far the loading is, as the main thread tells it
struct LoadingStatus
{
	float progress{0.f}; // of all the stages together, 0 to 1
	std::string text; // what is being done
	std::string notice; // shown at the top of the screen, clear of the trivia and the texts of the backgrounds at the bottom
};

// the loading screen over its background: the trivia, the bar and the wheel, which turns. drawn by the main thread, or
// by the one of LoadingThread with a copy of its own: it reads nothing of the game while it's drawn
class LoadingScene
{
  public:
	struct Contents
	{
		std::string triviaHeader;
		std::vector<std::string> trivia;
		std::string sceneryName;
		std::vector<LoadingPicture> wheel; // its frames, for one turn
	};
	// makes an image of the renderer drawing the scene. srgb: of colours, as a texture; of plain values otherwise. returns: its id
	using ImageMaker = function_ref<std::uint64_t(LoadingPicture const &picture, bool srgb)>;

	LoadingScene() = default;
	explicit LoadingScene(Contents shown) : contents{std::move(shown)} {}

	void MakeImages(ImageMaker maker);
	// the window of imgui the scene is measured in, as large as the screen; ImGui::End() closes it
	static void OpenWindow(ImVec2 size);
	// draws into the list, within the window opened above
	void Draw(ImDrawList &list, ImVec2 size, ImFont *font, LoadingStatus const &status) const;

  private:
	void drawTrivia(ImDrawList &list, ImVec2 size, float fontScale) const;
	void drawNotice(ImDrawList &list, ImVec2 size, float fontScale, std::string const &notice) const;

	Contents contents;
	std::uint64_t gradient{0};
	std::vector<std::uint64_t> wheel; // the images of its frames
};
