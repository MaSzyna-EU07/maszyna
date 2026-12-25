/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "application/loadingtrain.h"
#include "utilities/machineload.h"

#include <cstdint>
#include <deque>
#include <functional>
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
	bool preparing{false}; // the graphics are being prepared: the train slows down at the substitute signal
	bool departing{false}; // all is loaded: the train leaves the screen
	std::string text; // what is being done
	std::string notice; // shown at the top of the screen, clear of the trivia and the texts of the backgrounds at the bottom
};

// the loading screen over its background: the trivia, the ammeters and the train running along the bar. drawn by the main thread, or
// by the one of LoadingThread with a copy of its own: it reads nothing of the game while it's drawn
class LoadingScene
{
  public:
	struct Vehicle
	{
		LoadingPicture picture;
		LoadingDrive drive{LoadingDrive::none};
	};
	struct Contents
	{
		std::string triviaHeader;
		std::vector<std::string> trivia;
		std::string sceneryName;
		std::vector<Vehicle> train; // the player's one, from its first vehicle
		float iconHeight{0.f}; // of the row of the ammeters
	};
	// makes an image of the renderer drawing the scene. srgb: of colours, as a texture; of plain values otherwise. returns: its id
	using ImageMaker = std::function<std::uint64_t(LoadingPicture const &picture, bool srgb)>;

	LoadingScene() = default;
	explicit LoadingScene(Contents shown) : contents{std::move(shown)} {}

	void MakeImages(ImageMaker const &maker);
	// the window of imgui the scene is measured in, as large as the screen; ImGui::End() closes it
	static void OpenWindow(ImVec2 size);
	// draws into the list, within the window opened above. the train moves on by the time since the frame before
	void Draw(ImDrawList &list, ImVec2 size, ImFont *font, LoadingStatus const &status);
	// whether the train is gone
	bool HasDeparted() const { return motion.departure >= 1.f; }
	// goes on from where the other scene is
	void ContinueFrom(LoadingScene const &other) { motion = other.motion; }

  private:
	struct Motion
	{
		float train{0.f}; // where the front of the train is, in widths of the screen: it follows the progress as fast as it may go
		float speed{0.f}; // in widths of the screen a second
		float departure{0.f}; // how much of the way out of the screen the train has made
		MachineLoad load; // what the train and the ammeters show of the processor and the disk
		LoadingCrossing crossing;
		LoadingAmmeter processorMeter;
		LoadingAmmeter diskMeter;
	};

	void drawTrivia(ImDrawList &list, ImVec2 size, float fontScale) const;
	void drawNotice(ImDrawList &list, ImVec2 size, float fontScale, std::string const &notice) const;
	void drawTrack(ImDrawList &list, ImVec2 size, LoadingStatus const &status);
	void moveTrain(LoadingStatus const &status);

	Contents contents;
	std::uint64_t gradient{0};
	std::vector<LoadingCar> cars;
	Motion motion;
};
