/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

// an image of a screen, RGBA, 4 bytes a pixel, from the top row down
struct ScreenImage
{
	int width{0};
	int height{0};
	std::vector<std::uint8_t> pixels;
};

// the timetable and the screens of the cab shown to phones and tablets of the local network: a small http server on a thread of its own. it only reads:
// GET of the page (/, /rozklad and /ekran), of the timetable (/api/timetable.json), of the image of a screen
// (/screen/<number>.jpg) and of the stream of changes (/events, with ?screen=<number> for the images of one screen too).
// given a token, every request has to carry it as t=<token>.
// whatever else is asked for gets 404, and a peer outside the local network is dropped. no file of the machine is reachable.
// the game gives it texts to serve; the thread of the server never reads the game
// what a device has to know to get anything: both are shown with the QR code
struct PhoneSecrets
{
	// carried by every request
	std::string token;
	// 32 bytes: the data and the images are encrypted with it, the page itself is not
	std::string key;
};

class PhoneServer
{
  public:
	// makes the bytes of a jpeg file of an image; run on the thread of the server
	using Encoder = std::function<std::string(ScreenImage const &)>;
	// screens a device can watch, numbered from 0
	static int constexpr mostScreens{64};
	// devices which watch one screen, or the timetable, at once
	static int constexpr mostPerScreen{3};
	// listens on the first free port of port .. port + attempts - 1 (port 0: one picked by the system). throws, with the
	// reason of every port, when none can be had. localOnly: on 127.0.0.1 alone, out of sight of the network (the tests)
	PhoneServer(std::uint16_t port, int attempts, std::string page, bool localOnly = false, Encoder encoder = {}, PhoneSecrets secrets = {});
	~PhoneServer();
	PhoneServer(PhoneServer const &) = delete;
	PhoneServer &operator=(PhoneServer const &) = delete;

	std::uint16_t Port() const;
	// why the ports before Port() couldn't be had, a line each
	std::vector<std::string> const &Rejected() const;
	// the timetable and the state of the train (clock, station), as json of one line each; sent to the devices watching
	// when they differ from the ones before
	void PublishTimetable(std::string json);
	void PublishState(std::string json);
	// the list of the screens, as json of one line; another list drops the images kept of the one before
	void PublishScreens(std::string json);
	// a new image of the screen of this number
	void PublishFrame(int screen, ScreenImage image);
	// what a device refused for lack of room is told, as a json string of one line
	void PublishFullNote(std::string json);
	// false while the image given last for this screen still waits to be encoded: a newer one would only pile up
	bool Ready(int screen) const;
	// which screens some device watches now, a bit for each number
	std::uint64_t Watched() const;
	// how many machines watch the stream of changes now
	std::size_t Devices() const;

  private:
	struct State;
	std::unique_ptr<State> impl;
};
