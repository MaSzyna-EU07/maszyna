/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

// what a device has to know to get anything: both are shown with the QR code
struct PhoneSecrets
{
	// carried by every request
	std::string token;
	// 32 bytes: the data, the images and the touches are encrypted with it, the page itself is not
	std::string key;
};

// how long the server waits
struct PhoneTimes
{
	// for the headers: short, as whoever opens a connection holds one before showing the token
	std::chrono::milliseconds request{3000};
	// for the game to take the touches: past it nobody drives (the editor is open, say), and a touch would come to the cab much
	// later than it was made
	std::chrono::milliseconds touch{1000};
	// for a device to confirm what was sent to it: one which left the network without a word gives its place back
	std::chrono::seconds lost{20};
};

// a touch of the image of a screen, 0 to 1 from its top left corner
struct PhoneTouch
{
	int screen{0};
	float x{0.f};
	float y{0.f};
};

// thrown by the server which can't have any port, with the reason of every one
class NoFreePort : public std::runtime_error
{
  public:
	using std::runtime_error::runtime_error;
};

// the timetable and the screens of the cab shown to phones and tablets of the local network: a small http server on a thread
// of its own. it answers GET of the page (/, /rozklad and /ekran), of the timetable (/api/timetable.json, for other programs),
// of the image of a screen (/screen/<number>.jpg), of a sound of the radio (/sound/<number>.wav) and of the stream of changes (/events, with ?screen=<number> for the images
// of one screen too, and &radio=1 from a device which plays the radio), and POST of a touch (/touch).
// given a token, every request has to carry it as t=<token>. a peer outside the local network is dropped. no file of the
// machine is reachable. the game gives it texts to serve and takes the touches; the thread of the server never reads the game
class PhoneServer
{
  public:
	// makes the bytes of a jpeg file; run on the thread of the server
	using Picture = std::function<std::string()>;
	// makes the bytes of a wav file; run on the thread of the server
	using Sound = std::function<std::string()>;
	// screens a device can watch, numbered from 0
	static int constexpr mostScreens{64};
	// devices which watch one screen, or the timetable, at once
	static int constexpr mostPerScreen{3};
	// touches waiting for TakeTouches(); more are refused
	static std::size_t constexpr mostTouches{32};
	static std::uint16_t constexpr defaultPort{7424};
	// the port asked for, or the default one for a number which isn't a port
	static std::uint16_t PortOf(int asked);
	// listens on the first free port of port .. port + attempts - 1 (port 0: one picked by the system). throws, with the
	// reason of every port, when none can be had. localOnly: on 127.0.0.1 alone, out of sight of the network (the tests)
	PhoneServer(std::uint16_t port, int attempts, std::string page, bool localOnly = false, PhoneSecrets secrets = {}, PhoneTimes times = {});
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
	// the names of the screens; one is told apart by its place on the list
	void PublishScreens(std::vector<std::string> const &names);
	// forgets the images and the touches: the screens are others now, whatever their names
	void DropFrames();
	// a new image of the screen of this number
	void PublishFrame(int screen, Picture picture);
	// what a device refused for lack of room is told, as a json string of one line
	void PublishFullNote(std::string json);
	// what the radio of the cab plays now, as json of one line, sent with its age to every device when called, and to one which comes
	// later. sounds: those the json names, by their numbers, served as /sound/<number>.wav; one already given isn't made again
	void PublishRadio(std::string json, std::map<int, Sound> sounds);
	// false while the image given last for this screen still waits to be made: a newer one would only pile up
	bool Ready(int screen) const;
	// which screens some device watches now, a bit for each number
	std::uint64_t Watched() const;
	// how many machines watch the stream of changes now
	std::size_t Devices() const;
	// how many devices play the radio of the cab now
	std::size_t Listening() const;
	// the touches since the last call. only a device which has the key and watches the screen can make one, and each only once.
	// none without a key. to be called all the time: left alone for PhoneTimes::touch, the server refuses touches and lets go of
	// those it has
	std::vector<PhoneTouch> TakeTouches();
	// what went wrong on the thread of the server since the last call, a line each, the same thing in a row once
	std::vector<std::string> TakeFailures();

  private:
	struct State;
	std::unique_ptr<State> impl;
};
