/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "application/lanaddresses.h"
#include "application/phoneserver.h"
#include "application/screensnapshot.h"
#include "application/uilayer.h"
#include "ref/qrcodegen/qrcodegen.hpp"

#include <array>
#include <chrono>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

// the window "Phone / tablet": the timetable and the screens of the cab served to the local network, with the address as a QR code. the server starts
// when the window is first open and goes on until the window's owner does, the window closed or not
class PhonePanel : public ui_panel
{
  public:
	PhonePanel();
	~PhonePanel() override;
	PhonePanel(PhonePanel const &) = delete;
	PhonePanel &operator=(PhonePanel const &) = delete;

	void update() override;
	void render() override;

  private:
	void start();
	void publish();
	void publishScreens();
	void takeTouches();
	void publishRadio();
	void refreshAddresses();
	void renderContents();
	void renderScreenChoice();
	void renderAddress();
	void renderStatus() const;

	std::unique_ptr<PhoneServer> server;
	std::string failure; // why the server couldn't start
	std::vector<lan::Address> addresses;
	std::size_t chosen{0}; // of the addresses
	std::chrono::steady_clock::time_point started{};
	std::chrono::steady_clock::time_point published{};
	std::chrono::steady_clock::time_point timetabled{};
	std::chrono::steady_clock::time_point listed{};
	std::chrono::steady_clock::time_point drawn{};
	// what the window points the phone at
	bool showScreen{false};
	int chosenScreen{0};
	std::vector<std::string> screenNames;
	// the secrets of this run of the server, parts of the address of the QR code
	PhoneSecrets secrets;
	// the address the QR code was made of, and the code: made again only for another address
	std::string codedUrl;
	std::optional<qrcodegen::QrCode> code;
	screen_snapshot::Monitors monitors;
	// the screens watched at the last look, and the image of each sent last
	std::uint64_t watched{0};
	std::array<std::uint64_t, PhoneServer::mostScreens> sent{};
	// of the monitors the images sent are of
	int generation{0};
	// the numbers of the monitors which are displays of a radiotelephone
	std::vector<int> radioScreens;
	// what the radio was told to play last, and the numbers the files of its sounds are served under
	std::string radioPlaying;
	std::map<std::string, int, std::less<>> soundNumbers;
};
