/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "application/phonepanel.h"

#include "application/phonecrypto.h"
#include "application/phonepage.h"
#include "application/timetablesnapshot.h"
#include "ref/qrcodegen/qrcodegen.hpp"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/translation.h"
#include "utilities/utilities.h"

#include "imgui/imgui.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <exception>
#include <nlohmann/json.hpp>

#include <format>

namespace
{

// ports tried from the one asked for on
int constexpr portAttempts{10};
auto constexpr publishTime{std::chrono::milliseconds(500)};
// at most 5 images of a screen a second
auto constexpr screenTime{std::chrono::milliseconds(200)};

auto constexpr listTime{std::chrono::seconds(5)};
// with no device after this long the window says what usually stands in the way
auto constexpr hintTime{std::chrono::seconds(20)};

// the code drawn as squares, black on white with the quiet zone around it, so that it needs no texture of a renderer
void drawCode(std::string const &text)
{
	auto const code{qrcodegen::QrCode::encodeText(text.c_str(), qrcodegen::QrCode::Ecc::MEDIUM)};
	int constexpr quiet{4};
	auto const module{std::max(3.f, std::round(5.f * Global.ui_scale))};
	auto const side{(code.getSize() + 2 * quiet) * module};
	auto const origin{ImGui::GetCursorScreenPos()};
	auto *list{ImGui::GetWindowDrawList()};
	list->AddRectFilled(origin, {origin.x + side, origin.y + side}, IM_COL32_WHITE);
	for (auto y{0}; y < code.getSize(); ++y)
	{
		auto x{0};
		while (x < code.getSize())
		{
			if (false == code.getModule(x, y))
			{
				++x;
				continue;
			}
			auto const first{x};
			while (x < code.getSize() && code.getModule(x, y))
				++x;
			ImVec2 const from{origin.x + (quiet + first) * module, origin.y + (quiet + y) * module};
			list->AddRectFilled(from, {origin.x + (quiet + x) * module, from.y + module}, IM_COL32_BLACK);
		}
	}
	ImGui::Dummy({side, side});
}

} // namespace

PhonePanel::PhonePanel() : ui_panel("Phone / tablet", false) {}

PhonePanel::~PhonePanel() = default;

void PhonePanel::update()
{
	if (server == nullptr && is_open && failure.empty())
		start();
	if (server == nullptr)
		return;

	auto const now{std::chrono::steady_clock::now()};
	if (is_open && now - listed >= listTime)
		refreshAddresses();
	// a device which has just come waits for the next look; nothing is made for nobody
	if (server->Devices() > 0 && now - published >= publishTime)
		publish();
	if (now - drawn >= screenTime)
		publishScreens();
	takeTouches();
	for (auto const &failure : server->TakeFailures())
		ErrorLog(std::format("phone view: {}", failure));
}

void PhonePanel::takeTouches()
{
	auto const touches{server->TakeTouches()};
	// with the camera outside the cab its screens stand still, and would get all the touches once it is back
	if (touches.empty() || FreeFlyModeFlag)
		return;
	auto const &screens{monitors.Current()};
	// those of another cab than the one looked at are let go
	if (monitors.Generation() != generation)
		return;
	for (auto const &touch : touches)
		if (touch.screen < static_cast<int>(screens.size()))
			screen_snapshot::Touch(screens[touch.screen], touch.x, touch.y);
}

void PhonePanel::start()
{
	try
	{
		auto const port{static_cast<std::uint16_t>(std::clamp(Global.remoteTimetablePort, 1, 0xFFFF))};
		// new at every start: only who sees the screen of the computer gets in, and reads what is sent
		secrets = {phone_crypto::Hex(phone_crypto::Random(8)), phone_crypto::Random(phone_crypto::keyBytes)};
		server = std::make_unique<PhoneServer>(port, portAttempts, PhonePage(STR("Scan the QR code shown by the simulator again.")), false, secrets);
		server->PublishFullNote(nlohmann::json(STR("Three devices already watch this. Pick another screen or wait.")).dump());
		for (auto const &reason : server->Rejected())
			WriteLog(std::format("phone timetable: can't listen on {}", reason));
		WriteLog(std::format("phone timetable: listening on port {}", server->Port()));
		started = std::chrono::steady_clock::now();
		refreshAddresses();
		publish();
	}
	catch (std::exception const &error)
	{
		failure = error.what();
		ErrorLog(std::format("phone timetable: can't start: {}", failure));
	}
}

void PhonePanel::publish()
{
	published = std::chrono::steady_clock::now();
	server->PublishTimetable(timetable_snapshot::Timetable());
	server->PublishState(timetable_snapshot::State());
}

void PhonePanel::publishScreens()
{
	drawn = std::chrono::steady_clock::now();
	auto const &screens{monitors.Current()};
	std::vector<std::string> names;
	for (auto const &screen : screens)
		names.push_back(screen.name);
	screenNames = std::move(names);
	if (monitors.Generation() != generation)
	{
		// another cab, maybe with the same names: all the images are sent anew
		generation = monitors.Generation();
		sent = {};
		server->DropFrames();
	}
	server->PublishScreens(screen_snapshot::List(screens));

	// only what some device looks at is copied
	auto const watching{server->Watched()};
	for (auto number{0}; number < std::min(static_cast<int>(screens.size()), PhoneServer::mostScreens); ++number)
	{
		auto const bit{std::uint64_t{1} << number};
		if ((watching & bit) == 0)
			continue;
		if ((watched & bit) == 0)
			sent[number] = 0;
		if (false == server->Ready(number))
			continue;
		server->PublishFrame(number, screen_snapshot::Take(screens[number], sent[number]));
	}
	watched = watching;
}

void PhonePanel::refreshAddresses()
{
	listed = std::chrono::steady_clock::now();
	auto const before{chosen < addresses.size() ? addresses[chosen].ip : std::string{}};
	addresses = lan::Addresses();
	// the choice stays with the address, wherever it is on the new list
	auto const found{std::ranges::find(addresses, before, &lan::Address::ip)};
	chosen = found != addresses.end() ? static_cast<std::size_t>(found - addresses.begin()) : 0;
}

void PhonePanel::render()
{
	if (false == is_open)
		return;
	auto const windowTitle{std::format("{}###phonepanel", STR("Phone / tablet"))};
	if (ImGui::Begin(windowTitle.c_str(), &is_open, ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoFocusOnAppearing))
		renderContents();
	ImGui::End();
}

void PhonePanel::renderContents()
{
	if (ImGui::RadioButton(STR_C("Timetable"), false == showScreen))
		showScreen = false;
	ImGui::SameLine();
	if (ImGui::RadioButton(STR_C("Screen"), showScreen))
		showScreen = true;
	if (showScreen)
		renderScreenChoice();

	if (server == nullptr)
	{
		if (false == failure.empty())
		{
			ImGui::TextUnformatted(STR_C("The server couldn't start:"));
			ImGui::PushTextWrapPos(ImGui::GetFontSize() * 30.f);
			ImGui::TextUnformatted(failure.c_str());
			ImGui::PopTextWrapPos();
			if (ImGui::Button(STR_C("Try again")))
				failure.clear();
		}
		return;
	}
	if (addresses.empty())
		ImGui::TextUnformatted(STR_C("No local network address found. Connect this computer to a network."));
	else
		renderAddress();
	renderStatus();
}

void PhonePanel::renderScreenChoice()
{
	if (screenNames.empty())
	{
		ImGui::TextUnformatted(STR_C("This vehicle has no screens."));
		return;
	}
	chosenScreen = std::clamp(chosenScreen, 0, static_cast<int>(screenNames.size()) - 1);
	auto const label = [this](int const number) { return std::format("{}. {}", number + 1, screenNames[number]); };
	if (ImGui::BeginCombo("##screen", label(chosenScreen).c_str()))
	{
		for (auto number{0}; number < static_cast<int>(screenNames.size()); ++number)
			if (ImGui::Selectable(label(number).c_str(), number == chosenScreen))
				chosenScreen = number;
		ImGui::EndCombo();
	}
}

void PhonePanel::renderAddress()
{
	auto const label = [](lan::Address const &address) { return std::format("{}  ({})", address.ip, address.adapter); };
	if (addresses.size() > 1 && ImGui::BeginCombo(STR_C("Network"), label(addresses[chosen]).c_str()))
	{
		for (std::size_t index = 0; index < addresses.size(); ++index)
			if (ImGui::Selectable(label(addresses[index]).c_str(), index == chosen))
				chosen = index;
		ImGui::EndCombo();
	}
	auto const address{std::format("http://{}:{}/{}", addresses[chosen].ip, server->Port(), showScreen ? "ekran" : "rozklad")};
	// the token and the key are only in the code and in what is copied, not written out: a screenshot or a stream of the
	// game mustn't be enough to read them off. after the '#' goes what the browser keeps to itself
	auto url{address};
	url += showScreen ? std::format("?n={}&t={}", chosenScreen + 1, secrets.token) : std::format("?t={}", secrets.token);
	url += "#k=" + phone_crypto::Hex(secrets.key);
	drawCode(url);
	ImGui::TextUnformatted(address.c_str());
	ImGui::SameLine();
	if (ImGui::SmallButton(STR_C("Copy")))
		ImGui::SetClipboardText(url.c_str());
	ImGui::TextUnformatted(STR_C("Scan the code: the address alone lets no device in."));
}

void PhonePanel::renderStatus() const
{
	auto const devices{server->Devices()};
	ImGui::Bullet();
	ImGui::SameLine();
	ImGui::Text("%s %zu  |  %s %d", STR_C("Running, connected devices:"), devices, STR_C("port:"), static_cast<int>(server->Port()));
	if (devices > 0 || std::chrono::steady_clock::now() - started < hintTime)
		return;

	ImGui::Separator();
	ImGui::PushTextWrapPos(ImGui::GetFontSize() * 30.f);
	ImGui::TextUnformatted(STR_C("Nothing has connected yet. Check that the phone is in the same network (not the guest one, no client isolation on the router) with its VPN off."));
#ifdef _WIN32
	ImGui::TextUnformatted(STR_C("Windows Firewall has to let the simulator in on private networks."));
#else
	ImGui::TextUnformatted(STR_C("A firewall may block the port. To open it:"));
	ImGui::Text("sudo ufw allow %d/tcp", static_cast<int>(server->Port()));
	ImGui::Text("sudo firewall-cmd --add-port=%d/tcp", static_cast<int>(server->Port()));
#endif
	ImGui::PopTextWrapPos();
}
