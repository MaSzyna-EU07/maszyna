/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the screen a game started with --ip opens with: the login and the password, the scenery and the train to choose from the lists

#pragma once

#include "application/menumode.h"
#include "application/encryptionchoice.h"
#include "application/textfield.h"
#include "launcher/scenery_scanner.h"
#include "launcher/textures_scanner.h"

#include <chrono>
#include <string>
#include <utility>

class sessionlobby_ui : public ui_layer
{
  public:
	sessionlobby_ui();

	// what is shown until the next try, why the last one ended
	void SetMessage(std::string Text) { message = std::move(Text); }
	// goes on with the session: checks its answers, starts the loading once the player is let in
	void Update(double Seconds);

  private:
	void render_() override;
	void renderAccount();
	void renderSceneries();
	void renderScenery(scenery_desc const &Scenery);
	// whether the scenery is one the player looks for
	bool sought(scenery_desc const &Scenery) const;
	void renderTrains();
	void renderConnect();
	// in the place of the button to connect, once a scenery was begun
	void renderRestart(ImVec2 const &Size);
	// what is still missing to connect, for the player; empty when nothing is
	std::string missing() const;
	void connect();
	void selectGiven();

	ui::vehicles_bank bank;
	scenery_scanner scanner;
	scenery_desc const *scenery{nullptr};
	std::string vehicle; // the player's, "ghostview" for none
	text_field<65> login;
	text_field<129> password;
	text_field<65> search;
	std::string message;
	encryption_choice encryption;
	bool connecting{false};
	bool given{false}; // all was given in the command line, so it connects at once
};

class sessionlobby_mode : public menu_mode
{
  public:
	sessionlobby_mode();
	bool update() override;
	void enter() override;
	void exit() override { /* the session goes on in the next mode */ }

  private:
	sessionlobby_ui &lobby() const { return static_cast<sessionlobby_ui &>(*m_userinterface); }
	std::chrono::steady_clock::time_point lastUpdate;
};
