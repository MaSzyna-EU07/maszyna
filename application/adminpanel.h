/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

// the panel of the administrators of a multiplayer server, shown instead of the game with --ip <server> --admin

#pragma once

#include "application/menumode.h"
#include "application/encryptionchoice.h"
#include "application/textfield.h"
#include "network/mp_admin.h"

#include <chrono>
#include <string>
#include <utility>

class adminpanel_ui : public ui_layer
{
  public:
	adminpanel_ui();
	void Update(double Seconds) { client.Update(Seconds); }

  private:
	using Player = network::AdminPlayer;
	using Room = network::AdminRoom;
	using Account = network::AdminAccount;

	// what a yes in the question whether to do it does
	struct Question
	{
		std::string text;
		std::string what;
		std::string id;
		bool withReason{false}; // the player is told it
	};

	void render_() override;
	void renderLogin();
	// the fields of the login. returns: whether to log in
	bool renderLoginFields();
	void renderLoginState() const;
	void renderPanel();
	void renderSession();
	void renderRooms();
	void renderPlayers(Room const &Shown);
	void renderPlayer(Player const &One);
	void renderChat(Room const &Shown) const;
	void renderMap(Room const &Shown);
	void renderAccounts();
	void renderAccount(Account const &One);
	void renderNewAccount();
	void renderPasswordPopup();
	void renderAdmins();
	void renderQuestion();
	void logIn();
	void ask(Question Asked);
	Room const *shownRoom();
	void fitMap(ImVec2 const &Size);

	network::AdminClient client;
	text_field<65> login;
	text_field<129> password;
	text_field<65> setupCode;
	bool firstAdmin{false};
	encryption_choice encryption;
	std::string notice; // what became of the last request
	Question question;
	bool questionAsked{false};
	text_field<201> reason;
	text_field<65> search;
	text_field<65> newLogin;
	text_field<129> newPassword;
	text_field<255> newEmail;
	bool newDispatcher{false};
	std::string changedAccount; // whose password is being changed
	text_field<129> changedPassword;
	text_field<65> newAdminLogin;
	text_field<129> newAdminPassword;
	text_field<129> ownPassword;
	text_field<129> ownNewPassword;
	std::string scenery; // of the room shown
	std::string fitted; // the scenery the map was fitted to
	glm::dvec2 middle{0.0}; // of the map [m]
	double scale{0.1}; // [pixels/m]
};

class adminpanel_mode : public menu_mode
{
  public:
	adminpanel_mode() : menu_mode(std::make_shared<adminpanel_ui>()) {}
	bool update() override;
	void enter() override;
	void exit() override { /* it's the only mode of its run */ }

  private:
	std::chrono::steady_clock::time_point lastUpdate;
};
