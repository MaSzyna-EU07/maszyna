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

class AdminPanelLayer : public ui_layer
{
  public:
	AdminPanelLayer();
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
	TextField<65> login;
	TextField<129> password;
	TextField<65> setupCode;
	bool firstAdmin{false};
	EncryptionChoice encryption;
	std::string notice; // what became of the last request
	Question question;
	bool questionAsked{false};
	TextField<201> reason;
	TextField<65> search;
	TextField<65> newLogin;
	TextField<129> newPassword;
	TextField<255> newEmail;
	bool newDispatcher{false};
	std::string changedAccount; // whose password is being changed
	TextField<129> changedPassword;
	TextField<65> newAdminLogin;
	TextField<129> newAdminPassword;
	TextField<129> ownPassword;
	TextField<129> ownNewPassword;
	std::string scenery; // of the room shown
	std::string fitted; // the scenery the map was fitted to
	glm::dvec2 middle{0.0}; // of the map [m]
	double scale{0.1}; // [pixels/m]
};

class AdminPanelMode : public MenuMode
{
  public:
	AdminPanelMode() : MenuMode(std::make_shared<AdminPanelLayer>()) {}
	bool update() override;
	void enter() override;
	void exit() override { /* it's the only mode of its run */ }

  private:
	std::chrono::steady_clock::time_point lastUpdate;
};
