/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "network/mp_texts.h"

#include <algorithm>
#include <array>
#include <utility>

namespace network
{

namespace
{

using Text = std::pair<std::string_view, char const *>;

std::string textOf(auto const &texts, std::string_view const key)
{
	auto const known = std::ranges::find(texts, key, &Text::first);
	return known != texts.end() ? STR(known->second) : std::string{};
}

} // namespace

std::string CodeText(std::string_view const code)
{
	static constexpr std::array texts{
	    Text{"auth_required", STRN("The server expected a login.")},
	    Text{"auth_in_progress", STRN("The login is being checked already.")},
	    Text{"protocol_mismatch", STRN("The server and the game are of different versions: both have to be updated to the same one.")},
	    Text{"server_busy", STRN("The server is checking too many logins now.")},
	    Text{"server_stopping", STRN("The server is stopping.")},
	    Text{"token_expired", STRN("The session has ended, give the password again.")},
	    Text{"session_expired", STRN("The session has ended, log in again.")},
	    Text{"too_many_attempts", STRN("Too many failed logins from this address.")},
	    Text{"account_locked", STRN("The account is locked for a few minutes after failed logins.")},
	    Text{"no_scenery", STRN("The server can't use the name of this scenery.")},
	    Text{"bad_credentials", STRN("Wrong login or password.")},
	    Text{"bad_setup_code", STRN("Wrong setup code: it's written in the console of the server.")},
	    Text{"account_blocked", STRN("The account is kept out for a few minutes, as the train moved in a way its speed doesn't allow.")},
	    Text{"server_full", STRN("The server is full.")},
	    Text{"too_many_rooms", STRN("The server has too many sceneries open.")},
	    Text{"room_full", STRN("The room of this scenery is full.")},
	    Text{"other_login", STRN("Your account logged in from another connection.")},
	    Text{"impossible_movement", STRN("Disconnected: the train moved in a way its speed doesn't allow, again and again.")},
	    Text{"kicked_by_admin", STRN("An administrator has disconnected you.")},
	    Text{"password_changed", STRN("An administrator has changed the password of your account.")},
	    Text{"account_deleted", STRN("An administrator has deleted your account.")},
	    Text{"vehicles_taken", STRN("Another player has already taken a vehicle of your train.")},
	    Text{"too_many_vehicles", STRN("There are too many vehicles of players in this scenery.")},
	    Text{"bad_vehicle", STRN("The others can't be shown a vehicle of your train: its files have a name the server doesn't take.")},
	    Text{"muted", STRN("Your account is muted: you can only read the messages.")},
	    Text{"not_found", STRN("It isn't there any more.")},
	    Text{"storage", STRN("The server couldn't write its files, nothing was changed.")},
	    Text{"own_account", STRN("You can't delete the account you are logged in with.")},
	    Text{"login_length", STRN("The login has to have from 3 to 32 characters.")},
	    Text{"login_letters", STRN("The login can't have such characters.")},
	    Text{"login_reserved", STRN("This login is reserved.")},
	    Text{"login_taken", STRN("There is an account with such a login, or one which looks the same.")},
	    Text{"password_length", STRN("The password is too short or too long.")},
	    Text{"password_simple", STRN("The password is too easy to guess.")},
	    Text{"email", STRN("It isn't an e-mail address.")},
	    Text{"email_taken", STRN("There is an account with this e-mail address.")},
	    Text{"unknown_request", STRN("The server doesn't know this request.")},
	};
	return textOf(texts, code);
}

std::string ReasonText(mp_server_message const &msg, std::string const &fallback)
{
	// the administrator's own words, when there are any
	if (msg.code == "kicked_by_admin" && false == msg.reason.empty())
	{
		return msg.reason;
	}
	if (auto text = CodeText(msg.code); false == text.empty())
	{
		return text;
	}
	return msg.reason.empty() ? fallback : msg.reason;
}

std::string RefusalText(mp_server_message const &msg)
{
	static constexpr std::array reasons{
	    Text{"rate", STRN("too many of them at once")},
	    Text{"movement", STRN("the train is further away than its speed takes it")},
	    Text{"position", STRN("sent from where your train isn't")},
	    Text{"vehicles", STRN("too many different vehicles in a short time, the others will see yours later")},
	    Text{"role", STRN("only a dispatcher may send it")},
	    Text{"muted", STRN("your account is muted")},
	};
	auto reason = textOf(reasons, msg.reason);
	if (reason.empty())
	{
		reason = msg.reason;
	}
	auto const what = msg.event_name.empty() ? msg.what : std::format("{} {}", msg.what, msg.event_name);
	return FormatText(STRN("The server refused a message ({}): {}"), what, reason);
}

} // namespace network
