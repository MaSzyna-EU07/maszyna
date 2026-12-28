/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "network/server/credentials.h"

#include <algorithm>
#include <array>
#include <bit>
#include <charconv>
#include <cstdint>
#include <format>
#include <set>
#include <vector>

#include "application/phonecrypto.h"
#include "network/mp_protocol.h"
#include "network/server/scrypt.h"
#include "utilities/utilities.h"

namespace network::mp_server
{

namespace
{

// the letters of U+00C0 to U+017F without their marks; ? for the two which are no letters
constexpr char32_t firstMarked{0xC0};
constexpr std::string_view plainLetters{
    "aaaaaaaceeeeiiiidnooooo?ouuuuytsaaaaaaaceeeeiiiidnooooo?ouuuuyty"
    "aaaaaaccccccccddddeeeeeeeeeegggggggghhhhiiiiiiiiiiiijjkkklllllll"
    "lllnnnnnnnnnoooooooorrrrrrssssssssttttttuuuuuuuuuuuuwwyyyzzzzzzs"};

char32_t smallLetter(char32_t const letter)
{
	if (letter < 0x80)
	{
		return letter >= 'A' && letter <= 'Z' ? letter + 0x20 : letter;
	}
	if (letter >= 0xC0 && letter <= 0xDE && letter != 0xD7)
	{
		return letter + 0x20;
	}
	if (letter == 0x178)
	{
		return 0xFF;
	}
	// pairs of a capital and a small one, the capital at an even place except in two rows
	bool const capitalOdd{(letter >= 0x139 && letter <= 0x148) || (letter >= 0x179 && letter <= 0x17E)};
	bool const paired{letter >= 0x100 && letter <= 0x17E && letter != 0x130 && letter != 0x131 && letter != 0x138 && letter != 0x149};
	return paired && (letter % 2 == 1) == capitalOdd ? letter + 1 : letter;
}

bool isMarkedLetter(char32_t const letter)
{
	return letter >= firstMarked && letter < firstMarked + plainLetters.size() && plainLetters[letter - firstMarked] != '?';
}

void append(std::string &text, char32_t const letter)
{
	if (letter < 0x80)
	{
		text.push_back(static_cast<char>(letter));
	}
	else if (letter < 0x800)
	{
		text.push_back(static_cast<char>(0xC0 | (letter >> 6)));
		text.push_back(static_cast<char>(0x80 | (letter & 0x3F)));
	}
	else
	{
		// no letter of a login the rules let in, only told from the others
		text += std::format("<{:x}>", static_cast<std::uint32_t>(letter));
	}
}

std::u32string letters(std::string_view const text)
{
	std::u32string out;
	if (false == utf8_to_utf32(ensure_utf8(text), out))
	{
		out.clear();
	}
	return out;
}

std::string_view trimmed(std::string_view text)
{
	text.remove_prefix(std::min(text.find_first_not_of(' '), text.size()));
	return text.substr(0, text.find_last_not_of(' ') + 1);
}

// a hash as it's kept
struct KeptPassword
{
	ScryptCost cost;
	std::string salt; // the hexadecimal digits themselves go into scrypt
	std::string key;
};

constexpr std::size_t keyBytes{64};
constexpr ScryptCost oldCost{16384, 8, 1};

std::optional<std::uint32_t> number(std::string_view const text)
{
	std::uint32_t value{0};
	auto const [end, error]{std::from_chars(text.data(), text.data() + text.size(), value)};
	return error == std::errc{} && end == text.data() + text.size() ? std::optional{value} : std::nullopt;
}

std::vector<std::string_view> split(std::string_view text)
{
	std::vector<std::string_view> parts;
	for (auto at{text.find(':')}; at != std::string_view::npos; at = text.find(':'))
	{
		parts.push_back(text.substr(0, at));
		text.remove_prefix(at + 1);
	}
	parts.push_back(text);
	return parts;
}

// the cost of a file someone wrote by hand could take all of the memory
bool isSensible(ScryptCost const &cost)
{
	return std::has_single_bit(cost.n) && cost.n >= 1024 && cost.n <= 131072 && cost.r >= 1 && cost.r <= 16 && cost.p >= 1 && cost.p <= 16;
}

std::optional<KeptPassword> readHash(std::string_view const hash)
{
	auto const parts{split(hash)};
	KeptPassword kept;
	if (parts.size() == 2)
	{
		kept = {oldCost, std::string{parts[0]}, phone_crypto::FromHex(parts[1])};
	}
	else if (parts.size() == 6 && parts[0] == "scrypt")
	{
		auto const n{number(parts[1])};
		auto const r{number(parts[2])};
		auto const p{number(parts[3])};
		if (false == n.has_value() || false == r.has_value() || false == p.has_value())
		{
			return std::nullopt;
		}
		kept = {{*n, *r, *p}, std::string{parts[4]}, phone_crypto::FromHex(parts[5])};
	}
	if (kept.salt.empty() || kept.key.size() != keyBytes || false == isSensible(kept.cost))
	{
		return std::nullopt;
	}
	return kept;
}

} // namespace

std::string LoginKey(std::string_view const login)
{
	std::string key;
	for (char32_t const letter : letters(trimmed(login)))
	{
		append(key, smallLetter(letter));
	}
	return key;
}

std::string LoginLook(std::string_view const login)
{
	std::string look;
	for (char32_t const letter : letters(login))
	{
		char32_t const plain{smallLetter(isMarkedLetter(letter) ? static_cast<char32_t>(plainLetters[letter - firstMarked]) : letter)};
		if (plain == '1' || plain == 'l')
		{
			look.push_back('i');
		}
		else if (plain == '0')
		{
			look.push_back('o');
		}
		else if (plain >= 0x80 || IsAsciiAlnum(static_cast<unsigned char>(plain)))
		{
			append(look, plain);
		}
	}
	return look;
}

Mistake CheckLogin(std::string_view const login)
{
	auto const text{letters(login)};
	if (text.size() < 3 || login.size() > 64)
	{
		return "login_length";
	}
	auto const isLetter{[](char32_t const letter) { return letter < 0x80 ? IsAsciiAlnum(static_cast<unsigned char>(letter)) : isMarkedLetter(letter); }};
	auto const isAllowed{[&isLetter](char32_t const letter) { return isLetter(letter) || std::u32string_view{U" ._-"}.find(letter) != std::u32string_view::npos; }};
	if (false == isLetter(text.front()) || false == isLetter(text.back()) || false == std::ranges::all_of(text, isAllowed))
	{
		return "login_letters";
	}
	return {};
}

Mistake CheckPlayerLogin(std::string_view const login)
{
	static constexpr std::array<std::string_view, 10> reserved{"system", "server", "serwer", "admin", "administrator", "root", "moderator", "dispatcher", "dyzurny", "dyzurny ruchu"};
	if (auto const mistake{CheckLogin(login)}; false == mistake.empty())
	{
		return mistake;
	}
	auto const look{LoginLook(login)};
	return std::ranges::any_of(reserved, [&look](std::string_view const name) { return LoginLook(name) == look; }) ? "login_reserved" : Mistake{};
}

Mistake CheckPassword(std::string_view const password, std::string_view const login, std::size_t const shortest)
{
	auto const text{letters(password)};
	if (text.size() < shortest || password.size() > longestPassword)
	{
		return "password_length";
	}
	bool const holdsLogin{login.size() >= 4 && LoginKey(password).find(LoginKey(login)) != std::string::npos};
	if (std::set<char32_t>(text.begin(), text.end()).size() < 5 || holdsLogin)
	{
		return "password_simple";
	}
	return {};
}

Mistake CheckEmail(std::string_view const email)
{
	if (email.empty())
	{
		return {};
	}
	auto const at{email.find('@')};
	bool const oneAt{at != std::string_view::npos && at > 0 && email.find('@', at + 1) == std::string_view::npos};
	bool const plain{std::ranges::all_of(email, [](unsigned char const c) { return c > 0x20 && c < 0x7F; })};
	if (email.size() > 254 || false == oneAt || false == plain)
	{
		return "email";
	}
	auto const domain{email.substr(at + 1)};
	bool const dotted{domain.find('.') != std::string_view::npos && domain.front() != '.' && domain.back() != '.' && domain.find("..") == std::string_view::npos};
	return dotted ? Mistake{} : "email";
}

std::string HashPassword(std::string_view const password)
{
	ScryptCost const cost;
	auto const salt{phone_crypto::Hex(phone_crypto::Random(16))};
	return std::format("scrypt:{}:{}:{}:{}:{}", cost.n, cost.r, cost.p, salt, phone_crypto::Hex(Scrypt(password, salt, cost, keyBytes)));
}

bool VerifyPassword(std::string_view const password, std::string_view const hash)
{
	auto const kept{readHash(hash)};
	return kept.has_value() && SameSecret(Scrypt(password, kept->salt, kept->cost, keyBytes), kept->key);
}

bool IsPasswordHash(std::string_view const hash)
{
	return readHash(hash).has_value();
}

bool IsWeakHash(std::string_view const hash)
{
	auto const kept{readHash(hash)};
	ScryptCost const cost;
	return kept.has_value() && std::uint64_t{kept->cost.n} * kept->cost.r * kept->cost.p < std::uint64_t{cost.n} * cost.r * cost.p;
}

void VerifyNothing(std::string_view const password)
{
	// the result is let go of: only the time counts
	static_cast<void>(Scrypt(password, "0000000000000000", ScryptCost{}, keyBytes));
}

} // namespace network::mp_server
