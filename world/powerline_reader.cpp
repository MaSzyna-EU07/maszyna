/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "world/powerline_reader.h"
#include "utilities/parser.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <utility>

namespace powerline
{

EntryReader::EntryReader(cParser &Input, std::string_view const End) : input{Input}, end{End} {}

std::string EntryReader::Next(bool const ToLower)
{
	if (hasPending)
	{
		hasPending = false;
		auto token{std::exchange(pending, std::string{})};
		if (ToLower)
		{
			std::ranges::transform(token, token.begin(), [](unsigned char const Letter) { return static_cast<char>(std::tolower(Letter)); });
		}
		return token;
	}
	return input.getToken<std::string>(ToLower);
}

void EntryReader::Unread(std::string Token)
{
	pending = std::move(Token);
	hasPending = true;
}

bool EntryReader::isEnd(std::string_view const Token) const
{
	return std::ranges::equal(Token, end, [](char const Left, char const Right) { return std::tolower(static_cast<unsigned char>(Left)) == Right; });
}

bool EntryReader::AtEnd()
{
	auto token{Next(false)};
	auto const atEnd{token.empty() || isEnd(token)};
	Unread(std::move(token));
	return atEnd;
}

bool EntryReader::Word(std::string &Value, bool const ToLower)
{
	auto token{Next(ToLower)};
	if (token.empty() || isEnd(token))
	{
		Unread(std::move(token));
		return false;
	}
	Value = std::move(token);
	return true;
}

bool EntryReader::Number(double &Value)
{
	std::string text;
	if (false == Word(text))
	{
		return false;
	}
	char *rest{nullptr};
	auto const read{std::strtod(text.c_str(), &rest)};
	if (rest == text.c_str() || *rest != '\0' || false == std::isfinite(read))
	{
		return false;
	}
	Value = read;
	return true;
}

void EntryReader::SkipToEnd()
{
	auto token{Next()};
	while (false == token.empty() && false == isEnd(token))
	{
		token = Next();
	}
}

} // namespace powerline
