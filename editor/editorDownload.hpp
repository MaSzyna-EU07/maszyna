/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <algorithm>
#include <array>
#include <climits>
#include <cstddef>
#include <cstdint>
#include <map>
#include <set>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

// the download of an area to the disk cache ahead of its use, the same for the aerial photos and the terrain model: which squares of
// their grid are to be fetched next, in what batches, and what became of them. It neither fetches nor locks anything itself, the
// time is given to it
namespace editor_download
{

using square = std::pair<int, int>; // easting and northing index on the grid of the service

enum class outcome
{
	stored, // in the disk cache
	nothing, // the service has nothing there and won't have: not asked for again
	failed // asked for again after a while
};

// squares handed to a worker, all of one block of the grid, so that one request may bring them
struct ticket
{
	std::vector<square> squares;
	std::uint32_t generation{0};
};

// what became of the area so far
struct progress
{
	int total{0};
	int stored{0}; // those with nothing there included
	int nothing{0};
	int running{0};
	int failed{0}; // waiting to be asked for again
	double retry_in{0.0}; // s to the next try, while there's nothing else to do or the service doesn't answer
	bool held{false}; // the service failed time after time: nothing is asked of it until the next try
	std::string error; // the last one; empty once something came again

	bool complete() const
	{
		return stored == total;
	}
};

class queue
{
  public:
	// another area, or none: what's being fetched for the one before no longer counts
	void set(std::vector<square> const &Squares)
	{
		m_squares.clear();
		m_counts = {};
		for (auto const &key : Squares)
			if (m_squares.try_emplace(key).second)
				++count(phase::waiting);
		forgive();
		m_error.clear();
		++m_generation;
	}
	// the area grown or shrunk: what's known of the squares which stay is kept, with the time of the next try of the ones which failed
	void resize(std::vector<square> const &Squares)
	{
		std::set<square> const wanted(Squares.begin(), Squares.end());
		if (std::ranges::none_of(m_squares, [&wanted](auto const &Known) { return wanted.contains(Known.first); }))
		{
			set(Squares);
			return;
		}
		auto known{std::exchange(m_squares, {})};
		m_counts = {};
		for (auto const &key : wanted)
		{
			auto &entry{m_squares[key]};
			if (auto const found{known.find(key)}; found != known.end())
				entry = found->second;
			// what's being fetched is given up with the area before, and asked for again
			if (entry.where == phase::running)
				entry.where = phase::waiting;
			++count(entry.where);
		}
		find_retry();
		++m_generation;
	}
	std::uint32_t generation() const
	{
		return m_generation;
	}
	// there's something to fetch now
	bool ready(double const Now) const
	{
		return Now >= m_held_until && (count(phase::waiting) > 0 || (count(phase::failed) > 0 && Now >= m_retry_at));
	}
	// the square to fetch nearest to the Focus, with the others to fetch of its block of Side x Side squares of the grid. One which
	// failed goes alone and after all the others: it doesn't take a whole block down with it again
	ticket take(square const &Focus, int const Side, double const Now)
	{
		ticket result{{}, m_generation};
		if (false == ready(Now))
			return result;
		auto const wanted{count(phase::waiting) > 0 ? phase::waiting : phase::failed};
		auto const *nearest{find_nearest(Focus, wanted, Now)};
		if (nearest == nullptr)
			return result;
		if (wanted == phase::failed)
			result.squares.push_back(*nearest);
		else
			result.squares = waiting_in_block(*nearest, Side);
		for (auto const &key : result.squares)
			change(m_squares.at(key), phase::running);
		find_retry();
		return result;
	}
	// a square of the ticket fetched, or not; one of an area given up since is passed over
	void report(ticket const &Ticket, square const &Square, outcome const Outcome, double const Now, std::string_view const Error = {})
	{
		auto const found{m_squares.find(Square)};
		if (Ticket.generation != m_generation || found == m_squares.end())
			return;
		auto &entry{found->second};
		if (Outcome != outcome::failed)
		{
			change(entry, Outcome == outcome::stored ? phase::stored : phase::nothing);
			m_error.clear();
			m_failures = 0;
			m_hold = first_hold;
			m_held_until = 0.0;
			return;
		}
		++entry.tries;
		entry.retry_at = Now + std::min(longest_wait, first_wait * static_cast<double>(1 << std::min(entry.tries - 1, 10)));
		change(entry, phase::failed);
		find_retry();
		m_error = Error;
	}
	// a square of the area which came another way, as one asked for around the camera
	void found(square const &Square)
	{
		if (auto const known{m_squares.find(Square)}; known != m_squares.end() && known->second.where == phase::waiting)
			change(known->second, phase::stored);
	}
	// a request which brought nothing at all: after a few of them in a row the service is left alone for a while, longer each time
	void request_failed(ticket const &Ticket, double const Now)
	{
		if (Ticket.generation != m_generation)
			return;
		++m_failures;
		if (m_failures < failures_to_hold)
			return;
		m_failures = 0;
		m_held_until = Now + m_hold;
		m_hold = std::min(longest_wait, m_hold * 2.0);
	}
	// everything which failed asked for again at once
	void retry()
	{
		for (auto &[key, entry] : m_squares)
			if (entry.where == phase::failed)
				change(entry, phase::waiting);
		forgive();
	}
	progress state(double const Now) const
	{
		progress result;
		result.total = static_cast<int>(m_squares.size());
		result.nothing = count(phase::nothing);
		result.stored = count(phase::stored) + result.nothing;
		result.running = count(phase::running);
		result.failed = count(phase::failed);
		result.held = Now < m_held_until && false == result.complete();
		if (result.held)
			result.retry_in = m_held_until - Now;
		else if (result.failed > 0 && count(phase::waiting) == 0)
			result.retry_in = std::max(0.0, m_retry_at - Now);
		result.error = m_error;
		return result;
	}
	// the squares the service didn't give, to be shown on the map
	std::vector<square> failed() const
	{
		std::vector<square> result;
		for (auto const &[key, entry] : m_squares)
			if (entry.where == phase::failed)
				result.push_back(key);
		return result;
	}

	static double constexpr first_wait{30.0}; // s before a square which failed is asked for again, twice as long each time
	static double constexpr first_hold{60.0}; // s the service is left alone, twice as long each time
	static double constexpr longest_wait{600.0};
	static int constexpr failures_to_hold{6};

  private:
	enum class phase
	{
		waiting,
		running,
		stored,
		nothing,
		failed,
		count_
	};
	struct entry
	{
		phase where{phase::waiting};
		int tries{0};
		double retry_at{0.0};
	};

	int &count(phase const Phase)
	{
		return m_counts[static_cast<std::size_t>(Phase)];
	}
	int count(phase const Phase) const
	{
		return m_counts[static_cast<std::size_t>(Phase)];
	}
	void change(entry &Entry, phase const Phase)
	{
		--count(Entry.where);
		++count(Phase);
		Entry.where = Phase;
	}
	void forgive()
	{
		m_failures = 0;
		m_hold = first_hold;
		m_held_until = 0.0;
		m_retry_at = 0.0;
	}
	void find_retry()
	{
		m_retry_at = 0.0;
		for (auto const &[key, entry] : m_squares)
			if (entry.where == phase::failed && (m_retry_at == 0.0 || entry.retry_at < m_retry_at))
				m_retry_at = entry.retry_at;
	}
	square const *find_nearest(square const &Focus, phase const Wanted, double const Now) const
	{
		square const *result{nullptr};
		auto best{LLONG_MAX};
		for (auto const &[key, entry] : m_squares)
		{
			if (entry.where != Wanted || (Wanted == phase::failed && Now < entry.retry_at))
				continue;
			auto const dx{static_cast<long long>(key.first) - Focus.first};
			auto const dy{static_cast<long long>(key.second) - Focus.second};
			if (auto const distance{dx * dx + dy * dy}; distance < best)
			{
				best = distance;
				result = &key;
			}
		}
		return result;
	}
	std::vector<square> waiting_in_block(square const &Square, int const Side) const
	{
		std::vector<square> result;
		auto const [x, y]{block_of(Square, Side)};
		for (int dy = 0; dy < Side; ++dy)
			for (int dx = 0; dx < Side; ++dx)
				if (auto const found{m_squares.find({x + dx, y + dy})}; found != m_squares.end() && found->second.where == phase::waiting)
					result.push_back(found->first);
		return result;
	}

  public:
	// the first square, the south-western one, of the block of Side x Side squares the square is in
	static square block_of(square const &Square, int const Side)
	{
		auto const first = [Side](int const Index) { return Index - ((Index % Side) + Side) % Side; };
		return {first(Square.first), first(Square.second)};
	}

  private:
	std::map<square, entry> m_squares;
	std::array<int, static_cast<std::size_t>(phase::count_)> m_counts{};
	std::uint32_t m_generation{0};
	std::string m_error;
	int m_failures{0}; // requests failed in a row
	double m_hold{first_hold};
	double m_held_until{0.0};
	double m_retry_at{0.0}; // the earliest of the failed ones
};

// what the user is told of a download, the first of these which holds
enum class condition
{
	no_client, // this build can't fetch anything
	switched_off,
	no_place, // it isn't known where the scenery lies
	no_area,
	outside, // the service covers no part of the area
	complete,
	held, // the service doesn't answer: the next try in a while
	retrying, // only the ones which failed are left
	downloading
};

struct circumstances
{
	bool client{true};
	bool on{true};
	bool placed{true};
	bool area{true};
};

inline condition condition_of(circumstances const &Around, progress const &Progress)
{
	using enum condition;
	if (false == Around.client)
		return no_client;
	if (false == Around.on)
		return switched_off;
	if (false == Around.placed)
		return no_place;
	if (false == Around.area)
		return no_area;
	if (Progress.total == 0)
		return outside;
	if (Progress.complete())
		return complete;
	if (Progress.held)
		return held;
	if (Progress.failed > 0 && Progress.running == 0 && Progress.stored + Progress.failed == Progress.total)
		return retrying;
	return downloading;
}

struct report
{
	editor_download::condition condition;
	editor_download::progress progress;
};

// why a request failed, of what the http client tells
enum class fault
{
	none,
	timeout, // the service didn't answer in time
	connection, // there's no way to the service: the network, the name, the certificates
	service, // it answered with an error, or with something else than asked for
	disk // what came can't be kept
};

// what a download which can't be kept tells
char constexpr not_written[]{"can't be written to the disk"};

inline fault fault_of(std::string_view const Error)
{
	if (Error.empty())
		return fault::none;
	auto const tells = [Error](std::string_view const Text) { return Error.find(Text) != std::string_view::npos; };
	// WinHTTP and libcurl
	if (tells(not_written))
		return fault::disk;
	if (tells("WinHTTP error 12002") || tells("imeout") || tells("timed out"))
		return fault::timeout;
	if (tells("WinHTTP") || tells("WinHttp") || tells("ouldn't") || tells("ould not") || tells("SSL") || tells("onnect"))
		return fault::connection;
	return fault::service;
}

} // namespace editor_download
