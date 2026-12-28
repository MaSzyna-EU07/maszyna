/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/


// the changes of the switches and signals the dispatchers of a session make, in the order the server gave them

#pragma once

#include <cstdint>
#include <deque>
#include <optional>
#include <string>
#include <utility>

namespace network
{

struct DispatcherChange
{
	enum class Kind
	{
		event,
		light,
		answer, // of the server to the player's own one: it has a number now
		refusal // the same, without a number: the others don't get it
	};
	Kind kind{Kind::event};
	std::string name;
	int index{0};
	float level{0.0f};
	std::int64_t seq{0}; // the number the server gave it
};

// every game has to end with the change with the highest number, whoever made it. the player's own are run here before they have one, so
// one of another dispatcher may come in between: the own one is then run again at its turn
class DispatcherChanges
{
public:
	// the player's own, run here already
	void Sent(DispatcherChange change) { own.push_back({std::move(change), false}); }
	// from the server; kept until the scenery is ready to run it
	void Came(DispatcherChange change) { queue.push_back(std::move(change)); }
	std::size_t Waiting() const { return queue.size(); }
	// takes the next one out of the queue. returns: what is to be run here for it, if anything
	std::optional<DispatcherChange> Take()
	{
		auto change{std::move(queue.front())};
		queue.pop_front();
		if (change.seq > 0)
		{
			last = change.seq;
		}
		if (change.kind == DispatcherChange::Kind::event || change.kind == DispatcherChange::Kind::light)
		{
			for (auto &waiting : own)
			{
				waiting.overtaken = true;
			}
			return change;
		}
		if (own.empty())
		{
			return std::nullopt;
		}
		auto answered{std::move(own.front())};
		own.pop_front();
		if (change.kind == DispatcherChange::Kind::refusal || false == answered.overtaken)
		{
			return std::nullopt;
		}
		return std::move(answered.change);
	}
	// the number of the last one run here, for the server to send those after it to a player who comes back
	std::int64_t Last() const { return last; }
	// the server numbers them from the start again
	void NewRoom() { last = 0; }
	// the connection is lost: the server sends all after the last one run here again, the player's own too
	void Drop()
	{
		queue.clear();
		own.clear();
	}

private:
	struct Own
	{
		DispatcherChange change;
		bool overtaken; // one of another dispatcher was run here after it
	};
	std::deque<DispatcherChange> queue;
	std::deque<Own> own; // not answered yet
	std::int64_t last{0};
};

} // namespace network
