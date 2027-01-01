#include "stdafx.h"
#include "doctest.h"

#include "world/eventnames.h"
#include "world/eventqueue.h"

#include <cstdint>
#include <format>
#include <memory>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

// which events of a repeated name run and when, as event_manager calls and queues them (event_to_queue() and repeated_names of
// world/eventnames.h, event_queue of world/eventqueue.h). this is what the queue does today, the sceneries are made to it: a name whose first event is
// ignored, for it leads the name, runs nothing at all

namespace {

class vehicle;

// as much of basic_event as the queue takes. Kind: "multiple" runs though it leads its name (multi_event::Ignored()), "addvalues" with
// no delay runs at once (updatevalues_event::is_instant())
struct event {
	std::string m_name;
	std::string kind;
	double m_delay{0.0};
	std::uint64_t order{0};
	event *m_sibling{nullptr};
	bool m_passive{false};
	bool m_lostcalllogged{false};
	int m_inqueue{0};
	double m_launchtime{0.0};
	vehicle const *m_activator{nullptr};
	bool leads{false};

	std::uint64_t StatementOrder() const { return order; }
	void LeadRepeatedName(bool const Lead) { leads = Lead; }
	bool Ignored() const { return leads && kind != "multiple"; }
	bool is_instant() const { return kind == "addvalues" && m_delay == 0.0; }
};

// the events of one name, called at the time 0
class called_name {
public:
	explicit called_name(bool const Joined = false) : joined{Joined} {}

	void add(std::string_view const Kind, double const Delay) {
		auto &added{*made.emplace_back(std::make_unique<event>("ev", std::string{Kind}, Delay, made.size() + 1))};
		if (made.size() == 1)
			added.LeadRepeatedName(names.LeadsAlone(added, joined));
		else
			names.Link(*made.front(), added, joined);
	}

	// the kinds of the events which ran, each with its time
	std::vector<std::string> call(int const Times = 1) {
		event_queue<event> queue;
		for (auto time{0}; time < Times; ++time) {
			// as AddToQuery() does, which takes no call of an event in the queue
			if (made.front()->m_inqueue > 0)
				continue;
			if (auto *queued{event_to_queue(made.front().get(), [this](event const &Event) { ran(Event, 0.0); })}; queued != nullptr) {
				queued->m_inqueue = 1;
				queued->m_launchtime = queued->m_delay;
				queue.insert(*queued);
			}
		}
		// a queue which never ends shows as too many runs, and doesn't stop the tests
		while (false == queue.empty() && runs.size() < 10) {
			if (auto &working{queue.take_first()}; false == working.Ignored() && false == working.m_passive) {
				--working.m_inqueue;
				ran(working, working.m_launchtime);
			}
		}
		return runs;
	}

private:
	void ran(event const &Event, double const Time) { runs.push_back(std::format("{} {}", Event.kind, static_cast<int>(Time))); }

	bool joined;
	repeated_names<event> names;
	std::vector<std::unique_ptr<event>> made;
	std::vector<std::string> runs;
};

using runs = std::vector<std::string>;

} // namespace

TEST_CASE("event queue: one event of a name runs after its delay") {
	called_name name;
	name.add("updatevalues", 5.0);
	CHECK(name.call() == runs{"updatevalues 5"});
}

TEST_CASE("event queue: of two updatevalues of one name none runs") {
	called_name name;
	name.add("updatevalues", 1.0);
	name.add("updatevalues", 5.0);
	CHECK(name.call().empty());
}

TEST_CASE("event queue: of two multiple of one name both run, the second at the time of the first") {
	called_name name;
	name.add("multiple", 1.0);
	name.add("multiple", 5.0);
	CHECK(name.call() == runs{"multiple 1", "multiple 1"});
}

TEST_CASE("event queue: the kind of the first event of the name decides") {
	SUBCASE("a multiple first") {
		called_name name;
		name.add("multiple", 1.0);
		name.add("updatevalues", 5.0);
		CHECK(name.call() == runs{"multiple 1", "updatevalues 1"});
	}
	SUBCASE("a multiple second") {
		called_name name;
		name.add("updatevalues", 1.0);
		name.add("multiple", 5.0);
		CHECK(name.call().empty());
	}
}

TEST_CASE("event queue: after an addvalues run at once the next event keeps its delay, the ones after it take that time") {
	SUBCASE("the first one leads, so it doesn't run") {
		called_name name;
		name.add("addvalues", 0.0);
		name.add("updatevalues", 5.0);
		name.add("updatevalues", 9.0);
		CHECK(name.call() == runs{"updatevalues 5", "updatevalues 5"});
	}
	SUBCASE("joined, it runs") {
		called_name name{true};
		name.add("addvalues", 0.0);
		name.add("updatevalues", 5.0);
		name.add("updatevalues", 9.0);
		CHECK(name.call() == runs{"addvalues 0", "updatevalues 5", "updatevalues 5"});
	}
}

TEST_CASE("event queue: joined events of one name all run at the time of the first") {
	called_name name{true};
	name.add("updatevalues", 1.0);
	name.add("updatevalues", 5.0);
	CHECK(name.call() == runs{"updatevalues 1", "updatevalues 1"});
}

TEST_CASE("event queue: a name with two events behind an addvalues, called twice before the queue runs") {
	// as a counter of axles of a line in linia61.ctr, called by every vehicle passing it. the second call queues the third event, and
	// the second event takes it along as it leaves the queue: it was linked into a ring then, and the game stopped responding
	called_name name;
	name.add("addvalues", 0.0);
	name.add("updatevalues", 0.0);
	name.add("updatevalues", 0.0);
	CHECK(name.call(2) == runs{"updatevalues 0", "updatevalues 0"});
}

TEST_CASE("event queue: an event queued by another call takes the time of the one of its name before it") {
	called_name name;
	name.add("addvalues", 0.0);
	name.add("updatevalues", 5.0);
	name.add("updatevalues", 9.0);
	CHECK(name.call(2) == runs{"updatevalues 5", "updatevalues 5"});
}

TEST_CASE("event queue: the events wait in the order of their times, those of one time in the order they came in") {
	std::vector<event> events;
	for (auto const &[name, time] : std::vector<std::pair<std::string, double>>{{"a", 5.0}, {"b", 1.0}, {"c", 5.0}, {"d", 0.0}, {"e", 1.0}})
		events.push_back({.m_name = name, .m_inqueue = 1, .m_launchtime = time});
	event_queue<event> queue;
	CHECK(queue.empty());
	for (auto &item : events)
		queue.insert(item);
	auto const names = [&queue]() {
		std::string text;
		for (auto const *queued : queue)
			text += queued->m_name;
		return text;
	};
	CHECK(names() == "dbeac");
	CHECK(queue.first().m_name == "d");
	CHECK(queue.take_first().m_name == "d");
	CHECK(names() == "beac");
	queue.clear();
	CHECK(queue.empty());
	// the one taken out is the caller's to mark
	CHECK(events[3].m_inqueue == 1);
	CHECK(events[0].m_inqueue == 0);
}
