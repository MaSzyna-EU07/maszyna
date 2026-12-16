#include "stdafx.h"
#include "doctest.h"

#include "world/eventnames.h"

#include <cstdint>
#include <deque>
#include <memory>
#include <string>
#include <unordered_set>
#include <vector>

// the events of a repeated name (world/eventnames.h, event_manager::insert()): they follow in the order of their statements in the
// file, the first one leading them without running, whatever order the regions of the logic load in and are let go of (world.regions)

namespace {

struct event {
	std::string m_name;
	event *m_sibling{nullptr};
	bool m_passive{true};
	std::uint64_t order{0};
	bool leads{false};

	std::uint64_t StatementOrder() const { return order; }
	void LeadRepeatedName(bool const Lead) { leads = Lead; }
};

// the events of one name as event_manager keeps them: all of them, and the one the name leads to
class events_of_name {
public:
	explicit events_of_name(bool const Joined = false) : joined{Joined} {}

	// the statement of the first event of the name in the file, as the statement table of the logic cache gives it
	void first_in_file(std::uint64_t const Order) { names.FirstInFile("ev", Order); }

	event *insert(std::uint64_t const Order) {
		auto *added{made.emplace_back(std::make_unique<event>(event{"ev", nullptr, true, Order, false})).get()};
		alive.push_back(added);
		if (first == nullptr) {
			first = added;
			added->LeadRepeatedName(names.LeadsAlone(*added, joined));
		}
		else if (names.Link(*first, *added, joined)) {
			first = added;
		}
		return added;
	}

	// as a region is let go of: the name goes to the first of the events left in the order of the statements
	void take_out(std::unordered_set<event const *> const &Taken) {
		std::erase_if(alive, [&Taken](event const *Event) { return Taken.contains(Event); });
		repeated_names<event>::Relink(alive, Taken);
		if (false == Taken.contains(first))
			return;
		first = nullptr;
		for (auto *left : alive) {
			if (first == nullptr || left->order < first->order)
				first = left;
		}
	}

	std::vector<event *> chain() const {
		std::vector<event *> result;
		for (auto *item{first}; item != nullptr && result.size() < 16; item = item->m_sibling)
			result.push_back(item);
		return result;
	}

private:
	bool joined;
	repeated_names<event> names;
	std::deque<std::unique_ptr<event>> made;
	std::vector<event *> alive;
	event *first{nullptr};
};

} // namespace

TEST_CASE("events of a repeated name inserted in the order of the file: the first leads, the later ones follow it, as they always did") {
	events_of_name events;
	auto *first{events.insert(1)};
	auto *second{events.insert(2)};
	auto *third{events.insert(3)};
	CHECK(events.chain() == std::vector<event *>{first, second, third});
	CHECK(first->leads);
	CHECK_FALSE(second->leads);
	CHECK_FALSE(third->leads);
	// the first keeps whether it is only scanned, the ones appended to it are queued
	CHECK(first->m_passive);
	CHECK_FALSE(second->m_passive);
	CHECK_FALSE(third->m_passive);
}

TEST_CASE("events of a repeated name inserted out of the order of the file follow the order of their statements") {
	events_of_name events;
	auto *later{events.insert(20)};
	auto *earliest{events.insert(5)};
	auto *middle{events.insert(12)};
	CHECK(events.chain() == std::vector<event *>{earliest, middle, later});
	CHECK(earliest->leads);
	CHECK(earliest->m_passive);
	CHECK_FALSE(middle->leads);
	CHECK_FALSE(later->leads);
	CHECK_FALSE(later->m_passive);
}

TEST_CASE("the event of a region let go of and loaded again takes the lead back, and nothing outside the region has it appended") {
	events_of_name events;
	auto const *lead{events.insert(5)};
	auto *kept{events.insert(9)};
	events.take_out({lead});
	// the event left runs, as it does with the region in
	CHECK(events.chain() == std::vector<event *>{kept});
	CHECK_FALSE(kept->leads);
	// a region loading for the first time meanwhile adds to them, and doesn't make the event left lead
	auto *added{events.insert(12)};
	CHECK(events.chain() == std::vector<event *>{kept, added});
	CHECK_FALSE(kept->leads);
	// the region loads again: its event leads, and the others follow it
	auto *back{events.insert(5)};
	CHECK(events.chain() == std::vector<event *>{back, kept, added});
	CHECK(back->leads);
	CHECK_FALSE(kept->leads);
	CHECK_FALSE(added->leads);
}

TEST_CASE("an event of a later statement than the first of its name doesn't take the lead while the first is let go of") {
	// a name with events in three regions, of statements 1, 3 and 5
	events_of_name events;
	auto const *first{events.insert(1)};
	auto *middle{events.insert(3)};
	auto *last{events.insert(5)};
	events.take_out({first});
	CHECK(events.chain() == std::vector<event *>{middle, last});
	CHECK_FALSE(middle->leads);
	events.take_out({middle});
	CHECK(events.chain() == std::vector<event *>{last});
	CHECK_FALSE(last->leads);
	// the region of the middle one loads again: both run, as they do in a whole load
	auto *middleback{events.insert(3)};
	CHECK(events.chain() == std::vector<event *>{middleback, last});
	CHECK_FALSE(middleback->leads);
	CHECK_FALSE(last->leads);
	// and the region of the first one: it leads again
	auto *firstback{events.insert(1)};
	CHECK(events.chain() == std::vector<event *>{firstback, middleback, last});
	CHECK(firstback->leads);
	CHECK_FALSE(middleback->leads);
	CHECK_FALSE(last->leads);
}

TEST_CASE("events of a repeated name loading for the first time before the first of the name run until it loads") {
	events_of_name events;
	events.first_in_file(5);
	auto *later{events.insert(20)};
	auto *middle{events.insert(12)};
	CHECK(events.chain() == std::vector<event *>{middle, later});
	CHECK_FALSE(middle->leads);
	CHECK_FALSE(later->leads);
	auto *first{events.insert(5)};
	CHECK(events.chain() == std::vector<event *>{first, middle, later});
	CHECK(first->leads);
	CHECK_FALSE(middle->leads);
	CHECK_FALSE(later->leads);
}

TEST_CASE("the first event of a repeated name the logic cache knows leads it while it is loaded alone, as a whole load ignores it") {
	events_of_name events;
	events.first_in_file(5);
	auto *first{events.insert(5)};
	CHECK(events.chain() == std::vector<event *>{first});
	CHECK(first->leads);
	CHECK(first->m_passive);
	auto *later{events.insert(12)};
	CHECK(events.chain() == std::vector<event *>{first, later});
	CHECK(first->leads);
	CHECK_FALSE(later->leads);
	// let go of with the others and loaded again alone, it leads again
	events.take_out({first, later});
	auto *back{events.insert(5)};
	CHECK(events.chain() == std::vector<event *>{back});
	CHECK(back->leads);
}

TEST_CASE("an event loaded alone doesn't lead its name unless the logic cache knows it as the first of a repeated name") {
	// without the cache the first of the name isn't known
	events_of_name unknown;
	auto *alone{unknown.insert(5)};
	CHECK_FALSE(alone->leads);
	// a later event of a repeated name runs while it is alone
	events_of_name known;
	known.first_in_file(5);
	auto *later{known.insert(12)};
	CHECK_FALSE(later->leads);
	// and joined events don't lead at all
	events_of_name joined{true};
	joined.first_in_file(5);
	auto *first{joined.insert(5)};
	CHECK_FALSE(first->leads);
}

TEST_CASE("only the first event is kept of a name with a cross, of W5, of the horn and of SHP") {
	CHECK(keeps_first_only("#setradiochannel2"));
	CHECK(keeps_first_only("w5_lineinfo:"));
	CHECK(keeps_first_only("przejazd_warning"));
	CHECK(keeps_first_only("sem_a_shp"));
	CHECK_FALSE(keeps_first_only(""));
	CHECK_FALSE(keeps_first_only("ev"));
	CHECK_FALSE(keeps_first_only("set#radio"));
	CHECK_FALSE(keeps_first_only("sem_a_shp_on"));
}

TEST_CASE("the first event of a name of which only the first is kept runs, though the logic cache lists the name as repeated") {
	// the later events of the name are thrown away, so none would run instead of it
	for (std::string const name : {"#setradiochannel2", "w5_lineinfo:", "przejazd_warning", "sem_a_shp"}) {
		CAPTURE(name);
		repeated_names<event> names;
		names.FirstInFile(name, 5);
		event const first{name, nullptr, true, 5, false};
		CHECK_FALSE(names.LeadsAlone(first, false));
	}
}

TEST_CASE("an event taken out of the middle of the events of its name leaves the rest linked in their order") {
	events_of_name events;
	auto *first{events.insert(1)};
	auto const *second{events.insert(2)};
	auto *third{events.insert(3)};
	events.take_out({second});
	CHECK(events.chain() == std::vector<event *>{first, third});
	CHECK(first->leads);
}

TEST_CASE("joined events of a repeated name follow the order of their statements, with none of them leading") {
	events_of_name events{true};
	auto *later{events.insert(9)};
	auto *earlier{events.insert(3)};
	CHECK(events.chain() == std::vector<event *>{earlier, later});
	CHECK_FALSE(earlier->leads);
	CHECK_FALSE(later->leads);
}
