#include "stdafx.h"
#include "doctest.h"
#include "utilities/Names.h"

#include <algorithm>
#include <cstdint>
#include <string>
#include <vector>

// the table of names: a repeated name goes to the later item, and while the statements of a scenery load out of the order of the file,
// to the item of the later statement (docs/world-format-eu07.md, D4)

namespace {

struct named {
	std::string label;
	std::string const &name() const { return label; }
};

} // namespace

TEST_CASE("a repeated name goes to the item inserted later, as it always did") {
	basic_table<named> table;
	auto *first{new named{"tor1"}};
	auto *second{new named{"tor1"}};
	CHECK(table.insert(first));
	CHECK_FALSE(table.insert(second));
	CHECK(table.find("tor1") == second);
}

TEST_CASE("with the statements loading out of order, a repeated name goes to the item of the later statement") {
	basic_table<named> table;
	auto *later{new named{"tor1"}};
	auto *earlier{new named{"tor1"}};
	// the statement 20 of the file loads first, the statement 5 after it
	table_statement_order() = 20;
	CHECK(table.insert(later));
	table_statement_order() = 5;
	CHECK_FALSE(table.insert(earlier));
	table_statement_order().reset();
	CHECK(table.find("tor1") == later);
	// an item added after the load, at no statement, is the newest one
	auto *added{new named{"tor1"}};
	CHECK_FALSE(table.insert(added));
	CHECK(table.find("tor1") == added);
}

TEST_CASE("items taken out of the table leave the rest in their order, found by their names as before") {
	basic_table<named> table;
	for (auto const *label : {"a", "b", "c", "d"})
		table.insert(new named{label});
	// the statements of the items: a 1, b 2, c 3, d 4 (each after the last one)
	auto const out{table.take_out([](named const *Item) { return Item->label == "b" || Item->label == "c"; })};
	REQUIRE(out.size() == 2);
	CHECK(out[0]->label == "b");
	CHECK(out[1]->label == "c");
	REQUIRE(table.sequence().size() == 2);
	CHECK(table.sequence()[0]->label == "a");
	CHECK(table.sequence()[1]->label == "d");
	CHECK(table.find("a") == table.sequence()[0]);
	CHECK(table.find("d") == table.sequence()[1]);
	CHECK(table.find("b") == nullptr);
	CHECK(table.find("c") == nullptr);
	for (auto *item : out)
		delete item;
}

TEST_CASE("a repeated name of an item taken out goes to the latest item of it left, and to the item of the later statement once it is back") {
	basic_table<named> table;
	auto *earlier{new named{"tor1"}};
	auto *later{new named{"tor1"}};
	auto *other{new named{"tor2"}};
	table_statement_order() = 7;
	table.insert(earlier);
	table_statement_order() = 9;
	table.insert(later);
	table.insert(other);
	table_statement_order().reset();
	REQUIRE(table.find("tor1") == later);
	// the items of the statement 9 go, as their region of the logic is let go of
	auto const out{table.take_out([&](named const *Item) { return Item == later || Item == other; })};
	CHECK(out.size() == 2);
	REQUIRE(table.sequence().size() == 1);
	CHECK(table.find("tor1") == earlier);
	CHECK(table.find("tor2") == nullptr);
	// and come back with the region, the item of the later statement taking the name again
	auto *back{new named{"tor1"}};
	table_statement_order() = 9;
	CHECK_FALSE(table.insert(back));
	table_statement_order().reset();
	CHECK(table.find("tor1") == back);
	for (auto *item : out)
		delete item;
}

TEST_CASE("items let go of and made anew go back to their places, found by their names, after the items added since") {
	basic_table<named> table;
	for (auto const *label : {"a", "b", "c", "d"})
		table.insert(new named{label});
	std::vector<named *> const leaving{table.sequence()[1], table.sequence()[2]};
	auto const births{table.births_of(leaving)};
	CHECK(births == std::vector<std::uint64_t>{2, 3});
	auto const out{table.take_out([&leaving](named const *Item) { return std::ranges::find(leaving, Item) != leaving.end(); })};
	REQUIRE(out.size() == 2);
	// a region loaded for the first time while they were away, then they come back, made anew
	table.insert(new named{"e"});
	std::vector<named *> const back{new named{"b"}, new named{"c"}};
	for (auto *item : back)
		table.insert(item);
	table.settle(back, births);
	REQUIRE(table.sequence().size() == 5);
	std::string order;
	for (auto const *item : table.sequence())
		order += item->label;
	CHECK(order == "abcde");
	CHECK(table.find("b") == back[0]);
	CHECK(table.find("c") == back[1]);
	CHECK(table.find("e") == table.sequence()[4]);
	CHECK(table.find("d") == table.sequence()[3]);
	// what the births of the table give for those back, and none for an item not in it
	named stranger{"x"};
	std::vector<named *> const asked{back[1], &stranger};
	CHECK(table.births_of(asked) == std::vector<std::uint64_t>{3, 0});
	for (auto *item : out)
		delete item;
}

TEST_CASE("items made anew with no births given stay where they came in") {
	basic_table<named> table;
	table.insert(new named{"a"});
	auto *added{new named{"b"}};
	table.insert(added);
	std::vector<named *> const items{added};
	std::vector<std::uint64_t> const none{0};
	table.settle(items, none);
	REQUIRE(table.sequence().size() == 2);
	CHECK(table.sequence()[1] == added);
	CHECK(table.find("b") == added);
}

TEST_CASE("an item which first comes in among items made anew gets the birth it would have with nothing let go of") {
	basic_table<named> table;
	for (auto const *label : {"a", "b", "c", "d"})
		table.insert(new named{label});
	std::vector<named *> const leaving{table.sequence()[1], table.sequence()[2]};
	auto const births{table.births_of(leaving)};
	auto const out{table.take_out([&leaving](named const *Item) { return std::ranges::find(leaving, Item) != leaving.end(); })};
	// the region comes back together with one loaded for the first time, their statements mixed
	std::vector<named *> const back{new named{"b"}, new named{"c"}};
	table.insert(back[0]);
	auto *first{new named{"e"}};
	table.insert(first);
	table.insert(back[1]);
	table.settle(back, births);
	std::string order;
	for (auto const *item : table.sequence())
		order += item->label;
	CHECK(order == "abcde");
	CHECK(table.birth(4) == 5);
	CHECK(table.last_birth() == 5);
	// and what comes next follows on
	table.insert(new named{"f"});
	CHECK(table.birth(5) == 6);
	for (std::size_t index = 0; index < table.sequence().size(); ++index)
		CHECK(table.birth(index) == index + 1);
	for (auto *item : out)
		delete item;
}

TEST_CASE("a track made on the run takes no birth, so what comes in after it is born as it would be without it") {
	// a train runs off the end of a track (TTrack::NullCreate()) before a region with c loads
	basic_table<named> late;
	late.insert(new named{"a"});
	late.insert(new named{"b"});
	late.insert_unborn(new named{"auto_null"});
	late.insert(new named{"c"});
	// the session putting the snapshot over its scenery loads everything first and makes the track after it
	basic_table<named> whole;
	for (auto const *label : {"a", "b", "c"})
		whole.insert(new named{label});
	whole.insert_unborn(new named{"auto_null"});
	CHECK(late.birth(3) == 3);
	CHECK(late.birth(3) == whole.birth(2));
	CHECK(late.last_birth() == whole.last_birth());
	// the made track comes after the things of the scenery in both, as the places of a snapshot's references have it
	CHECK(late.birth(2) == 4);
	CHECK(late.birth(2) == whole.birth(3));
}
