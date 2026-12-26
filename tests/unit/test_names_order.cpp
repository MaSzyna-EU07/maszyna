#include "stdafx.h"
#include "doctest.h"
#include "utilities/Names.h"

#include <algorithm>
#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <vector>

// the table of names: a repeated name goes to the later item, and while the statements of a scenery load out of the order of the file,
// to the item of the later statement (docs/world-format-eu07.md, D4)

namespace {

struct named {
	std::string label;
	std::string const &name() const { return label; }
};

// an item for a table, which takes it over and deletes it
named *made(std::string_view const Label) {
	return std::make_unique<named>(std::string{Label}).release();
}

// takes over the items taken out of a table, which are the caller's to delete
std::vector<std::unique_ptr<named>> taken_over(std::span<named *const> const Items) {
	return std::vector<std::unique_ptr<named>>(Items.begin(), Items.end());
}

} // namespace

TEST_CASE("a repeated name goes to the item inserted later, as it always did") {
	basic_table<named> table;
	auto *first{made("tor1")};
	auto *second{made("tor1")};
	CHECK(table.insert(first));
	CHECK_FALSE(table.insert(second));
	CHECK(table.find("tor1") == second);
}

TEST_CASE("with the statements loading out of order, a repeated name goes to the item of the later statement") {
	basic_table<named> table;
	auto *later{made("tor1")};
	auto *earlier{made("tor1")};
	// the statement 20 of the file loads first, the statement 5 after it
	table_statement_order() = 20;
	CHECK(table.insert(later));
	table_statement_order() = 5;
	CHECK_FALSE(table.insert(earlier));
	table_statement_order().reset();
	CHECK(table.find("tor1") == later);
	// an item added after the load, at no statement, is the newest one
	auto *added{made("tor1")};
	CHECK_FALSE(table.insert(added));
	CHECK(table.find("tor1") == added);
}

TEST_CASE("an item detached leaves its place empty, so the items after it keep theirs") {
	basic_table<named> table;
	auto *a{made("a")};
	auto *b{made("b")};
	auto *c{made("c")};
	table.insert(a);
	table.insert(b);
	table.insert(c);
	auto const place{table.find_id("c")};
	table.detach("b");
	// the caller's now, not deleted by the table
	std::unique_ptr<named> const detached{b};
	CHECK(detached->label == "b");
	CHECK(table.find("b") == nullptr);
	REQUIRE(table.sequence().size() == 3);
	CHECK(table.sequence()[1] == nullptr);
	CHECK(table.find("a") == a);
	CHECK(table.find("c") == c);
	CHECK(table.find_id("c") == place);
	// a name which isn't in the table changes nothing
	table.detach("b");
	CHECK(table.sequence().size() == 3);
	// the name is free for another item, which goes to the end
	auto *again{made("b")};
	CHECK(table.insert(again));
	CHECK(table.find("b") == again);
	CHECK(table.find_id("b") == 3);
	CHECK(table.find_id("c") == place);
}

TEST_CASE("items taken out of the table leave the rest in their order, found by their names as before") {
	basic_table<named> table;
	for (auto const *label : {"a", "b", "c", "d"})
		table.insert(made(label));
	// the statements of the items: a 1, b 2, c 3, d 4 (each after the last one)
	auto const out{table.take_out([](named const *Item) { return Item->label == "b" || Item->label == "c"; })};
	auto const owned{taken_over(out)};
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
}

TEST_CASE("a repeated name of an item taken out goes to the latest item of it left, and to the item of the later statement once it is back") {
	basic_table<named> table;
	auto *earlier{made("tor1")};
	auto *later{made("tor1")};
	auto *other{made("tor2")};
	table_statement_order() = 7;
	table.insert(earlier);
	table_statement_order() = 9;
	table.insert(later);
	table.insert(other);
	table_statement_order().reset();
	REQUIRE(table.find("tor1") == later);
	// the items of the statement 9 go, as their region of the logic is let go of
	auto const out{table.take_out([&later, &other](named const *Item) { return Item == later || Item == other; })};
	auto const owned{taken_over(out)};
	CHECK(out.size() == 2);
	REQUIRE(table.sequence().size() == 1);
	CHECK(table.find("tor1") == earlier);
	CHECK(table.find("tor2") == nullptr);
	// and come back with the region, the item of the later statement taking the name again
	auto *back{made("tor1")};
	table_statement_order() = 9;
	CHECK_FALSE(table.insert(back));
	table_statement_order().reset();
	CHECK(table.find("tor1") == back);
}

TEST_CASE("items let go of and made anew go back to their places, found by their names, after the items added since") {
	basic_table<named> table;
	for (auto const *label : {"a", "b", "c", "d"})
		table.insert(made(label));
	std::vector const leaving{table.sequence()[1], table.sequence()[2]};
	auto const births{table.births_of(leaving)};
	CHECK(births == std::vector<std::uint64_t>{2, 3});
	auto const out{table.take_out([&leaving](named const *Item) { return std::ranges::find(leaving, Item) != leaving.end(); })};
	auto const owned{taken_over(out)};
	REQUIRE(out.size() == 2);
	// a region loaded for the first time while they were away, then they come back, made anew
	table.insert(made("e"));
	std::vector const back{made("b"), made("c")};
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
	std::vector const asked{back[1], &stranger};
	CHECK(table.births_of(asked) == std::vector<std::uint64_t>{3, 0});
}

TEST_CASE("items made anew with no births given stay where they came in") {
	basic_table<named> table;
	table.insert(made("a"));
	auto *added{made("b")};
	table.insert(added);
	std::vector const items{added};
	std::vector<std::uint64_t> const none{0};
	table.settle(items, none);
	REQUIRE(table.sequence().size() == 2);
	CHECK(table.sequence()[1] == added);
	CHECK(table.find("b") == added);
}

TEST_CASE("an item which first comes in among items made anew gets the birth it would have with nothing let go of") {
	basic_table<named> table;
	for (auto const *label : {"a", "b", "c", "d"})
		table.insert(made(label));
	std::vector const leaving{table.sequence()[1], table.sequence()[2]};
	auto const births{table.births_of(leaving)};
	auto const out{table.take_out([&leaving](named const *Item) { return std::ranges::find(leaving, Item) != leaving.end(); })};
	auto const owned{taken_over(out)};
	// the region comes back together with one loaded for the first time, their statements mixed
	std::vector const back{made("b"), made("c")};
	table.insert(back[0]);
	auto *first{made("e")};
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
	table.insert(made("f"));
	CHECK(table.birth(5) == 6);
	for (std::size_t index = 0; index < table.sequence().size(); ++index)
		CHECK(table.birth(index) == index + 1);
}

TEST_CASE("a track made on the run takes no birth, so what comes in after it is born as it would be without it") {
	// a train runs off the end of a track (TTrack::NullCreate()) before a region with c loads
	basic_table<named> late;
	late.insert(made("a"));
	late.insert(made("b"));
	late.insert_unborn(made("auto_null"));
	late.insert(made("c"));
	// the session putting the snapshot over its scenery loads everything first and makes the track after it
	basic_table<named> whole;
	for (auto const *label : {"a", "b", "c"})
		whole.insert(made(label));
	whole.insert_unborn(made("auto_null"));
	CHECK(late.birth(3) == 3);
	CHECK(late.birth(3) == whole.birth(2));
	CHECK(late.last_birth() == whole.last_birth());
	// the made track comes after the things of the scenery in both, as the places of a snapshot's references have it
	CHECK(late.birth(2) == 4);
	CHECK(late.birth(2) == whole.birth(3));
}

TEST_CASE("an item purged leaves an empty place, the other items keep theirs and their names") {
	basic_table<named> table;
	for (auto const *label : {"a", "b", "c", "d"})
		table.insert(made(label));
	table.purge(table.find("b"));
	REQUIRE(table.sequence().size() == 4);
	CHECK(table.sequence()[0] == table.find("a"));
	CHECK(table.sequence()[1] == nullptr);
	CHECK(table.sequence()[2] == table.find("c"));
	// the next one after the one purged last, then one before it
	table.purge(table.find("c"));
	CHECK(table.sequence()[2] == nullptr);
	CHECK(table.sequence()[3] == table.find("d"));
	table.purge(table.find("a"));
	CHECK(table.sequence()[0] == nullptr);
	CHECK(table.sequence()[3] == table.find("d"));
	// an item which isn't in the table changes nothing
	auto const stranger{std::make_unique<named>("e")};
	table.purge(stranger.get());
	CHECK(table.sequence()[3] == table.find("d"));
}
