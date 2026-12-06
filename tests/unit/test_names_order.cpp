#include "stdafx.h"
#include "doctest.h"
#include "utilities/Names.h"

#include <string>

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
