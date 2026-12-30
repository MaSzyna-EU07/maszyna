// the list of the instances whose parts events animate or whose skins they change (instance_table::altered()), which a saved game goes by
// instead of all the models of the scenery: whatever is added, deleted and loaded again, it has to give what a walk of the whole table gives

#include "stdafx.h"
#include "doctest.h"
#include "engine.h"
#include "fake_models.h"

#include "model/AnimModel.h"
#include "scene/scenenode.h"
#include "utilities/parser.h"

#include <algorithm>
#include <format>
#include <memory>
#include <random>
#include <string>
#include <string_view>
#include <vector>

namespace {

TAnimModel *made(test::Model &Shape, std::string_view const Name)
{
	scene::node_data data;
	data.name = Name;
	auto *model{new TAnimModel{data}}; // NOSONAR: goes to the table, which owns its items as plain pointers
	model->pModel = &Shape.model();
	return model;
}

bool changed(TAnimModel const &Model)
{
	return false == Model.Animations().empty() || Model.SkinChanged(1) || Model.SkinChanged(2) || Model.SkinChanged(3) || Model.SkinChanged(4);
}

// what a saved game went by before
std::vector<TAnimModel const *> walked(instance_table const &Table)
{
	std::vector<TAnimModel const *> models;
	for (auto const *model : Table.sequence())
	{
		if (model != nullptr && changed(*model))
			models.push_back(model);
	}
	return models;
}

// whether a saved game has something to keep of the model
bool kept(TAnimModel const *Model)
{
	if (Model == nullptr)
		return false;
	for (auto const skin : {1, 2, 3, 4})
	{
		if (Model->SkinChanged(skin))
			return true;
	}
	return std::ranges::any_of(Model->Animations(), [](auto const &Part) { return Part->PoseKinds() != 0 || Part->InMovement(); });
}

// the models a saved game keeps, picked from the list and from the whole table, are the same
bool keeps_the_same(instance_table &Table)
{
	std::vector<TAnimModel const *> listed;
	std::ranges::copy_if(Table.altered(), std::back_inserter(listed), kept);
	std::vector<TAnimModel const *> all;
	std::ranges::copy_if(Table.sequence(), std::back_inserter(all), kept);
	return listed == all;
}

bool places_right(instance_table &Table)
{
	for (std::size_t place{0}; auto const *model : Table.sequence())
	{
		if (model != nullptr && Table.place_of(model) != place)
			return false;
		++place;
	}
	return true;
}

std::vector<std::size_t> places(instance_table &Table, std::vector<TAnimModel const *> const &Models)
{
	std::vector<std::size_t> result;
	std::ranges::transform(Models, std::back_inserter(result), [&Table](TAnimModel const *Model) { return Table.place_of(Model); });
	return result;
}

// a region of the logic let go of (world.regions): its models leave the table, and the places of the others move; it's then loaded again,
// some of its parts moved as they were. whether the list was right in between
bool letGoAndLoaded(instance_table &Table, test::Model &Shape, std::size_t const Keeps)
{
	std::vector<TAnimModel *> leaving;
	for (std::size_t place{0}; auto *model : Table.sequence())
	{
		if (model != nullptr && place % 4 == Keeps)
			leaving.push_back(model);
		++place;
	}
	auto const births{Table.births_of(leaving)};
	auto const out{Table.take_out([&leaving](TAnimModel const *Model) { return std::ranges::find(leaving, Model) != leaving.end(); })};
	for (auto const *model : out)
		delete model; // NOSONAR: taken out of the table, which owned it
	auto const same{keeps_the_same(Table) && places_right(Table)};
	std::vector<TAnimModel *> back;
	for (std::size_t index{0}; index < births.size(); ++index)
	{
		back.push_back(made(Shape, ""));
		Table.insert(back.back());
		if (index % 2 == 0)
			back.back()->GetContainer("arm");
	}
	Table.settle(back, births);
	return same;
}

void updateParts(instance_table &Table)
{
	for (auto const *model : Table.altered())
	{
		for (auto const &part : model->Animations())
			part->UpdateModel();
	}
}

} // namespace

TEST_CASE("altered models: those moved or given another skin are on the list, in the order of the table")
{
	test::Model gate{"gate", {"arm"}};
	instance_table table;
	for (auto const *name : {"first", "", "third", "", "fifth"})
		table.insert(made(gate, name));
	CHECK(table.altered().empty());

	table.sequence()[3]->SkinSet(2, null_handle);
	table.sequence()[1]->GetContainer("arm");
	table.sequence()[1]->SkinSet(1, null_handle);
	// the model has no such part, so nothing of it moves
	table.sequence()[4]->GetContainer("leg");
	CHECK(table.altered() == std::vector<TAnimModel const *>{table.sequence()[1], table.sequence()[3]});
	CHECK(table.altered() == walked(table));

	table.purge(table.sequence()[1]);
	CHECK(table.altered() == std::vector<TAnimModel const *>{table.sequence()[3]});
	table.purge(table.sequence()[3]);
	CHECK(table.altered().empty());
	test::takeJournal();
}

TEST_CASE("altered models: a model of no table isn't among those of the scenery")
{
	test::Model gate{"gate", {"arm"}};
	instance_table table;
	table.insert(made(gate, "placed"));
	std::unique_ptr<TAnimModel> const shown{made(gate, "shown in the editor")};
	shown->GetContainer("arm");
	CHECK(table.altered().empty());
	CHECK(table.place_of(shown.get()) == table.sequence().size());
	test::takeJournal();
}

TEST_CASE("altered models: a model read anew in the editor is on the list, and is kept as it is now")
{
	test::Model gate{"gate", {"arm"}};
	instance_table table;
	table.insert(made(gate, "gate"));
	auto *model{table.sequence().front()};
	model->SkinSet(1, null_handle);
	CHECK(keeps_the_same(table));
	cParser definition{"gate none endmodel"};
	model->Load(&definition);
	CHECK_FALSE(kept(model));
	CHECK(keeps_the_same(table));
	// an event moves its part after that
	model->GetContainer("arm")->SetRotateAnim({0.f, 0.f, 90.f}, 10.0);
	CHECK(kept(model));
	CHECK(keeps_the_same(table));
	test::takeJournal();
}

TEST_CASE("altered models: the list is what a walk of the table gives, whatever is added, deleted, let go of and loaded again")
{
	test::Model gate{"gate", {"arm", "leg"}};
	instance_table table;
	std::mt19937 random{20261226}; // NOSONAR: the same run each time
	auto const pick{[&random](std::size_t const Count) { return static_cast<std::size_t>(random() % Count); }};
	// what the animation events do with a part of the model
	auto const moves{[](TAnimModel &Model, std::string const &Part, float const Angle, double const Shift)
	{
		auto const part{Model.GetContainer(Part)};
		part->SetRotateAnim({0.f, 0.f, Angle}, 1000.0);
		part->SetTranslateAnim({0.0, Shift, 0.0}, 1000.0);
	}};
	auto const any{[&table, &pick]() { return table.sequence()[pick(table.sequence().size())]; }};
	for (auto count{0}; count < 40; ++count)
		table.insert(made(gate, count % 3 == 0 ? std::string{} : std::to_string(count)));

	test::clock().frame = 0.05;
	auto same{true};
	for (auto step{0}; step < 2000; ++step)
	{
		if (false == same)
			break;
		switch (pick(10))
		{
		case 0:
			table.insert(made(gate, step % 2 == 0 ? std::string{} : std::format("later {}", step)));
			break;
		case 1:
			if (auto *model{any()}; model != nullptr && table.sequence().size() > 20)
				table.purge(model);
			break;
		case 2:
			if (auto *model{any()}; model != nullptr)
				model->GetContainer(step % 2 == 0 ? "arm" : "leg");
			break;
		case 3:
			if (auto *model{any()}; model != nullptr)
				model->SkinSet(static_cast<int>(pick(4)) + 1, null_handle);
			break;
		case 4:
			same = letGoAndLoaded(table, gate, pick(4));
			break;
		case 5:
			if (auto *model{any()}; model != nullptr)
				moves(*model, step % 2 == 0 ? "arm" : "leg", 45.f, 2.0);
			break;
		case 6:
			// back to rest: the model stays on the list, with nothing to keep of it once it gets there
			if (auto *model{any()}; model != nullptr)
				moves(*model, "arm", 0.f, 0.0);
			break;
		case 7:
			// the editor reads its definition anew
			if (auto *model{any()}; model != nullptr)
			{
				cParser definition{"gate none endmodel"};
				model->Load(&definition);
			}
			break;
		default:
			updateParts(table);
			break;
		}
		// one read anew has no changed skin, yet stays on the list: the walk is a part of it then
		same = same && std::ranges::includes(places(table, table.altered()), places(table, walked(table))) && keeps_the_same(table) && places_right(table);
		if (step % 100 == 0)
			test::takeJournal();
	}
	test::clock().frame = 0.0;
	CHECK(same);
	CHECK_FALSE(table.altered().empty());
	test::takeJournal();
}
