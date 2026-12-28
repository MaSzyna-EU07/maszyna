#include "stdafx.h"
#include "doctest.h"
#include "scratch.h"
#include "vehicle.h"
#include "utilities/Globals.h"
#include "vehicle/odometer.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <format>
#include <fstream>
#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>
#ifdef _WIN32
#include <process.h>
#else
#include <unistd.h>
#endif

// the odometer of a vehicle, kept between the sessions (eu07/maszyna#72): one state the cab's counters and the
// python screens show, saved in one store, taking over the states the python screens kept in their own files

namespace {

odometer::reading started(double const Km, odometer::origin const Source = odometer::origin::saved) {
	odometer::reading reading;
	reading.begin(Km, Source);
	return reading;
}

odometer::reading run(double const Km, double const Metres) {
	auto reading{started(Km)};
	reading.run(Metres);
	return reading;
}

// a directory of its own for a test, removed afterwards
struct scratch_directory {
	std::filesystem::path path;
	explicit scratch_directory(std::string const &Name) : path{test::scratch_path(Name)} {
		std::filesystem::remove_all(path);
		std::filesystem::create_directories(path);
	}
	scratch_directory(scratch_directory const &) = delete;
	scratch_directory &operator=(scratch_directory const &) = delete;
	~scratch_directory() {
		std::error_code error;
		std::filesystem::remove_all(path, error);
	}
};

void write_file(std::filesystem::path const &Path, std::string const &Content) {
	std::filesystem::create_directories(Path.parent_path());
	std::ofstream{Path, std::ios::binary} << Content;
}

} // namespace

TEST_CASE("odometer: a vehicle counts the distance it runs either way, as the session's counter does") {
	for (auto const velocity : {40.0, -40.0}) {
		CAPTURE(velocity);
		test::vehicle vehicle{test::definition::load("wagon"), velocity};
		vehicle->Odometer.begin(123456.0, odometer::origin::saved);
		vehicle.run(10.0);
		CHECK(vehicle->DistCounter() > 0.05);
		CHECK(vehicle->Odometer.km - 123456.0 == doctest::Approx(vehicle->DistCounter()));
		CHECK(vehicle->Odometer.start == 123456.0);
		CHECK(vehicle->Odometer.moved());
	}
}

TEST_CASE("odometer: the store reads back what it writes") {
	odometer::store store;
	store.record("EN76-012a", run(1361539.4283, 1000.0));
	store.record("loco with spaces", run(42.0, 500.0));
	CHECK(store.modified());

	std::stringstream file;
	store.write(file);
	odometer::store read;
	CHECK(read.read(file) == 2);
	CHECK(read.find("EN76-012a").value() == doctest::Approx(1361540.4283));
	CHECK(read.find("loco with spaces").value() == doctest::Approx(42.5));
	CHECK_FALSE(read.find("EN76-012").has_value());
	CHECK_FALSE(read.modified());
}

TEST_CASE("odometer: the store skips the comments and the malformed lines") {
	std::stringstream file{"# comment\r\n"
	                       "100.5 good\r\n"
	                       "\n"
	                       "nonsense\n"
	                       "abc name\n"
	                       "-5 negative\n"
	                       "nan notanumber\n"
	                       "7 \n"
	                       "200\ttabbed\n"};
	odometer::store store;
	CHECK(store.read(file) == 2);
	CHECK(store.find("good").value() == 100.5);
	CHECK(store.find("tabbed").value() == 200.0);
	CHECK(store.size() == 2);
}

TEST_CASE("odometer: a vehicle gets in the store once it has run, then it's kept up to date") {
	odometer::store store;
	SUBCASE("a vehicle which only stood doesn't get in") {
		store.record("standing", started(5000.0, odometer::origin::guessed));
		CHECK_FALSE(store.find("standing").has_value());
		CHECK_FALSE(store.modified());
	}
	SUBCASE("one which ran does") {
		store.record("running", run(5000.0, 250.0));
		CHECK(store.find("running").value() == doctest::Approx(5000.25));
		CHECK(store.modified());
	}
	SUBCASE("one already in the store follows its state, and an unchanged one doesn't make the store modified") {
		std::stringstream file{"300 known\n"};
		store.read(file);
		store.record("known", started(300.0));
		CHECK_FALSE(store.modified());
		store.record("known", run(300.0, 1000.0));
		CHECK(store.find("known").value() == doctest::Approx(301.0));
		CHECK(store.modified());
		store.saved();
		CHECK_FALSE(store.modified());
	}
	SUBCASE("a nameless vehicle doesn't") {
		store.record("", run(1.0, 1000.0));
		CHECK(store.size() == 0);
	}
}

TEST_CASE("odometer: the state the python screens kept is read") {
	auto const legacy = [](std::string const &Content) {
		std::stringstream file{Content};
		return odometer::read_legacy(file);
	};
	// written as python's str() of a float
	CHECK(legacy("1361539.4283109533").value() == doctest::Approx(1361539.4283109533));
	CHECK(legacy("170650.0\n").value() == 170650.0);
	CHECK(legacy("  5000 ").value() == 5000.0);
	CHECK_FALSE(legacy("").has_value());
	CHECK_FALSE(legacy("12 km").has_value());
	CHECK_FALSE(legacy("inf").has_value());
}

TEST_CASE("odometer: the state starts from the store, else the python screens' file, else a guess") {
	scratch_directory directory{"odometer_legacy"};
	// the python screens dropped the last letter of the vehicle name: the units of the EN76 shared the file
	write_file(directory.path / "kilometry" / "EN76-012_przebieg.txt", "1361539.5");
	std::stringstream file{"2000 EN76-012b\n"};
	odometer::store store;
	store.read(file);

	auto const saved{odometer::starting_state(store, "EN76-012b", directory.path)};
	CHECK(saved.source == odometer::origin::saved);
	CHECK(saved.km == 2000.0);

	auto const legacy{odometer::starting_state(store, "EN76-012a", directory.path)};
	CHECK(legacy.source == odometer::origin::legacy);
	CHECK(legacy.km == 1361539.5);
	CHECK(legacy.start == legacy.km);

	auto const guessed{odometer::starting_state(store, "SM42-001", directory.path)};
	CHECK(guessed.source == odometer::origin::guessed);
	CHECK(guessed.km == odometer::guessed_state("SM42-001"));
	CHECK_FALSE(guessed.moved());

	// an unreadable legacy file is no state
	write_file(directory.path / "kilometry" / "ET22-100_przebieg.txt", "");
	CHECK(odometer::starting_state(store, "ET22-100a", directory.path).source == odometer::origin::guessed);
}

TEST_CASE("odometer: a guessed state is the same for the same vehicle, in range") {
	for (auto const *name : {"", "a", "EN57-1001ra", "ET22-100", "SM42-001"}) {
		CAPTURE(name);
		auto const state{odometer::guessed_state(name)};
		CHECK(state == odometer::guessed_state(name));
		CHECK(state >= 10000.0);
		CHECK(state < 500000.0);
	}
	CHECK(odometer::guessed_state("ET22-100") != odometer::guessed_state("ET22-101"));
}

TEST_CASE("odometer: both cabs of a unit nothing is known about start from the same state") {
	scratch_directory directory{"odometer_unit"};
	odometer::store const store;
	auto const start = [&](char const *Vehicle) { return odometer::starting_state(store, Vehicle, directory.path, directory.path).km; };
	CHECK(start("EN76-022a") == start("EN76-022d"));
	CHECK(start("EN57-001ra") == start("EN57-001rb"));
	CHECK(start("EN57-2062RA'21") == start("EN57-2062RB'21"));
	CHECK(start("EN57-082'11RA") == start("EN57-082'11RB"));
	// other units have states of their own
	CHECK(start("EN76-022a") != start("EN76-023a"));

	for (auto const &[vehicle, unit] : {std::pair{"EN76-022a", "EN76-022"}, std::pair{"EN57-1051RA", "EN57-1051"}, std::pair{"EN57-2062RA'21", "EN57-2062'21"},
	                                    std::pair{"EN57-082'11S", "EN57-082'11"}, std::pair{"36WEa-008c", "36WEa-008"}, std::pair{"SM42-001", "SM42-001"},
	                                    std::pair{"EN57-2062'21", "EN57-2062'21"}, std::pair{"loco", "loco"}, std::pair{"wagon_a", "wagon_a"}, std::pair{"a", "a"},
	                                    std::pair{"", ""}, std::pair{"'21", "'21"}, std::pair{"ra'21", "ra'21"}, std::pair{"12", "12"}, std::pair{"EN57-1abc", "EN57-1abc"}}) {
		CAPTURE(vehicle);
		CHECK(odometer::unit_name(vehicle) == unit);
	}
}

TEST_CASE("odometer: a saved state counted from the state made up of the whole name of the car keeps its distance run") {
	// the made up states of the names, as every build before gave them
	scratch_directory directory{"odometer_unit_saved"};
	for (auto const &[vehicle, madeup] : {std::pair{"EN76-022a", 375849.0}, std::pair{"EN76-022d", 300482.0}, std::pair{"EN57-001ra", 232917.0}, std::pair{"EN57-001rb", 308284.0}}) {
		CAPTURE(vehicle);
		// saved by such a build, and by this one: 12.5 km run either way
		for (auto const from : {madeup, odometer::guessed_state(vehicle)}) {
			std::stringstream file{std::format("~{} {}\n", from + 12.5, vehicle)};
			odometer::store store;
			REQUIRE(store.read(file) == 1);
			auto const state{odometer::starting_state(store, vehicle, directory.path, directory.path)};
			CHECK(state.source == odometer::origin::guessed);
			CHECK(state.km == doctest::Approx(from + 12.5));
			CHECK(state.guess == doctest::Approx(from));
		}
	}
}

TEST_CASE("odometer: the cab's counter offset replaces only a guessed state, the distance run kept") {
	CHECK(odometer::counter_seed(101532.f, 1.f).value() == 101532.0);
	CHECK(odometer::counter_seed(1015320.f, 10.f).value() == doctest::Approx(101532.0));
	CHECK_FALSE(odometer::counter_seed(0.f, 1.f).has_value());
	CHECK_FALSE(odometer::counter_seed(100.f, 0.f).has_value());
	CHECK_FALSE(odometer::counter_seed(-100.f, 1.f).has_value());

	SUBCASE("guessed") {
		auto reading{started(33333.0, odometer::origin::guessed)};
		reading.run(2000.0);
		reading.seed(101532.0);
		CHECK(reading.source == odometer::origin::counter);
		CHECK(reading.start == 101532.0);
		CHECK(reading.km == doctest::Approx(101534.0));
		// the next cab load doesn't seed it again
		reading.seed(5.0);
		CHECK(reading.start == 101532.0);
	}
	for (auto const source : {odometer::origin::saved, odometer::origin::legacy}) {
		CAPTURE(static_cast<int>(source));
		auto reading{started(777.0, source)};
		reading.seed(101532.0);
		CHECK(reading.km == 777.0);
		CHECK(reading.source == source);
	}
}

TEST_CASE("odometer: a state counted from a made up one is saved as such, the cab's counter still replaces it") {
	scratch_directory directory{"odometer_guessed"};
	auto const guess{odometer::guessed_state("EU07-424")};
	// the vehicle runs 30 km with no cab loaded (the AI's, loose stock)
	odometer::store first;
	auto ai{odometer::starting_state(first, "EU07-424", directory.path)};
	REQUIRE(ai.source == odometer::origin::guessed);
	ai.run(30000.0);
	first.record("EU07-424", ai);
	std::stringstream file;
	first.write(file);
	CHECK(file.str().find("\n~") != std::string::npos);

	odometer::store second;
	REQUIRE(second.read(file) == 1);
	CHECK(second.guessed("EU07-424"));
	CHECK(second.find("EU07-424").value() == doctest::Approx(guess + 30.0));
	auto player{odometer::starting_state(second, "EU07-424", directory.path)};
	CHECK(player.source == odometer::origin::guessed);
	CHECK(player.km == doctest::Approx(guess + 30.0));

	SUBCASE("a cab whose counter has an offset loads it: the offset replaces the made up state, the 30 km kept") {
		player.run(2000.0);
		player.seed(101532.0);
		CHECK(player.source == odometer::origin::counter);
		CHECK(player.start == doctest::Approx(101562.0));
		CHECK(player.km == doctest::Approx(101564.0));
		// recorded as known, also when the counter shows less than the made up state did
		second.record("EU07-424", player);
		CHECK_FALSE(second.guessed("EU07-424"));
		CHECK(second.find("EU07-424").value() == doctest::Approx(101564.0));
		odometer::reading low;
		low.begin(10.0, odometer::origin::counter);
		odometer::store replaced;
		std::stringstream guessedfile{"~400000 SM42-001\n"};
		replaced.read(guessedfile);
		replaced.record("SM42-001", low);
		CHECK(replaced.find("SM42-001").value() == 10.0);
		CHECK_FALSE(replaced.guessed("SM42-001"));
		CHECK(replaced.modified());
	}
	SUBCASE("it runs with no cab again: it stays guessed") {
		player.run(1000.0);
		second.record("EU07-424", player);
		CHECK(second.guessed("EU07-424"));
		CHECK(second.find("EU07-424").value() == doctest::Approx(guess + 31.0));
	}
}

TEST_CASE("odometer: the store reads the marker of a made up state, and skips it malformed") {
	std::stringstream file{"~300 guessed one\n"
	                       "~ nothing\n"
	                       "~abc name\n"
	                       "~-5 negative\n"
	                       "~~5 twice\n"
	                       "400 known\n"};
	odometer::store store;
	CHECK(store.read(file) == 2);
	CHECK(store.find("guessed one").value() == 300.0);
	CHECK(store.guessed("guessed one"));
	CHECK_FALSE(store.guessed("known"));
	CHECK_FALSE(store.guessed("missing"));
}

TEST_CASE("odometer: a recorded state is replaced only by a newer one") {
	std::stringstream file{"500 known\n~600 guessed\n"};
	odometer::store store;
	store.read(file);
	// a vehicle of this simulation counting from less than another simulation saved meanwhile
	store.record("known", run(400.0, 50000.0));
	CHECK(store.find("known").value() == 500.0);
	CHECK_FALSE(store.modified());
	// a larger one does, also when the vehicle hasn't run in this session
	store.record("known", run(900.0, 0.0));
	CHECK(store.find("known").value() == 900.0);
	CHECK(store.modified());
	// a guessed state doesn't replace a known one, even a larger one
	odometer::reading guessed;
	guessed.begin(5000.0, odometer::origin::guessed);
	guessed.run(1000.0);
	store.record("known", guessed);
	CHECK(store.find("known").value() == 900.0);
	CHECK_FALSE(store.guessed("known"));
	// a larger guessed one replaces a guessed one
	store.record("guessed", guessed);
	CHECK(store.find("guessed").value() == doctest::Approx(5001.0));
	CHECK(store.guessed("guessed"));
}

TEST_CASE("odometer: two simulations saving one file keep each other's states") {
	scratch_directory directory{"odometer_merge"};
	auto const path{directory.path / "eu07_odometers.txt"};
	write_file(path, "1000 shared\n~20000 both guessed\n50 untouched\n");
	auto const load = [&path]() {
		odometer::store store;
		std::ifstream input{path, std::ios::binary};
		store.read(input);
		return store;
	};
	auto first{load()};
	auto second{load()};
	auto const guessed = [](double const Km, double const Metres) {
		odometer::reading reading;
		reading.begin(Km, odometer::origin::guessed);
		reading.run(Metres);
		return reading;
	};

	// both run the shared vehicle, as two multiplayer simulations of the same train do, the first one further
	first.record("shared", run(1000.0, 5000.0));
	first.record("first only", run(70.0, 1000.0));
	first.record("both guessed", guessed(20000.0, 3000.0));
	second.record("shared", run(1000.0, 2000.0));
	second.record("second only", run(80.0, 1000.0));
	second.record("both guessed", guessed(20000.0, 1000.0));

	REQUIRE(odometer::save(first, path));
	CHECK_FALSE(first.modified());
	REQUIRE(odometer::save(second, path));

	auto const saved{load()};
	CHECK(saved.size() == 5);
	// the larger state of the shared vehicle, not the sum of the two: they counted the same run
	CHECK(saved.find("shared").value() == doctest::Approx(1005.0));
	CHECK(saved.find("first only").value() == doctest::Approx(71.0));
	CHECK(saved.find("second only").value() == doctest::Approx(81.0));
	CHECK(saved.find("both guessed").value() == doctest::Approx(20003.0));
	CHECK(saved.guessed("both guessed"));
	CHECK(saved.find("untouched").value() == 50.0);
	// the second one now knows the states the first one saved, for the vehicles it loads later
	CHECK(second.find("first only").value() == doctest::Approx(71.0));

	SUBCASE("a known state saved by one replaces a guessed one of the other") {
		odometer::reading seeded;
		seeded.begin(100.0, odometer::origin::counter);
		first.record("both guessed", seeded);
		REQUIRE(odometer::save(first, path));
		second.record("both guessed", guessed(20003.0, 5000.0));
		REQUIRE(odometer::save(second, path));
		auto const after{load()};
		CHECK(after.find("both guessed").value() == 100.0);
		CHECK_FALSE(after.guessed("both guessed"));
		CHECK(after.find("second only").value() == doctest::Approx(81.0));
	}
	SUBCASE("nothing but the file is left in the directory") {
		std::size_t files{0};
		for (auto const &entry : std::filesystem::directory_iterator{directory.path}) {
			CAPTURE(entry.path().string());
			CHECK(entry.path().filename() == path.filename());
			++files;
		}
		CHECK(files == 1);
	}
	SUBCASE("a store with nothing recorded since doesn't write, once the file showed what it saved") {
		REQUIRE(odometer::save(second, path));
		write_file(path, "1 replaced by hand\n");
		REQUIRE(odometer::save(second, path));
		CHECK(load().size() == 1);
	}
}

namespace {

odometer::store load_store(std::filesystem::path const &Path) {
	odometer::store store;
	std::ifstream input{Path, std::ios::binary};
	store.read(input);
	return store;
}

// a comment line added to the file; a save that writes the file drops it
void mark(std::filesystem::path const &Path) {
	std::ofstream{Path, std::ios::binary | std::ios::app} << "# not written since\n";
}

bool marked(std::filesystem::path const &Path) {
	std::ifstream input{Path, std::ios::binary};
	std::stringstream content;
	content << input.rdbuf();
	return content.str().find("# not written since") != std::string::npos;
}

// the save of Late reads the file before the save of Early writes it, and puts its own file in place after: Late
// writes the file as it was before Early's save, Early's states are gone from it
void interleave(odometer::store &Early, odometer::store &Late, std::filesystem::path const &Path) {
	auto const view{Path.parent_path() / "late_view" / Path.filename()};
	std::filesystem::create_directories(view.parent_path());
	std::filesystem::copy_file(Path, view, std::filesystem::copy_options::overwrite_existing);
	REQUIRE(odometer::save(Early, Path));
	REQUIRE(odometer::save(Late, view));
	std::filesystem::rename(view, Path);
}

} // namespace

TEST_CASE("odometer: a save another simulation's save put its file over is written again") {
	scratch_directory directory{"odometer_lost_save"};
	auto const path{directory.path / "eu07_odometers.txt"};
	write_file(path, "1000 shared\n");
	auto first{load_store(path)};
	auto second{load_store(path)};
	first.record("first only", run(70.0, 1000.0));
	second.record("second only", run(80.0, 1000.0));

	interleave(second, first, path);
	// the race of the two saves: the second one's state is gone from the file
	REQUIRE_FALSE(load_store(path).find("second only").has_value());
	REQUIRE(load_store(path).find("first only").has_value());

	// the second one's next save, nothing recorded since, finds the file without its state and writes it again
	CHECK_FALSE(second.modified());
	REQUIRE(odometer::save(second, path));
	auto const saved{load_store(path)};
	CHECK(saved.size() == 3);
	CHECK(saved.find("second only").value_or(0.0) == doctest::Approx(81.0));
	CHECK(saved.find("first only").value_or(0.0) == doctest::Approx(71.0));
	CHECK(saved.find("shared").value_or(0.0) == 1000.0);

	// both find their states in the file now: their next saves don't write it
	mark(path);
	for (auto round{0}; round < 3; ++round) {
		REQUIRE(odometer::save(first, path));
		REQUIRE(odometer::save(second, path));
	}
	CHECK(marked(path));
	CHECK(load_store(path).size() == 3);
}

TEST_CASE("odometer: two simulations with different states of a vehicle settle on the newer one") {
	scratch_directory directory{"odometer_lost_save_conflict"};
	auto const path{directory.path / "eu07_odometers.txt"};
	write_file(path, "1000 shared\n~20000 guessed by both\n");
	auto first{load_store(path)};
	auto second{load_store(path)};
	// the first one ran the shared vehicle further, and the made up one further from its made up state; the second
	// one has a known state of the made up one, from a cab's counter
	first.record("shared", run(1000.0, 10000.0));
	second.record("shared", run(1000.0, 5000.0));
	odometer::reading guessed;
	guessed.begin(20000.0, odometer::origin::guessed);
	guessed.run(9000.0);
	first.record("guessed by both", guessed);
	odometer::reading seeded;
	seeded.begin(300.0, odometer::origin::counter);
	second.record("guessed by both", seeded);

	// the second one's save is lost to the first one's, which holds the made up state
	interleave(second, first, path);
	REQUIRE(load_store(path).guessed("guessed by both"));

	// the second one writes its known state again. the first one takes it, and the second one the larger state of
	// the shared vehicle the first one saved
	REQUIRE(odometer::save(second, path));
	REQUIRE(odometer::save(first, path));
	auto const settled{load_store(path)};
	CHECK(settled.find("shared").value_or(0.0) == doctest::Approx(1010.0));
	CHECK(settled.find("guessed by both").value_or(0.0) == 300.0);
	CHECK_FALSE(settled.guessed("guessed by both"));
	CHECK(first.find("guessed by both").value_or(0.0) == 300.0);
	CHECK(second.find("shared").value_or(0.0) == doctest::Approx(1010.0));

	// neither one keeps writing the file over to have its own state there
	mark(path);
	for (auto round{0}; round < 3; ++round) {
		REQUIRE(odometer::save(first, path));
		REQUIRE(odometer::save(second, path));
	}
	CHECK(marked(path));
}

TEST_CASE("odometer: a save with nothing recorded since doesn't write the file again") {
	scratch_directory directory{"odometer_saved_once"};
	auto const path{directory.path / "eu07_odometers.txt"};
	odometer::store store;
	// states the file holds rounded to its digits
	store.record("known", run(1000.0, 1234.56789));
	odometer::reading guessed;
	guessed.begin(12345.678912, odometer::origin::guessed);
	guessed.run(98.76543);
	store.record("guessed", guessed);
	REQUIRE(odometer::save(store, path));
	CHECK_FALSE(store.modified());

	// the next save finds the file holding the states, rounded as they are: it doesn't write it
	mark(path);
	REQUIRE(odometer::save(store, path));
	CHECK(marked(path));
	// and the saves after it don't look at the file any more
	std::filesystem::remove(path);
	REQUIRE(odometer::save(store, path));
	CHECK_FALSE(std::filesystem::exists(path));
}

TEST_CASE("odometer: a test run neither reads nor saves the player's store") {
	if (false == Global.test.enabled)
		CHECK(odometer::persistent());
	// the autotests (--test) run the vehicles of the player's game, their runs aren't the player's
	struct test_mode {
		bool const was{Global.test.enabled};
		test_mode() { Global.test.enabled = true; }
		test_mode(test_mode const &) = delete;
		test_mode &operator=(test_mode const &) = delete;
		~test_mode() { Global.test.enabled = was; }
	};
	test_mode const testmode;
	// stops before the player's file is touched, if the gate is gone
	REQUIRE_FALSE(odometer::persistent());

	auto &states{odometer::states()};
	states.record("tested", run(1000.0, 5000.0));
	CHECK(states.find("tested").value() == doctest::Approx(1005.0));
	CHECK(odometer::save());
	// a save to the file would have cleared it
	CHECK(states.modified());
}

TEST_CASE("odometer: the vehicles with a driver's cab are the ones with the driver's brake valve") {
	// the definitions of the game: a locomotive, cab cars of units, a motor car of a unit without a cab, the wagons
	struct expected {
		char const *path;
		bool cab;
	};
	for (auto const &[path, cab] : {expected{"4e_v1/4e", true}, expected{"sm42_v1/6d1", true}, expected{"en57_v1/5bgb", true},
	                                expected{"21xm_v1/214ma", true}, expected{"impuls_v1/31we-a_pr", true},
	                                expected{"ed72_v1/6bs-sa", false}, expected{"impuls_v1/31we-b_pr", false},
	                                expected{"11xa_v2/93a", false}, expected{"bdhpumn_v3/bdhpumn", false},
	                                expected{"430w_v2/430w", false}}) {
		CAPTURE(path);
		test::vehicle vehicle{test::definition::fiz(path)};
		CHECK(vehicle->HasDriverCab() == cab);
	}
	test::vehicle wagon{test::definition::load("wagon")};
	CHECK_FALSE(wagon->HasDriverCab());
	test::vehicle locomotive{test::definition::load("wagon").set("Cntrl", "BrakeHandle", "FV4a")};
	CHECK(locomotive->HasDriverCab());
}

TEST_CASE("odometer: only the vehicles with a driver's cab are recorded") {
	odometer::store store;
	SUBCASE("a wagon which ran doesn't get in") {
		odometer::record(store, "wagon", false, run(5000.0, 1000.0));
		CHECK_FALSE(store.find("wagon").has_value());
		CHECK_FALSE(store.modified());
	}
	SUBCASE("a locomotive the AI ran before any cab loaded it gets in with its made up state, still replaceable") {
		odometer::reading ai;
		ai.begin(odometer::guessed_state("ET22-100"), odometer::origin::guessed);
		ai.run(2000.0);
		odometer::record(store, "ET22-100", true, ai);
		CHECK(store.find("ET22-100").value() == doctest::Approx(ai.km));
		CHECK(store.guessed("ET22-100"));
		CHECK(store.modified());
	}
	SUBCASE("the state of a wagon already in the file stays as it was, and is written back") {
		std::stringstream file{"300 old wagon\n"};
		store.read(file);
		odometer::record(store, "old wagon", false, run(300.0, 1000.0));
		CHECK(store.find("old wagon").value() == 300.0);
		CHECK_FALSE(store.modified());
		std::stringstream written;
		store.write(written);
		odometer::store read;
		CHECK(read.read(written) == 1);
		CHECK(read.find("old wagon").value() == 300.0);
	}
}

TEST_CASE("odometer: a vehicle driven without a driver's brake valve is recorded once a cab shows its odometer") {
	// the draisines (DL2, DR2) have a cab and no BrakeHandle, so their type doesn't tell of the cab; the cab of the
	// DL2 has a counter with an offset of 85
	auto const definition{test::definition::fiz("dr2_v1/dr2")};
	test::vehicle draisine{definition};
	REQUIRE_FALSE(draisine->HasDriverCab());
	scratch_directory directory{"odometer_cab_without_brake_valve"};
	auto const file{directory.path / "eu07_odometers.txt"};
	std::string const name{"DL2-001"};
	// the state a vehicle of the name starts a session with, nothing kept by the python screens
	auto const start = [&](odometer::store const &States) { return odometer::starting_state(States, name, directory.path, directory.path); };
	odometer::store store;
	draisine->Odometer = start(store);
	REQUIRE(draisine->Odometer.source == odometer::origin::guessed);

	SUBCASE("run by the AI, no cab loaded and no counter bound, it isn't recorded") {
		draisine->Odometer.run(1500.0);
		CHECK_FALSE(odometer::kept(draisine->HasDriverCab(), draisine->Odometer));
		odometer::record(store, name, draisine->HasDriverCab(), draisine->Odometer);
		CHECK_FALSE(store.find(name).has_value());
		CHECK_FALSE(store.modified());
	}
	SUBCASE("its state seeded by the cab's counter is saved, read back, and counted on in the next session") {
		// the cab loads: the counter seeds the state (TTrain, distcounter:)
		draisine->Odometer.seed(odometer::counter_seed(85.f, 1.f).value());
		REQUIRE(draisine->Odometer.source == odometer::origin::counter);
		draisine->Odometer.run(2500.0);
		CHECK(odometer::kept(draisine->HasDriverCab(), draisine->Odometer));
		odometer::record(store, name, draisine->HasDriverCab(), draisine->Odometer);
		CHECK(store.find(name).value() == doctest::Approx(87.5));
		CHECK_FALSE(store.guessed(name));
		REQUIRE(odometer::save(store, file));

		// the next session: the vehicle starts from the saved state, not from the offset of the counter
		odometer::store next;
		{
			std::ifstream input{file, std::ios::binary};
			CHECK(next.read(input) == 1);
		}
		test::vehicle again{definition};
		again->Odometer = start(next);
		CHECK(again->Odometer.km == doctest::Approx(87.5));
		CHECK(again->Odometer.source == odometer::origin::saved);
		// the cab loads again: the counter has nothing to seed, a saved state isn't the counter's any more. the
		// counter bound to the vehicle is what tells of its cab now
		again->Odometer.seed(odometer::counter_seed(85.f, 1.f).value());
		CHECK(again->Odometer.km == doctest::Approx(87.5));
		CHECK(again->Odometer.source == odometer::origin::saved);
		again->Odometer.shown = true;
		again->Odometer.run(1000.0);
		CHECK(odometer::kept(again->HasDriverCab(), again->Odometer));
		odometer::record(next, name, again->HasDriverCab(), again->Odometer);
		CHECK(next.find(name).value() == doctest::Approx(88.5));
		CHECK(next.modified());
		REQUIRE(odometer::save(next, file));

		// a session the AI runs it in, with no cab loaded: the saved state stays as it is
		test::vehicle ai{definition};
		ai->Odometer = start(next);
		CHECK(ai->Odometer.km == doctest::Approx(88.5));
		ai->Odometer.run(4000.0);
		odometer::record(next, name, ai->HasDriverCab(), ai->Odometer);
		CHECK(next.find(name).value() == doctest::Approx(88.5));
		CHECK_FALSE(next.modified());
	}
	SUBCASE("its cab loaded for a player, with no counter in it, it's recorded with its made up state") {
		draisine->Odometer.shown = true;
		draisine->Odometer.run(1500.0);
		odometer::record(store, name, draisine->HasDriverCab(), draisine->Odometer);
		CHECK(store.find(name).value() == doctest::Approx(draisine->Odometer.km));
		CHECK(store.guessed(name));
	}
	SUBCASE("a state the session starts with doesn't carry the cab of an earlier one") {
		draisine->Odometer.shown = true;
		draisine->Odometer = start(store);
		CHECK_FALSE(draisine->Odometer.shown);
	}
}

TEST_CASE("odometer: the files of both kinds of python screens are read, by the name each used") {
	scratch_directory directory{"odometer_legacy_screens"};
	auto const vehicles{directory.path / "dynamic" / "elf_v1"};
	auto const scripts{directory.path / "scripts"};
	// the renderers of the units, next to the .mmd: state['name'][:-1], the cab cars of a unit share the file
	write_file(vehicles / "kilometry" / "EN76-022_przebieg.txt", "250000.5");
	CHECK(odometer::legacy_state(vehicles, "EN76-022a", scripts).value() == 250000.5);
	CHECK(odometer::legacy_state(vehicles, "EN76-022d", scripts).value() == 250000.5);
	// the shared screens of scripts/ (koliber_*): the whole name
	write_file(scripts / "kilometry" / "EU07-424_przebieg.txt", "123456.0");
	CHECK(odometer::legacy_state(vehicles, "EU07-424", scripts).value() == 123456.0);
	auto const started{odometer::starting_state(odometer::store{}, "EU07-424", vehicles, scripts)};
	CHECK(started.source == odometer::origin::legacy);
	CHECK(started.km == 123456.0);
	// neither
	CHECK_FALSE(odometer::legacy_state(vehicles, "EU07-425", scripts).has_value());
	CHECK_FALSE(odometer::legacy_state(vehicles, "", scripts).has_value());
}

TEST_CASE("odometer: only the plain name of a vehicle has a file of the python screens") {
	scratch_directory directory{"odometer_legacy_names"};
	auto const vehicles{directory.path / "dynamic" / "elf_v1"};
	auto const scripts{directory.path / "scripts"};
	write_file(vehicles / "kilometry" / "EN76-022_przebieg.txt", "250000.5");
	write_file(directory.path / "other_przebieg.txt", "777.0");
	auto const absolute{(directory.path / "other").generic_string()};
	for (std::string const &name : {absolute, absolute + "a", std::string{"../../other"}, std::string{"../../../other"}, std::string{"..\\..\\other"}, std::string{"../kilometry/EN76-022a"}}) {
		CAPTURE(name);
		CHECK_FALSE(odometer::legacy_state(vehicles, name, scripts).has_value());
		// the vehicle runs with a state made up from its name, as any other without a file
		CHECK(odometer::starting_state(odometer::store{}, name, vehicles, scripts).source == odometer::origin::guessed);
	}
	CHECK(odometer::legacy_state(vehicles, "EN76-022a", scripts).has_value());
}

// the day a state was last updated, kept in the file so the vehicles not run for long are dropped from it (review of
// eu07/maszyna#283: the file grew with every vehicle ever run). the tests give the day, the clock of the machine
// doesn't matter

namespace {

constexpr odometer::day today{std::chrono::year{2026} / 11 / 21};

odometer::day days_ago(int const Days) {
	return today - std::chrono::days{Days};
}

odometer::day days_on(int const Days) {
	return today + std::chrono::days{Days};
}

odometer::store read_text(std::string const &Text, odometer::day const Today = today) {
	std::stringstream file{Text};
	odometer::store store;
	store.read(file, Today);
	return store;
}

std::string read_file(std::filesystem::path const &Path) {
	std::ifstream input{Path, std::ios::binary};
	std::stringstream content;
	content << input.rdbuf();
	return content.str();
}

std::string written(odometer::store const &Store) {
	std::stringstream text;
	Store.write(text);
	return text.str();
}

// the reader of the builds before the stamps, as it was (2f127688, odometer::store::read): the states it gets
struct old_state {
	double km;
	bool guessed;
};

std::optional<old_state> old_line(std::string_view const Line, std::string &Name) {
	auto const separator{Line.find_first_of(" \t")};
	if (separator == std::string::npos)
		return std::nullopt;
	std::string number{Line.substr(0, separator)};
	auto const guessed{false == number.empty() && number.front() == '~'};
	if (guessed)
		number.erase(0, 1);
	std::size_t used{0};
	double km{0.0};
	try {
		km = std::stod(number, &used);
	} catch (std::invalid_argument const &) {
		// the invalid argument and the out of range errors which std::stod throws
		return std::nullopt;
	} catch (std::out_of_range const &) {
		// the invalid argument and the out of range errors which std::stod throws
		return std::nullopt;
	}
	Name = Line.substr(separator + 1);
	if (used != number.size() || false == std::isfinite(km) || km < 0.0 || Name.empty())
		return std::nullopt;
	return old_state{km, guessed};
}

std::map<std::string, old_state, std::less<>> old_read(std::string const &Text) {
	std::map<std::string, old_state, std::less<>> states;
	std::stringstream input{Text};
	std::string line;
	while (std::getline(input, line)) {
		if (false == line.empty() && line.back() == '\r')
			line.pop_back();
		if (line.empty() || line.front() == '#')
			continue;
		std::string name;
		if (auto const state{old_line(line, name)}; state.has_value())
			states[name] = *state;
	}
	return states;
}

odometer::reading guessed_run(double const Km, double const Metres) {
	odometer::reading reading;
	reading.begin(Km, odometer::origin::guessed);
	reading.run(Metres);
	return reading;
}

} // namespace

TEST_CASE("odometer: a file of the builds before the stamps is read whole, its states updated the day it's read") {
	std::string const unstamped{"# odometer states of the vehicles: <km> <vehicle name>, ~<km> for one counted from a made up state\n"
	                            "1000.0000 EU07-424\n"
	                            "~20000.0000 SM42-001\n"
	                            "42.5000 loco with spaces\n"};
	auto const store{read_text(unstamped)};
	REQUIRE(store.size() == 3);
	CHECK(store.find("EU07-424").value() == 1000.0);
	CHECK(store.guessed("SM42-001"));
	CHECK(store.find("loco with spaces").value() == 42.5);
	for (auto const *name : {"EU07-424", "SM42-001", "loco with spaces"}) {
		CAPTURE(name);
		CHECK(store.updated(name) == today);
	}
	CHECK_FALSE(store.updated("EU07-425").has_value());

	// saved, all of them are written with the day they were read, none dropped
	scratch_directory directory{"odometer_unstamped"};
	auto const path{directory.path / "eu07_odometers.txt"};
	write_file(path, unstamped);
	auto loaded{read_text(read_file(path))};
	loaded.record("EU07-424", run(1000.0, 1000.0), today);
	REQUIRE(odometer::save(loaded, path, today));
	auto const text{read_file(path)};
	CHECK(text.find("# updated 2026-11-21\n") != std::string::npos);
	auto const after{read_text(text, days_on(10))};
	CHECK(after.size() == 3);
	CHECK(after.find("EU07-424").value() == doctest::Approx(1001.0));
	CHECK(after.find("SM42-001").value() == 20000.0);
	CHECK(after.updated("SM42-001") == today);
}

TEST_CASE("odometer: the day a state was last updated is written with it and read back") {
	odometer::store store;
	store.record("EU07-424", run(1000.0, 1000.0), days_ago(10));
	store.record("loco with spaces", run(42.0, 500.0), today);
	store.record("SM42-001", guessed_run(20000.0, 1000.0), days_ago(10));
	store.record("ET22-001", run(5.0, 1000.0), days_ago(400));
	auto const text{written(store)};
	// grouped by the day, the oldest first, by the name in a group
	CHECK(text.find("# updated 2025-10-17\n6.0000 ET22-001\n"
	                "# updated 2026-11-11\n1001.0000 EU07-424\n~20001.0000 SM42-001\n"
	                "# updated 2026-11-21\n42.5000 loco with spaces\n")
	      != std::string::npos);

	auto const read{read_text(text)};
	CHECK(read.size() == 4);
	CHECK(read.updated("EU07-424") == days_ago(10));
	CHECK(read.updated("SM42-001") == days_ago(10));
	CHECK(read.guessed("SM42-001"));
	CHECK(read.updated("loco with spaces") == today);
	CHECK(read.updated("ET22-001") == days_ago(400));
	CHECK(read.find("loco with spaces").value() == doctest::Approx(42.5));
	// the store read writes the same file again
	CHECK(written(read) == text);
}

TEST_CASE("odometer: a build before the stamps reads the file with them as it read its own") {
	odometer::store store;
	store.record("EU07-424", run(1000.0, 1000.0), days_ago(10));
	store.record("loco with spaces", run(42.0, 500.0), today);
	store.record("SM42-001", guessed_run(20000.0, 1000.0), days_ago(300));
	auto const old{old_read(written(store))};
	REQUIRE(old.size() == 3);
	CHECK(old.at("EU07-424").km == doctest::Approx(1001.0));
	CHECK_FALSE(old.at("EU07-424").guessed);
	CHECK(old.at("loco with spaces").km == doctest::Approx(42.5));
	CHECK(old.at("SM42-001").km == doctest::Approx(20001.0));
	CHECK(old.at("SM42-001").guessed);
}

TEST_CASE("odometer: a stamp later than the day is kept as written, a malformed one doesn't make a state expire") {
	auto const store{read_text("# updated 2099-01-01\n1 future\n"
	                           "# updated 2025-01-01\n2 dated\n"
	                           "# a comment between\n3 after a comment\n"
	                           "# updated nonsense\n4 malformed\n"
	                           "# updated 2026-02-30\n5 no such day\n"
	                           "# updated 2025-1-01\n6 short\n"
	                           "# updated 2025-01-01 \r\n7 trailing space\n"
	                           "#updated 2024-01-01\n8 not a stamp\n")};
	odometer::day const newyear{std::chrono::year{2025} / 1 / 1};
	CHECK(store.size() == 8);
	// a clock set back doesn't move it back (review of #435: the next session with the right clock dropped them all)
	CHECK(store.updated("future") == odometer::day{std::chrono::year{2099} / 1 / 1});
	CHECK(store.updated("dated") == newyear);
	CHECK(store.updated("after a comment") == newyear);
	CHECK(store.updated("malformed") == today);
	CHECK(store.updated("no such day") == today);
	CHECK(store.updated("short") == today);
	CHECK(store.updated("trailing space") == newyear);
	CHECK(store.updated("not a stamp") == newyear);
}

TEST_CASE("odometer: a state is updated the day it's recorded, one left as it was keeps its day") {
	auto store{read_text("# updated 2026-08-13\n300 known\n")};
	REQUIRE(store.updated("known") == days_ago(100));
	store.record("known", started(300.0), today);
	CHECK(store.updated("known") == days_ago(100));
	store.record("known", run(300.0, 1000.0), today);
	CHECK(store.updated("known") == today);
}

TEST_CASE("odometer: of two stores merged, the later day of a state is kept, whichever state is newer") {
	auto const other{read_text("# updated 2026-11-01\n100 known\n# updated 2026-11-20\n200 other\n")};
	auto mine{read_text("# updated 2026-11-10\n150 known\n# updated 2026-11-15\n250 other\n")};
	mine.merge(other);
	CHECK(mine.find("known").value() == 150.0);
	CHECK(mine.updated("known") == days_ago(11));
	CHECK(mine.find("other").value() == 250.0);
	CHECK(mine.updated("other") == days_ago(1));
	auto const newer{read_text("# updated 2026-11-01\n500 known\n")};
	mine.merge(newer);
	CHECK(mine.find("known").value() == 500.0);
	CHECK(mine.updated("known") == days_ago(11));
}

TEST_CASE("odometer: a save drops the states not updated for longer than a year, the other simulations' too") {
	CHECK(odometer::expiry() == std::chrono::days{365});
	scratch_directory directory{"odometer_expiry"};
	auto const path{directory.path / "eu07_odometers.txt"};
	write_file(path, "# updated 2025-11-20\n100 over a year\n"
	                 "# updated 2025-11-21\n200 a year\n"
	                 "# updated 2026-11-21\n300 fresh\n");
	auto store{read_text(read_file(path))};
	// another simulation saved meanwhile, with a state as old as one of this one's
	write_file(path, "# updated 2025-11-20\n100 over a year\n"
	                 "# updated 2025-11-21\n200 a year\n"
	                 "# updated 2025-06-01\n5 old of another\n"
	                 "# updated 2026-11-21\n300 fresh\n6 fresh of another\n");
	store.record("run today", run(70.0, 1000.0), today);
	REQUIRE(odometer::save(store, path, today));

	auto const saved{read_text(read_file(path))};
	CHECK(saved.size() == 4);
	CHECK_FALSE(saved.find("over a year").has_value());
	CHECK_FALSE(saved.find("old of another").has_value());
	CHECK(saved.find("a year").value() == 200.0);
	CHECK(saved.updated("a year") == days_ago(365));
	CHECK(saved.find("fresh").value() == 300.0);
	CHECK(saved.find("fresh of another").value() == 6.0);
	CHECK(saved.find("run today").value() == doctest::Approx(71.0));
	// gone from the store of the simulation too
	CHECK_FALSE(store.find("over a year").has_value());
	CHECK(store.size() == 4);

	SUBCASE("the one of a year drops too once the file was updated a day later, in the session that reads it") {
		// the session goes on the next day: measured from the day the file had when the session read it
		store.record("run today", run(71.0, 1000.0), days_on(1));
		REQUIRE(odometer::save(store, path, days_on(1)));
		CHECK(read_text(read_file(path), days_on(1)).find("a year").has_value());
		// the next session
		auto next{read_text(read_file(path), days_on(1))};
		next.record("run today", run(72.0, 1000.0), days_on(1));
		REQUIRE(odometer::save(next, path, days_on(1)));
		auto const later{read_text(read_file(path), days_on(1))};
		CHECK(later.size() == 3);
		CHECK_FALSE(later.find("a year").has_value());
		CHECK(later.updated("run today") == days_on(1));
	}
	SUBCASE("a store with nothing recorded since doesn't write the file only to drop them") {
		REQUIRE(odometer::save(store, path, today));
		mark(path);
		REQUIRE(odometer::save(store, path, days_on(1)));
		CHECK(marked(path));
		CHECK(read_text(read_file(path), days_on(1)).find("a year").has_value());
	}
}

TEST_CASE("odometer: a save lost to another simulation's save is written again with its stamps") {
	scratch_directory directory{"odometer_lost_save_stamps"};
	auto const path{directory.path / "eu07_odometers.txt"};
	write_file(path, "# updated 2026-06-01\n1000 shared\n");
	auto first{read_text(read_file(path))};
	auto second{read_text(read_file(path))};
	first.record("shared", run(1000.0, 5000.0), today);
	first.record("first only", run(70.0, 1000.0), today);
	second.record("second only", run(80.0, 1000.0), days_ago(1));

	// the second one reads the file before the first one writes it, and puts its own in place after
	auto const view{directory.path / "late_view" / path.filename()};
	std::filesystem::create_directories(view.parent_path());
	std::filesystem::copy_file(path, view);
	REQUIRE(odometer::save(first, path, today));
	REQUIRE(odometer::save(second, view, today));
	std::filesystem::rename(view, path);
	REQUIRE_FALSE(read_text(read_file(path)).find("first only").has_value());

	REQUIRE(odometer::save(first, path, today));
	REQUIRE(odometer::save(second, path, today));
	auto const saved{read_text(read_file(path))};
	CHECK(saved.size() == 3);
	CHECK(saved.find("shared").value() == doctest::Approx(1005.0));
	CHECK(saved.updated("shared") == today);
	CHECK(saved.find("first only").value() == doctest::Approx(71.0));
	CHECK(saved.updated("first only") == today);
	CHECK(saved.find("second only").value() == doctest::Approx(81.0));
	CHECK(saved.updated("second only") == days_ago(1));
}

// a wrong clock, the period of eu07.ini (odometer.expiry) and the log of what's dropped (review of eu07/maszyna#435)

// the lines logged while the object lives, kept by the engine stubs (engine_stubs.cpp)
void unit_tests_log_capture(bool Enabled);
std::vector<std::string> unit_tests_logged_lines();

namespace {

odometer::day const backintime{std::chrono::year{2000} / 1 / 1};

int process_id() {
#ifdef _WIN32
	return _getpid();
#else
	return static_cast<int>(getpid());
#endif
}

class log_capture {
public:
	log_capture() { unit_tests_log_capture(true); }
	~log_capture() { unit_tests_log_capture(false); }
	log_capture(log_capture const &) = delete;
	log_capture &operator=(log_capture const &) = delete;

	std::size_t count(std::string_view const Text) const {
		auto const lines{unit_tests_logged_lines()};
		return static_cast<std::size_t>(std::ranges::count_if(lines, [Text](std::string_view const Line) { return Line.find(Text) != std::string::npos; }));
	}
};

std::string const stamped_file{"# updated 2025-12-01\n100 a year ago\n"
                               "# updated 2026-11-11\n200 driven\n"
                               "# updated 2026-11-21\n300 fresh\n"};

} // namespace

TEST_CASE("odometer: a clock set back doesn't move the days of the states back, nor drops them then") {
	scratch_directory directory{"odometer_clock_back"};
	auto const path{directory.path / "eu07_odometers.txt"};
	write_file(path, stamped_file);
	// a dead battery of the clock: the session starts on 2000-01-01
	auto back{read_text(read_file(path), backintime)};
	CHECK(back.updated("a year ago") == days_ago(355));
	back.record("driven", run(200.0, 1000.0), backintime);
	CHECK(back.updated("driven") == days_ago(10));
	REQUIRE(odometer::save(back, path, backintime));
	auto const written{read_file(path)};
	CHECK(written.find("# updated 2000-01-01") == std::string::npos);
	CHECK(read_text(written).size() == 3);

	// the next session with the right clock drops none of them
	auto right{read_text(written, days_on(1))};
	right.record("fresh", run(300.0, 1000.0), days_on(1));
	REQUIRE(odometer::save(right, path, days_on(1)));
	auto const after{read_text(read_file(path), days_on(1))};
	CHECK(after.size() == 3);
	CHECK(after.updated("a year ago") == days_ago(355));
	CHECK(after.updated("driven") == days_ago(10));
	CHECK(after.find("driven").value() == doctest::Approx(201.0));
}

TEST_CASE("odometer: a clock set forward doesn't drop the states not run in that session") {
	scratch_directory directory{"odometer_clock_forward"};
	auto const path{directory.path / "eu07_odometers.txt"};
	write_file(path, stamped_file);
	// two years ahead: measured from the day the file had when the session read it
	auto ahead{read_text(read_file(path), days_on(730))};
	ahead.record("driven", run(200.0, 1000.0), days_on(730));
	REQUIRE(odometer::save(ahead, path, days_on(730)));
	// the later saves of the session too, which find its own states of that day in the file
	ahead.record("driven", run(201.0, 1000.0), days_on(730));
	REQUIRE(odometer::save(ahead, path, days_on(730)));
	CHECK(read_text(read_file(path), days_on(730)).size() == 3);

	// the next session with the right clock: the day ahead is kept as written, nothing drops
	auto right{read_text(read_file(path), days_on(1))};
	CHECK(right.updated("driven") == days_on(730));
	right.record("fresh", run(300.0, 1000.0), days_on(1));
	REQUIRE(odometer::save(right, path, days_on(1)));
	auto const after{read_text(read_file(path), days_on(1))};
	CHECK(after.size() == 3);
	CHECK(after.updated("a year ago") == days_ago(355));
	CHECK(after.updated("driven") == days_on(730));
}

TEST_CASE("odometer: a player back after a break keeps the states in the session he comes back in") {
	scratch_directory directory{"odometer_break"};
	auto const path{directory.path / "eu07_odometers.txt"};
	// the last session was 500 days ago
	write_file(path, "# updated 2024-05-19\n10 too old\n"
	                 "# updated 2025-01-31\n20 older\n"
	                 "# updated 2025-07-09\n30 last run\n40 not run since\n");
	REQUIRE(odometer::day{std::chrono::year{2025} / 7 / 9} == days_ago(500));
	auto back{read_text(read_file(path))};
	back.record("last run", run(30.0, 1000.0), today);
	REQUIRE(odometer::save(back, path, today));
	auto const first{read_text(read_file(path))};
	// more than a year before the last session: gone, as that session would have dropped it the next day
	CHECK_FALSE(first.find("too old").has_value());
	CHECK(first.find("older").has_value());
	CHECK(first.find("not run since").has_value());
	CHECK(first.updated("last run") == today);

	// the session after: not run for a year before the last one, they drop
	auto next{read_text(read_file(path), days_on(1))};
	next.record("last run", run(31.0, 1000.0), days_on(1));
	REQUIRE(odometer::save(next, path, days_on(1)));
	auto const second{read_text(read_file(path), days_on(1))};
	CHECK(second.size() == 1);
	CHECK(second.find("last run").has_value());
}

TEST_CASE("odometer: the period is the one eu07.ini gives, 0 keeps every state") {
	auto const text{"# updated 2000-01-01\n1 long ago\n# updated 2026-10-21\n2 a month ago\n# updated 2026-11-21\n3 fresh\n"};
	{
		auto store{read_text(text)};
		CHECK(store.expire(today, std::chrono::days{0}) == 0);
		CHECK(store.size() == 3);
	}
	{
		auto store{read_text(text)};
		CHECK(store.expire(today, std::chrono::days{30}) == 2);
		CHECK(store.find("fresh").has_value());
	}
	{
		// and a save with it
		scratch_directory directory{"odometer_never"};
		auto const path{directory.path / "eu07_odometers.txt"};
		write_file(path, text);
		auto store{read_text(read_file(path))};
		store.record("fresh", run(3.0, 1000.0), today);
		REQUIRE(odometer::save(store, path, today, std::chrono::days{0}));
		CHECK(read_text(read_file(path)).size() == 3);
	}

	// odometer.expiry <days> in eu07.ini, a year unless set (the parser of eu07.ini, Globals.cpp, isn't in the build of
	// the unit tests)
	CHECK(std::make_unique<global_settings>()->odometer_expiry == 365);
	// the store of the simulation takes it from the settings, a negative one as 0
	auto const kept{Global.odometer_expiry};
	Global.odometer_expiry = 90;
	CHECK(odometer::expiry() == std::chrono::days{90});
	Global.odometer_expiry = 0;
	CHECK(odometer::expiry() == std::chrono::days{0});
	Global.odometer_expiry = -5;
	CHECK(odometer::expiry() == std::chrono::days{0});
	Global.odometer_expiry = kept;
}

TEST_CASE("odometer: the states dropped are logged once, by the save that writes the file without them") {
	scratch_directory directory{"odometer_dropped_log"};
	auto const path{directory.path / "eu07_odometers.txt"};
	write_file(path, "# updated 2025-01-01\n1 long ago\n# updated 2026-11-21\n2 fresh\n");
	auto store{read_text(read_file(path))};
	store.record("fresh", run(2.0, 1000.0), today);
	constexpr std::string_view dropped{"not updated for 365 days dropped"};
	log_capture const log;

	// the file aside can't be written: each save fails, none logs the states dropped
	auto temporary{path};
	temporary += std::format(".{}.tmp", process_id());
	std::filesystem::create_directories(temporary / "blocked");
	CHECK_FALSE(odometer::save(store, path, today, std::chrono::days{365}));
	CHECK_FALSE(odometer::save(store, path, today, std::chrono::days{365}));
	CHECK(log.count(dropped) == 0);
	// the error names the file of the states, not the file aside: its name holds the number of the process, and the error
	// would differ from run to run
	CHECK(log.count("Failed to save the odometer states to \"" + path.string() + "\": ") == 2);
	CHECK(log.count(temporary.filename().string()) == 0);
	CHECK(read_text(read_file(path)).find("long ago").has_value());

	std::filesystem::remove_all(temporary);
	REQUIRE(odometer::save(store, path, today, std::chrono::days{365}));
	CHECK(log.count(dropped) == 1);
	CHECK_FALSE(read_text(read_file(path)).find("long ago").has_value());
	// the save after, which finds the file as written, doesn't log them again
	REQUIRE(odometer::save(store, path, today, std::chrono::days{365}));
	CHECK(log.count(dropped) == 1);
}
