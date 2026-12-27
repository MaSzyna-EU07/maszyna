// characterisation of the locks of the walks of the scene (rendering/common/walksync.h): who waits for whom while the window of the
// parallel walks is open, and that nothing is held outside of it. what a test says waits is watched for a moment only: a thread slow
// to start would look the same, so such a check never fails by itself, while what is let through is waited for to the end

#include "stdafx.h"
#include "doctest.h"

#include "rendering/common/walksync.h"

#include <array>
#include <atomic>
#include <chrono>
#include <functional>
#include <semaphore>
#include <thread>
#include <utility>

namespace {

using namespace gfx::walk_sync;
using namespace std::chrono_literals;

// the window open for the life of the object, the thread of the test holding the walk lock shared as the main thread does
struct Window {
	Window() { open(); }
	~Window() { close(); }
	Window(Window const &) = delete;
	Window &operator=(Window const &) = delete;
};

// a thread doing the job, and whether it's done with it
class Other {
  public:
	explicit Other(std::function<void()> Job)
	    : m_thread{[this, job = std::move(Job)] {
		      job();
		      m_done.store(true);
	      }} {}
	bool stillWaits() const {
		std::this_thread::sleep_for(30ms);
		return false == m_done.load();
	}
	bool done() const { return m_done.load(); }
	void wait() { m_thread.join(); }

  private:
	std::atomic<bool> m_done{false};
	std::jthread m_thread; // the last: it uses the other
};

// models there are only the addresses of; the locks never look inside
class Models {
  public:
	TModel3d const *operator[](std::size_t const Index) const { return static_cast<TModel3d const *>(static_cast<void const *>(&m_places[Index * 16])); }

  private:
	alignas(16) std::array<char, 16 * 256> m_places{};
};

} // namespace

TEST_CASE("walk sync: with the window closed nothing is held") {
	Models const models;
	CHECK_FALSE(parallel());
	walk_scope const walk;
	model_hold const model{models[0]};
	vehicle_hold const vehicles;
	change const alteration;
	Other other{[&models] {
		walk_scope const otherwalk;
		vehicle_hold const othervehicles;
		model_hold const othermodel{models[0]};
		change const otheralteration;
	}};
	other.wait();
	CHECK(other.done());
}

TEST_CASE("walk sync: the window is open from open() to close(), and either may be called again") {
	open();
	CHECK(parallel());
	open();
	CHECK(parallel());
	leave();
	CHECK(parallel());
	leave();
	close();
	CHECK_FALSE(parallel());
	close();
	CHECK_FALSE(parallel());
}

TEST_CASE("walk sync: the walks go side by side") {
	Window const window;
	walk_scope const again; // the thread holds the lock already
	Other other{[] { walk_scope const walk; }};
	other.wait();
	CHECK(other.done());
}

TEST_CASE("walk sync: a walk waits for a change to end") {
	Window const window;
	std::jthread waiting;
	std::atomic<bool> walked{false};
	{
		change const alteration;
		change const inner; // of the same thread, covered by the first
		waiting = std::jthread{[&walked] {
			walk_scope const walk;
			walked.store(true);
		}};
		std::this_thread::sleep_for(30ms);
		CHECK_FALSE(walked.load());
	}
	waiting.join();
	CHECK(walked.load());
}

TEST_CASE("walk sync: a change nobody wants is not waited for") {
	Window const window;
	Other other{[] { change const alteration{false}; }};
	other.wait();
	CHECK(other.done());
}

TEST_CASE("walk sync: a change waits for the main thread to leave the window") {
	Window const window;
	Other other{[] { change const alteration; }};
	CHECK(other.stillWaits());
	leave();
	other.wait();
	CHECK(other.done());
	CHECK(parallel());
}

TEST_CASE("walk sync: after its change the thread holds the walk lock again") {
	Window const window;
	{
		change const alteration;
	}
	Other other{[] { change const alteration; }};
	CHECK(other.stillWaits());
	leave();
	other.wait();
}

TEST_CASE("walk sync: a yielding walk lets the change waiting go first") {
	Window const window;
	yield(); // nobody waits: nothing happens
	Other other{[] { change const alteration; }};
	auto const deadline{std::chrono::steady_clock::now() + 20s};
	while (false == other.done() && std::chrono::steady_clock::now() < deadline) {
		yield();
		std::this_thread::sleep_for(1ms);
	}
	CHECK(other.done());
	leave(); // what lets the other thread end when the yielding didn't
	other.wait();
}

TEST_CASE("walk sync: a walk holding a model does not yield") {
	Models const models;
	Window const window;
	Other other{[] { change const alteration; }};
	CHECK(other.stillWaits());
	{
		model_hold const model{models[0]};
		yield();
		CHECK(other.stillWaits());
	}
	leave();
	other.wait();
}

TEST_CASE("walk sync: a change with a model or the vehicles held isn't taken") {
	Models const models;
	Window const window;
	auto const othersWalkOn = [] {
		Other other{[] { walk_scope const walk; }};
		other.wait();
		return other.done();
	};
	SUBCASE("a scenery model") {
		model_hold const model{models[0]};
		change const refused;
		CHECK(othersWalkOn());
	}
	SUBCASE("the vehicles") {
		vehicle_hold const vehicles;
		change const refused;
		CHECK(othersWalkOn());
	}
	SUBCASE("a helper of a walk") {
		borrowed_scope const helper;
		change const refused;
		CHECK(othersWalkOn());
	}
}

TEST_CASE("walk sync: a helper takes no hold of its own, so a change does not wait for it") {
	Window const window;
	std::binary_semaphore inside{0};
	std::binary_semaphore finish{0};
	std::jthread const helper{[&inside, &finish] {
		borrowed_scope const borrowed;
		walk_scope const walk;
		inside.release();
		finish.acquire();
	}};
	inside.acquire();
	{
		change const alteration;
		CHECK(parallel());
	}
	finish.release();
}

TEST_CASE("walk sync: a model is held by one thread at a time") {
	Models const models;
	Window const window;
	std::atomic<bool> held{false};
	std::jthread other;
	{
		model_hold const model{models[0]};
		model_hold const again{models[0]}; // the same thread may ask again
		other = std::jthread{[&held, &models] {
			model_hold const theirs{models[0]};
			held.store(true);
		}};
		std::this_thread::sleep_for(30ms);
		CHECK_FALSE(held.load());
	}
	other.join();
	CHECK(held.load());
}

TEST_CASE("walk sync: another model may be held meanwhile, no model holds nothing") {
	Models const models;
	Window const window;
	model_hold const model{models[0]};
	model_hold const none{nullptr};
	// the models share 64 locks, and two next to each other in the memory never the same one
	Other other{[&models] { model_hold const theirs{models[1]}; }};
	other.wait();
	CHECK(other.done());
}

TEST_CASE("walk sync: the vehicles keep the scenery models of the other threads away, not those of their own") {
	Models const models;
	Window const window;
	std::atomic<bool> held{false};
	std::jthread other;
	{
		vehicle_hold const vehicles;
		vehicle_hold const again;
		model_hold const own{models[0]};
		other = std::jthread{[&held, &models] {
			model_hold const theirs{models[1]};
			held.store(true);
		}};
		std::this_thread::sleep_for(30ms);
		CHECK_FALSE(held.load());
	}
	other.join();
	CHECK(held.load());
}

TEST_CASE("walk sync: the vehicles aren't held by a thread which holds a scenery model") {
	Models const models;
	Window const window;
	model_hold const model{models[0]};
	vehicle_hold const refused;
	// the hold of the vehicles would keep every model away
	Other other{[&models] { model_hold const theirs{models[1]}; }};
	other.wait();
	CHECK(other.done());
}
