/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/common/walksync.h"

#include "utilities/Logs.h"

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <shared_mutex>
#include <string>
#include <thread>

namespace gfx::walk_sync
{

namespace
{

// how long a thread looks whether it can go on before it sleeps: the changes and the vehicles are held for microseconds, while a thread
// put to sleep is woken tens of them late, many times in a frame
constexpr std::chrono::microseconds spin_time{50};

template <typename Condition_> bool spin_for(Condition_ const &Ready)
{
	auto const end{std::chrono::steady_clock::now() + spin_time};
	do
	{
		if (Ready())
		{
			return true;
		}
		std::this_thread::yield();
	} while (std::chrono::steady_clock::now() < end);
	return false;
}

// the walk lock: shared by the walks, exclusive for a change. a change waiting goes before the walks asking for the lock again
// (yield()), which the locks of the standard library don't promise
class walk_lock
{
  public:
	void lock_shared()
	{
		spin_for([this]() { return (false == m_writer.load()) && (m_waiting.load() == 0); });
		std::unique_lock lock(m_mutex);
		m_wake.wait(lock, [this]() { return (false == m_writer) && (m_waiting.load() == 0); });
		++m_readers;
	}
	void unlock_shared()
	{
		std::scoped_lock lock(m_mutex);
		if (--m_readers == 0)
		{
			m_wake.notify_all();
		}
	}
	void lock()
	{
		// the walks asking for the lock let it go first from here on
		m_waiting.fetch_add(1);
		spin_for([this]() { return (false == m_writer.load()) && (m_readers.load() == 0); });
		std::unique_lock lock(m_mutex);
		m_wake.wait(lock, [this]() { return (false == m_writer) && (m_readers == 0); });
		m_waiting.fetch_sub(1);
		m_writer = true;
	}
	void unlock()
	{
		std::scoped_lock lock(m_mutex);
		m_writer = false;
		m_wake.notify_all();
	}
	bool waiting() const
	{
		return m_waiting.load() > 0;
	}

  private:
	std::mutex m_mutex;
	std::condition_variable m_wake;
	std::atomic<int> m_readers{0};
	std::atomic<bool> m_writer{false};
	std::atomic<int> m_waiting{0};
};

constexpr std::size_t stripe_count{64};

struct sync_state
{
	std::atomic<bool> parallel{false};
	walk_lock walk;
	// the vehicles exclusive, the scenery models shared with a stripe each
	std::shared_mutex vehicles;
	std::array<std::mutex, stripe_count> models;
	std::atomic<bool> reported{false};
};

sync_state &state()
{
	static sync_state instance;
	return instance;
}

// what the thread holds
struct thread_holds
{
	bool shared{false};
	bool borrowed{false}; // the hold of another thread covers this one (borrowed_scope)
	int exclusive{0};
	int pattern{0}; // shared states of models held
	bool vehicles{false};
	std::uint64_t stripes{0}; // the stripes held, a bit each
};
thread_local thread_holds t_held;

std::size_t stripe_of(void const *Pointer)
{
	auto const value{static_cast<std::uint64_t>(reinterpret_cast<std::uintptr_t>(Pointer))};
	return static_cast<std::size_t>(((value >> 4) * 0x9E3779B97F4A7C15ULL) >> 58) % stripe_count;
}

void report(char const *What)
{
	if (false == state().reported.exchange(true))
	{
		ErrorLog(std::string("parallel walks of the scene: ") + What + " (reported once)");
	}
}

} // namespace

bool parallel()
{
	return state().parallel.load();
}

void open()
{
	auto &sync{state()};
	if (sync.parallel.load())
	{
		return;
	}
	sync.parallel.store(true);
	sync.walk.lock_shared();
	t_held.shared = true;
}

void close()
{
	auto &sync{state()};
	if (t_held.shared)
	{
		sync.walk.unlock_shared();
		t_held.shared = false;
	}
	sync.parallel.store(false);
}

void leave()
{
	if (t_held.shared)
	{
		state().walk.unlock_shared();
		t_held.shared = false;
	}
}

walk_scope::walk_scope()
{
	if (parallel() && (false == t_held.shared) && (false == t_held.borrowed))
	{
		state().walk.lock_shared();
		t_held.shared = true;
		m_held = true;
	}
}

walk_scope::~walk_scope()
{
	if (m_held)
	{
		state().walk.unlock_shared();
		t_held.shared = false;
	}
}

change::change(bool const Wanted)
{
	if ((false == Wanted) || (false == parallel()) || (t_held.exclusive > 0))
	{
		return;
	}
	if ((t_held.pattern > 0) || t_held.borrowed)
	{
		// the walks waiting for the model held would wait for the change, which waits for them; the walk a helper works for waits for
		// it: not taken
		report(t_held.borrowed ? "a change made by a helper of a walk" : "a change made while the shared state of a model was held");
		return;
	}
	auto &sync{state()};
	if (t_held.shared)
	{
		sync.walk.unlock_shared();
		t_held.shared = false;
		m_shared = true;
	}
	sync.walk.lock();
	++t_held.exclusive;
	m_exclusive = true;
}

change::~change()
{
	if (false == m_exclusive)
	{
		return;
	}
	auto &sync{state()};
	--t_held.exclusive;
	sync.walk.unlock();
	if (m_shared)
	{
		sync.walk.lock_shared();
		t_held.shared = true;
	}
}

borrowed_scope::borrowed_scope()
{
	t_held.borrowed = true;
}

borrowed_scope::~borrowed_scope()
{
	t_held.borrowed = false;
}

void yield()
{
	if ((false == t_held.shared) || (t_held.exclusive > 0) || (t_held.pattern > 0) || t_held.borrowed)
	{
		return;
	}
	auto &sync{state()};
	if (sync.walk.waiting())
	{
		sync.walk.unlock_shared();
		sync.walk.lock_shared();
	}
}

model_hold::model_hold(TModel3d const *Model)
{
	if ((Model == nullptr) || t_held.vehicles || (false == parallel()))
	{
		return;
	}
	m_stripe = stripe_of(Model);
	auto const bit{std::uint64_t{1} << m_stripe};
	if ((t_held.stripes & bit) != 0)
	{
		// held already by this thread (a model of the same stripe drawn inside the one held)
		return;
	}
	auto &sync{state()};
	m_vehicles = std::shared_lock(sync.vehicles);
	m_model = std::unique_lock(sync.models[m_stripe]);
	t_held.stripes |= bit;
	++t_held.pattern;
}

model_hold::~model_hold()
{
	if (false == m_model.owns_lock())
	{
		return;
	}
	--t_held.pattern;
	t_held.stripes &= ~(std::uint64_t{1} << m_stripe);
	// m_model, then m_vehicles let go of as the members go
}

vehicle_hold::vehicle_hold()
{
	if (t_held.vehicles || (false == parallel()))
	{
		return;
	}
	if (t_held.pattern > 0)
	{
		// a scenery model held, which the vehicles would wait for
		report("a vehicle drawn while the shared state of a model was held");
		return;
	}
	m_vehicles = std::unique_lock(state().vehicles, std::defer_lock);
	if (false == spin_for([this]() { return m_vehicles.try_lock(); }))
	{
		m_vehicles.lock();
	}
	t_held.vehicles = true;
	++t_held.pattern;
}

vehicle_hold::~vehicle_hold()
{
	if (false == m_vehicles.owns_lock())
	{
		return;
	}
	--t_held.pattern;
	t_held.vehicles = false;
	// m_vehicles let go of as the member goes
}

} // namespace gfx::walk_sync
