/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the streaming of the geometry of the scenery models (modelstreaming): a streamed geometry bank is made with its chunks empty, and
// its data is read and unpacked by the threads of the streamer when the bank is about to be drawn (or ahead of it, the prefetch),
// handed to the bank by the main thread a few at a frame, and let go of once the bank isn't drawn for a while. what reads the vertices
// of a bank without its data loads them at once (geometry_bank::load_now())

#include "rendering/geometrybank.h"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <stop_token>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

namespace gfx {

// a piece of work of the streamer besides the loads of the banks (the first make of the shapes of a section, world.streaming): run once
// by one of its threads, then finished by the main thread as the loads are handed over, within the same budget of a frame
class streamer_job {

public:
    virtual ~streamer_job() = default;
    // the thread of the streamer: the reading and the decoding
    virtual void run() = 0;
    // the main thread, while no walk draws: what was read handed on. returns: the bytes handed to the banks
    virtual auto finish() -> std::size_t = 0;
    // asked of the streamer already: it's run once, the requests after only move it ahead
    auto requested() const -> bool {
        return m_requested.load(); }

private:
    friend class geometry_streamer;
    std::atomic<bool> m_requested { false };
};

class geometry_streamer {

public:
    geometry_streamer() = default;
    ~geometry_streamer();
    geometry_streamer( geometry_streamer const & ) = delete;
    geometry_streamer &operator=( geometry_streamer const & ) = delete;

    static auto instance() -> geometry_streamer &;
    // the clock the banks note their use with, in milliseconds; moved on by update()
    static auto now() -> std::uint32_t;

    // a load of the bank asked for, or asked for sooner (the lower the Priority, the sooner). any thread
    void request( geometry_bank &Bank, float const Priority );
    // a job asked for, or asked for sooner, as a bank is; it runs once. any thread
    void request( std::shared_ptr<streamer_job> const &Job, float const Priority );
    // the main thread, once a frame, while no walk draws: the loads done handed to their banks as far as the budget of the frame goes,
    // and the banks unused for a while let go of
    void update();
    // the clock of now() moved on by Milliseconds besides the time passing, from the next update() on: a test of the sweep doesn't wait
    void advance_clock_for_test( std::uint32_t Milliseconds );
    // the loads done handed over at once, the ones under way waited for, till none is left or Timeout passes (the loading screen).
    // returns: the loads left
    auto finish( std::chrono::milliseconds const Timeout ) -> std::size_t;
    // the loads asked for and not handed over yet
    auto pending() const -> std::size_t;
    // a bank which got its data by itself (geometry_bank::load_now()), let go of with the others
    void register_resident( geometry_bank &Bank );
    // the data of every streamed bank which isn't kept for good let go of (the self-test: modelstream evict). the main thread
    auto evict_all() -> std::size_t;
    // a load which failed, told in the log by the main thread. any thread
    void report_failure( std::string_view const Name, std::string_view const Error );
    // the threads ended and the loads dropped, before the banks go (the renderer is closed)
    void stop();
    // the loads taken again after stop(), by a renderer made after another one closed (vulkan falling back to opengl as it starts,
    // before any bank is made); the threads start with the first request
    void resume();
    // how many times banks were given their data. the walks kept by the gpu culling, made while a bank had none, are made anew when
    // it changes
    auto adoptions() const -> std::uint64_t {
        return m_adoptions.load(); }

    struct statistics {
        std::size_t resident { 0 }; // banks with their data
        std::size_t bytes { 0 }; // of their data
        std::size_t pending { 0 };
        std::uint64_t loaded { 0 }; // since the start
        std::uint64_t evicted { 0 };
        std::uint64_t failed { 0 };
    };
    auto stats() const -> statistics;

private:
// types
    // a bank or a job asked for: by the priority, then in the order of the requests
    using queue_key = std::pair<float, std::uint64_t>;
    struct queued {
        geometry_bank *bank { nullptr };
        std::shared_ptr<streamer_job> job;
    };
    using queue_map = std::map<queue_key, queued>;
    struct result {
        geometry_bank *bank { nullptr };
        std::shared_ptr<streamer_job> job;
        std::uint32_t epoch { 0 };
        bank_data data;
        bool ok { false };
        std::string error;
    };

// methods
    void start_threads();
    void work( std::stop_token const Stop );
    // a bank or a job put in the queue, or moved ahead in it when it's there. with the lock held. returns: whether it was there
    auto queue_( void const *Key, queued Entry, float const Priority ) -> bool;
    // the results handed to their banks, at most Bytes of them (0: all). returns: the bytes handed over
    auto hand_over( std::size_t const Bytes, std::chrono::steady_clock::duration const Time ) -> std::size_t;
    // returns: the bytes handed over
    auto hand_over_one( result &Result ) -> std::size_t;
    // a part of the banks with their data gone through, the ones unused for a while before Clock let go of
    void sweep( std::uint32_t Clock );
    void report_failures();

// members
    mutable std::mutex m_mutex;
    std::condition_variable_any m_wake; // a request for the threads // NOSONAR: its wait takes the std::stop_token of the threads, which std::condition_variable has no overload for
    std::condition_variable m_idle; // a load done
    queue_map m_queue;
    std::unordered_map<void const *, queue_map::iterator> m_queued; // by the bank or the job
    std::uint64_t m_order { 0 };
    std::size_t m_working { 0 }; // loads under way
    std::deque<result> m_done;
    std::vector<std::jthread> m_threads;
    bool m_stopped { false };
    std::vector<geometry_bank *> m_resident; // the banks with their data, for the sweep
    std::size_t m_sweepcursor { 0 };
    std::vector<std::string> m_failures;
    std::atomic<std::uint64_t> m_adoptions { 0 };
    std::chrono::steady_clock::time_point const m_start { std::chrono::steady_clock::now() };
    std::atomic<std::uint32_t> m_now { 0 }; // now(), since m_start
    std::uint32_t m_testoffset { 0 }; // advance_clock_for_test()
    std::atomic<std::uint64_t> m_loaded { 0 };
    std::atomic<std::uint64_t> m_evicted { 0 };
    std::atomic<std::uint64_t> m_failed { 0 };
};

} // namespace gfx
