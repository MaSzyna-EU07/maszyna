/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <atomic>
#include <chrono>
#include <deque>
#include <memory>
#include <mutex>
#include <stop_token>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "hardware/diagnostics/hardware_diagnostics.h"
#include "hardware/hardware_config.h"
#include "hardware/protocol/protocol_session.h"
#include "hardware/transport/hardware_transport.h"

// owner of every hardware protocol v2 connection, regardless of the transport behind it
//
// threading: each link has a worker thread of its own, which does all of the blocking work, that is
// opening the port, reading and writing bytes and turning them into frames. the simulation thread only
// exchanges ready made frames with it through small locked queues, and is the only one which ever
// touches simulation state. a device which stops responding, floods the link or disappears therefore
// can stall neither the simulation nor the other links
//
// links may be added, switched off and removed while the simulation runs, which is what lets the
// debug panel release a port so that a controller can be reprogrammed and then reconnected

namespace hardware
{

class hardware_link : public session_output
{

public:
// methods
	hardware_link( std::unique_ptr<hardware_transport> Transport, config const &Config );
	~hardware_link() override;

	// starts the worker thread of the link
	void start();
	// asks the worker to release the port and end, doesn't wait for it
	void stop();
	// true once the worker has ended, so the link can be destroyed without waiting
	bool stopped() const { return m_stopped; }

	// worker thread: services the transport
	void service();
	// simulation thread: processes received frames and runs the session
	void update( double const Deltatime, state_snapshot const &Snapshot );
	// simulation thread: the report gathered during the last update
	link_report const &report() const { return m_report; }
	// simulation thread: the session, for the debug panel
	protocol_session &session() { return m_session; }

	// switching a link off tells the device, closes the port and stops reconnecting, which frees the device
	void set_enabled( bool const Enabled );
	bool enabled() const { return m_enabled; }
	std::string const &endpoint() const { return m_endpoint; }

	void send_packet( packet_header const &Header, std::vector<std::uint8_t> const &Payload ) override;
	bool congested() const override;

private:
// types
	using clock = std::chrono::steady_clock;

	struct queued_frame
	{
		std::vector<std::uint8_t> bytes;
		message_type type = message_type::invalid;
	};

	// what the worker needs to keep the session alive on its own
	struct keepalive
	{
		std::uint32_t session_id = 0;
		session_state state = session_state::waiting_for_hello;
		clock::time_point updated;
	};

// methods, worker thread only
	void run( std::stop_token const &Stop );
	void connect();
	// both return false when the link is lost
	bool receive();
	bool transmit();
	// takes the next frame to send, false if there's none
	bool next_frame();
	// a heartbeat for the device while the simulation thread is busy with something else, loading for example
	bool keepalive_frame();
	// true if the device has been silent for so long that only opening the port again may help
	bool silent() const;
	// closes a lost link
	void drop( std::string_view const Reason );
	// sends what is left, the farewell to the device included, and closes the port
	void close();
	void clear_queues();

// members
	std::unique_ptr<hardware_transport> m_transport;
	config m_config;
	protocol_session m_session;
	link_report m_report;
	std::string m_endpoint;
	std::atomic<bool> m_enabled { true };
	std::atomic<bool> m_stopped { false };

	// worker thread only
	frame_decoder m_decoder;
	std::vector<std::uint8_t> m_readbuffer;
	std::vector<std::uint8_t> m_writebuffer;
	std::size_t m_framesize = 0; // of the frame in the write buffer
	clock::time_point m_lastconnectattempt;
	clock::time_point m_txready; // the line is free for the next frame from here on
	clock::time_point m_lastsent;
	clock::time_point m_lastheard; // the last valid frame, or the opening of the port
	bool m_heard = false; // whether the device has sent anything valid since the port was opened
	int m_silentopenings = 0; // how many times in a row the port was opened and the device stayed silent
	bool m_connectfailed = false;

	// simulation thread only
	frame_decoder::counters m_lastframeerrors;
	bool m_loggedconnected = false;
	std::string m_loggederror;

	// shared
	mutable std::mutex m_mutex;
	std::deque<decoded_packet> m_rxqueue;
	std::deque<queued_frame> m_txqueue;
	std::uint32_t m_txsequence = 0;
	keepalive m_keepalive;
	transport_diagnostics m_transportstatus;
	frame_decoder::counters m_framecounters;
	bool m_transportdropped = false;

	// the last one, so that the thread ends before what it works with is gone
	std::jthread m_thread;
};

class hardware_manager
{

public:
// methods
	explicit hardware_manager( config const &Config );
	~hardware_manager();

	// called once per simulation frame from the input polling code; the time step is measured here
	void update();

	std::vector<link_report> const &reports() const { return m_reports; }
	bool active() const { return false == m_reports.empty(); }

	// ---- operations available from the debug panel, simulation thread only ----

	// adds a serial link while the simulation runs; false if the port is already in use
	bool add_serial_link( std::string const &Port, int const Baud );
	// removes a link; its port is released
	bool remove_link( std::size_t const Index );
	// switching a link off releases its port without forgetting the link
	void set_link_enabled( std::size_t const Index, bool const Enabled );

	bool start_diagnostic( std::size_t const Index, std::uint8_t const Function );
	void cancel_diagnostic( std::size_t const Index );
	void answer_prompt( std::size_t const Index, std::uint8_t const Option );

	// serial ports present in the system. they are looked for in the background, only while this keeps being called
	std::vector<std::string> available_ports();

	// the running instance, if any; used by the debug panel
	static hardware_manager *instance() { return s_instance; }

private:
// methods
	void add_link( std::string const &Port, int const Baud );
	void scan_ports( std::stop_token const &Stop );
	hardware_link *link_at( std::size_t const Index ) const;

// members
	static hardware_manager *s_instance;

	config m_config;
	std::vector<std::unique_ptr<hardware_link>> m_links;
	// links removed, waiting for their workers to end
	std::vector<std::unique_ptr<hardware_link>> m_retired;
	std::vector<link_report> m_reports;
	state_snapshot m_snapshot;

	std::chrono::steady_clock::time_point m_lastupdate;
	bool m_updatestarted = false;

	std::mutex m_portsmutex;
	std::vector<std::string> m_ports;
	std::chrono::steady_clock::time_point m_portsrequested;
	std::jthread m_portscanner;
};

} // namespace hardware
