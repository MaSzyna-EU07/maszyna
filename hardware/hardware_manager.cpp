/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "hardware/hardware_manager.h"

#include "utilities/Logs.h"

#include <format>

#ifdef WITH_UART
#include "hardware/transport/serial_transport.h"
#endif

namespace hardware
{

namespace
{

using namespace std::chrono_literals;

// received frames waiting to be picked up by the simulation thread, some seconds of a busy device
constexpr std::size_t rx_queue_limit = 1024;
// frames waiting to be pushed out by the worker thread
constexpr std::size_t tx_queue_limit = 512;
constexpr std::size_t read_chunk_size = 4096;
// the time a device gets between two frames. an avr has room for 64 bytes received, about half a millisecond at
// 1000000 baud, and reads none of them while it checks and handles the frame before
constexpr auto frame_gap = 3ms;
// a link without an open port has nothing to do but wait
constexpr auto idle_interval = 20ms;
// how long the farewell may take on closing the port
constexpr auto close_limit = 300ms;
// the bytes still in the buffers of a usb converter when the port is closed get lost
constexpr auto close_linger = 20ms;
// how long the end of the simulation waits for the links to close their ports
constexpr auto exit_limit = 1s;
// the worker keeps a session alive on its own for this long, then the simulation counts as hung
constexpr auto keepalive_limit = 60s;
// a device heard before and silent for this long gets its port opened again, and one never heard since the port was
// opened after the second one, doubled with every try: opening the port restarts an arduino, which may need its time
constexpr auto silence_limit = 8s;
constexpr auto first_silence_limit = 15s;
constexpr int silence_doublings = 3;
// how often the list of serial ports is refreshed for the debug panel, and how long after it was last asked for
constexpr auto port_scan_interval = 2s;
constexpr auto port_scan_demand = 1s;
constexpr auto port_scan_poll = 100ms;

// destroys the links whose workers end in time. one in the middle of opening its port can't be interrupted, and may take
// many seconds, so such a link is left to its worker for the rest of the process
void finish( std::vector<std::unique_ptr<hardware_link>> &Links, std::chrono::steady_clock::time_point const Deadline )
{
	for( auto &link : Links )
	{
		while( ( false == link->stopped() ) && ( std::chrono::steady_clock::now() < Deadline ) )
		{
			std::this_thread::sleep_for( 1ms );
		}
		if( false == link->stopped() )
		{
			static_cast<void>( link.release() ); // NOSONAR: its worker still uses it, the end of the process frees it
		}
	}
	Links.clear();
}

} // anonymous namespace

debug_switches debug_flags;

hardware_manager *hardware_manager::s_instance = nullptr;

hardware_link::hardware_link( std::unique_ptr<hardware_transport> Transport, config const &Config ) : m_transport( std::move( Transport ) ), m_config( Config ), m_session( *this, Config )
{
	m_readbuffer.resize( read_chunk_size );
	m_decoder.set_frame_size_limit( m_config.frame_size );
	// the first attempt to connect is made at once
	m_lastconnectattempt = clock::now() - 1h;

	m_endpoint = m_transport->endpoint();
	m_report.transport_kind = m_transport->kind();
	m_report.endpoint = m_endpoint;
	m_transportstatus.endpoint = m_endpoint;
}

hardware_link::~hardware_link()
{
	stop();
	if( true == m_thread.joinable() )
	{
		m_thread.join();
	}
	m_transport->disconnect();
}

void hardware_link::start()
{
	m_thread = std::jthread( [ this ]( std::stop_token const &Stop ) { run( Stop ); } );
}

void hardware_link::stop()
{
	m_thread.request_stop();
}

void hardware_link::run( std::stop_token const &Stop )
{
	auto const interval = std::chrono::milliseconds( std::max( 1, m_config.poll_interval_ms ) );
	while( false == Stop.stop_requested() )
	{
		service();
		std::this_thread::sleep_for( m_transport->connected() ? interval : std::max<std::chrono::milliseconds>( interval, idle_interval ) );
	}
	if( true == m_transport->connected() )
	{
		close();
	}
	m_stopped = true;
}

void hardware_link::set_enabled( bool const Enabled )
{
	if( ( false == Enabled ) && ( true == m_enabled ) )
	{
		// the device learns at once that nobody drives its gauges any more, rather than after a timeout
		m_session.close();
		std::scoped_lock lock( m_mutex );
		std::erase_if( m_txqueue, []( queued_frame const &Frame ) { return Frame.type == message_type::state_update; } );
		m_keepalive.session_id = 0;
	}
	m_enabled = Enabled;
	m_report.enabled = Enabled;
}

void hardware_link::send_packet( packet_header const &Header, std::vector<std::uint8_t> const &Payload )
{
	std::scoped_lock lock( m_mutex );
	auto header = Header;
	header.sequence = m_txsequence++;
	queued_frame frame;
	frame.type = Header.type;
	encode_frame( header, Payload.data(), Payload.size(), frame.bytes );

	if( m_txqueue.size() >= tx_queue_limit )
	{
		// the device isn't keeping up; the oldest update is the least interesting one
		m_txqueue.pop_front();
	}
	m_txqueue.emplace_back( std::move( frame ) );
}

bool hardware_link::congested() const
{
	std::scoped_lock lock( m_mutex );
	return std::ranges::any_of( m_txqueue, []( queued_frame const &Frame ) { return Frame.type == message_type::state_update; } );
}

void hardware_link::service()
{
	if( false == m_enabled )
	{
		// the link was switched off from the debug panel; release the port and stay quiet
		if( true == m_transport->connected() )
		{
			close();
		}
		return;
	}

	if( false == m_transport->connected() )
	{
		connect();
		return;
	}

	if( ( false == receive() ) || ( false == transmit() ) )
	{
		drop( m_transport->last_error() );
	}
	else if( true == silent() )
	{
		++m_silentopenings;
		drop( "the device is silent" );
	}
}

void hardware_link::connect()
{
	if( auto const now = clock::now(); std::chrono::duration<float>( now - m_lastconnectattempt ).count() < m_config.reconnect_interval )
	{
		return;
	}
	bool const connected = m_transport->connect();
	// opening a port may take long, the pause is counted from its end
	m_lastconnectattempt = clock::now();

	if( true == connected )
	{
		m_decoder.reset();
		m_writebuffer.clear();
		m_txready = m_lastconnectattempt;
		m_lastsent = m_lastconnectattempt;
		m_lastheard = m_lastconnectattempt;
		m_heard = false;
	}

	std::scoped_lock lock( m_mutex );
	m_transportstatus.connected = connected;
	if( true == connected )
	{
		clear_queues();
		++m_transportstatus.reconnects;
	}
	else
	{
		if( false == m_connectfailed )
		{
			++m_transportstatus.transport_errors;
		}
		m_transportstatus.last_error = m_transport->last_error();
	}
	m_connectfailed = !connected;
}

bool hardware_link::receive()
{
	int const received = m_transport->read( m_readbuffer.data(), m_readbuffer.size() );
	if( received <= 0 )
	{
		return received == 0;
	}

	std::vector<decoded_packet> packets;
	m_decoder.feed( std::span { m_readbuffer }.first( static_cast<std::size_t>( received ) ), packets );
	if( false == packets.empty() )
	{
		m_lastheard = clock::now();
		m_heard = true;
		m_silentopenings = 0;
	}

	std::scoped_lock lock( m_mutex );
	m_transportstatus.rx_bytes += received;
	m_framecounters = m_decoder.stats();
	for( auto &packet : packets )
	{
		if( m_rxqueue.size() >= rx_queue_limit )
		{
			m_rxqueue.pop_front();
		}
		m_rxqueue.emplace_back( std::move( packet ) );
	}
	return true;
}

bool hardware_link::next_frame()
{
	std::scoped_lock lock( m_mutex );
	if( true == m_txqueue.empty() )
	{
		return false;
	}
	m_writebuffer = std::move( m_txqueue.front().bytes );
	m_txqueue.pop_front();
	return true;
}

bool hardware_link::keepalive_frame()
{
	auto const now = clock::now();
	auto const interval = std::chrono::milliseconds( m_config.heartbeat_interval_ms );
	std::scoped_lock lock( m_mutex );
	if( ( m_keepalive.session_id == 0 )
	 // the session sends heartbeats of its own, unless it isn't being updated
	 || ( now - m_lastsent < interval * 3 / 2 )
	 || ( now - m_keepalive.updated > keepalive_limit ) )
	{
		return false;
	}
	auto const uptime = static_cast<std::uint32_t>( std::chrono::duration_cast<std::chrono::milliseconds>( now.time_since_epoch() ).count() );
	payload_writer payload;
	payload.write_uint32( uptime );
	payload.write_uint32( 0 );
	payload.write_uint16( static_cast<std::uint16_t>( m_keepalive.state ) );
	packet_header header;
	header.type = message_type::heartbeat;
	header.session_id = m_keepalive.session_id;
	header.sequence = m_txsequence++;
	header.timestamp_ms = uptime;
	header.payload_length = static_cast<std::uint16_t>( payload.size() );
	m_writebuffer.clear();
	encode_frame( header, payload.data(), payload.size(), m_writebuffer );
	return true;
}

bool hardware_link::transmit()
{
	auto const now = clock::now();
	if( true == m_writebuffer.empty() )
	{
		// one frame at a time, at the pace of the line: whatever is handed over earlier only waits in the buffers of the
		// driver, where fresh values can't replace it and the answers the device waits for stand in line behind it
		if( ( now < m_txready ) || ( ( false == next_frame() ) && ( false == keepalive_frame() ) ) )
		{
			return true;
		}
		m_framesize = m_writebuffer.size();
	}

	int const written = m_transport->write( m_writebuffer.data(), m_writebuffer.size() );
	if( written < 0 )
	{
		return false;
	}
	if( written == 0 )
	{
		return true;
	}

	m_writebuffer.erase( m_writebuffer.begin(), m_writebuffer.begin() + written );
	m_lastsent = clock::now();
	if( auto const speed = m_transport->bytes_per_second(); ( speed > 0.0 ) && ( true == m_writebuffer.empty() ) )
	{
		m_txready = now + frame_gap + std::chrono::duration_cast<clock::duration>( std::chrono::duration<double>( static_cast<double>( m_framesize ) / speed ) );
	}

	std::scoped_lock lock( m_mutex );
	m_transportstatus.tx_bytes += written;
	return true;
}

bool hardware_link::silent() const
{
	// a session may be set to wait longer than that for its device
	auto const sessiontimeout = std::chrono::milliseconds( m_config.heartbeat_interval_ms ) * m_config.heartbeat_timeout_count;
	auto const limit = ( m_heard ? silence_limit : first_silence_limit * ( 1 << std::min( m_silentopenings, silence_doublings ) ) );
	return clock::now() - m_lastheard > std::max<std::chrono::milliseconds>( limit, 2 * sessiontimeout );
}

void hardware_link::drop( std::string_view const Reason )
{
	m_transport->disconnect();
	m_writebuffer.clear();
	m_decoder.reset();
	// the driver, or the device starting anew, gets a moment before the port is opened again
	m_lastconnectattempt = clock::now();

	std::scoped_lock lock( m_mutex );
	m_transportstatus.connected = false;
	++m_transportstatus.transport_errors;
	m_transportstatus.last_error = Reason;
	m_transportdropped = true;
	clear_queues();
}

void hardware_link::close()
{
	auto const pending = [ this ]()
	{
		std::scoped_lock lock( m_mutex );
		return ( false == m_writebuffer.empty() ) || ( false == m_txqueue.empty() );
	};
	auto const deadline = clock::now() + close_limit;
	while( ( clock::now() < deadline ) && ( true == pending() ) && ( true == transmit() ) )
	{
		std::this_thread::sleep_for( 1ms );
	}
	std::this_thread::sleep_until( std::min( deadline, m_txready + close_linger ) );

	m_transport->disconnect();
	m_writebuffer.clear();
	m_decoder.reset();
	// switched on again, the link connects at once
	m_lastconnectattempt = clock::now() - 1h;
	m_silentopenings = 0;

	std::scoped_lock lock( m_mutex );
	m_transportstatus.connected = false;
	m_transportstatus.last_error.clear();
	m_transportdropped = true;
	clear_queues();
}

void hardware_link::clear_queues()
{
	m_rxqueue.clear();
	m_txqueue.clear();
	m_keepalive.session_id = 0;
}

void hardware_link::update( double const Deltatime, state_snapshot const &Snapshot )
{
	std::deque<decoded_packet> packets;
	transport_diagnostics status;
	frame_decoder::counters counters;
	bool dropped = false;

	{
		std::scoped_lock lock( m_mutex );
		packets.swap( m_rxqueue );
		status = m_transportstatus;
		counters = m_framecounters;
		dropped = m_transportdropped;
		m_transportdropped = false;
	}

	if( ( status.connected != m_loggedconnected ) || ( ( false == status.connected ) && ( status.last_error != m_loggederror ) ) )
	{
		m_loggedconnected = status.connected;
		m_loggederror = status.last_error;
		WriteLog( "hardware: " + m_endpoint + ( status.connected ? " opened" : " closed" ) + ( ( status.connected || status.last_error.empty() ) ? "" : ", " + status.last_error ) );
	}

	if( true == dropped )
	{
		m_session.reset();
	}

	frame_decoder::counters delta;
	delta.frames = counters.frames - m_lastframeerrors.frames;
	delta.crc_errors = counters.crc_errors - m_lastframeerrors.crc_errors;
	delta.frame_errors = counters.frame_errors - m_lastframeerrors.frame_errors;
	delta.length_errors = counters.length_errors - m_lastframeerrors.length_errors;
	m_lastframeerrors = counters;
	m_session.add_frame_errors( delta );

	// a link switched off answers nothing, or the greetings the device repeats would start a new session
	if( true == m_enabled )
	{
		// the session answers a subscription with an immediate snapshot, so it needs the current state first
		m_session.set_snapshot( Snapshot );

		for( auto const &packet : packets )
		{
			m_session.handle_packet( packet );
		}

		m_session.update( Deltatime, Snapshot );
	}

	m_report.transport = status;
	m_report.enabled = m_enabled;
	m_report.state = ( ( m_enabled && status.connected ) ? m_session.link_condition() : link_state::disconnected );
	m_session.fill_report( m_report );

	std::scoped_lock lock( m_mutex );
	m_keepalive.session_id = ( m_enabled ? m_report.session_id : 0 );
	m_keepalive.state = m_report.session;
	m_keepalive.updated = clock::now();
}

hardware_manager::hardware_manager( config const &Config ) : m_config( Config )
{
	debug_flags.log_messages = m_config.debug;
	debug_flags.log_frames = m_config.debug_frames;

#ifdef WITH_UART
	for( auto const &link : m_config.serial_links )
	{
		add_link( link.port, link.baud );
		WriteLog( std::format( "hardware: protocol v2 link on {} @ {}", link.port, link.baud ) );
	}
#endif

	m_reports.resize( m_links.size() );

	s_instance = this;
}

hardware_manager::~hardware_manager()
{
	s_instance = nullptr;
	// all of them first, so that they close their ports at the same time
	for( auto const &link : m_links )
	{
		link->session().farewell();
		link->stop();
	}
	auto const deadline = std::chrono::steady_clock::now() + exit_limit;
	finish( m_links, deadline );
	finish( m_retired, deadline );
}

void hardware_manager::add_link( std::string const &Port, int const Baud )
{
#ifdef WITH_UART
	m_links.emplace_back( std::make_unique<hardware_link>( std::make_unique<serial_transport>( Port, Baud ), m_config ) );
	m_links.back()->start();
#endif
}

void hardware_manager::scan_ports( std::stop_token const &Stop )
{
#ifdef WITH_UART
	auto lastscan = std::chrono::steady_clock::now() - port_scan_interval;
	while( false == Stop.stop_requested() )
	{
		auto const now = std::chrono::steady_clock::now();
		bool wanted = false;
		{
			std::scoped_lock lock( m_portsmutex );
			wanted = ( now - m_portsrequested < port_scan_demand );
		}
		if( ( true == wanted ) && ( now - lastscan >= port_scan_interval ) )
		{
			lastscan = now;
			auto ports = list_serial_ports();
			std::scoped_lock lock( m_portsmutex );
			m_ports = std::move( ports );
		}
		std::this_thread::sleep_for( port_scan_poll );
	}
#endif
}

hardware_link *hardware_manager::link_at( std::size_t const Index ) const
{
	return ( Index < m_links.size() ? m_links[ Index ].get() : nullptr );
}

std::vector<std::string> hardware_manager::available_ports()
{
	std::scoped_lock lock( m_portsmutex );
	m_portsrequested = std::chrono::steady_clock::now();
	if( false == m_portscanner.joinable() )
	{
		m_portscanner = std::jthread( [ this ]( std::stop_token const &Stop ) { scan_ports( Stop ); } );
	}
	return m_ports;
}

bool hardware_manager::add_serial_link( std::string const &Port, int const Baud )
{
#ifdef WITH_UART
	if( true == Port.empty() )
	{
		return false;
	}

	// the port may already have a link, enabled or not
	if( std::ranges::any_of( m_links, [ &Port ]( auto const &Link ) { return Link->endpoint().starts_with( Port + " " ); } ) )
	{
		return false;
	}

	add_link( Port, Baud );
	WriteLog( std::format( "hardware: protocol v2 link added on {} @ {}", Port, Baud ) );
	return true;
#else
	( void )Port;
	( void )Baud;
	return false;
#endif
}

bool hardware_manager::remove_link( std::size_t const Index )
{
	if( Index >= m_links.size() )
	{
		return false;
	}
	auto &link = m_links[ Index ];
	link->set_enabled( false );
	link->stop();
	WriteLog( "hardware: protocol v2 link on " + link->endpoint() + " removed" );
	// its worker may be in the middle of opening the port, which the simulation doesn't wait for
	m_retired.emplace_back( std::move( link ) );
	m_links.erase( m_links.begin() + static_cast<std::ptrdiff_t>( Index ) );
	return true;
}

void hardware_manager::set_link_enabled( std::size_t const Index, bool const Enabled )
{
	auto *link = link_at( Index );
	if( ( link == nullptr ) || ( link->enabled() == Enabled ) )
	{
		return;
	}
	link->set_enabled( Enabled );
	WriteLog( "hardware: protocol v2 link on " + link->endpoint() + ( Enabled ? " connected" : " disconnected" ) );
}

bool hardware_manager::start_diagnostic( std::size_t const Index, std::uint8_t const Function )
{
	auto *link = link_at( Index );
	return ( link != nullptr ? link->session().start_diagnostic( Function ) : false );
}

void hardware_manager::cancel_diagnostic( std::size_t const Index )
{
	if( auto *link = link_at( Index ); link != nullptr )
	{
		link->session().cancel_diagnostic();
	}
}

void hardware_manager::answer_prompt( std::size_t const Index, std::uint8_t const Option )
{
	if( auto *link = link_at( Index ); link != nullptr )
	{
		link->session().answer_prompt( Option );
	}
}

void hardware_manager::update()
{
	std::erase_if( m_retired, []( auto const &Link ) { return Link->stopped(); } );

	if( true == m_links.empty() )
	{
		m_reports.clear();
		return;
	}

	// the input polling code doesn't carry a time step, so the sessions get their own
	auto const now = std::chrono::steady_clock::now();
	double deltatime = 0.0;
	if( true == m_updatestarted )
	{
		deltatime = std::clamp( std::chrono::duration<double>( now - m_lastupdate ).count(), 0.0, 0.5 );
	}
	m_updatestarted = true;
	m_lastupdate = now;

	state_registry::capture( m_snapshot );

	m_reports.resize( m_links.size() );
	for( std::size_t index = 0; index < m_links.size(); ++index )
	{
		m_links[ index ]->update( deltatime, m_snapshot );
		m_reports[ index ] = m_links[ index ]->report();
		m_reports[ index ].index = index;
	}
}

} // namespace hardware
