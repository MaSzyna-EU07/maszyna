/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "hardware/transport/serial_transport.h"

#include <format>

namespace hardware
{

namespace
{

// how long the driver may take to accept a frame; the bytes left over are sent with the next write
constexpr unsigned int write_timeout_ms = 500;
// the bytes read are there already, this only keeps a faulty driver from holding the thread
constexpr unsigned int read_timeout_ms = 50;
// a port failing for shorter than this is only a hiccup of its driver. closing it would cost much more: opening
// it again resets an arduino
constexpr std::chrono::milliseconds failure_tolerance { 250 };
// a port taking nothing for this long doesn't recover on its own
constexpr std::chrono::milliseconds stall_tolerance { 2000 };

// the text of the last error of the system, on its own after the description
std::string with_system_error( std::string const &What )
{
	auto *message = sp_last_error_message();
	if( message == nullptr )
	{
		return What;
	}
	auto result = What + ": " + message;
	sp_free_error_message( message );
	// the messages of windows end with a line break
	result.erase( result.find_last_not_of( " \r\n" ) + 1 );
	return result;
}

} // anonymous namespace

serial_transport::serial_transport( std::string Port, int const Baud ) : m_portname( std::move( Port ) ), m_baud( Baud )
{
}

serial_transport::~serial_transport()
{
	serial_transport::disconnect();
}

std::string serial_transport::endpoint() const
{
	return std::format( "{} @ {}", m_portname, m_baud );
}

bool serial_transport::configure( sp_port *Port )
{
	sp_port_config *config = nullptr;
	if( sp_new_config( &config ) != SP_OK )
	{
		return false;
	}
	// both control lines are raised explicitly. left as the driver has them, a board with a usb port of its own may
	// take the port for closed and send nothing, and the circuit resetting an arduino may fire again later
	bool const configured = (
	    ( sp_set_config_baudrate( config, m_baud ) == SP_OK )
	 && ( sp_set_config_bits( config, 8 ) == SP_OK )
	 && ( sp_set_config_stopbits( config, 1 ) == SP_OK )
	 && ( sp_set_config_parity( config, SP_PARITY_NONE ) == SP_OK )
	 && ( sp_set_config_flowcontrol( config, SP_FLOWCONTROL_NONE ) == SP_OK )
	 && ( sp_set_config_rts( config, SP_RTS_ON ) == SP_OK )
	 && ( sp_set_config_dtr( config, SP_DTR_ON ) == SP_OK )
	 && ( sp_set_config( Port, config ) == SP_OK ) );
	sp_free_config( config );
	return configured;
}

bool serial_transport::connect()
{
	disconnect();

	sp_port *port = nullptr;
	if( sp_get_port_by_name( m_portname.c_str(), &port ) != SP_OK )
	{
		m_lasterror = "port not found";
		return false;
	}

	if( sp_open( port, SP_MODE_READ_WRITE ) != SP_OK )
	{
		m_lasterror = with_system_error( "cannot open port" );
		sp_free_port( port );
		return false;
	}

	if( false == configure( port ) )
	{
		m_lasterror = with_system_error( "cannot configure port" );
		sp_close( port );
		sp_free_port( port );
		return false;
	}

	if( sp_flush( port, SP_BUF_BOTH ) != SP_OK )
	{
		m_lasterror = with_system_error( "cannot flush port" );
		sp_close( port );
		sp_free_port( port );
		return false;
	}

	m_port = port;
	m_lasterror.clear();
	m_readfailingsince.reset();
	m_writefailingsince.reset();
	m_stalledsince.reset();
	return true;
}

void serial_transport::disconnect()
{
	if( m_port == nullptr )
	{
		return;
	}
	sp_close( m_port );
	sp_free_port( m_port );
	m_port = nullptr;
}

int serial_transport::failed( std::optional<time_point> &Since, char const *What )
{
	auto const now = std::chrono::steady_clock::now();
	if( false == Since.has_value() )
	{
		Since = now;
	}
	if( now - *Since < failure_tolerance )
	{
		return 0;
	}
	m_lasterror = with_system_error( What );
	return -1;
}

int serial_transport::read( std::uint8_t *Buffer, std::size_t const Size )
{
	if( m_port == nullptr )
	{
		return -1;
	}

	int const waiting = sp_input_waiting( m_port );
	if( waiting < 0 )
	{
		return failed( m_readfailingsince, "read failed" );
	}
	if( waiting == 0 )
	{
		m_readfailingsince.reset();
		return 0;
	}

	// NOTE: not sp_nonblocking_read(). on windows it takes a read the driver hasn't completed yet for a failure
	int const result = sp_blocking_read( m_port, Buffer, std::min( Size, static_cast<std::size_t>( waiting ) ), read_timeout_ms );
	if( result < 0 )
	{
		return failed( m_readfailingsince, "read failed" );
	}
	m_readfailingsince.reset();
	return result;
}

int serial_transport::write( std::uint8_t const *Data, std::size_t const Size )
{
	if( m_port == nullptr )
	{
		return -1;
	}

	// NOTE: not sp_nonblocking_write(). on windows it sends one byte at a time and returns after the first one the driver
	// doesn't complete at once. with a 16u2 that is every byte: 500 bytes a second, whatever the speed of the port
	int const result = sp_blocking_write( m_port, Data, Size, write_timeout_ms );
	if( result < 0 )
	{
		return failed( m_writefailingsince, "write failed" );
	}
	if( result > 0 )
	{
		m_writefailingsince.reset();
		m_stalledsince.reset();
		return result;
	}

	auto const now = std::chrono::steady_clock::now();
	if( false == m_stalledsince.has_value() )
	{
		m_stalledsince = now;
	}
	if( now - *m_stalledsince < stall_tolerance )
	{
		return 0;
	}
	m_lasterror = "the port takes no data";
	return -1;
}

std::vector<std::string> list_serial_ports()
{
	std::vector<std::string> result;
	sp_port **ports = nullptr;
	if( sp_list_ports( &ports ) != SP_OK )
	{
		return result;
	}
	for( int index = 0; ports[ index ] != nullptr; ++index )
	{
		result.emplace_back( sp_get_port_name( ports[ index ] ) );
	}
	sp_free_port_list( ports );
	return result;
}

} // namespace hardware
