/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "hardware/protocol/protocol_defs.h"

#include <algorithm>
#include <array>
#include <utility>

namespace hardware
{

char const *to_string( message_type const Type )
{
	using enum message_type;
	static constexpr auto names = std::to_array<std::pair<message_type, char const *>>( {
	    { hello, "HELLO" },
	    { welcome, "WELCOME" },
	    { heartbeat, "HEARTBEAT" },
	    { ack, "ACK" },
	    { nack, "NACK" },
	    { ping, "PING" },
	    { pong, "PONG" },
	    { device_ready, "DEVICE_READY" },
	    { device_info, "DEVICE_INFO" },
	    { device_diagnostics, "DEVICE_DIAGNOSTICS" },
	    { device_log, "DEVICE_LOG" },
	    { resolve_symbols, "RESOLVE_SYMBOLS" },
	    { symbols_resolved, "SYMBOLS_RESOLVED" },
	    { query_symbol, "QUERY_SYMBOL" },
	    { symbol_info, "SYMBOL_INFO" },
	    { symbol_context_changed, "SYMBOL_CONTEXT_CHANGED" },
	    { subscribe, "SUBSCRIBE" },
	    { subscribe_result, "SUBSCRIBE_RESULT" },
	    { unsubscribe, "UNSUBSCRIBE" },
	    { state_update, "STATE_UPDATE" },
	    { command_event, "COMMAND_EVENT" },
	    { control_set, "CONTROL_SET" },
	    { control_claim, "CONTROL_CLAIM" },
	    { control_claim_result, "CONTROL_CLAIM_RESULT" },
	    { control_release, "CONTROL_RELEASE" },
	    { property_read, "PROPERTY_READ" },
	    { property_value, "PROPERTY_VALUE" },
	    { property_write, "PROPERTY_WRITE" },
	    { diagnostic_functions, "DIAGNOSTIC_FUNCTIONS" },
	    { diagnostic_run, "DIAGNOSTIC_RUN" },
	    { diagnostic_cancel, "DIAGNOSTIC_CANCEL" },
	    { diagnostic_status, "DIAGNOSTIC_STATUS" },
	    { diagnostic_prompt, "DIAGNOSTIC_PROMPT" },
	    { diagnostic_prompt_result, "DIAGNOSTIC_PROMPT_RESULT" } } );
	auto const name = std::ranges::find( names, Type, &std::pair<message_type, char const *>::first );
	return ( name != names.end() ? name->second : "UNKNOWN" );
}

char const *to_string( error_code const Code )
{
	using enum error_code;
	switch( Code )
	{
		case none: return "NONE";
		case unsupported_version: return "UNSUPPORTED_VERSION";
		case invalid_session: return "INVALID_SESSION";
		case invalid_frame: return "INVALID_FRAME";
		case invalid_length: return "INVALID_LENGTH";
		case invalid_field: return "INVALID_FIELD";
		case unknown_message: return "UNKNOWN_MESSAGE";
		case unknown_symbol: return "UNKNOWN_SYMBOL";
		case unknown_handle: return "UNKNOWN_HANDLE";
		case access_denied: return "ACCESS_DENIED";
		case out_of_range: return "OUT_OF_RANGE";
		case wrong_type: return "WRONG_TYPE";
		case not_ready: return "NOT_READY";
		case busy: return "BUSY";
		case control_not_owned: return "CONTROL_NOT_OWNED";
		case rate_limited: return "RATE_LIMITED";
		case unsupported_operation: return "UNSUPPORTED_OPERATION";
		default: return "INTERNAL_ERROR";
	}
}

char const *to_string( value_quality const Quality )
{
	using enum value_quality;
	switch( Quality )
	{
		case valid: return "VALID";
		case stale: return "STALE";
		case unavailable: return "UNAVAILABLE";
		case invalid: return "INVALID";
		default: return "NOT_APPLICABLE";
	}
}

char const *to_string( session_state const State )
{
	using enum session_state;
	switch( State )
	{
		case disconnected: return "DISCONNECTED";
		case waiting_for_hello: return "WAITING FOR HELLO";
		case established: return "ESTABLISHED";
		default: return "READY";
	}
}

char const *to_string( link_state const State )
{
	using enum link_state;
	switch( State )
	{
		case disconnected: return "DISCONNECTED";
		case connecting: return "CONNECTING";
		case healthy: return "HEALTHY";
		case degraded: return "DEGRADED";
		default: return "ERROR";
	}
}

char const *to_string( log_severity const Severity )
{
	using enum log_severity;
	switch( Severity )
	{
		case debug: return "debug";
		case info: return "info";
		case warning: return "warning";
		default: return "error";
	}
}

char const *to_string( diagnostic_state const State )
{
	using enum diagnostic_state;
	switch( State )
	{
		case idle: return "IDLE";
		case running: return "RUNNING";
		case succeeded: return "SUCCEEDED";
		default: return "FAILED";
	}
}

std::size_t value_type_size( value_type const Type )
{
	using enum value_type;
	switch( Type )
	{
		case boolean:
		case uint8:
		case int8:
		case enumeration:
			return 1;
		case uint16:
		case int16:
			return 2;
		case uint32:
		case int32:
		case float32:
		case bitfield:
			return 4;
		case uint64:
		case int64:
		case float64:
			return 8;
		default:
			// variable length, or nothing at all
			return 0;
	}
}

} // namespace hardware
