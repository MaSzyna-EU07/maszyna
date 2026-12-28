/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

namespace network
{

struct ws_event
{
	enum class kind_t
	{
		connected,
		message,
		disconnected
	};

	kind_t kind{kind_t::message};
	std::string text;
	uint16_t close_code{0};
};

std::string compute_ws_accept_key(std::string_view client_key);
bool verify_ws_handshake_response(std::string_view response_header, std::string_view expected_accept);
// what is wrong with the frame of the server which starts with these two bytes, null when nothing is; fragmented: a message has
// begun and goes on
char const *ws_frame_error(uint32_t first, uint32_t second, bool fragmented) noexcept;

// runs the lookup of a name on a thread nobody waits for: the system takes as long as it wants for one (many seconds without an answer
// of the DNS), and it can't be given up. false when so many already run that no more are begun
bool RunLookup(std::function<void()> lookup);

class mp_websocket
{
public:
	mp_websocket() = default;
	~mp_websocket();

	mp_websocket(mp_websocket const &) = delete;
	mp_websocket &operator=(mp_websocket const &) = delete;

	void connect(std::string host, uint16_t port, bool use_tls = true);
	// returns at once, whatever the server does
	void disconnect();
	void send_text(std::string_view text);
	// what came, in order; of what takes more than max_bytes the rest stays for the next call
	std::vector<ws_event> poll_events(size_t max_bytes);

	bool is_connected() const noexcept;
	// whether wss:// can be used: with WinHTTP on Windows, elsewhere with the system's libcurl, loaded when it's first needed.
	// without it connect() with use_tls refuses at once, with a disconnected event of code 1015 that says why
	static bool TlsSupported() noexcept;

private:
	struct Connection;
	std::shared_ptr<Connection> connection;
	std::jthread thread; // of the connection
};

} // namespace network
