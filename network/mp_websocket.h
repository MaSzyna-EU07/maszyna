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
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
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

class mp_websocket
{
public:
	mp_websocket() = default;
	~mp_websocket();

	mp_websocket(mp_websocket const &) = delete;
	mp_websocket &operator=(mp_websocket const &) = delete;

	void connect(std::string host, uint16_t port, bool use_tls = true);
	void disconnect();
	void send_text(std::string text);
	std::vector<ws_event> poll_events();

	bool is_connected() const noexcept { return m_connected.load(std::memory_order_relaxed); }
	// whether this build can connect to wss:// (Windows: WinHTTP; elsewhere: OpenSSL, CMake option WITH_MULTIPLAYER_OPENSSL).
	// without it connect() with use_tls refuses at once, with a disconnected event of code 1015
	static bool TlsSupported() noexcept;

private:
	struct impl;
	std::shared_ptr<impl> m_impl;
	std::jthread m_thread;
	std::atomic<bool> m_connected{false};
};

} // namespace network
