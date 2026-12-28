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

struct SocketEvent
{
	enum class Kind
	{
		connected,
		message,
		disconnected
	};

	Kind kind{Kind::message};
	std::string text;
	uint16_t closeCode{0};
};

std::string ComputeWsAcceptKey(std::string_view clientKey);
bool VerifyWsHandshakeResponse(std::string_view responseHeader, std::string_view expectedAccept);
// what is wrong with the frame of the server which starts with these two bytes, null when nothing is; fragmented: a message has
// begun and goes on
char const *WsFrameError(uint32_t first, uint32_t second, bool fragmented) noexcept;

// runs the lookup of a name on a thread nobody waits for: the system takes as long as it wants for one (many seconds without an answer
// of the DNS), and it can't be given up. false when so many already run that no more are begun
bool RunLookup(std::function<void()> lookup);

class WebSocket
{
public:
	WebSocket() = default;
	~WebSocket();

	WebSocket(WebSocket const &) = delete;
	WebSocket &operator=(WebSocket const &) = delete;

	void Connect(std::string host, uint16_t port, bool useTls = true);
	// returns at once, whatever the server does
	void Disconnect();
	void SendText(std::string_view text);
	// what came, in order; of what takes more than maxBytes the rest stays for the next call
	std::vector<SocketEvent> PollEvents(size_t maxBytes);

	bool IsConnected() const noexcept;
	// whether wss:// can be used: with WinHTTP on Windows, elsewhere with the system's libcurl, loaded when it's first needed.
	// without it Connect() with useTls refuses at once, with a disconnected event of code 1015 that says why
	static bool TlsSupported() noexcept;

private:
	struct Connection;
	std::shared_ptr<Connection> connection;
	std::jthread thread; // of the connection
};

} // namespace network
