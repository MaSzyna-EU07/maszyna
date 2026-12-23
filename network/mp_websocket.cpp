/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "network/mp_websocket.h"
#include "network/mp_limits.h"

#ifdef DBG_NEW
#undef new
#endif

#define ASIO_DISABLE_VISIBILITY
#include <asio.hpp>
#if defined(EU07_WITH_OPENSSL)
#include <asio/ssl.hpp>
#include <openssl/ssl.h>
#endif

#ifdef _WIN32
#include <windows.h>
#include <winhttp.h>
#endif

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <deque>
#include <format>
#include <optional>
#include <random>
#include <span>
#include <string_view>

namespace network
{

namespace
{

uint32_t rol32(uint32_t v, int bits) noexcept
{
	return (v << bits) | (v >> (32 - bits));
}

std::array<uint8_t, 20> sha1_digest(std::string_view input)
{
	uint32_t h0 = 0x67452301u;
	uint32_t h1 = 0xEFCDAB89u;
	uint32_t h2 = 0x98BADCFEu;
	uint32_t h3 = 0x10325476u;
	uint32_t h4 = 0xC3D2E1F0u;

	std::vector<uint8_t> msg(input.begin(), input.end());
	uint64_t const bit_len = static_cast<uint64_t>(msg.size()) * 8ULL;
	msg.push_back(0x80u);
	while ((msg.size() % 64) != 56)
	{
		msg.push_back(0x00u);
	}
	for (int shift = 56; shift >= 0; shift -= 8)
	{
		msg.push_back(static_cast<uint8_t>((bit_len >> shift) & 0xFFu));
	}

	std::array<uint32_t, 80> w{};
	for (size_t offset = 0; offset < msg.size(); offset += 64)
	{
		for (size_t i = 0; i < 16; ++i)
		{
			size_t const j = offset + i * 4;
			w[i] = (static_cast<uint32_t>(msg[j]) << 24) |
			       (static_cast<uint32_t>(msg[j + 1]) << 16) |
			       (static_cast<uint32_t>(msg[j + 2]) << 8) |
			       static_cast<uint32_t>(msg[j + 3]);
		}
		for (size_t i = 16; i < 80; ++i)
		{
			w[i] = rol32(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1);
		}

		uint32_t a = h0;
		uint32_t b = h1;
		uint32_t c = h2;
		uint32_t d = h3;
		uint32_t e = h4;

		for (size_t i = 0; i < 80; ++i)
		{
			uint32_t f = 0;
			uint32_t k = 0;
			if (i < 20)
			{
				f = (b & c) | ((~b) & d);
				k = 0x5A827999u;
			}
			else if (i < 40)
			{
				f = b ^ c ^ d;
				k = 0x6ED9EBA1u;
			}
			else if (i < 60)
			{
				f = (b & c) | (b & d) | (c & d);
				k = 0x8F1BBCDCu;
			}
			else
			{
				f = b ^ c ^ d;
				k = 0xCA62C1D6u;
			}
			uint32_t const temp = rol32(a, 5) + f + e + k + w[i];
			e = d;
			d = c;
			c = rol32(b, 30);
			b = a;
			a = temp;
		}

		h0 += a;
		h1 += b;
		h2 += c;
		h3 += d;
		h4 += e;
	}

	std::array<uint8_t, 20> digest{};
	std::array<uint32_t, 5> const hs{h0, h1, h2, h3, h4};
	for (size_t i = 0; i < 5; ++i)
	{
		digest[i * 4] = static_cast<uint8_t>((hs[i] >> 24) & 0xFFu);
		digest[i * 4 + 1] = static_cast<uint8_t>((hs[i] >> 16) & 0xFFu);
		digest[i * 4 + 2] = static_cast<uint8_t>((hs[i] >> 8) & 0xFFu);
		digest[i * 4 + 3] = static_cast<uint8_t>(hs[i] & 0xFFu);
	}
	return digest;
}

std::string base64_encode(std::span<uint8_t const> data)
{
	static constexpr std::string_view table = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
	std::string out;
	out.reserve(((data.size() + 2) / 3) * 4);
	for (size_t i = 0; i < data.size(); i += 3)
	{
		uint32_t const octet_a = data[i];
		uint32_t const octet_b = (i + 1 < data.size()) ? data[i + 1] : 0;
		uint32_t const octet_c = (i + 2 < data.size()) ? data[i + 2] : 0;
		uint32_t const triple = (octet_a << 16) | (octet_b << 8) | octet_c;

		out.push_back(table[(triple >> 18) & 0x3F]);
		out.push_back(table[(triple >> 12) & 0x3F]);
		out.push_back((i + 1 < data.size()) ? table[(triple >> 6) & 0x3F] : '=');
		out.push_back((i + 2 < data.size()) ? table[triple & 0x3F] : '=');
	}
	return out;
}

std::string generate_ws_key()
{
	std::random_device rd;
	std::array<uint8_t, 16> bytes{};
	for (auto &b : bytes)
	{
		b = static_cast<uint8_t>(rd() & 0xFF);
	}
	return base64_encode(bytes);
}

std::vector<uint8_t> build_ws_frame(uint8_t opcode, std::string_view payload)
{
	std::vector<uint8_t> frame;
	size_t const len = payload.size();
	frame.reserve(14 + len);

	frame.push_back(static_cast<uint8_t>(0x80 | (opcode & 0x0F)));

	if (len <= 125)
	{
		frame.push_back(static_cast<uint8_t>(0x80 | len));
	}
	else if (len <= 65535)
	{
		frame.push_back(static_cast<uint8_t>(0x80 | 126));
		frame.push_back(static_cast<uint8_t>((len >> 8) & 0xFF));
		frame.push_back(static_cast<uint8_t>(len & 0xFF));
	}
	else
	{
		frame.push_back(static_cast<uint8_t>(0x80 | 127));
		for (int shift = 56; shift >= 0; shift -= 8)
		{
			frame.push_back(static_cast<uint8_t>((static_cast<uint64_t>(len) >> shift) & 0xFF));
		}
	}

	// from the system each time: whoever sees some of the masks must not be able to tell the next one (RFC 6455, 10.3)
	thread_local std::random_device system_random;
	uint32_t const mask_val = system_random();
	std::array<uint8_t, 4> const mask{
	    static_cast<uint8_t>((mask_val >> 24) & 0xFF),
	    static_cast<uint8_t>((mask_val >> 16) & 0xFF),
	    static_cast<uint8_t>((mask_val >> 8) & 0xFF),
	    static_cast<uint8_t>(mask_val & 0xFF)};
	frame.insert(frame.end(), mask.begin(), mask.end());

	for (size_t i = 0; i < len; ++i)
	{
		frame.push_back(static_cast<uint8_t>(payload[i]) ^ mask[i & 3]);
	}
	return frame;
}

std::string to_lower_ascii(std::string_view s)
{
	std::string out;
	out.reserve(s.size());
	for (unsigned char const c : s)
	{
		out.push_back(static_cast<char>(std::tolower(c)));
	}
	return out;
}

std::string_view trim_ascii(std::string_view s)
{
	while (!s.empty() && (s.front() == ' ' || s.front() == '\t' || s.front() == '\r' || s.front() == '\n'))
	{
		s.remove_prefix(1);
	}
	while (!s.empty() && (s.back() == ' ' || s.back() == '\t' || s.back() == '\r' || s.back() == '\n'))
	{
		s.remove_suffix(1);
	}
	return s;
}

} // namespace

std::string compute_ws_accept_key(std::string_view client_key)
{
	std::string combined;
	combined.reserve(client_key.size() + 36);
	combined.append(client_key);
	combined.append("258EAFA5-E914-47DA-95CA-C5AB0DC85B11");
	auto const digest = sha1_digest(combined);
	return base64_encode(digest);
}

char const *ws_frame_error(uint8_t const first, uint8_t const second, bool const fragmented) noexcept
{
	uint8_t const opcode = first & 0x0F;
	bool const last = (first & 0x80) != 0;
	if ((first & 0x70) != 0)
	{
		return "Reserved bits set";
	}
	if ((second & 0x80) != 0)
	{
		return "Masked frame from the server";
	}
	if (opcode >= 0x8)
	{
		if (opcode > 0xA)
		{
			return "Unknown opcode";
		}
		return (last && (second & 0x7F) <= 125) ? nullptr : "Bad control frame";
	}
	if (opcode > 0x2)
	{
		return "Unknown opcode";
	}
	// a message begins with its kind and goes on without it
	return ((opcode == 0x0) == fragmented) ? nullptr : "Fragments out of order";
}

bool verify_ws_handshake_response(std::string_view response_header, std::string_view expected_accept)
{
	auto const line_end = response_header.find("\r\n");
	if (line_end == std::string_view::npos)
	{
		return false;
	}
	auto const status_line = response_header.substr(0, line_end);
	if (!status_line.starts_with("HTTP/1.1 101 ") && status_line != "HTTP/1.1 101")
	{
		return false;
	}

	size_t pos = line_end + 2;
	while (pos < response_header.size())
	{
		auto next = response_header.find("\r\n", pos);
		if (next == std::string_view::npos)
		{
			next = response_header.size();
		}
		auto const line = response_header.substr(pos, next - pos);
		pos = next + 2;
		if (line.empty())
		{
			break;
		}
		auto const colon = line.find(':');
		if (colon == std::string_view::npos)
		{
			continue;
		}
		if (to_lower_ascii(trim_ascii(line.substr(0, colon))) == "sec-websocket-accept")
		{
			return trim_ascii(line.substr(colon + 1)) == expected_accept;
		}
	}
	return false;
}

struct mp_websocket::impl : std::enable_shared_from_this<mp_websocket::impl>
{
	asio::io_context io;
	asio::ip::tcp::resolver resolver{io};
	asio::ip::tcp::socket socket{io};
#if defined(EU07_WITH_OPENSSL)
	asio::ssl::context ssl_ctx{asio::ssl::context::tls_client};
	std::unique_ptr<asio::ssl::stream<asio::ip::tcp::socket &>> tls_stream;
#endif
	// set before the network thread starts and never changed, so both threads read it without a lock
	bool use_tls;
	std::atomic<bool> &connected_flag;
	std::atomic<bool> closing{false};

#ifdef _WIN32
	// wss:// on Windows: WinHTTP in its asynchronous mode. Every WinHTTP call is made on the network thread, which then waits
	// on winHttpCv for what it started; the callback of WinHTTP, on threads of its own, only queues the completions. The
	// main thread only sets `closing` (under winHttpMutex, so the waiting thread can't miss it) and queues messages to
	// send; the network thread then closes the handles itself. In the asynchronous mode closing a handle is how what is
	// pending on it is cancelled (WinHttpCloseHandle), so a server that is gone holds nothing up. Each handle that carries
	// this impl as its context gets WINHTTP_CALLBACK_STATUS_HANDLE_CLOSING as its last callback; the network thread waits
	// for all of them before it ends, so no callback can come once the impl is gone.
	struct WinHttpCompletion
	{
		DWORD status{0};
		DWORD bytes{0};
		WINHTTP_WEB_SOCKET_BUFFER_TYPE type{WINHTTP_WEB_SOCKET_BINARY_MESSAGE_BUFFER_TYPE};
		DWORD error{0};
	};

	// guards the members up to winHttpWriteQueue, and the waits on `closing`
	std::mutex winHttpMutex;
	std::condition_variable winHttpCv;
	std::deque<WinHttpCompletion> winHttpCompletions;
	int winHttpAttached{0};
	std::deque<std::string> winHttpWriteQueue;
	// the network thread's own; the buffers stay valid until the handles are closed
	HINTERNET winHttpSession{nullptr};
	HINTERNET winHttpConnect{nullptr};
	HINTERNET winHttpRequest{nullptr};
	HINTERNET winHttpSocket{nullptr};
	std::vector<uint8_t> winHttpChunk;
	DWORD winHttpChunkBytes{0};
	WINHTTP_WEB_SOCKET_BUFFER_TYPE winHttpChunkType{WINHTTP_WEB_SOCKET_BINARY_MESSAGE_BUFFER_TYPE};
	std::string winHttpMessage;
	std::string winHttpSending;
	bool winHttpSendPending{false};
#endif

	std::mutex events_mutex;
	std::deque<ws_event> events;
	size_t waiting_bytes{0}; // of the events
	// queued by send_text() and the pings, and not sent yet
	std::atomic<size_t> unsent_bytes{0};

	std::mutex write_mutex;
	std::deque<std::vector<uint8_t>> write_queue;
	bool write_in_progress{false};

	// a server which doesn't answer the opening handshake; past it, it may be silent
	asio::steady_timer handshake_timer{io};
	asio::streambuf handshake_buf{limits::handshakeBytes};
	std::string expected_accept;
	std::vector<uint8_t> rx_pending;
	size_t rx_pending_offset{0};

	std::array<uint8_t, 2> frame_hdr{};
	std::array<uint8_t, 8> ext_len_buf{};
	std::vector<uint8_t> payload_buf;
	std::string fragment_buf;
	uint8_t fragment_opcode{0};
	bool fragmented{false}; // a message has begun and goes on

	bool cur_fin{true};
	uint8_t cur_opcode{0};
	uint64_t cur_len{0};

	impl(std::atomic<bool> &flag, bool tls) : use_tls(tls), connected_flag(flag)
	{
#if defined(EU07_WITH_OPENSSL)
		// TLS 1.3 where the server has it, never below 1.2
		SSL_CTX_set_min_proto_version(ssl_ctx.native_handle(), TLS1_2_VERSION);
#endif
	}

	void push_event(ws_event ev)
	{
		std::scoped_lock lock(events_mutex);
		waiting_bytes += limits::eventOverhead + ev.text.size();
		events.push_back(std::move(ev));
	}

	// a message for the game; false when more of them wait than it may keep: the connection is closed then
	bool push_message(std::string text)
	{
		{
			std::scoped_lock lock(events_mutex);
			if (waiting_bytes + limits::eventOverhead + text.size() > limits::waitingBytes)
			{
				events.clear();
				waiting_bytes = 0;
			}
			else
			{
				waiting_bytes += limits::eventOverhead + text.size();
				events.push_back(ws_event{ws_event::kind_t::message, std::move(text), 0});
				return true;
			}
		}
		fail_and_close(1008, "Too many messages waiting");
		return false;
	}

	void close_transport()
	{
		asio::error_code ec;
		handshake_timer.cancel();
		socket.shutdown(asio::ip::tcp::socket::shutdown_both, ec);
		socket.close(ec);
	}

	void fail_and_close(uint16_t code, std::string reason)
	{
		if (closing.exchange(true))
		{
			return;
		}
		connected_flag.store(false);
		close_transport();
		push_event(ws_event{ws_event::kind_t::disconnected, std::move(reason), code});
		io.stop();
	}

	template <typename Callback>
	void async_read_exact(void *dst, size_t n, Callback &&cb)
	{
		size_t const avail = rx_pending.size() - rx_pending_offset;
		if (avail >= n)
		{
			std::memcpy(dst, rx_pending.data() + rx_pending_offset, n);
			rx_pending_offset += n;
			if (rx_pending_offset == rx_pending.size())
			{
				rx_pending.clear();
				rx_pending_offset = 0;
			}
			// not called from here: thousands of tiny frames that came with the handshake would go as deep on the stack
			asio::post(io, [done = std::forward<Callback>(cb), n]() mutable { done(asio::error_code{}, n); });
			return;
		}

		size_t copied = 0;
		if (avail > 0)
		{
			std::memcpy(dst, rx_pending.data() + rx_pending_offset, avail);
			rx_pending.clear();
			rx_pending_offset = 0;
			copied = avail;
		}

		auto buf = asio::buffer(static_cast<uint8_t *>(dst) + copied, n - copied);
#if defined(EU07_WITH_OPENSSL)
		if (use_tls && tls_stream)
		{
			asio::async_read(*tls_stream, buf, std::forward<Callback>(cb));
			return;
		}
#endif
		asio::async_read(socket, buf, std::forward<Callback>(cb));
	}

	template <typename Callback>
	void async_write_buf(asio::const_buffer buf, Callback &&cb)
	{
#if defined(EU07_WITH_OPENSSL)
		if (use_tls && tls_stream)
		{
			asio::async_write(*tls_stream, buf, std::forward<Callback>(cb));
			return;
		}
#endif
		asio::async_write(socket, buf, std::forward<Callback>(cb));
	}

	template <typename Callback>
	void async_read_handshake(Callback &&cb)
	{
#if defined(EU07_WITH_OPENSSL)
		if (use_tls && tls_stream)
		{
			asio::async_read_until(*tls_stream, handshake_buf, "\r\n\r\n", std::forward<Callback>(cb));
			return;
		}
#endif
		asio::async_read_until(socket, handshake_buf, "\r\n\r\n", std::forward<Callback>(cb));
	}

	void start_connect(std::string const &host, uint16_t port)
	{
#ifdef _WIN32
		if (use_tls)
		{
			runWinHttp(host, port);
			return;
		}
#endif

		auto self = shared_from_this();
		handshake_timer.expires_after(std::chrono::seconds(limits::handshakeSeconds));
		handshake_timer.async_wait([self](asio::error_code const &ec) {
			if (!ec && !self->connected_flag.load())
			{
				self->fail_and_close(1006, "No answer from the server");
			}
		});
		std::string const port_str = std::to_string(port);
		resolver.async_resolve(host, port_str, [self, host, port](asio::error_code const &ec, asio::ip::tcp::resolver::results_type results) {
			if (ec || self->closing.load())
			{
				self->fail_and_close(1006, ec ? ec.message() : "Resolve cancelled");
				return;
			}
			asio::async_connect(self->socket, results, [self, host, port](asio::error_code const &conn_ec, asio::ip::tcp::endpoint const &) {
				if (conn_ec || self->closing.load())
				{
					self->fail_and_close(1006, conn_ec ? conn_ec.message() : "Connect cancelled");
					return;
				}
				self->onTcpConnected(host, port);
			});
		});
	}

	void onTcpConnected(std::string const &host, uint16_t port)
	{
		asio::error_code nodelay_ec;
		socket.set_option(asio::ip::tcp::no_delay(true), nodelay_ec);
#if defined(EU07_WITH_OPENSSL)
		if (use_tls)
		{
			startTlsHandshake(host, port);
			return;
		}
#endif
		send_handshake(host, port);
	}

#if defined(EU07_WITH_OPENSSL)
	void startTlsHandshake(std::string const &host, uint16_t port)
	{
		asio::error_code ssl_ec;
		ssl_ctx.set_default_verify_paths(ssl_ec);
		if (ssl_ec)
		{
			fail_and_close(1006, ssl_ec.message());
			return;
		}
		tls_stream = std::make_unique<asio::ssl::stream<asio::ip::tcp::socket &>>(socket, ssl_ctx);
		tls_stream->set_verify_mode(asio::ssl::verify_peer);
		tls_stream->set_verify_callback(asio::ssl::host_name_verification(host));
		SSL_set_tlsext_host_name(tls_stream->native_handle(), host.c_str());
		auto self = shared_from_this();
		tls_stream->async_handshake(asio::ssl::stream_base::client, [self, host, port](asio::error_code const &hs_ec) {
			if (hs_ec || self->closing.load())
			{
				self->fail_and_close(1006, hs_ec ? hs_ec.message() : "TLS handshake failed");
				return;
			}
			self->send_handshake(host, port);
		});
	}
#endif

#ifdef _WIN32
	static constexpr DWORD winHttpNotifications =
	    WINHTTP_CALLBACK_FLAG_ALL_COMPLETIONS | WINHTTP_CALLBACK_FLAG_HANDLES | WINHTTP_CALLBACK_STATUS_SHUTDOWN_COMPLETE;

	static void CALLBACK WinHttpCallback(HINTERNET, DWORD_PTR context, DWORD status, LPVOID info, DWORD infoLength)
	{
		// the handles without this impl as their context (the session, the connection, a request before its context is
		// set) have nothing to report
		if (context != 0)
		{
			reinterpret_cast<impl *>(context)->onWinHttpStatus(status, info, infoLength);
		}
	}

	void onWinHttpStatus(DWORD status, void const *info, DWORD infoLength)
	{
		WinHttpCompletion done{status};
		bool const socketStatus{status == WINHTTP_CALLBACK_STATUS_READ_COMPLETE || status == WINHTTP_CALLBACK_STATUS_WRITE_COMPLETE};
		if (socketStatus && info != nullptr && infoLength >= sizeof(WINHTTP_WEB_SOCKET_STATUS))
		{
			WINHTTP_WEB_SOCKET_STATUS socketResult{};
			std::memcpy(&socketResult, info, sizeof(socketResult));
			done.bytes = socketResult.dwBytesTransferred;
			done.type = socketResult.eBufferType;
		}
		else if (status == WINHTTP_CALLBACK_STATUS_REQUEST_ERROR && info != nullptr && infoLength >= sizeof(WINHTTP_ASYNC_RESULT))
		{
			// for the WebSocket handle this is a WINHTTP_WEB_SOCKET_ASYNC_RESULT, which starts with the same struct
			WINHTTP_ASYNC_RESULT result{};
			std::memcpy(&result, info, sizeof(result));
			done.error = result.dwError;
		}
		// notified under the lock: once the last handle is closed the network thread may end and the impl go, so nothing
		// of it may be touched after the lock is released
		std::scoped_lock lock(winHttpMutex);
		if (status == WINHTTP_CALLBACK_STATUS_HANDLE_CLOSING)
		{
			--winHttpAttached;
		}
		else
		{
			winHttpCompletions.push_back(done);
		}
		winHttpCv.notify_all();
	}

	// makes the callback report the handle's completions to this impl, and counts the handle until it closes
	bool attachWinHttp(HINTERNET handle)
	{
		auto context = reinterpret_cast<DWORD_PTR>(this);
		if (WinHttpSetStatusCallback(handle, &impl::WinHttpCallback, winHttpNotifications, 0) == WINHTTP_INVALID_STATUS_CALLBACK ||
		    !WinHttpSetOption(handle, WINHTTP_OPTION_CONTEXT_VALUE, &context, sizeof(context)))
		{
			return false;
		}
		std::scoped_lock lock(winHttpMutex);
		++winHttpAttached;
		return true;
	}

	static void closeWinHttpHandle(HINTERNET &handle)
	{
		if (handle != nullptr)
		{
			WinHttpCloseHandle(handle);
			handle = nullptr;
		}
	}

	// the next completion; none once the client is closing
	std::optional<WinHttpCompletion> nextWinHttpCompletion()
	{
		std::unique_lock lock(winHttpMutex);
		winHttpCv.wait(lock, [this]() { return closing.load() || !winHttpCompletions.empty(); });
		if (closing.load())
		{
			return std::nullopt;
		}
		auto const done = winHttpCompletions.front();
		winHttpCompletions.pop_front();
		return done;
	}

	// waits for the completion `expected` of a step of the opening handshake; false when it failed or the client is closing
	bool waitWinHttpStep(DWORD expected)
	{
		while (auto const done = nextWinHttpCompletion())
		{
			if (done->status == expected)
			{
				return true;
			}
			if (done->status == WINHTTP_CALLBACK_STATUS_REQUEST_ERROR)
			{
				fail_and_close(1006, std::format("TLS WebSocket request failed (WinHTTP error {})", done->error));
				return false;
			}
		}
		return false;
	}

	bool openWinHttp(std::string const &host, uint16_t port)
	{
		int const wlen = MultiByteToWideChar(CP_UTF8, 0, host.data(), static_cast<int>(host.size()), nullptr, 0);
		std::wstring whost(static_cast<size_t>(std::max(0, wlen)), L'\0');
		if (wlen > 0)
		{
			MultiByteToWideChar(CP_UTF8, 0, host.data(), static_cast<int>(host.size()), whost.data(), wlen);
		}
		if (whost.find(L':') != std::wstring::npos)
		{
			whost = L'[' + whost + L']'; // an IPv6 address
		}
		winHttpSession = WinHttpOpen(L"MaSzyna-MP/1.0", WINHTTP_ACCESS_TYPE_DEFAULT_PROXY, WINHTTP_NO_PROXY_NAME, WINHTTP_NO_PROXY_BYPASS, WINHTTP_FLAG_ASYNC);
		if (winHttpSession != nullptr)
		{
			WinHttpSetTimeouts(winHttpSession, 5000, 5000, 5000, 30000);
			// never below TLS 1.2; an older Windows doesn't know 1.3
			DWORD protocols = WINHTTP_FLAG_SECURE_PROTOCOL_TLS1_2;
#ifdef WINHTTP_FLAG_SECURE_PROTOCOL_TLS1_3
			DWORD newerProtocols = protocols | WINHTTP_FLAG_SECURE_PROTOCOL_TLS1_3;
			if (!WinHttpSetOption(winHttpSession, WINHTTP_OPTION_SECURE_PROTOCOLS, &newerProtocols, sizeof(newerProtocols)))
#endif
			{
				WinHttpSetOption(winHttpSession, WINHTTP_OPTION_SECURE_PROTOCOLS, &protocols, sizeof(protocols));
			}
			winHttpConnect = WinHttpConnect(winHttpSession, whost.c_str(), port, 0);
		}
		if (winHttpConnect != nullptr)
		{
			winHttpRequest = WinHttpOpenRequest(winHttpConnect, L"GET", L"/", nullptr, WINHTTP_NO_REFERER, WINHTTP_DEFAULT_ACCEPT_TYPES, WINHTTP_FLAG_SECURE);
		}
		// the server asked for, no other it sends the client to, and nothing of the user's Windows account for it. the certificate
		// and the name in it are always checked: WinHTTP does so unless told not to
		DWORD disabled = WINHTTP_DISABLE_REDIRECTS | WINHTTP_DISABLE_AUTHENTICATION | WINHTTP_DISABLE_COOKIES;
		if (winHttpRequest == nullptr || !WinHttpSetOption(winHttpRequest, WINHTTP_OPTION_DISABLE_FEATURE, &disabled, sizeof(disabled)) || !attachWinHttp(winHttpRequest))
		{
			fail_and_close(1006, "WinHTTP initialization failed");
			return false;
		}
		return true;
	}

	// the HTTP request, its answer and the upgrade to a WebSocket, each waited for on this thread
	bool upgradeWinHttp()
	{
		auto const context = reinterpret_cast<DWORD_PTR>(this);
		if (!WinHttpSetOption(winHttpRequest, WINHTTP_OPTION_UPGRADE_TO_WEB_SOCKET, nullptr, 0) ||
		    !WinHttpSendRequest(winHttpRequest, WINHTTP_NO_ADDITIONAL_HEADERS, 0, WINHTTP_NO_REQUEST_DATA, 0, 0, context))
		{
			fail_and_close(1006, "TLS WebSocket request failed");
			return false;
		}
		if (!waitWinHttpStep(WINHTTP_CALLBACK_STATUS_SENDREQUEST_COMPLETE))
		{
			return false;
		}
		if (!WinHttpReceiveResponse(winHttpRequest, nullptr))
		{
			fail_and_close(1006, "TLS WebSocket request failed");
			return false;
		}
		if (!waitWinHttpStep(WINHTTP_CALLBACK_STATUS_HEADERS_AVAILABLE))
		{
			return false;
		}
		winHttpSocket = WinHttpWebSocketCompleteUpgrade(winHttpRequest, context);
		if (winHttpSocket == nullptr || !attachWinHttp(winHttpSocket))
		{
			fail_and_close(1002, "WebSocket upgrade failed");
			return false;
		}
		closeWinHttpHandle(winHttpRequest);
		return true;
	}

	bool receiveWinHttp()
	{
		if (WinHttpWebSocketReceive(winHttpSocket, winHttpChunk.data(), static_cast<DWORD>(winHttpChunk.size()), &winHttpChunkBytes, &winHttpChunkType) == NO_ERROR)
		{
			return true;
		}
		fail_and_close(1006, "WebSocket closed");
		return false;
	}

	// a piece of a message, or the closing frame of the server, has come; false when the connection ends with it
	bool onWinHttpRead(WinHttpCompletion const &done)
	{
		if (done.type == WINHTTP_WEB_SOCKET_CLOSE_BUFFER_TYPE)
		{
			USHORT status = 1000;
			DWORD reasonLength = 0;
			std::array<char, WINHTTP_WEB_SOCKET_MAX_CLOSE_REASON_LENGTH> reason{};
			WinHttpWebSocketQueryCloseStatus(winHttpSocket, &status, reason.data(), static_cast<DWORD>(reason.size()), &reasonLength);
			fail_and_close(status, std::string(reason.data(), reasonLength));
			return false;
		}
		if (winHttpMessage.size() + done.bytes > limits::messageBytes)
		{
			fail_and_close(1009, "Message too large");
			return false;
		}
		winHttpMessage.append(reinterpret_cast<char const *>(winHttpChunk.data()), done.bytes);
		if (done.type == WINHTTP_WEB_SOCKET_UTF8_MESSAGE_BUFFER_TYPE)
		{
			if (!push_message(std::move(winHttpMessage)))
			{
				return false;
			}
			winHttpMessage.clear();
		}
		else if (done.type == WINHTTP_WEB_SOCKET_BINARY_MESSAGE_BUFFER_TYPE)
		{
			winHttpMessage.clear();
		}
		return receiveWinHttp();
	}

	// false when the connection ends with it
	bool onWinHttpCompletion(WinHttpCompletion const &done)
	{
		switch (done.status)
		{
		case WINHTTP_CALLBACK_STATUS_READ_COMPLETE:
			return onWinHttpRead(done);
		case WINHTTP_CALLBACK_STATUS_WRITE_COMPLETE:
			winHttpSendPending = false;
			return true;
		case WINHTTP_CALLBACK_STATUS_REQUEST_ERROR:
			fail_and_close(1006, std::format("WebSocket closed (WinHTTP error {})", done.error));
			return false;
		default:
			return true;
		}
	}

	bool sendWinHttp()
	{
		if (WinHttpWebSocketSend(winHttpSocket, WINHTTP_WEB_SOCKET_UTF8_MESSAGE_BUFFER_TYPE, winHttpSending.data(), static_cast<DWORD>(winHttpSending.size())) != NO_ERROR)
		{
			fail_and_close(1006, "WebSocket closed");
			return false;
		}
		winHttpSendPending = true;
		return true;
	}

	// one receive is always pending, and at most one send (WinHTTP allows no more); returns when the connection ends or
	// the client is closing
	void runWinHttpOpen()
	{
		if (!receiveWinHttp())
		{
			return;
		}
		while (true)
		{
			std::optional<WinHttpCompletion> done;
			{
				std::unique_lock lock(winHttpMutex);
				winHttpCv.wait(lock, [this]() {
					return closing.load() || !winHttpCompletions.empty() || (!winHttpSendPending && !winHttpWriteQueue.empty());
				});
				if (closing.load())
				{
					return;
				}
				if (!winHttpCompletions.empty())
				{
					done = winHttpCompletions.front();
					winHttpCompletions.pop_front();
				}
				else
				{
					winHttpSending = std::move(winHttpWriteQueue.front());
					winHttpWriteQueue.pop_front();
					unsent_bytes -= winHttpSending.size();
				}
			}
			if (!(done ? onWinHttpCompletion(*done) : sendWinHttp()))
			{
				return;
			}
		}
	}

	// the closing frame for the server, when no send is pending (WinHTTP refuses it then). ERROR_IO_PENDING means it is
	// still being sent: that is waited for at most a second, so that a server that is gone doesn't hold up disconnect()
	void shutdownWinHttp()
	{
		if (winHttpSocket == nullptr || winHttpSendPending)
		{
			return;
		}
		if (WinHttpWebSocketShutdown(winHttpSocket, WINHTTP_WEB_SOCKET_SUCCESS_CLOSE_STATUS, nullptr, 0) != ERROR_IO_PENDING)
		{
			return;
		}
		std::unique_lock lock(winHttpMutex);
		winHttpCv.wait_for(lock, std::chrono::seconds(1), [this]() {
			return std::ranges::any_of(winHttpCompletions, [](WinHttpCompletion const &done) {
				return done.status == WINHTTP_CALLBACK_STATUS_SHUTDOWN_COMPLETE || done.status == WINHTTP_CALLBACK_STATUS_REQUEST_ERROR;
			});
		});
	}

	// closing the WebSocket and the request cancels whatever is pending on them; their HANDLE_CLOSING is waited for, after
	// which no callback refers to this impl. The connection and the session have no context and nothing pending
	void closeWinHttp()
	{
		closeWinHttpHandle(winHttpSocket);
		closeWinHttpHandle(winHttpRequest);
		{
			std::unique_lock lock(winHttpMutex);
			winHttpCv.wait(lock, [this]() { return winHttpAttached <= 0; });
		}
		closeWinHttpHandle(winHttpConnect);
		closeWinHttpHandle(winHttpSession);
	}

	void runWinHttp(std::string const &host, uint16_t port)
	{
		winHttpChunk.resize(65536);
		if (openWinHttp(host, port) && upgradeWinHttp())
		{
			connected_flag.store(true);
			push_event(ws_event{ws_event::kind_t::connected, {}, 0});
			runWinHttpOpen();
			shutdownWinHttp();
		}
		closeWinHttp();
	}
#endif

	void send_handshake(std::string const &host, uint16_t port)
	{
		auto self = shared_from_this();
		std::string const ws_key = generate_ws_key();
		expected_accept = compute_ws_accept_key(ws_key);
		std::string const req =
		    "GET / HTTP/1.1\r\n"
		    "Host: " + (host.find(':') == std::string::npos ? host : "[" + host + "]") + ":" + std::to_string(port) + "\r\n"
		    "Upgrade: websocket\r\n"
		    "Connection: Upgrade\r\n"
		    "Sec-WebSocket-Key: " + ws_key + "\r\n"
		    "Sec-WebSocket-Version: 13\r\n\r\n";

		auto buf = std::make_shared<std::string>(req);
		async_write_buf(asio::buffer(*buf), [self, buf](asio::error_code const &ec, size_t) {
			if (ec || self->closing.load())
			{
				self->fail_and_close(1006, ec ? ec.message() : "Handshake write failed");
				return;
			}
			self->async_read_handshake([self](asio::error_code const &read_ec, size_t bytes_transferred) {
				if (read_ec || self->closing.load())
				{
					self->fail_and_close(1006, read_ec ? read_ec.message() : "Handshake read failed");
					return;
				}
				std::string header(asio::buffers_begin(self->handshake_buf.data()), asio::buffers_begin(self->handshake_buf.data()) + bytes_transferred);
				self->handshake_buf.consume(bytes_transferred);
				if (self->handshake_buf.size() > 0)
				{
					self->rx_pending.assign(
					    asio::buffers_begin(self->handshake_buf.data()),
					    asio::buffers_end(self->handshake_buf.data()));
					self->rx_pending_offset = 0;
					self->handshake_buf.consume(self->handshake_buf.size());
				}
				if (!verify_ws_handshake_response(header, self->expected_accept))
				{
					self->fail_and_close(1002, "Invalid WebSocket handshake response");
					return;
				}
				self->handshake_timer.cancel();
				self->connected_flag.store(true);
				self->push_event(ws_event{ws_event::kind_t::connected, {}, 0});
				self->read_frame_header();
			});
		});
	}

	void enqueue_frame(std::vector<uint8_t> frame)
	{
		if (closing.load())
		{
			return;
		}
		auto self = shared_from_this();
		if (unsent_bytes.load() + frame.size() > limits::unsentBytes)
		{
			asio::post(io, [self]() { self->fail_and_close(1008, "The server doesn't read what is sent to it"); });
			return;
		}
		unsent_bytes += frame.size();
		asio::post(io, [self, f = std::move(frame)]() mutable {
			if (self->closing.load())
			{
				return;
			}
			std::scoped_lock lock(self->write_mutex);
			self->write_queue.push_back(std::move(f));
			if (!self->write_in_progress)
			{
				self->write_in_progress = true;
				self->do_write();
			}
		});
	}

	void do_write()
	{
		auto self = shared_from_this();
		async_write_buf(asio::buffer(write_queue.front()), [self](asio::error_code const &ec, size_t) {
			if (ec)
			{
				self->fail_and_close(1006, ec.message());
				return;
			}
			std::scoped_lock lock(self->write_mutex);
			self->unsent_bytes -= self->write_queue.front().size();
			self->write_queue.pop_front();
			if (!self->write_queue.empty() && !self->closing.load())
			{
				self->do_write();
			}
			else
			{
				self->write_in_progress = false;
			}
		});
	}

	void read_frame_header()
	{
		auto self = shared_from_this();
		async_read_exact(frame_hdr.data(), frame_hdr.size(), [self](asio::error_code const &ec, size_t) {
			if (ec || self->closing.load())
			{
				self->fail_and_close(1006, ec ? ec.message() : "Closed");
				return;
			}
			uint8_t const b0 = self->frame_hdr[0];
			uint8_t const b1 = self->frame_hdr[1];
			if (char const *error = ws_frame_error(b0, b1, self->fragmented); error != nullptr)
			{
				self->fail_and_close(1002, error);
				return;
			}
			self->cur_fin = (b0 & 0x80) != 0;
			self->cur_opcode = static_cast<uint8_t>(b0 & 0x0F);
			uint8_t const len7 = static_cast<uint8_t>(b1 & 0x7F);

			if (len7 <= 125)
			{
				self->cur_len = len7;
				self->read_payload();
			}
			else if (len7 == 126)
			{
				self->async_read_exact(self->ext_len_buf.data(), 2, [self](asio::error_code const &e2, size_t) {
					if (e2)
					{
						self->fail_and_close(1006, e2.message());
						return;
					}
					self->cur_len = (static_cast<uint64_t>(self->ext_len_buf[0]) << 8) | self->ext_len_buf[1];
					self->read_payload();
				});
			}
			else
			{
				self->async_read_exact(self->ext_len_buf.data(), 8, [self](asio::error_code const &e8, size_t) {
					if (e8)
					{
						self->fail_and_close(1006, e8.message());
						return;
					}
					uint64_t v = 0;
					for (int i = 0; i < 8; ++i)
					{
						v = (v << 8) | self->ext_len_buf[i];
					}
					self->cur_len = v;
					self->read_payload();
				});
			}
		});
	}

	void read_payload()
	{
		// what of the message has come already counts too
		if (cur_len > limits::messageBytes - fragment_buf.size())
		{
			fail_and_close(1009, "Message too large");
			return;
		}
		payload_buf.resize(static_cast<size_t>(cur_len));
		if (cur_len == 0)
		{
			handle_frame();
			return;
		}
		auto self = shared_from_this();
		async_read_exact(payload_buf.data(), payload_buf.size(), [self](asio::error_code const &ec, size_t) {
			if (ec)
			{
				self->fail_and_close(1006, ec.message());
				return;
			}
			self->handle_frame();
		});
	}

	void handle_frame()
	{
		if (cur_opcode == 0x8)
		{
			uint16_t code = 1000;
			std::string reason;
			if (payload_buf.size() >= 2)
			{
				code = static_cast<uint16_t>((payload_buf[0] << 8) | payload_buf[1]);
				if (payload_buf.size() > 2)
				{
					reason.assign(reinterpret_cast<char const *>(payload_buf.data() + 2), payload_buf.size() - 2);
				}
			}
			fail_and_close(code, std::move(reason));
			return;
		}
		if (cur_opcode == 0x9)
		{
			std::string_view p(reinterpret_cast<char const *>(payload_buf.data()), payload_buf.size());
			enqueue_frame(build_ws_frame(0xA, p));
		}
		else if (cur_opcode <= 0x2)
		{
			if (cur_opcode != 0x0)
			{
				fragment_opcode = cur_opcode;
			}
			fragmented = !cur_fin;
			fragment_buf.append(reinterpret_cast<char const *>(payload_buf.data()), payload_buf.size());
			// a binary message isn't of this protocol, it's read and left
			if (cur_fin && fragment_opcode == 0x1 && !push_message(std::move(fragment_buf)))
			{
				return;
			}
			if (cur_fin)
			{
				fragment_buf.clear();
			}
		}

		if (!closing.load())
		{
			read_frame_header();
		}
	}
};

mp_websocket::~mp_websocket()
{
	try
	{
		disconnect();
	}
	catch (std::exception const &)
	{
		m_impl.reset(); // the thread couldn't be waited for: nothing more to close
	}
}

void mp_websocket::connect(std::string host, uint16_t port, bool use_tls)
{
	disconnect();
	m_connected.store(false);
	m_impl = std::make_shared<impl>(m_connected, use_tls);
	if (use_tls && !TlsSupported())
	{
		m_impl->push_event(ws_event{
		    ws_event::kind_t::disconnected,
		    "wss:// isn't available in this build (built without WITH_MULTIPLAYER_OPENSSL); use a ws:// server",
		    1015});
		return;
	}
	auto impl_ptr = m_impl;
	m_thread = std::jthread([impl_ptr, host = std::move(host), port]() {
		try
		{
			impl_ptr->start_connect(host, port);
			impl_ptr->io.run();
		}
		catch (std::exception const &error)
		{
			impl_ptr->fail_and_close(1006, error.what());
		}
		// what was cancelled still holds the impl, which holds it: let go of here, or it would stay in the memory for good
		impl_ptr->io.restart();
		impl_ptr->io.run_for(std::chrono::milliseconds(100));
	});
}

void mp_websocket::disconnect()
{
	if (m_impl)
	{
#ifdef _WIN32
		{
			// under the mutex the WinHTTP thread waits with, so that it can't miss the wake-up; that thread then closes
			// the connection itself
			std::scoped_lock lock(m_impl->winHttpMutex);
			m_impl->closing.store(true);
		}
		m_impl->winHttpCv.notify_all();
#else
		m_impl->closing.store(true);
#endif
		m_connected.store(false);
		// not a shared pointer: the thread may have ended, and what waits in the io of an impl can't hold that impl
		asio::post(m_impl->io, [impl_ptr = m_impl.get()]() {
			impl_ptr->close_transport();
			impl_ptr->io.stop();
		});
	}
	if (m_thread.joinable())
	{
		m_thread.join();
	}
	m_impl.reset();
}

void mp_websocket::send_text(std::string text)
{
	if (!m_impl || !m_connected.load())
	{
		return;
	}
#ifdef _WIN32
	if (m_impl->use_tls)
	{
		std::scoped_lock lock(m_impl->winHttpMutex);
		if (m_impl->unsent_bytes.load() + text.size() > limits::unsentBytes)
		{
			m_impl->fail_and_close(1008, "The server doesn't read what is sent to it");
		}
		else
		{
			m_impl->unsent_bytes += text.size();
			m_impl->winHttpWriteQueue.push_back(std::move(text));
		}
		m_impl->winHttpCv.notify_all();
		return;
	}
#endif
	m_impl->enqueue_frame(build_ws_frame(0x1, text));
}

bool mp_websocket::TlsSupported() noexcept
{
#if defined(_WIN32) || defined(EU07_WITH_OPENSSL)
	return true;
#else
	return false;
#endif
}

std::vector<ws_event> mp_websocket::poll_events(size_t const max_bytes)
{
	if (!m_impl)
	{
		return {};
	}
	std::scoped_lock lock(m_impl->events_mutex);
	std::vector<ws_event> out;
	size_t bytes = 0;
	while (!m_impl->events.empty() && bytes < max_bytes)
	{
		bytes += limits::eventOverhead + m_impl->events.front().text.size();
		out.push_back(std::move(m_impl->events.front()));
		m_impl->events.pop_front();
	}
	m_impl->waiting_bytes -= bytes;
	return out;
}

} // namespace network
