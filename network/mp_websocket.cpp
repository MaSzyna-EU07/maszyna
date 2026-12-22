#include "stdafx.h"
#include "network/mp_websocket.h"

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
#include <cctype>
#include <condition_variable>
#include <cstring>
#include <random>
#include <span>

namespace network
{

namespace
{

constexpr size_t MAX_WS_FRAME_SIZE = 4 * 1024 * 1024;
constexpr size_t MAX_WS_MESSAGE_SIZE = 16 * 1024 * 1024;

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
	static constexpr char table[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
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

	thread_local std::mt19937 rng{std::random_device{}()};
	uint32_t const mask_val = rng();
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

bool verify_ws_handshake_response(std::string_view response_header, std::string_view expected_accept)
{
	auto const line_end = response_header.find("\r\n");
	if (line_end == std::string_view::npos)
	{
		return false;
	}
	auto const status_line = response_header.substr(0, line_end);
	if (status_line.find(" 101 ") == std::string_view::npos && !status_line.ends_with(" 101"))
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
	asio::ssl::context ssl_ctx{asio::ssl::context::tlsv12_client};
	std::unique_ptr<asio::ssl::stream<asio::ip::tcp::socket &>> tls_stream;
#endif
	bool use_tls{false};
	std::atomic<bool> &connected_flag;
	std::atomic<bool> closing{false};

#ifdef _WIN32
	std::mutex winhttp_handle_mutex;
	HINTERNET winhttp_session{nullptr};
	HINTERNET winhttp_connect{nullptr};
	HINTERNET winhttp_request{nullptr};
	HINTERNET winhttp_ws{nullptr};
	std::mutex winhttp_write_mutex;
	std::condition_variable winhttp_write_cv;
	std::deque<std::string> winhttp_write_queue;
#endif

	std::mutex events_mutex;
	std::vector<ws_event> events;

	std::mutex write_mutex;
	std::deque<std::vector<uint8_t>> write_queue;
	bool write_in_progress{false};

	asio::streambuf handshake_buf;
	std::string expected_accept;
	std::vector<uint8_t> rx_pending;
	size_t rx_pending_offset{0};

	std::array<uint8_t, 2> frame_hdr{};
	std::array<uint8_t, 8> ext_len_buf{};
	std::array<uint8_t, 4> mask_buf{};
	std::vector<uint8_t> payload_buf;
	std::string fragment_buf;
	uint8_t fragment_opcode{0};

	bool cur_fin{true};
	uint8_t cur_opcode{0};
	bool cur_masked{false};
	uint64_t cur_len{0};

	explicit impl(std::atomic<bool> &flag) : connected_flag(flag) {}

	void push_event(ws_event ev)
	{
		std::scoped_lock lock(events_mutex);
		events.push_back(std::move(ev));
	}

	void close_transport()
	{
		asio::error_code ec;
		socket.shutdown(asio::ip::tcp::socket::shutdown_both, ec);
		socket.close(ec);
	}

#ifdef _WIN32
	void abort_winhttp()
	{
		std::scoped_lock lock(winhttp_handle_mutex);
		if (winhttp_ws != nullptr)
		{
			WinHttpWebSocketShutdown(winhttp_ws, WINHTTP_WEB_SOCKET_SUCCESS_CLOSE_STATUS, nullptr, 0);
		}
		if (winhttp_request != nullptr)
		{
			WinHttpCloseHandle(winhttp_request);
			winhttp_request = nullptr;
		}
		winhttp_write_cv.notify_all();
	}

	void close_winhttp_handles()
	{
		std::scoped_lock lock(winhttp_handle_mutex);
		if (winhttp_ws != nullptr)
		{
			WinHttpCloseHandle(winhttp_ws);
			winhttp_ws = nullptr;
		}
		if (winhttp_request != nullptr)
		{
			WinHttpCloseHandle(winhttp_request);
			winhttp_request = nullptr;
		}
		if (winhttp_connect != nullptr)
		{
			WinHttpCloseHandle(winhttp_connect);
			winhttp_connect = nullptr;
		}
		if (winhttp_session != nullptr)
		{
			WinHttpCloseHandle(winhttp_session);
			winhttp_session = nullptr;
		}
	}
#endif

	void fail_and_close(uint16_t code, std::string reason)
	{
		if (closing.exchange(true))
		{
			return;
		}
		connected_flag.store(false, std::memory_order_relaxed);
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
			cb(asio::error_code{}, n);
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

	void start_connect(std::string const &host, uint16_t port, bool tls)
	{
		use_tls = tls;
#ifdef _WIN32
		if (use_tls)
		{
			run_winhttp_wss(host, port);
			return;
		}
#elif !defined(EU07_WITH_OPENSSL)
		if (use_tls)
		{
			fail_and_close(1006, "TLS (wss://) requires OpenSSL support in this build");
			return;
		}
#endif

		auto self = shared_from_this();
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
				asio::error_code nodelay_ec;
				self->socket.set_option(asio::ip::tcp::no_delay(true), nodelay_ec);
#if defined(EU07_WITH_OPENSSL)
				if (self->use_tls)
				{
					asio::error_code ssl_ec;
					self->ssl_ctx.set_default_verify_paths(ssl_ec);
					if (ssl_ec)
					{
						self->fail_and_close(1006, ssl_ec.message());
						return;
					}
					self->tls_stream = std::make_unique<asio::ssl::stream<asio::ip::tcp::socket &>>(self->socket, self->ssl_ctx);
					self->tls_stream->set_verify_mode(asio::ssl::verify_peer);
					self->tls_stream->set_verify_callback(asio::ssl::host_name_verification(host));
					SSL_set_tlsext_host_name(self->tls_stream->native_handle(), host.c_str());
					self->tls_stream->async_handshake(asio::ssl::stream_base::client, [self, host, port](asio::error_code const &hs_ec) {
						if (hs_ec || self->closing.load())
						{
							self->fail_and_close(1006, hs_ec ? hs_ec.message() : "TLS handshake failed");
							return;
						}
						self->send_handshake(host, port);
					});
					return;
				}
#endif
				self->send_handshake(host, port);
			});
		});
	}

#ifdef _WIN32
	void run_winhttp_wss(std::string const &host, uint16_t port)
	{
		int const wlen = MultiByteToWideChar(CP_UTF8, 0, host.data(), static_cast<int>(host.size()), nullptr, 0);
		std::wstring whost(static_cast<size_t>(std::max(0, wlen)), L'\0');
		if (wlen > 0)
		{
			MultiByteToWideChar(CP_UTF8, 0, host.data(), static_cast<int>(host.size()), whost.data(), wlen);
		}
		{
			std::scoped_lock lock(winhttp_handle_mutex);
			winhttp_session = WinHttpOpen(L"MaSzyna-MP/1.0", WINHTTP_ACCESS_TYPE_DEFAULT_PROXY, WINHTTP_NO_PROXY_NAME, WINHTTP_NO_PROXY_BYPASS, 0);
			if (winhttp_session != nullptr)
			{
				WinHttpSetTimeouts(winhttp_session, 5000, 5000, 5000, 30000);
				winhttp_connect = WinHttpConnect(winhttp_session, whost.c_str(), port, 0);
			}
			if (winhttp_connect != nullptr)
			{
				winhttp_request = WinHttpOpenRequest(winhttp_connect, L"GET", L"/", nullptr, WINHTTP_NO_REFERER, WINHTTP_DEFAULT_ACCEPT_TYPES, WINHTTP_FLAG_SECURE);
			}
		}
		if (!winhttp_session || !winhttp_connect || !winhttp_request)
		{
			close_winhttp_handles();
			fail_and_close(1006, "WinHTTP initialization failed");
			return;
		}
		if (!WinHttpSetOption(winhttp_request, WINHTTP_OPTION_UPGRADE_TO_WEB_SOCKET, nullptr, 0) ||
		    !WinHttpSendRequest(winhttp_request, WINHTTP_NO_ADDITIONAL_HEADERS, 0, WINHTTP_NO_REQUEST_DATA, 0, 0, 0) ||
		    !WinHttpReceiveResponse(winhttp_request, nullptr))
		{
			close_winhttp_handles();
			fail_and_close(1006, "TLS WebSocket request failed");
			return;
		}
		{
			std::scoped_lock lock(winhttp_handle_mutex);
			if (winhttp_request != nullptr)
			{
				winhttp_ws = WinHttpWebSocketCompleteUpgrade(winhttp_request, 0);
				WinHttpCloseHandle(winhttp_request);
				winhttp_request = nullptr;
			}
		}
		if (!winhttp_ws)
		{
			close_winhttp_handles();
			fail_and_close(1002, "WebSocket upgrade failed");
			return;
		}

		connected_flag.store(true, std::memory_order_relaxed);
		push_event(ws_event{ws_event::kind_t::connected, {}, 0});

		auto self = shared_from_this();
		std::jthread writer([self]() {
			while (!self->closing.load())
			{
				std::string msg;
				{
					std::unique_lock lock(self->winhttp_write_mutex);
					self->winhttp_write_cv.wait(lock, [self]() {
						return self->closing.load() || !self->winhttp_write_queue.empty();
					});
					if (self->closing.load())
					{
						break;
					}
					msg = std::move(self->winhttp_write_queue.front());
					self->winhttp_write_queue.pop_front();
				}
				HINTERNET ws = nullptr;
				{
					std::scoped_lock lock(self->winhttp_handle_mutex);
					ws = self->winhttp_ws;
				}
				if (ws == nullptr)
				{
					break;
				}
				DWORD const send_err = WinHttpWebSocketSend(
				    ws,
				    WINHTTP_WEB_SOCKET_UTF8_MESSAGE_BUFFER_TYPE,
				    msg.data(),
				    static_cast<DWORD>(msg.size()));
				if (send_err != NO_ERROR)
				{
					self->abort_winhttp();
					break;
				}
			}
		});

		std::vector<uint8_t> chunk(65536);
		std::string msg_buf;
		while (!closing.load())
		{
			DWORD bytes_read = 0;
			WINHTTP_WEB_SOCKET_BUFFER_TYPE buf_type{};
			DWORD const err = WinHttpWebSocketReceive(winhttp_ws, chunk.data(), static_cast<DWORD>(chunk.size()), &bytes_read, &buf_type);
			if (err != NO_ERROR)
			{
				break;
			}
			if (buf_type == WINHTTP_WEB_SOCKET_CLOSE_BUFFER_TYPE)
			{
				USHORT status = 1000;
				DWORD reason_len = 0;
				std::array<char, 256> reason_buf{};
				WinHttpWebSocketQueryCloseStatus(winhttp_ws, &status, reason_buf.data(), static_cast<DWORD>(reason_buf.size()), &reason_len);
				closing.store(true);
				winhttp_write_cv.notify_all();
				connected_flag.store(false, std::memory_order_relaxed);
				push_event(ws_event{ws_event::kind_t::disconnected, std::string(reason_buf.data(), reason_len), status});
				goto cleanup_winhttp;
			}
			if (msg_buf.size() + bytes_read > MAX_WS_MESSAGE_SIZE)
			{
				break;
			}
			msg_buf.append(reinterpret_cast<char const *>(chunk.data()), bytes_read);
			if (buf_type == WINHTTP_WEB_SOCKET_UTF8_MESSAGE_BUFFER_TYPE)
			{
				push_event(ws_event{ws_event::kind_t::message, std::move(msg_buf), 0});
				msg_buf.clear();
			}
			else if (buf_type == WINHTTP_WEB_SOCKET_BINARY_MESSAGE_BUFFER_TYPE)
			{
				msg_buf.clear();
			}
		}

		if (!closing.exchange(true))
		{
			connected_flag.store(false, std::memory_order_relaxed);
			push_event(ws_event{ws_event::kind_t::disconnected, "WebSocket closed", 1006});
		}
cleanup_winhttp:
		winhttp_write_cv.notify_all();
		writer.join();
		close_winhttp_handles();
	}
#endif

	void send_handshake(std::string const &host, uint16_t port)
	{
		auto self = shared_from_this();
		std::string const ws_key = generate_ws_key();
		expected_accept = compute_ws_accept_key(ws_key);
		std::string const req =
		    "GET / HTTP/1.1\r\n"
		    "Host: " + host + ":" + std::to_string(port) + "\r\n"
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
				self->connected_flag.store(true, std::memory_order_relaxed);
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
			self->cur_fin = (b0 & 0x80) != 0;
			self->cur_opcode = static_cast<uint8_t>(b0 & 0x0F);
			self->cur_masked = (b1 & 0x80) != 0;
			uint8_t const len7 = static_cast<uint8_t>(b1 & 0x7F);

			if (len7 <= 125)
			{
				self->cur_len = len7;
				self->read_mask_if_needed();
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
					self->read_mask_if_needed();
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
					self->read_mask_if_needed();
				});
			}
		});
	}

	void read_mask_if_needed()
	{
		if (cur_len > MAX_WS_FRAME_SIZE)
		{
			fail_and_close(1009, "Frame too large");
			return;
		}
		if (cur_masked)
		{
			auto self = shared_from_this();
			async_read_exact(mask_buf.data(), mask_buf.size(), [self](asio::error_code const &ec, size_t) {
				if (ec)
				{
					self->fail_and_close(1006, ec.message());
					return;
				}
				self->read_payload();
			});
		}
		else
		{
			read_payload();
		}
	}

	void read_payload()
	{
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
			if (self->cur_masked)
			{
				for (size_t i = 0; i < self->payload_buf.size(); ++i)
				{
					self->payload_buf[i] ^= self->mask_buf[i & 3];
				}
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
		else if (cur_opcode == 0x1 || cur_opcode == 0x2 || cur_opcode == 0x0)
		{
			if (cur_opcode != 0x0)
			{
				fragment_opcode = cur_opcode;
				fragment_buf.clear();
			}
			if (fragment_buf.size() + payload_buf.size() > MAX_WS_MESSAGE_SIZE)
			{
				fail_and_close(1009, "Message too large");
				return;
			}
			fragment_buf.append(reinterpret_cast<char const *>(payload_buf.data()), payload_buf.size());
			if (cur_fin && fragment_opcode == 0x1)
			{
				push_event(ws_event{ws_event::kind_t::message, std::move(fragment_buf), 0});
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
	disconnect();
}

void mp_websocket::connect(std::string host, uint16_t port, bool use_tls)
{
	disconnect();
	m_connected.store(false, std::memory_order_relaxed);
	m_impl = std::make_shared<impl>(m_connected);
	auto impl_ptr = m_impl;
	m_thread = std::jthread([impl_ptr, host = std::move(host), port, use_tls]() {
		impl_ptr->start_connect(host, port, use_tls);
		impl_ptr->io.run();
	});
}

void mp_websocket::disconnect()
{
	if (m_impl)
	{
		m_impl->closing.store(true);
		m_connected.store(false, std::memory_order_relaxed);
#ifdef _WIN32
		if (m_impl->use_tls)
		{
			m_impl->abort_winhttp();
		}
#endif
		asio::post(m_impl->io, [impl_ptr = m_impl]() {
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
	if (!m_impl || !m_connected.load(std::memory_order_relaxed))
	{
		return;
	}
#ifdef _WIN32
	if (m_impl->use_tls)
	{
		std::scoped_lock lock(m_impl->winhttp_write_mutex);
		m_impl->winhttp_write_queue.push_back(std::move(text));
		m_impl->winhttp_write_cv.notify_one();
		return;
	}
#endif
	m_impl->enqueue_frame(build_ws_frame(0x1, text));
}

std::vector<ws_event> mp_websocket::poll_events()
{
	if (!m_impl)
	{
		return {};
	}
	std::scoped_lock lock(m_impl->events_mutex);
	std::vector<ws_event> out;
	out.swap(m_impl->events);
	return out;
}

} // namespace network
