#include "stdafx.h"
#include "network/mp_websocket.h"

#ifdef DBG_NEW
#undef new
#endif

#define ASIO_DISABLE_VISIBILITY
#include <asio.hpp>

#include <algorithm>
#include <array>
#include <cctype>
#include <cstring>
#include <random>
#include <span>

namespace network
{

namespace
{

std::string base64_encode(std::span<uint8_t const> data)
{
	static constexpr char table[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
	std::string out;
	out.reserve(((data.size() + 2) / 3) * 4);
	for (size_t i = 0; i < data.size(); i += 3)
	{
		uint32_t octet_a = data[i];
		uint32_t octet_b = (i + 1 < data.size()) ? data[i + 1] : 0;
		uint32_t octet_c = (i + 2 < data.size()) ? data[i + 2] : 0;
		uint32_t triple = (octet_a << 16) | (octet_b << 8) | octet_c;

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

	frame.push_back(static_cast<uint8_t>(0x80 | (opcode & 0x0F))); // FIN=1

	if (len <= 125)
	{
		frame.push_back(static_cast<uint8_t>(0x80 | len)); // MASK=1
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
	std::array<uint8_t, 4> mask{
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

bool contains_101_switching(std::string_view header)
{
	auto const line_end = header.find("\r\n");
	auto const first_line = (line_end == std::string_view::npos) ? header : header.substr(0, line_end);
	return first_line.find("101") != std::string_view::npos;
}

} // namespace

struct mp_websocket::impl : std::enable_shared_from_this<mp_websocket::impl>
{
	asio::io_context io;
	asio::ip::tcp::resolver resolver{io};
	asio::ip::tcp::socket socket{io};
	std::atomic<bool> &connected_flag;
	std::atomic<bool> closing{false};

	std::mutex events_mutex;
	std::vector<ws_event> events;

	std::mutex write_mutex;
	std::deque<std::vector<uint8_t>> write_queue;
	bool write_in_progress{false};

	asio::streambuf handshake_buf;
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

	void fail_and_close(uint16_t code, std::string reason)
	{
		if (closing.exchange(true))
		{
			return;
		}
		connected_flag.store(false, std::memory_order_relaxed);
		asio::error_code ec;
		socket.shutdown(asio::ip::tcp::socket::shutdown_both, ec);
		socket.close(ec);
		push_event(ws_event{ws_event::kind_t::disconnected, std::move(reason), code});
		io.stop();
	}

	void start_connect(std::string const &host, uint16_t port)
	{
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
				self->send_handshake(host, port);
			});
		});
	}

	void send_handshake(std::string const &host, uint16_t port)
	{
		auto self = shared_from_this();
		std::string const req =
		    "GET / HTTP/1.1\r\n"
		    "Host: " + host + ":" + std::to_string(port) + "\r\n"
		    "Upgrade: websocket\r\n"
		    "Connection: Upgrade\r\n"
		    "Sec-WebSocket-Key: " + generate_ws_key() + "\r\n"
		    "Sec-WebSocket-Version: 13\r\n\r\n";

		auto buf = std::make_shared<std::string>(req);
		asio::async_write(socket, asio::buffer(*buf), [self, buf](asio::error_code const &ec, size_t) {
			if (ec || self->closing.load())
			{
				self->fail_and_close(1006, ec ? ec.message() : "Handshake write failed");
				return;
			}
			asio::async_read_until(self->socket, self->handshake_buf, "\r\n\r\n", [self](asio::error_code const &read_ec, size_t bytes_transferred) {
				if (read_ec || self->closing.load())
				{
					self->fail_and_close(1006, read_ec ? read_ec.message() : "Handshake read failed");
					return;
				}
				std::string header(asio::buffers_begin(self->handshake_buf.data()), asio::buffers_begin(self->handshake_buf.data()) + bytes_transferred);
				self->handshake_buf.consume(bytes_transferred);
				if (!contains_101_switching(header))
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
		asio::async_write(socket, asio::buffer(write_queue.front()), [self](asio::error_code const &ec, size_t) {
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
		asio::async_read(socket, asio::buffer(frame_hdr), [self](asio::error_code const &ec, size_t) {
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
				asio::async_read(self->socket, asio::buffer(self->ext_len_buf.data(), 2), [self](asio::error_code const &e2, size_t) {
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
				asio::async_read(self->socket, asio::buffer(self->ext_len_buf.data(), 8), [self](asio::error_code const &e8, size_t) {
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
		if (cur_len > 4 * 1024 * 1024)
		{
			fail_and_close(1009, "Frame too large");
			return;
		}
		if (cur_masked)
		{
			auto self = shared_from_this();
			asio::async_read(socket, asio::buffer(mask_buf), [self](asio::error_code const &ec, size_t) {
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
		asio::async_read(socket, asio::buffer(payload_buf), [self](asio::error_code const &ec, size_t) {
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
		if (cur_opcode == 0x8) // Close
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
		if (cur_opcode == 0x9) // Ping -> Pong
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

void mp_websocket::connect(std::string host, uint16_t port)
{
	disconnect();
	m_connected.store(false, std::memory_order_relaxed);
	m_impl = std::make_shared<impl>(m_connected);
	auto impl_ptr = m_impl;
	m_thread = std::jthread([impl_ptr, host = std::move(host), port]() {
		impl_ptr->start_connect(host, port);
		impl_ptr->io.run();
	});
}

void mp_websocket::disconnect()
{
	if (m_impl)
	{
		m_impl->closing.store(true);
		m_connected.store(false, std::memory_order_relaxed);
		asio::post(m_impl->io, [impl_ptr = m_impl]() {
			asio::error_code ec;
			impl_ptr->socket.shutdown(asio::ip::tcp::socket::shutdown_both, ec);
			impl_ptr->socket.close(ec);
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
	if (m_impl && m_connected.load(std::memory_order_relaxed))
	{
		m_impl->enqueue_frame(build_ws_frame(0x1, text));
	}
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
