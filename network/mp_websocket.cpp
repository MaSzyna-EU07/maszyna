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

// wss://: the system's libcurl where the build has its headers (Linux and macOS), WinHTTP on Windows
#if defined(EU07_WITH_CURL)
// of libcurl only the types and the constants: its functions are looked up at run time, as editor/editorHttp.cpp does, so the
// game starts on a system without libcurl and only wss:// is off there
#include <curl/curl.h>
#include <dlfcn.h>
#include <cstdlib>
#include <filesystem>
#elif defined(_WIN32)
#define EU07_MP_WINHTTP
#include <windows.h>
#include <winhttp.h>
#endif

#ifndef _WIN32
#include <csignal>
#include <pthread.h>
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
#include <functional>
#include <mutex>
#include <optional>
#include <random>
#include <span>
#include <string_view>
#include <utility>

namespace network
{

namespace
{

uint32_t rotateLeft(uint32_t v, int bits) noexcept
{
	return (v << bits) | (v >> (32 - bits));
}

std::array<uint8_t, 20> sha1Digest(std::string_view input)
{
	uint32_t h0 = 0x67452301u;
	uint32_t h1 = 0xEFCDAB89u;
	uint32_t h2 = 0x98BADCFEu;
	uint32_t h3 = 0x10325476u;
	uint32_t h4 = 0xC3D2E1F0u;

	std::vector<uint8_t> msg(input.begin(), input.end());
	uint64_t const bitLength = static_cast<uint64_t>(msg.size()) * 8ULL;
	msg.push_back(0x80u);
	while ((msg.size() % 64) != 56)
	{
		msg.push_back(0x00u);
	}
	for (int shift = 56; shift >= 0; shift -= 8)
	{
		msg.push_back(static_cast<uint8_t>((bitLength >> shift) & 0xFFu));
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
			w[i] = rotateLeft(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1);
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
			uint32_t const temp = rotateLeft(a, 5) + f + e + k + w[i];
			e = d;
			d = c;
			c = rotateLeft(b, 30);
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

std::string base64Encode(std::span<uint8_t const> data)
{
	static constexpr std::string_view table = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
	std::string out;
	out.reserve(((data.size() + 2) / 3) * 4);
	for (size_t i = 0; i < data.size(); i += 3)
	{
		uint32_t const octetA = data[i];
		uint32_t const octetB = (i + 1 < data.size()) ? data[i + 1] : 0;
		uint32_t const octetC = (i + 2 < data.size()) ? data[i + 2] : 0;
		uint32_t const triple = (octetA << 16) | (octetB << 8) | octetC;

		out.push_back(table[(triple >> 18) & 0x3F]);
		out.push_back(table[(triple >> 12) & 0x3F]);
		out.push_back((i + 1 < data.size()) ? table[(triple >> 6) & 0x3F] : '=');
		out.push_back((i + 2 < data.size()) ? table[triple & 0x3F] : '=');
	}
	return out;
}

std::string generateKey()
{
	std::random_device rd;
	std::array<uint8_t, 16> bytes{};
	for (auto &b : bytes)
	{
		b = static_cast<uint8_t>(rd() & 0xFF);
	}
	return base64Encode(bytes);
}

std::vector<uint8_t> buildFrame(uint32_t const opcode, std::string_view const payload)
{
	std::vector<uint8_t> frame;
	size_t const length = payload.size();
	frame.reserve(14 + length);

	frame.push_back(static_cast<uint8_t>(0x80u | (opcode & 0x0Fu)));

	if (length <= 125)
	{
		frame.push_back(static_cast<uint8_t>(0x80u | length));
	}
	else if (length <= 65535)
	{
		frame.push_back(static_cast<uint8_t>(0x80u | 126u));
		frame.push_back(static_cast<uint8_t>((length >> 8) & 0xFFu));
		frame.push_back(static_cast<uint8_t>(length & 0xFFu));
	}
	else
	{
		frame.push_back(static_cast<uint8_t>(0x80u | 127u));
		for (int shift = 56; shift >= 0; shift -= 8)
		{
			frame.push_back(static_cast<uint8_t>((static_cast<uint64_t>(length) >> shift) & 0xFFu));
		}
	}

	// from the system each time: whoever sees some of the masks must not be able to tell the next one (RFC 6455, 10.3)
	thread_local std::random_device systemRandom;
	uint32_t const maskValue = systemRandom();
	std::array<uint32_t, 4> const mask{(maskValue >> 24) & 0xFFu, (maskValue >> 16) & 0xFFu, (maskValue >> 8) & 0xFFu, maskValue & 0xFFu};
	for (uint32_t const part : mask)
	{
		frame.push_back(static_cast<uint8_t>(part));
	}

	for (size_t i = 0; i < length; ++i)
	{
		frame.push_back(static_cast<uint8_t>(static_cast<uint8_t>(payload[i]) ^ mask[i & 3]));
	}
	return frame;
}

std::string toLowerAscii(std::string_view const text)
{
	std::string out;
	out.reserve(text.size());
	for (unsigned char const c : text)
	{
		out.push_back(static_cast<char>(std::tolower(c)));
	}
	return out;
}

std::string_view trimAscii(std::string_view text)
{
	constexpr std::string_view blanks{" \t\r\n"};
	text.remove_prefix(std::min(text.find_first_not_of(blanks), text.size()));
	return text.substr(0, text.find_last_not_of(blanks) + 1);
}

// whether "upgrade" is one of the words of a Connection header
bool namesUpgrade(std::string_view value)
{
	while (!value.empty())
	{
		auto const word = value.substr(0, value.find(','));
		if (toLowerAscii(trimAscii(word)) == "upgrade")
		{
			return true;
		}
		value.remove_prefix(std::min(word.size() + 1, value.size()));
	}
	return false;
}

// what came and waits for the game: written by the network thread, read by the main one
class EventQueue
{
public:
	void Push(ws_event event)
	{
		std::scoped_lock lock(mutex);
		waitingBytes += limits::eventOverhead + event.text.size();
		events.push_back(std::move(event));
	}

	// a message; false when more would wait than may: nothing waits any more then
	bool PushMessage(std::string text)
	{
		std::scoped_lock lock(mutex);
		size_t const bytes = limits::eventOverhead + text.size();
		if (waitingBytes + bytes > limits::waitingBytes)
		{
			events.clear();
			waitingBytes = 0;
			return false;
		}
		waitingBytes += bytes;
		events.emplace_back(ws_event::kind_t::message, std::move(text), uint16_t{0});
		return true;
	}

	std::vector<ws_event> Take(size_t const maxBytes)
	{
		std::scoped_lock lock(mutex);
		std::vector<ws_event> out;
		size_t bytes = 0;
		while (!events.empty() && bytes < maxBytes)
		{
			bytes += limits::eventOverhead + events.front().text.size();
			out.push_back(std::move(events.front()));
			events.pop_front();
		}
		waitingBytes -= bytes;
		return out;
	}

private:
	std::mutex mutex;
	std::deque<ws_event> events;
	size_t waitingBytes{0};
};

#if defined(EU07_WITH_CURL)

// the functions of the system's libcurl the client uses, with the types its headers give them
struct CurlLibrary
{
	decltype(&::curl_global_init) globalInit{nullptr};
	decltype(&::curl_easy_init) easyInit{nullptr};
	decltype(&::curl_easy_cleanup) easyCleanup{nullptr};
	decltype(&::curl_easy_setopt) easySetopt{nullptr};
	decltype(&::curl_easy_strerror) easyStrerror{nullptr};
	decltype(&::curl_easy_recv) easyRecv{nullptr};
	decltype(&::curl_easy_send) easySend{nullptr};
	decltype(&::curl_multi_init) multiInit{nullptr};
	decltype(&::curl_multi_cleanup) multiCleanup{nullptr};
	decltype(&::curl_multi_add_handle) multiAdd{nullptr};
	decltype(&::curl_multi_remove_handle) multiRemove{nullptr};
	decltype(&::curl_multi_perform) multiPerform{nullptr};
	decltype(&::curl_multi_info_read) multiInfoRead{nullptr};
	decltype(&::curl_slist_append) listAppend{nullptr};
	decltype(&::curl_slist_free_all) listFree{nullptr};
	bool loaded{false}; // all of them found
};

template <typename Function>
bool resolveFunction(void *const library, char const *const name, Function &into) // NOSONAR: cpp:S5008 - the handle dlopen() gives
{
	// dlsym() gives a function's address as void *, which POSIX lets be converted back to the function's type
	into = reinterpret_cast<Function>(::dlsym(library, name));
	return into != nullptr;
}

// the names of the runtime packages of libcurl, then that of its development files, then the library macOS ships
CurlLibrary loadCurl()
{
	void *library{nullptr};
	for (char const *const name : {"libcurl.so.4", "libcurl-gnutls.so.4", "libcurl.so", "libcurl.4.dylib"})
	{
		if (library == nullptr)
		{
			library = ::dlopen(name, RTLD_NOW | RTLD_LOCAL);
		}
	}
	CurlLibrary curl;
	if (library == nullptr)
	{
		return curl;
	}
	curl.loaded = resolveFunction(library, "curl_global_init", curl.globalInit) && resolveFunction(library, "curl_easy_init", curl.easyInit) &&
	              resolveFunction(library, "curl_easy_cleanup", curl.easyCleanup) && resolveFunction(library, "curl_easy_setopt", curl.easySetopt) &&
	              resolveFunction(library, "curl_easy_strerror", curl.easyStrerror) && resolveFunction(library, "curl_easy_recv", curl.easyRecv) &&
	              resolveFunction(library, "curl_easy_send", curl.easySend) && resolveFunction(library, "curl_multi_init", curl.multiInit) &&
	              resolveFunction(library, "curl_multi_cleanup", curl.multiCleanup) && resolveFunction(library, "curl_multi_add_handle", curl.multiAdd) &&
	              resolveFunction(library, "curl_multi_remove_handle", curl.multiRemove) && resolveFunction(library, "curl_multi_perform", curl.multiPerform) &&
	              resolveFunction(library, "curl_multi_info_read", curl.multiInfoRead) && resolveFunction(library, "curl_slist_append", curl.listAppend) &&
	              resolveFunction(library, "curl_slist_free_all", curl.listFree) && curl.globalInit(CURL_GLOBAL_DEFAULT) == CURLE_OK;
	return curl;
}

// opened when it's first needed and kept for the rest of the run
CurlLibrary const &libcurl()
{
	static CurlLibrary const curl{loadCurl()};
	return curl;
}

// the file of the certificates the server's is checked with: the one the user names, or the one the distribution keeps; empty
// leaves libcurl's own (as editor/editorHttp.cpp does)
std::string certificatesFile()
{
	std::error_code error;
	for (char const *const variable : {"SSL_CERT_FILE", "CURL_CA_BUNDLE"})
	{
		if (char const *const value = std::getenv(variable); value != nullptr && std::filesystem::is_regular_file(value, error))
		{
			return value;
		}
	}
	for (char const *const candidate : {
	         "/etc/ssl/certs/ca-certificates.crt", // Debian, Ubuntu, Arch, SteamOS, Gentoo, NixOS
	         "/etc/pki/tls/certs/ca-bundle.crt", // Fedora, RHEL
	         "/etc/pki/ca-trust/extracted/pem/tls-ca-bundle.pem", // Fedora, RHEL
	         "/etc/ssl/ca-bundle.pem", // openSUSE
	         "/etc/ssl/cert.pem", // Alpine, the BSDs, macOS
	     })
	{
		if (std::filesystem::is_regular_file(candidate, error))
		{
			return candidate;
		}
	}
	return {};
}

// TLS over the connected socket, made by libcurl: a transfer of the "connect only" kind, which ends with the handshake done, and
// then curl_easy_recv() and curl_easy_send() for the bytes. libcurl is handed the socket (CURLOPT_OPENSOCKETFUNCTION): the name
// is looked up, the socket connected, waited on and closed by asio, as without TLS, so nothing here ever blocks. An
// AsyncReadStream and AsyncWriteStream of asio, so asio::async_read() and the others work with it. For the network thread only
class TlsStream
{
public:
	using executor_type = asio::ip::tcp::socket::executor_type;

	explicit TlsStream(asio::ip::tcp::socket &connected) : socket(connected) {}
	~TlsStream() { Close(); }
	TlsStream(TlsStream const &) = delete;
	TlsStream &operator=(TlsStream const &) = delete;

	executor_type get_executor() { return socket.get_executor(); }

	// checks the certificate of the server and the name in it; done is called with what went wrong, empty when nothing did
	template <typename Done> void AsyncHandshake(std::string const &host, uint16_t const port, Done done)
	{
		if (prepare(host, port))
		{
			continueHandshake(std::move(done));
		}
		else
		{
			done(std::string{"TLS couldn't be started"});
		}
	}

	template <typename Buffers, typename Handler> void async_read_some(Buffers const &buffers, Handler handler)
	{
		readInto(asio::mutable_buffer{*asio::buffer_sequence_begin(buffers)}, std::move(handler));
	}

	template <typename Buffers, typename Handler> void async_write_some(Buffers const &buffers, Handler handler)
	{
		writeFrom(asio::const_buffer{*asio::buffer_sequence_begin(buffers)}, std::move(handler));
	}

	// has to come before the socket is closed: libcurl may still write to it
	void Close()
	{
		retry.cancel();
		if (easy == nullptr && multi == nullptr)
		{
			return; // a ws:// connection doesn't load libcurl
		}
		auto const &curl = libcurl();
		if (multi != nullptr && easy != nullptr)
		{
			curl.multiRemove(multi, easy);
		}
		if (easy != nullptr)
		{
			curl.easyCleanup(easy);
			easy = nullptr;
		}
		if (multi != nullptr)
		{
			curl.multiCleanup(multi);
			multi = nullptr;
		}
		if (addresses != nullptr)
		{
			curl.listFree(addresses);
			addresses = nullptr;
		}
	}

private:
	struct Moved
	{
		asio::error_code error;
		size_t bytes{0};
	};

	// the socket which is connected already, once: libcurl has no other to open
	static curl_socket_t openSocket(void *const stream, curlsocktype, curl_sockaddr *) // NOSONAR: cpp:S5008 - a callback of libcurl
	{
		auto *const self = static_cast<TlsStream *>(stream);
		return std::exchange(self->handedOver, true) ? CURL_SOCKET_BAD : static_cast<curl_socket_t>(self->socket.native_handle());
	}
	static int socketConnected(void *, curl_socket_t, curlsocktype) { return CURL_SOCKOPT_ALREADY_CONNECTED; } // NOSONAR: cpp:S5008 - as above
	static int leaveSocketOpen(void *, curl_socket_t) { return 0; } // NOSONAR: cpp:S5008 - as above

	bool prepare(std::string const &host, uint16_t const port)
	{
		auto const &curl = libcurl();
		easy = curl.easyInit();
		multi = curl.multiInit();
		if (easy == nullptr || multi == nullptr)
		{
			return false;
		}
		// the address isn't used, as the socket is connected; given, so that libcurl doesn't look the name up again
		addresses = curl.listAppend(nullptr, std::format("{}:{}:127.0.0.1", host, port).c_str());
		auto const url = std::format("https://{}:{}/", host.find(':') == std::string::npos ? host : '[' + host + ']', port);
		auto const set = [&curl, this](CURLoption const option, auto const value) { return curl.easySetopt(easy, option, value) == CURLE_OK; };
		if (auto const certificates = certificatesFile(); !certificates.empty())
		{
			set(CURLOPT_CAINFO, certificates.c_str()); // refused by a libcurl which has only the store of the system: that one is used
		}
		set(CURLOPT_ERRORBUFFER, errorText.data());
		return set(CURLOPT_URL, url.c_str()) && set(CURLOPT_RESOLVE, addresses) && set(CURLOPT_CONNECT_ONLY, 1L) && set(CURLOPT_NOSIGNAL, 1L) &&
		       set(CURLOPT_PROXY, "") && set(CURLOPT_SSL_VERIFYPEER, 1L) && set(CURLOPT_SSL_VERIFYHOST, 2L) &&
		       set(CURLOPT_SSLVERSION, static_cast<long>(CURL_SSLVERSION_TLSv1_2)) && // the oldest one allowed
		       set(CURLOPT_HTTP_VERSION, static_cast<long>(CURL_HTTP_VERSION_1_1)) && set(CURLOPT_CONNECTTIMEOUT, static_cast<long>(limits::handshakeSeconds)) &&
		       set(CURLOPT_OPENSOCKETFUNCTION, &TlsStream::openSocket) && set(CURLOPT_OPENSOCKETDATA, this) &&
		       set(CURLOPT_SOCKOPTFUNCTION, &TlsStream::socketConnected) && set(CURLOPT_CLOSESOCKETFUNCTION, &TlsStream::leaveSocketOpen) &&
		       curl.multiAdd(multi, easy) == CURLM_OK;
	}

	// a step of the handshake, again and again until it's done; the limit of its time is the timer of the connection
	template <typename Done> void continueHandshake(Done done)
	{
		if (easy == nullptr)
		{
			done(std::string{"Closed"});
			return;
		}
		int running = 0;
		if (libcurl().multiPerform(multi, &running) != CURLM_OK || running == 0)
		{
			done(handshakeError());
			return;
		}
		retry.expires_after(handshakeStep);
		retry.async_wait([this, done = std::move(done)](asio::error_code const &) mutable { continueHandshake(std::move(done)); });
	}

	// of a handshake that ended, empty when it went well
	std::string handshakeError()
	{
		int left = 0;
		CURLMsg const *const message = libcurl().multiInfoRead(multi, &left);
		if (message == nullptr || message->msg != CURLMSG_DONE)
		{
			return "TLS handshake failed";
		}
		if (message->data.result == CURLE_OK)
		{
			return {};
		}
		return std::format("TLS handshake failed: {}", errorText[0] != '\0' ? errorText.data() : libcurl().easyStrerror(message->data.result));
	}

	Moved result(CURLcode const code, size_t const bytes, bool const reading) const
	{
		if (code == CURLE_AGAIN)
		{
			return {asio::error::would_block};
		}
		if (code != CURLE_OK)
		{
			return {asio::error::connection_reset};
		}
		if (bytes == 0)
		{
			return {reading ? asio::error_code{asio::error::eof} : asio::error_code{asio::error::would_block}};
		}
		return {{}, bytes};
	}

	Moved receive(asio::mutable_buffer const &into)
	{
		if (easy == nullptr)
		{
			return {asio::error::operation_aborted};
		}
		size_t bytes = 0;
		auto const code = libcurl().easyRecv(easy, into.data(), into.size(), &bytes);
		return result(code, bytes, true);
	}

	Moved send(asio::const_buffer const &from)
	{
		if (easy == nullptr)
		{
			return {asio::error::operation_aborted};
		}
		size_t bytes = 0;
		auto const code = libcurl().easySend(easy, from.data(), from.size(), &bytes);
		return result(code, bytes, false);
	}

	// always tried before it's waited for: what TLS has read from the socket and holds doesn't wake up anyone
	template <typename Handler> void readInto(asio::mutable_buffer const into, Handler handler)
	{
		auto const [error, bytes] = receive(into);
		if (error != asio::error::would_block)
		{
			finish(std::move(handler), error, bytes);
			return;
		}
		socket.async_wait(asio::ip::tcp::socket::wait_read, [this, into, handler = std::move(handler)](asio::error_code const &waitError) mutable {
			if (waitError)
			{
				handler(waitError, size_t{0});
				return;
			}
			readInto(into, std::move(handler));
		});
	}

	// tried again after a while rather than when the socket can be written to: TLS may as well wait for something to read
	template <typename Handler> void writeFrom(asio::const_buffer const from, Handler handler)
	{
		auto const [error, bytes] = send(from);
		if (error != asio::error::would_block)
		{
			finish(std::move(handler), error, bytes);
			return;
		}
		retry.expires_after(writeStep);
		retry.async_wait([this, from, handler = std::move(handler)](asio::error_code const &) mutable { writeFrom(from, std::move(handler)); });
	}

	// not called from here, as asio asks of a stream: the callers would pile up on the stack
	template <typename Handler> void finish(Handler handler, asio::error_code const error, size_t const bytes)
	{
		asio::post(socket.get_executor(), [handler = std::move(handler), error, bytes]() mutable { handler(error, bytes); });
	}

	static constexpr std::chrono::milliseconds handshakeStep{10};
	static constexpr std::chrono::milliseconds writeStep{5};

	asio::ip::tcp::socket &socket;
	asio::steady_timer retry{socket.get_executor()}; // of the handshake, then of the writes
	CURL *easy{nullptr};
	CURLM *multi{nullptr};
	curl_slist *addresses{nullptr};
	std::array<char, CURL_ERROR_SIZE> errorText{};
	bool handedOver{false};
};

#endif

// a write to a connection the server has closed must not end the game: asio asks the system for an error instead, the TLS library
// under libcurl may not
void blockPipeSignal()
{
#ifndef _WIN32
	sigset_t signals;
	sigemptyset(&signals);
	sigaddset(&signals, SIGPIPE);
	pthread_sigmask(SIG_BLOCK, &signals, nullptr);
#endif
}

} // namespace

std::string compute_ws_accept_key(std::string_view client_key)
{
	std::string combined;
	combined.reserve(client_key.size() + 36);
	combined.append(client_key);
	combined.append("258EAFA5-E914-47DA-95CA-C5AB0DC85B11");
	auto const digest = sha1Digest(combined);
	return base64Encode(digest);
}

char const *ws_frame_error(uint32_t const first, uint32_t const second, bool const fragmented) noexcept
{
	uint32_t const opcode = first & 0x0Fu;
	bool const last = (first & 0x80u) != 0;
	if ((first & 0x70u) != 0)
	{
		return "Reserved bits set";
	}
	if ((second & 0x80u) != 0)
	{
		return "Masked frame from the server";
	}
	if (opcode >= 0x8)
	{
		if (opcode > 0xA)
		{
			return "Unknown opcode";
		}
		return (last && (second & 0x7Fu) <= 125) ? nullptr : "Bad control frame";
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
	if (auto const status_line = response_header.substr(0, line_end); !status_line.starts_with("HTTP/1.1 101 ") && status_line != "HTTP/1.1 101")
	{
		return false;
	}

	bool upgraded = false;
	bool connectionUpgraded = false;
	bool accepted = false;
	std::string_view rest = response_header.substr(line_end + 2);
	while (!rest.empty() && !rest.starts_with("\r\n"))
	{
		auto const line = rest.substr(0, rest.find("\r\n"));
		rest.remove_prefix(std::min(line.size() + 2, rest.size()));
		auto const colon = line.find(':');
		if (colon == std::string_view::npos)
		{
			continue;
		}
		auto const name = toLowerAscii(trimAscii(line.substr(0, colon)));
		auto const value = trimAscii(line.substr(colon + 1));
		upgraded = upgraded || (name == "upgrade" && toLowerAscii(value) == "websocket");
		connectionUpgraded = connectionUpgraded || (name == "connection" && namesUpgrade(value));
		if (name == "sec-websocket-accept")
		{
			accepted = value == expected_accept;
		}
	}
	return upgraded && connectionUpgraded && accepted;
}

// one connection to a server. the network thread runs it; the main thread only sends, reads the events and asks for its end
struct mp_websocket::Connection : std::enable_shared_from_this<mp_websocket::Connection>
{
	// a frame being read
	struct Frame
	{
		std::array<uint8_t, 2> header{};
		std::array<uint8_t, 8> longLength{};
		size_t longLengthBytes{0};
		std::vector<uint8_t> payload;
		uint32_t opcode{0};
		bool last{true};
	};
	// a message put together of its frames
	struct Message
	{
		std::string text;
		uint32_t opcode{0};
		bool goesOn{false}; // it has begun, and its last frame hasn't come
	};
	// bytes of the server that came together with its answer to the handshake
	struct Early
	{
		std::vector<uint8_t> bytes;
		size_t used{0};
	};

	asio::io_context io;
	asio::ip::tcp::resolver resolver{io};
	asio::ip::tcp::socket socket{io};
	// set before the network thread starts and never changed, so both threads read it without a lock
	bool const useTls;
#if defined(EU07_WITH_CURL)
	TlsStream tls{socket};
#endif
	std::atomic<bool> connected{false};
	std::atomic<bool> closing{false};
	std::atomic<bool> lookingUp{false}; // the system may be looking the name of the server up, which can't be given up

#if defined(EU07_MP_WINHTTP)
	// wss:// on Windows: WinHTTP in its asynchronous mode. Every WinHTTP call is made on the network thread, which then waits
	// on winHttpCv for what it started; the callback of WinHTTP, on threads of its own, only queues the completions. The
	// main thread only sets `closing` (under winHttpMutex, so the waiting thread can't miss it) and queues messages to
	// send; the network thread then closes the handles itself. In the asynchronous mode closing a handle is how what is
	// pending on it is cancelled (WinHttpCloseHandle), so a server that is gone holds nothing up. Each handle that carries
	// this connection as its context gets WINHTTP_CALLBACK_STATUS_HANDLE_CLOSING as its last callback; the network thread waits
	// for all of them before it ends, so no callback can come once the connection object is gone.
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
	std::chrono::steady_clock::time_point winHttpDeadline; // of the opening handshake
#endif

	EventQueue events;
	// queued by send_text() and the pings, and not sent yet
	std::atomic<size_t> unsentBytes{0};
	std::deque<std::vector<uint8_t>> writeQueue; // the network thread's own; the first one is being sent

	// a server which doesn't answer the opening handshake; past it, it may be silent
	asio::steady_timer handshakeTimer{io};
	// the server gets the closing frame before the connection goes, if it still reads
	asio::steady_timer farewellTimer{io};
	bool opened{false}; // the network thread's own: the handshake is done
	asio::streambuf handshakeAnswer{limits::handshakeBytes};
	std::function<void()> farewell; // what follows the closing frame
	std::string expectedAccept;
	Early early;
	Frame frame;
	Message message;

	explicit Connection(bool const tlsWanted) : useTls(tlsWanted) {}

	// a message for the game; false when more of them wait than it may keep: the connection is closed then
	bool pushMessage(std::string text)
	{
		if (events.PushMessage(std::move(text)))
		{
			return true;
		}
		failAndClose(1008, "Too many messages waiting");
		return false;
	}

	void closeTransport()
	{
		asio::error_code ec;
		handshakeTimer.cancel();
		farewellTimer.cancel();
#if defined(EU07_WITH_CURL)
		tls.Close();
#endif
		socket.shutdown(asio::ip::tcp::socket::shutdown_both, ec);
		socket.close(ec);
	}

	void failAndClose(uint16_t const code, std::string reason)
	{
		if (closing.exchange(true))
		{
			return;
		}
		connected.store(false);
		closeTransport();
		events.Push(ws_event{ws_event::kind_t::disconnected, std::move(reason), code});
		io.stop();
	}

	// for the main thread: the network thread then closes the connection itself and ends
	void RequestClose()
	{
#if defined(EU07_MP_WINHTTP)
		{
			// under the mutex the WinHTTP thread waits with, so that it can't miss the wake-up
			std::scoped_lock lock(winHttpMutex);
			closing.store(true);
		}
		winHttpCv.notify_all();
#else
		closing.store(true);
#endif
		connected.store(false);
		// not a shared pointer: the thread may have ended, and what waits in the io of a connection can't hold that connection
		asio::post(io, [this]() {
			if (false == opened || farewell)
			{
				end();
				return;
			}
			farewell = [this]() { end(); };
			sayFarewell();
		});
	}

	void end()
	{
		closeTransport();
		io.stop();
	}

	// sends the closing frame, after the message being sent, then goes on with the farewell; the time for both is short
	void sayFarewell()
	{
		farewellTimer.expires_after(std::chrono::milliseconds(300));
		farewellTimer.async_wait([this](asio::error_code const &ec) {
			if (!ec)
			{
				farewell();
			}
		});
		if (writeQueue.empty())
		{
			sendClosingFrame();
		}
	}

	void sendClosingFrame()
	{
		using namespace std::string_view_literals;
		auto const bytes = std::make_shared<std::vector<uint8_t>>(buildFrame(0x8, "\x03\xE8"sv)); // 1000
		auto sent = [self = shared_from_this(), bytes](asio::error_code const &ec, size_t) {
			if (!ec)
			{
				self->farewell();
			}
		};
		withStream([&bytes, &sent](auto &stream) { asio::async_write(stream, asio::buffer(*bytes), std::move(sent)); });
	}

	// the network thread
	void Run(std::string const &host, uint16_t const port)
	{
		blockPipeSignal();
		try
		{
			startConnect(host, port);
			io.run();
		}
		catch (std::exception const &error) // NOSONAR: cpp:S1181 - whatever it is, it ends the connection and not the game
		{
			failAndClose(1006, error.what());
		}
		// what was cancelled still holds the connection, which holds it: let go of here, or it would stay in the memory for good
		io.restart();
		io.run_for(std::chrono::milliseconds(100));
	}

	// calls the action with what the bytes go through: TLS or the socket itself
	template <typename Action> void withStream(Action action)
	{
#if defined(EU07_WITH_CURL)
		if (useTls)
		{
			action(tls);
			return;
		}
#endif
		action(socket);
	}

	// fills the buffer, then goes on with the step; an error closes the connection
	void readExact(std::span<uint8_t> const into, void (Connection::*next)())
	{
		size_t const copied = std::min(early.bytes.size() - early.used, into.size());
		std::copy_n(early.bytes.begin() + static_cast<std::ptrdiff_t>(early.used), copied, into.begin());
		early.used += copied;
		auto done = [self = shared_from_this(), next](asio::error_code const &ec, size_t) {
			if (ec || self->closing.load())
			{
				self->failAndClose(1006, ec ? ec.message() : "Closed");
				return;
			}
			((*self).*next)();
		};
		if (copied == into.size())
		{
			// not called from here: thousands of tiny frames that came with the handshake would go as deep on the stack
			asio::post(io, [done = std::move(done), copied]() { done(asio::error_code{}, copied); });
			return;
		}
		early = {};
		auto const rest = into.subspan(copied);
		withStream([rest, &done](auto &stream) { asio::async_read(stream, asio::buffer(rest.data(), rest.size()), std::move(done)); });
	}

	void startConnect(std::string const &host, uint16_t const port)
	{
#if defined(EU07_MP_WINHTTP)
		if (useTls)
		{
			runWinHttp(host, port);
			return;
		}
#endif

		auto self = shared_from_this();
		handshakeTimer.expires_after(std::chrono::seconds(limits::handshakeSeconds));
		handshakeTimer.async_wait([self](asio::error_code const &ec) {
			if (!ec && !self->connected.load())
			{
				self->failAndClose(1006, "No answer from the server");
			}
		});
		resolver.async_resolve(host, std::to_string(port), [self, host, port](asio::error_code const &ec, asio::ip::tcp::resolver::results_type const &found) {
			self->lookingUp.store(false);
			if (ec || self->closing.load())
			{
				self->failAndClose(1006, ec ? ec.message() : "Resolve cancelled");
				return;
			}
			self->connectTcp(found, host, port);
		});
	}

	void connectTcp(asio::ip::tcp::resolver::results_type const &found, std::string const &host, uint16_t const port)
	{
		asio::async_connect(socket, found, [self = shared_from_this(), host, port](asio::error_code const &ec, asio::ip::tcp::endpoint const &) {
			if (ec || self->closing.load())
			{
				self->failAndClose(1006, ec ? ec.message() : "Connect cancelled");
				return;
			}
			self->onTcpConnected(host, port);
		});
	}

	void onTcpConnected(std::string const &host, uint16_t const port)
	{
		asio::error_code noDelayError;
		socket.set_option(asio::ip::tcp::no_delay(true), noDelayError);
#if defined(EU07_WITH_CURL)
		if (useTls)
		{
			tls.AsyncHandshake(host, port, [self = shared_from_this(), host, port](std::string const &error) {
				if (!error.empty() || self->closing.load())
				{
					self->failAndClose(1006, error);
					return;
				}
				self->sendHandshake(host, port);
			});
			return;
		}
#endif
		sendHandshake(host, port);
	}

#if defined(EU07_MP_WINHTTP)
	static constexpr DWORD winHttpNotifications =
	    WINHTTP_CALLBACK_FLAG_ALL_COMPLETIONS | WINHTTP_CALLBACK_FLAG_HANDLES | WINHTTP_CALLBACK_STATUS_SHUTDOWN_COMPLETE;

	static void CALLBACK WinHttpCallback(HINTERNET, DWORD_PTR context, DWORD status, LPVOID info, DWORD infoLength)
	{
		// the handles without this connection as their context (the session, the connection, a request before its context is
		// set) have nothing to report
		if (context != 0)
		{
			reinterpret_cast<Connection *>(context)->onWinHttpStatus(status, info, infoLength);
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
		// notified under the lock: once the last handle is closed the network thread may end and the connection object go, so nothing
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

	// makes the callback report the handle's completions to this connection, and counts the handle until it closes
	bool attachWinHttp(HINTERNET handle)
	{
		auto context = reinterpret_cast<DWORD_PTR>(this);
		if (WinHttpSetStatusCallback(handle, &Connection::WinHttpCallback, winHttpNotifications, 0) == WINHTTP_INVALID_STATUS_CALLBACK ||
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

	// the next completion of the opening handshake; none once the client is closing, or when the server takes too long
	std::optional<WinHttpCompletion> nextWinHttpCompletion()
	{
		std::unique_lock lock(winHttpMutex);
		if (!winHttpCv.wait_until(lock, winHttpDeadline, [this]() { return closing.load() || !winHttpCompletions.empty(); }))
		{
			failAndClose(1006, "No answer from the server");
		}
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
				failAndClose(1006, std::format("TLS WebSocket request failed (WinHTTP error {})", done->error));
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
			bool secure = true;
			// never below TLS 1.2; an older Windows doesn't know 1.3
			DWORD protocols = WINHTTP_FLAG_SECURE_PROTOCOL_TLS1_2;
#ifdef WINHTTP_FLAG_SECURE_PROTOCOL_TLS1_3
			DWORD newerProtocols = protocols | WINHTTP_FLAG_SECURE_PROTOCOL_TLS1_3;
			if (!WinHttpSetOption(winHttpSession, WINHTTP_OPTION_SECURE_PROTOCOLS, &newerProtocols, sizeof(newerProtocols)))
#endif
			{
				// the system's own choice may be an older one
				secure = WinHttpSetOption(winHttpSession, WINHTTP_OPTION_SECURE_PROTOCOLS, &protocols, sizeof(protocols)) != FALSE;
			}
			winHttpConnect = secure ? WinHttpConnect(winHttpSession, whost.c_str(), port, 0) : nullptr;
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
			failAndClose(1006, "WinHTTP initialization failed");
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
			failAndClose(1006, "TLS WebSocket request failed");
			return false;
		}
		if (!waitWinHttpStep(WINHTTP_CALLBACK_STATUS_SENDREQUEST_COMPLETE))
		{
			return false;
		}
		if (!WinHttpReceiveResponse(winHttpRequest, nullptr))
		{
			failAndClose(1006, "TLS WebSocket request failed");
			return false;
		}
		if (!waitWinHttpStep(WINHTTP_CALLBACK_STATUS_HEADERS_AVAILABLE))
		{
			return false;
		}
		winHttpSocket = WinHttpWebSocketCompleteUpgrade(winHttpRequest, context);
		if (winHttpSocket == nullptr || !attachWinHttp(winHttpSocket))
		{
			failAndClose(1002, "WebSocket upgrade failed");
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
		failAndClose(1006, "WebSocket closed");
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
			failAndClose(status, std::string(reason.data(), reasonLength));
			return false;
		}
		if (winHttpMessage.size() + done.bytes > limits::messageBytes)
		{
			failAndClose(1009, "Message too large");
			return false;
		}
		winHttpMessage.append(reinterpret_cast<char const *>(winHttpChunk.data()), done.bytes);
		if (done.type == WINHTTP_WEB_SOCKET_UTF8_MESSAGE_BUFFER_TYPE)
		{
			if (!pushMessage(std::move(winHttpMessage)))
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
			failAndClose(1006, std::format("WebSocket closed (WinHTTP error {})", done.error));
			return false;
		default:
			return true;
		}
	}

	bool sendWinHttp()
	{
		if (WinHttpWebSocketSend(winHttpSocket, WINHTTP_WEB_SOCKET_UTF8_MESSAGE_BUFFER_TYPE, winHttpSending.data(), static_cast<DWORD>(winHttpSending.size())) != NO_ERROR)
		{
			failAndClose(1006, "WebSocket closed");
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
					unsentBytes -= winHttpSending.size();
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
	// which no callback refers to this connection. The connection and the session have no context and nothing pending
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
		winHttpDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(limits::handshakeSeconds);
		if (openWinHttp(host, port) && upgradeWinHttp())
		{
			connected.store(true);
			events.Push(ws_event{ws_event::kind_t::connected, {}, 0});
			runWinHttpOpen();
			shutdownWinHttp();
		}
		closeWinHttp();
	}
#endif

	void sendHandshake(std::string const &host, uint16_t const port)
	{
		auto const key = generateKey();
		expectedAccept = compute_ws_accept_key(key);
		auto const request = std::make_shared<std::string>(std::format(
		    "GET / HTTP/1.1\r\n"
		    "Host: {}:{}\r\n"
		    "Upgrade: websocket\r\n"
		    "Connection: Upgrade\r\n"
		    "Sec-WebSocket-Key: {}\r\n"
		    "Sec-WebSocket-Version: 13\r\n\r\n",
		    host.find(':') == std::string::npos ? host : '[' + host + ']', port, key));

		auto sent = [self = shared_from_this(), request](asio::error_code const &ec, size_t) {
			if (ec || self->closing.load())
			{
				self->failAndClose(1006, ec ? ec.message() : "Handshake write failed");
				return;
			}
			self->readHandshake();
		};
		withStream([&request, &sent](auto &stream) { asio::async_write(stream, asio::buffer(*request), std::move(sent)); });
	}

	void readHandshake()
	{
		auto came = [self = shared_from_this()](asio::error_code const &ec, size_t const bytes) {
			if (ec || self->closing.load())
			{
				self->failAndClose(1006, ec ? ec.message() : "Handshake read failed");
				return;
			}
			self->onHandshakeAnswer(bytes);
		};
		withStream([this, &came](auto &stream) { asio::async_read_until(stream, handshakeAnswer, "\r\n\r\n", std::move(came)); });
	}

	void onHandshakeAnswer(size_t const headerBytes)
	{
		auto const begin = asio::buffers_begin(handshakeAnswer.data());
		std::string const header(begin, begin + static_cast<std::ptrdiff_t>(headerBytes));
		handshakeAnswer.consume(headerBytes);
		early.bytes.assign(asio::buffers_begin(handshakeAnswer.data()), asio::buffers_end(handshakeAnswer.data()));
		handshakeAnswer.consume(handshakeAnswer.size());
		if (!verify_ws_handshake_response(header, expectedAccept))
		{
			failAndClose(1002, "Invalid WebSocket handshake response");
			return;
		}
		handshakeTimer.cancel();
		opened = true;
		connected.store(true);
		events.Push(ws_event{ws_event::kind_t::connected, {}, 0});
		readFrame();
	}

	// from both threads
	void enqueueFrame(std::vector<uint8_t> bytes)
	{
		if (closing.load())
		{
			return;
		}
		auto self = shared_from_this();
		if (unsentBytes.load() + bytes.size() > limits::unsentBytes)
		{
			asio::post(io, [self]() { self->failAndClose(1008, "The server doesn't read what is sent to it"); });
			return;
		}
		unsentBytes += bytes.size();
		asio::post(io, [self, bytes = std::move(bytes)]() mutable {
			if (self->closing.load() || self->farewell)
			{
				return;
			}
			self->writeQueue.push_back(std::move(bytes));
			if (self->writeQueue.size() == 1)
			{
				self->writeNext();
			}
		});
	}

	void writeNext()
	{
		auto written = [self = shared_from_this()](asio::error_code const &ec, size_t) {
			if (ec)
			{
				self->failAndClose(1006, ec.message());
				return;
			}
			self->unsentBytes -= self->writeQueue.front().size();
			self->writeQueue.pop_front();
			if (self->farewell)
			{
				self->sendClosingFrame();
			}
			else if (!self->writeQueue.empty() && !self->closing.load())
			{
				self->writeNext();
			}
		};
		withStream([this, &written](auto &stream) { asio::async_write(stream, asio::buffer(writeQueue.front()), std::move(written)); });
	}

	void readFrame() { readExact(frame.header, &Connection::onFrameHeader); }

	void onFrameHeader()
	{
		uint32_t const first = frame.header[0];
		uint32_t const second = frame.header[1];
		if (char const *const error = ws_frame_error(first, second, message.goesOn); error != nullptr)
		{
			failAndClose(1002, error);
			return;
		}
		frame.last = (first & 0x80u) != 0;
		frame.opcode = first & 0x0Fu;
		uint32_t const length = second & 0x7Fu;
		if (length <= 125)
		{
			readPayload(length);
			return;
		}
		frame.longLengthBytes = length == 126 ? 2 : 8;
		readExact(std::span(frame.longLength).first(frame.longLengthBytes), &Connection::onLongLength);
	}

	void onLongLength()
	{
		uint64_t length = 0;
		for (uint8_t const part : std::span(frame.longLength).first(frame.longLengthBytes))
		{
			length = length * 256 + part;
		}
		readPayload(length);
	}

	void readPayload(uint64_t const length)
	{
		// what of the message has come already counts too
		if (length > limits::messageBytes - message.text.size())
		{
			failAndClose(1009, "Message too large");
			return;
		}
		frame.payload.resize(static_cast<size_t>(length));
		if (length == 0)
		{
			handleFrame();
			return;
		}
		readExact(frame.payload, &Connection::handleFrame);
	}

	void handleFrame()
	{
		if (frame.opcode == 0x8)
		{
			handleClosingFrame();
			return;
		}
		std::string_view const payload(reinterpret_cast<char const *>(frame.payload.data()), frame.payload.size());
		if (frame.opcode == 0x9)
		{
			enqueueFrame(buildFrame(0xA, payload));
		}
		else if (frame.opcode <= 0x2 && !addToMessage(payload))
		{
			return;
		}
		if (!closing.load())
		{
			readFrame();
		}
	}

	void handleClosingFrame()
	{
		uint16_t code = 1000;
		std::string reason;
		if (auto const &payload = frame.payload; payload.size() >= 2)
		{
			code = static_cast<uint16_t>(payload[0] * 256u + payload[1]);
			reason.assign(payload.begin() + 2, payload.end());
		}
		if (farewell)
		{
			return; // the answer to ours
		}
		farewell = [this, code, reason = std::move(reason)]() { failAndClose(code, reason); };
		sayFarewell();
	}

	// false when the connection ends with it
	bool addToMessage(std::string_view const payload)
	{
		if (frame.opcode != 0x0)
		{
			message.opcode = frame.opcode;
		}
		message.goesOn = !frame.last;
		message.text.append(payload);
		if (!frame.last)
		{
			return true;
		}
		// a binary message isn't of this protocol, it's read and left
		bool const kept = message.opcode != 0x1 || pushMessage(std::move(message.text));
		message.text.clear();
		return kept;
	}
};

namespace
{

// the threads which wait for the system to end looking up a name nobody needs any more
constexpr int abandonedLookups{4};
std::atomic<int> &lookupsAbandoned()
{
	static std::atomic<int> count{0};
	return count;
}

// why wss:// can't be used here
char const *noTlsReason() noexcept
{
#if defined(EU07_WITH_CURL)
	return "wss:// needs the system's libcurl (libcurl.so.4), which is missing or too old: install it (the package libcurl4, libcurl or curl)";
#else
	return "wss:// isn't available in this build of the game (it was built without the headers of libcurl); use a ws:// server";
#endif
}

} // namespace

mp_websocket::~mp_websocket()
{
	try
	{
		disconnect();
	}
	catch (std::exception const &) // NOSONAR: cpp:S1181 - none may leave the destructor
	{
		connection.reset(); // the thread couldn't be waited for: nothing more to close
	}
}

void mp_websocket::connect(std::string host, uint16_t port, bool use_tls)
{
	disconnect();
	connection = std::make_shared<Connection>(use_tls);
	if (use_tls && !TlsSupported())
	{
		connection->events.Push(ws_event{ws_event::kind_t::disconnected, noTlsReason(), 1015});
		return;
	}
	if (lookupsAbandoned().load() >= abandonedLookups)
	{
		connection->events.Push(ws_event{ws_event::kind_t::disconnected, "The system is still looking the name of the server up", 1006});
		return;
	}
#if defined(EU07_MP_WINHTTP)
	connection->lookingUp.store(!use_tls); // WinHTTP gives up looking the name up as well
#else
	connection->lookingUp.store(true);
#endif
	thread = std::jthread([running = connection, host = std::move(host), port]() { running->Run(host, port); });
}

void mp_websocket::disconnect()
{
	if (connection)
	{
		connection->RequestClose();
	}
	if (connection && thread.joinable() && connection->lookingUp.load())
	{
		// the system looks the name of the server up for as long as it wants (many seconds without an answer of the DNS), and the
		// connection can't go before it ends. so another thread waits for that
		++lookupsAbandoned();
		std::jthread([abandoned = std::move(connection), running = std::move(thread)]() mutable {
			running.join();
			abandoned.reset();
			--lookupsAbandoned();
		}).detach();
		return;
	}
	if (thread.joinable())
	{
		thread.join();
	}
	connection.reset();
}

bool mp_websocket::is_connected() const noexcept
{
	return connection != nullptr && connection->connected.load();
}

void mp_websocket::send_text(std::string_view text) // NOSONAR: cpp:S5817 - it changes the connection, only not the pointer to it
{
	if (!is_connected())
	{
		return;
	}
#if defined(EU07_MP_WINHTTP)
	if (connection->useTls)
	{
		std::scoped_lock lock(connection->winHttpMutex);
		if (connection->unsentBytes.load() + text.size() > limits::unsentBytes)
		{
			connection->failAndClose(1008, "The server doesn't read what is sent to it");
		}
		else
		{
			connection->unsentBytes += text.size();
			connection->winHttpWriteQueue.emplace_back(text);
		}
		connection->winHttpCv.notify_all();
		return;
	}
#endif
	connection->enqueueFrame(buildFrame(0x1, text));
}

bool mp_websocket::TlsSupported() noexcept
{
#if defined(EU07_WITH_CURL)
	return libcurl().loaded;
#elif defined(EU07_MP_WINHTTP)
	return true;
#else
	return false;
#endif
}

std::vector<ws_event> mp_websocket::poll_events(size_t const max_bytes) // NOSONAR: cpp:S5817 - as send_text()
{
	return connection ? connection->events.Take(max_bytes) : std::vector<ws_event>{};
}

} // namespace network
