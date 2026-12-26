#include "stdafx.h"
#include "network/backend/asio.h"
#include "scene/sn_utils.h"
#include "utilities/Logs.h"

#include <format>
#include <stdexcept>
#include <utility>

namespace {

// the host and the port of an address of eu07.ini (network.server, network.client), as in 127.0.0.1:7424. throws for one the game can't
// use, with a text which says what it should be; a runtime_error, which the game shows as it ends (EU07.cpp)
std::pair<std::string, std::uint32_t> read_address(std::string const &Address)
{
	auto const colon{Address.rfind(':')};
	auto const host{Address.substr(0, colon)};
	std::uint32_t port{0};
	if (colon != std::string::npos) {
		std::istringstream number(Address.substr(colon + 1));
		if (false == static_cast<bool>(number >> port) || false == (number >> std::ws).eof())
			port = 0;
	}
	asio::error_code error;
	asio::ip::make_address(host, error);
	if (error || port == 0 || port > 65535)
		throw std::runtime_error(std::format("net: \"{}\" isn't an address of the network game: it has to be the number of an address and a port, as 127.0.0.1:7424", Address));
	return {host, port};
}

} // namespace

network::tcp::connection::connection(asio::io_context &io_ctx, bool client, size_t counter)
    : network::connection(client, counter),
      m_socket(io_ctx)
{
	m_header_buffer.resize(8);
}

network::tcp::connection::~connection()
{
	// error_code overloads: the throwing ones would escape the destructor, e.g. when the peer is already gone
	asio::error_code ec;
	m_socket.shutdown(m_socket.shutdown_both, ec);
	m_socket.close(ec);
}

void network::tcp::connection::disconnect()
{
	if (state == DEAD)
		return;
	network::connection::disconnect();
	// closed now, rather than left open for the peer to go on sending: the reads and the writes on the way end with an error
	asio::error_code ec;
	m_socket.shutdown(asio::socket_base::shutdown_both, ec);
	m_socket.close(ec);
}

void network::tcp::connection::stop_reading()
{
	disconnect();
	// the handler holds the connection: let go of, the connection is freed once the last write on the way ends
	message_handler = nullptr;
}

void network::tcp::connection::send_data(std::shared_ptr<std::string> buffer)
{
	if (state == DEAD)
		return;
	m_outgoing_size += buffer->size();
	m_outgoing.push_back(std::move(buffer));
	if (m_outgoing_size > MAX_OUTGOING_SIZE) {
		WriteLog("net: the peer doesn't take what is sent to it", logtype::net);
		disconnect();
		return;
	}
	if (m_outgoing.size() == 1)
		write_next();
}

void network::tcp::connection::write_next()
{
	asio::async_write(m_socket, asio::buffer(*m_outgoing.front()),
	                  [self = shared_from_this()](asio::error_code const &err, std::size_t) { self->handle_written(err); });
}

void network::tcp::connection::handle_written(const asio::error_code &err)
{
	auto const written{m_outgoing.front()};
	m_outgoing.pop_front();
	m_outgoing_size -= written->size();
	if (err)
		disconnect();
	if (state == DEAD) {
		m_outgoing.clear();
		m_outgoing_size = 0;
		return;
	}
	if (false == m_outgoing.empty())
		write_next();
	// may send more
	send_complete(written);
}

void network::tcp::connection::connected()
{
	network::connection::connected();
	read_header();
}

void network::tcp::connection::read_header()
{
	if (state == DEAD) {
		stop_reading();
		return;
	}
	asio::async_read(m_socket, asio::buffer(m_header_buffer),
	                    std::bind_front(&connection::handle_header, shared_from_this()));
}

void network::tcp::connection::handle_header(const asio::error_code &err, size_t bytes_transferred)
{
	if (err) {
		stop_reading();
		return;
	}

	std::istringstream header(m_header_buffer);
	if (m_header_buffer.size() != bytes_transferred) {
		stop_reading();
		return;
	}

	if (uint32_t sig = sn_utils::ld_uint32(header); sig != NETWORK_MAGIC) {
		stop_reading();
		return;
	}

	uint32_t len = sn_utils::ld_uint32(header);
	// checked before the buffer is made: the length comes from the other machine
	if (len > MAX_MSG_SIZE) {
		stop_reading();
		return;
	}
	m_body_buffer.resize(len);

	asio::async_read(m_socket, asio::buffer(m_body_buffer),
	                 std::bind_front(&connection::handle_data, shared_from_this()));
}

void network::tcp::connection::handle_data(const asio::error_code &err, size_t bytes_transferred)
{
	if (err) {
		stop_reading();
		return;
	}

	if (m_body_buffer.size() != bytes_transferred) {
		stop_reading();
		return;
	}

	std::istringstream stream(m_body_buffer);
	std::shared_ptr<message> msg = deserialize_message(stream);
	if (msg == nullptr) {
		stop_reading();
		return;
	}
	if (message_handler)
		message_handler(*msg);

	// a peer the handler dropped (refused, or sending what it may not) is read no more (read_header())
	read_header();
}

bool network::tcp::connection::write_message(const message &msg, std::ostream &stream) const
{
	std::ostringstream body;
	serialize_message(msg, body);
	auto const content{body.str()};
	if (content.size() > MAX_MSG_SIZE) {
		ErrorLog("net: message too big", logtype::net);
		return false;
	}

	sn_utils::ls_uint32(stream, NETWORK_MAGIC);
	sn_utils::ls_uint32(stream, static_cast<uint32_t>(content.size()));
	stream.write(content.data(), static_cast<std::streamsize>(content.size()));
	return true;
}

void network::tcp::connection::send_messages(const std::vector<std::shared_ptr<message> > &messages)
{
	if (messages.empty())
		return;

	std::ostringstream stream;
	for (auto const &msg : messages) {
		// a peer which misses a frame can't go on with the rest
		if (false == write_message(*msg.get(), stream)) {
			disconnect();
			return;
		}
	}

	stream.flush();
	send_data(std::make_shared<std::string>(stream.str()));
}

void network::tcp::connection::send_message(const message &msg)
{
	std::ostringstream stream;
	if (false == write_message(msg, stream)) {
		disconnect();
		return;
	}

	stream.flush();
	send_data(std::make_shared<std::string>(stream.str()));
}

// -----------------

network::tcp::server::server(std::shared_ptr<std::istream> buf, asio::io_context &io_ctx, const std::string &host, uint32_t port)
    : network::server(buf), m_acceptor(io_ctx), m_io_ctx(io_ctx)
{
	auto endpoint = asio::ip::tcp::endpoint(asio::ip::make_address(host), static_cast<asio::ip::port_type>(port));
	m_acceptor.open(endpoint.protocol());
	m_acceptor.set_option(asio::socket_base::reuse_address(true));
	m_acceptor.set_option(asio::ip::tcp::no_delay(true));
	m_acceptor.bind(endpoint);
	m_acceptor.listen(10);

	accept_conn();
}

void network::tcp::server::accept_conn()
{
    auto conn = std::make_shared<connection>(m_io_ctx);
    conn->set_handler(std::bind_front(&server::handle_message, this, conn));

    m_acceptor.async_accept(conn->m_socket, std::bind_front(&server::handle_accept, this, conn));
}

void network::tcp::server::handle_accept(std::shared_ptr<connection> conn, const asio::error_code &err)
{
	if (!err)
	{
		clients.emplace_back(conn);
		conn->connected();
	}
	else
	{
		WriteLog(std::string("net: failed to accept client: " + err.message()), logtype::net);
		conn->stop_reading();
	}

	accept_conn();
}

// ------------------

network::tcp::client::client(asio::io_context &io_ctxx, const std::string &hostarg, uint32_t portarg)
    : io_ctx(io_ctxx), host(hostarg), port(portarg)
{
}

void network::tcp::client::connect()
{
	if (this->conn)
		return;

	auto newconnection = std::make_shared<connection>(io_ctx, true, resume_frame_counter);
	newconnection->set_handler(std::bind_front(&client::handle_message, this, newconnection));

	asio::ip::tcp::endpoint endpoint(
	            asio::ip::make_address(host), static_cast<asio::ip::port_type>(port));
	newconnection->m_socket.open(endpoint.protocol());
	newconnection->m_socket.set_option(asio::ip::tcp::no_delay(true));
	newconnection->m_socket.async_connect(endpoint,
	                    std::bind_front(&client::handle_accept, this));

	this->conn = newconnection;

}

void network::tcp::client::handle_accept(const asio::error_code &err) const
{
	if (!err)
	{
		conn->connected();
	}
	else
	{
		WriteLog(std::string("net: failed to connect: " + err.message()), logtype::net);
		conn->disconnect();
	}
}

network::tcp::asio_manager::asio_manager() {
	backend_list().try_emplace("tcp", this);
}

std::shared_ptr<network::server> network::tcp::asio_manager::create_server(std::shared_ptr<std::fstream> backbuffer, const std::string &conf) {
	auto const [host, port]{read_address(conf)};

	return std::make_shared<tcp::server>(backbuffer, io_context, host, port);
}

std::shared_ptr<network::client> network::tcp::asio_manager::create_client(const std::string &conf) {
	auto const [host, port]{read_address(conf)};

	return std::make_shared<tcp::client>(io_context, host, port);
}

void network::tcp::asio_manager::update() {
	io_context.restart();
	io_context.poll();
}
