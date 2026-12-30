#pragma once

#ifdef DBG_NEW
#undef new
#endif

#define ASIO_DISABLE_VISIBILITY
#include <asio.hpp>

#include "network/network.h"

#include <deque>
#include <memory>
#include <string>

namespace network::tcp
{
    const uint32_t NETWORK_MAGIC = 0x37305545;
	const uint32_t MAX_MSG_SIZE = 100000;
	static_assert(MAX_FRAME_COMMANDS < MAX_MSG_SIZE);
	// the most which waits to be sent to a peer: above it the peer is dropped, and may join again
	const std::size_t MAX_OUTGOING_SIZE = 64 * 1024 * 1024;

	// the reads and the writes on the way keep the connection alive (shared_from_this()): its handler, which holds it as well,
	// is let go of once the reading stops, so a connection dropped is closed and freed
	class connection : public network::connection, public std::enable_shared_from_this<connection>
	{
		friend class server;
		friend class client;

	public:
                explicit connection(asio::io_context &io_ctx, bool client = false, size_t counter = 0);
		~connection();

		void connected() override;
		void disconnect() override;
		// drops the connection and lets go of its handler: nothing more is read
		void stop_reading();
		void send_messages(const std::vector<std::shared_ptr<message> > &messages) override;
		void send_message(const message &msg) override;

		asio::ip::tcp::socket m_socket;

	private:
		std::string m_header_buffer;
		std::string m_body_buffer;
		std::deque<std::shared_ptr<std::string>> m_outgoing; // the first one is being written
		std::size_t m_outgoing_size{0};

		// returns: false for a message too big to be sent, of which nothing is written
		bool write_message(const message &msg, std::ostream &stream) const;
		// the data go out one after another
		void send_data(std::shared_ptr<std::string> buffer);
		void write_next();
		void handle_written(const asio::error_code &err);
		void read_header();
		void handle_header(const asio::error_code &err, size_t bytes_transferred);
		void handle_data(const asio::error_code &err, size_t bytes_transferred);
	};

	class server : public network::server
	{
	private:
		void accept_conn();
		void handle_accept(std::shared_ptr<connection> conn, const asio::error_code &err);

		asio::ip::tcp::acceptor m_acceptor;
                asio::io_context &m_io_ctx;

	public:
		server(std::shared_ptr<std::istream> buf, asio::io_context &io_ctx, const std::string &host, uint32_t port);
	};

	class client : public network::client
	{
	private:
		void handle_accept(const asio::error_code &err) const;
		asio::io_context &io_ctx;
		std::string host;
		uint32_t port;

	protected:
		void connect() override;

	public:
		client(asio::io_context &io_ctx, const std::string &host, uint32_t port);
	};

	class asio_manager : public network::backend_manager {
		asio::io_context io_context;

	public:
		asio_manager();

		std::shared_ptr<network::server> create_server(std::shared_ptr<std::fstream>, const std::string &conf) override;
		std::shared_ptr<network::client> create_client(const std::string &conf) override;
		void update() override;
	};

	asio_manager manager;
}
