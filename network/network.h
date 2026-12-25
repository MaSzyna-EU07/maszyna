#pragma once
#include <memory>
#include <functional>
#include <optional>
#include <queue>
#include <chrono>
#include "network/message.h"
#include "input/command.h"
#include "utilities/transparenthash.h"

namespace network
{
    //m7todo: separate client/server connection class?
    class connection
	{
		friend class server;
		friend class client;

	private:
		const int CATCHUP_PACKETS = 300;

		bool is_client;
		bool reached{false}; // of a client: the server was there and took the connection
		bool answered{false}; // of a client: the server answered its hello

	protected:
		std::shared_ptr<std::istream> backbuffer;
		size_t backbuffer_pos;
		size_t packet_counter;

		void send_complete(std::shared_ptr<std::string> buf);
		void catch_up();

	public:
		std::function<void(const message &msg)> message_handler;

		virtual void connected() = 0;
		virtual void send_message(const message &msg) = 0;
		virtual void send_messages(const std::vector<std::shared_ptr<message>> &messages) = 0;

		explicit connection(bool client = false, size_t counter = 0);
		void set_handler(std::function<void(const message &msg)> handler);

		virtual void disconnect() = 0;

		enum peer_state {
			AWAITING_HELLO,
			CATCHING_UP,
			ACTIVE,
			DEAD
		};
		peer_state state;
		// whether the server takes the commands of the peer: once its hello was answered, until it's dropped
		bool accepted() const {
			return state == CATCHING_UP || state == ACTIVE;
		}
		virtual ~connection() = default;
	};

	class server
	{
	private:
		std::shared_ptr<std::istream> backbuffer;

	protected:
		void handle_message(std::shared_ptr<connection> conn, const message &msg);

		std::vector<std::shared_ptr<connection>> clients;

		command_queue::commands_map client_commands_queue;

	public:
		explicit server(std::shared_ptr<std::istream> buf);
		void push_delta(const frame_info &msg);
		command_queue::commands_map pop_commands();
	};

	class client
	{
	private:
		void count_refusals(connection const &Dropped);

	protected:
		virtual void connect() = 0;
		void handle_message(std::shared_ptr<connection> conn, const message &msg);
		std::shared_ptr<connection> conn;
		size_t resume_frame_counter = 0;
		size_t reconnect_delay = 0;
		int refusals = 0; // the connections in a row the server ended without answering the hello

		const size_t RECONNECT_DELAY_FRAMES = 60;
		const int REFUSALS_TOLD = 3;
		const float MAX_BUFFER_SIZE = 60.0f;
		const float JITTERINESS_MIX = 0.998f;
		const float TARGET_MIN = 2.0f;
		const float TARGET_MIX = 0.98f;
		const float JITTERINESS_MULTIPIER = 2.0f;
		const float CONSUME_MULTIPIER = 0.05f;

		std::queue<frame_info> delta_queue;

		float last_target = 20.0f;
		float jitteriness = 1.0f;
		float consume_counter = 0.0f;

		std::chrono::high_resolution_clock::time_point last_rcv;
		std::chrono::high_resolution_clock::time_point last_frame;
		std::chrono::high_resolution_clock::duration frame_time;

	public:
		void update();
		// whether the server keeps ending the connections of this client, as it does with one of another version. it doesn't tell why
		bool is_refused() const {
			return refusals >= REFUSALS_TOLD;
		}
		std::tuple<double, double, command_queue::commands_map> get_next_delta(int counter);
		void send_commands(command_queue::commands_map const &commands) const;
		int get_frame_counter() const {
			return static_cast<int>(resume_frame_counter);
		}
		int get_awaiting_frames() const {
			return static_cast<int>(delta_queue.size());
		}
		virtual ~client() = default;
	};

	class backend_manager
	{
	public:
		virtual std::shared_ptr<server> create_server(std::shared_ptr<std::fstream>, const std::string &conf) = 0;
		virtual std::shared_ptr<client> create_client(const std::string &conf) = 0;
		virtual void update() = 0;
		virtual ~backend_manager() = default;
	};

    // HACK: static initialization order fiasco fix
//	extern std::unordered_map<std::string, backend_manager*> backend_list;
    using backend_list_t = std::unordered_map<std::string, backend_manager*, transparent_string_hash, std::equal_to<>>;
    backend_list_t& backend_list();
}
