#include "stdafx.h"
#include "network/network.h"
#include "network/message.h"
#include "input/commandrights.h"
#include "utilities/Logs.h"
#include "scene/sn_utils.h"
#include "utilities/Timer.h"
#include "application/application.h"
#include "utilities/globalsession.h"

#include <cmath>
#include <format>
#include <sstream>
#include <utility>

// raised when the numbers of the commands (input/command.h) or the layout of a message change
std::uint32_t const EU07_NETWORK_VERSION = 3;

namespace network {

backend_list_t& backend_list() {
    // HACK: static initialization order fiasco fix
    // NOTE: potential static deinitialization order fiasco
    static backend_list_t backend_list;
    return backend_list;
}

}
namespace {

bool finite(command_data const &Command) {
	return std::isfinite(Command.param1) && std::isfinite(Command.param2) && std::isfinite(Command.time_delta)
	       && std::isfinite(Command.location.x) && std::isfinite(Command.location.y) && std::isfinite(Command.location.z);
}

// takes out the commands which are Wrong, and the recipients left with none. returns their number
template <typename Wrong_> std::size_t remove_commands(command_queue::commands_map &Commands, Wrong_ const &Wrong) {
	std::size_t removed{0};
	for (auto &[recipient, sequence] : Commands)
		removed += std::erase_if(sequence, Wrong);
	std::erase_if(Commands, [](auto const &Entry) { return Entry.second.empty(); });
	return removed;
}

// [bytes] what the commands take in a message
std::size_t size_of(command_queue::commands_map const &Commands) {
	network::request_command message;
	message.commands = Commands;
	std::ostringstream stream;
	message.serialize(stream);
	return stream.str().size();
}

} // namespace

// connection

void network::connection::disconnect() {
	WriteLog("net: peer dropped", logtype::net);
	state = DEAD;
}

void network::connection::set_handler(std::function<void (const message &)> const &handler) {
	message_handler = handler;
}

network::connection::connection(bool client, size_t counter) : is_client(client), packet_counter(counter) {
	state = AWAITING_HELLO;
}

void network::connection::connected()
{
	WriteLog("net: socket connected", logtype::net);

	if (is_client) {
		reached = true;
		client_hello msg;
		msg.version = EU07_NETWORK_VERSION;
		msg.start_packet = static_cast<uint32_t>(packet_counter);
		send_message(msg);
	}
}

void network::connection::catch_up()
{
	backbuffer->seekg(backbuffer_pos);

	std::vector<std::shared_ptr<message>> messages;

	for (int i = 0; i < CATCHUP_PACKETS; i++) {
		if (backbuffer->peek() == EOF) {
			send_messages(messages);
			state = ACTIVE;
			backbuffer->seekg(0, std::ios_base::end);
			return;
		}

		auto msg = deserialize_message(*backbuffer.get());

		if (packet_counter) {
			packet_counter--;
			i--; // GE#707: it would be better to skip frames in chunks
			continue;
		}

		// a damaged record gives nothing to send
		if (msg != nullptr)
			messages.push_back(msg);
	}

	backbuffer_pos = backbuffer->tellg();
	backbuffer->seekg(0, std::ios_base::end);

	send_messages(messages);
}

void network::connection::send_complete(std::shared_ptr<std::string> /*buf*/)
{
	if (!is_client && state == CATCHING_UP) {
		catch_up();
	}
}

// --------------

// server
network::server::server(std::shared_ptr<std::istream> buf) : backbuffer(buf)
{

}

void network::server::push_delta(const frame_info &msg)
{
	for (auto it = clients.begin(); it != clients.end(); ) {
		if ((*it)->state == connection::DEAD) {
			// the handler holds the connection: let go of, the connection dropped is freed
			(*it)->message_handler = nullptr;
			it = clients.erase(it);
			continue;
		}

		if ((*it)->state == connection::ACTIVE)
			(*it)->send_message(msg);

		it++;
	}
}

command_queue::commands_map network::server::pop_commands()
{
	command_queue::commands_map map;
	std::size_t taken{0};
	while (false == client_commands_queue.empty() && taken + client_commands_queue.front().size <= MAX_FRAME_COMMANDS) {
		auto const &next{client_commands_queue.front()};
		taken += next.size;
		waiting_size -= next.size;
		// a second message of the same frame for the same recipient adds to the first, rather than being lost (a key let go)
		add_to_dequemap(map, next.commands);
		client_commands_queue.pop_front();
	}
	if (client_commands_queue.empty())
		passed_over = false;
	return map;
}

void network::server::add_commands(command_queue::commands_map &&Commands)
{
	if (Commands.empty())
		return;
	auto const size{size_of(Commands)};
	if (size > MAX_FRAME_COMMANDS || waiting_size + size > MAX_WAITING_COMMANDS) {
		if (false == std::exchange(passed_over, true))
			WriteLog("net: commands of a client passed over, there are more than the frames can take", logtype::net);
		return;
	}
	waiting_size += size;
	client_commands_queue.emplace_back(std::move(Commands), size);
}

void network::server::handle_message(std::shared_ptr<connection> conn, const message &msg)
{
	// a peer dropped is heard no more, whatever it still sends
	if (conn->state == connection::DEAD)
		return;

	if (msg.type == message::TYPE_MAX)
	{
		conn->disconnect();
		return;
	}

	if (msg.type == message::CLIENT_HELLO) {
		// once: a hello again would start the catching up over
		if (conn->state != connection::AWAITING_HELLO) {
			WriteLog("net: client dropped, it said hello twice", logtype::net);
			conn->disconnect();
			return;
		}
		const auto& cmd = dynamic_cast<const client_hello&>(msg);

		if (cmd.version != EU07_NETWORK_VERSION) {
			WriteLog(std::format("net: client refused, its game has version {} of the network protocol and this one {}: both need the same", cmd.version, EU07_NETWORK_VERSION), logtype::net);
			conn->disconnect();
			return;
		}
		if (!Global.ready_to_load) {
			WriteLog("net: client refused, no scenery is chosen here yet: it will try again", logtype::net);
			conn->disconnect();
			return;
		}

		server_hello reply;
		reply.seed = Global.random_seed;
		reply.timestamp = Global.starting_timestamp;
        reply.config = 0; // TODO: pass bitfield with state of relevant setting switches
        reply.scenario = Global.SceneryFile;
		conn->state = connection::CATCHING_UP;
		conn->backbuffer = backbuffer;
		conn->backbuffer_pos = 0;
		conn->packet_counter = cmd.start_packet;

		conn->send_message(reply);

		WriteLog("net: client accepted", logtype::net);
	}
	else if (msg.type == message::REQUEST_COMMAND) {
		// only the commands of a client accepted (its hello answered). they are passed over before that rather than the peer
		// dropped: a client of an older build sends them ahead of its hello when a key is pressed while it reconnects
		if (false == conn->accepted())
			return;

		auto commands{dynamic_cast<const request_command&>(msg).commands};
		// refused here, before the frame goes out to the clients: no machine runs them
		if (remove_commands(commands, [](command_data const &Command) { return false == finite(Command); }) > 0)
			WriteLog("net: commands of a client passed over, with a parameter which isn't a finite number", logtype::net);
		// so are those which are the host's alone (input/commandrights.h), each told of once for a client: a key held sends many
		remove_commands(commands, [&conn](command_data const &Command) {
			if (command_rights::taken_from_joined(Command.command))
				return false;
			if (conn->refused.insert(Command.command).second)
				WriteLog(std::format("net: command {} of a client passed over, only the host may give it", simulation::Commands_descriptions[static_cast<std::size_t>(Command.command)].name), logtype::net);
			return true;
		});

		add_commands(std::move(commands));
	}
}

// ------------

// a server which isn't there refuses nobody, and one which answered and was lost later didn't refuse
void network::client::count_refusals(connection const &Dropped)
{
	if (false == Dropped.reached || Dropped.answered) {
		refusals = 0;
		return;
	}
	if (is_refused())
		return;
	++refusals;
	if (is_refused())
		// once, not at each try
		WriteLog("net: the server keeps refusing the connection: the games may have different versions, its log tells the reason. trying on", logtype::net);
}

void network::client::update()
{
	if (conn && conn->state == connection::DEAD) {
		count_refusals(*conn);
		// the handler holds the connection: let go of, the connection dropped is freed
		conn->message_handler = nullptr;
		conn.reset();
	}

	if (!conn) {
		if (!reconnect_delay) {
			connect();
			reconnect_delay = RECONNECT_DELAY_FRAMES;
		}
		reconnect_delay--;
	}
}

// client
std::tuple<double, double, command_queue::commands_map> network::client::get_next_delta(int counter)
{
	auto now = std::chrono::high_resolution_clock::now();
	if (counter == 1) {
		frame_time = now - last_frame;
		last_frame = now;
	}

	if (delta_queue.empty()) {
		// buffer underflow
		return std::tuple<double, double,
		        command_queue::commands_map>(0.0, 0.0, command_queue::commands_map());
	}


	float size = static_cast<float>(delta_queue.size()) - consume_counter;
	const auto& entry = delta_queue.front();
	auto mult = static_cast<float>(entry.render_dt / std::chrono::duration_cast<std::chrono::duration<float>>(frame_time).count());

	if (counter == 1 && size < MAX_BUFFER_SIZE * 2.0f) {
		last_target = last_target * TARGET_MIX +
		        (std::min(TARGET_MIN + jitteriness * JITTERINESS_MULTIPIER, MAX_BUFFER_SIZE)) * (1.0f - TARGET_MIX);
		float diff = size - last_target;
		jitteriness = std::max(jitteriness * JITTERINESS_MIX, std::abs(diff));

		float speed = 1.0f + diff * CONSUME_MULTIPIER;

		consume_counter += speed;
	}

	float last_rcv_diff = std::chrono::duration_cast<std::chrono::duration<float>>(now - last_rcv).count();

	if (size > MAX_BUFFER_SIZE || consume_counter > mult || last_rcv_diff > 1.0f) {
		if (consume_counter > mult) {
			consume_counter = std::clamp(consume_counter - mult, -MAX_BUFFER_SIZE, MAX_BUFFER_SIZE);
		}

		// taken before the frame goes from the queue, and its commands with it
		auto frame{std::make_tuple(entry.dt, entry.sync, entry.commands)};
		delta_queue.pop();

		return frame;
	} else {
		// nothing to push
		return std::tuple<double, double,
		        command_queue::commands_map>(0.0, 0.0, command_queue::commands_map());
	}
}

void network::client::send_commands(command_queue::commands_map const &commands) const
{
	// not before the server's hello: sent while the socket still connects, they would go out ahead of the hello of this client
	if (!conn || conn->state != connection::ACTIVE || commands.empty())
		return;
	// eh, maybe queue lost messages

	request_command msg;
	msg.commands = commands;

	conn->send_message(msg);
}

void network::client::handle_message(std::shared_ptr<connection> Connection, const message &msg)
{
	// a connection dropped is heard no more
	if (Connection->state == connection::DEAD)
		return;

	if (msg.type >= message::TYPE_MAX)
	{
		Connection->disconnect();
		return;
	}

	if (msg.type == message::SERVER_HELLO) {
		const auto& cmd = dynamic_cast<const server_hello&>(msg);
		Connection->state = connection::ACTIVE;
		Connection->answered = true;
		refusals = 0;

		if (!Global.ready_to_load) {
			Global.random_seed = cmd.seed;
			Global.random_seed_given = true;
			Global.random_engine.seed(Global.random_seed);
			Global.starting_timestamp = cmd.timestamp;
            // TODO: configure simulation settings according to received cmd.config
            Global.SceneryFile = cmd.scenario;
			Global.ready_to_load = true;
		} else if (Global.random_seed != cmd.seed) {
			ErrorLog("net: seed mismatch", logtype::net);
			Connection->disconnect();
			return;
		}

		WriteLog("net: accept received", logtype::net);
	}

	if (Connection->state != connection::ACTIVE)
		return;

	if (msg.type == message::FRAME_INFO) {
		resume_frame_counter++;

		auto delta = dynamic_cast<const frame_info&>(msg);
		delta_queue.push(delta);
		last_rcv = std::chrono::high_resolution_clock::now();
	}
}

// --------------
