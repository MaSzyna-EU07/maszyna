#pragma once

#include <libserialport.h>
#include "input/command.h"
#include "utilities/stringhash.h"
#include "utilities/uartconfig.h"
#include <array>
#include <span>
#include <unordered_map>
class cParser;
class TTrain;

extern const std::array<const char*, 15> uart_baudrates_list;
extern const size_t uart_baudrates_list_num;

class uart_status {
    public:
        std::string port_name = "";
        std::vector<std::string> available_ports = {};
        int selected_port_index = -1;
        int selected_baud_index = -1;
        int active_port_index = -1;
        int active_baud_index = -1;
        int baud = 0;
        bool enabled = false;
        bool is_connected = false;
        bool is_synced = false;
        unsigned long packets_sent = 0;
        unsigned long packets_received = 0;

        void reset_stats();
};

class uart_input
{
public:
// types
    using conf_t = uart_config;

// methods
    uart_input();
    ~uart_input();
    bool
        init() { return recall_bindings(); }
    bool
        recall_bindings();
    void
        poll();
    bool
        is_connected();

private:
// types
    enum class input_type_t
    {
        toggle, // two commands, each mapped to one state; press event on state change
        impulse, // one command; press event when set, release when cleared
        value // one command; press event, value of specified byte passed as param1
    };

    using input_pin_t = std::tuple<std::size_t, input_type_t, user_command, user_command>;
    using inputpin_sequence = std::vector<input_pin_t>;

    // takes the binding from the entry, if it holds one
    void add_binding( cParser &Entry, std::unordered_map<std::string, user_command, string_hash, std::equal_to<>> const &Commands, std::unordered_map<std::string, input_type_t, string_hash, std::equal_to<>> const &Types );
    bool setup_port();
    void close_port();
    // the port is gone: the controller goes by its position again, the power asked for by the device in per cent goes with it
    void releaseController();
    // writes the bytes, waiting no longer than they take at the speed of the port and a while more. returns: how many went, or a negative sp_return
    int write( std::span<std::uint8_t const> Bytes );
    void find_ports();
    // the parts of poll()
    void applySelection( uart_status &Status );
    bool receive();
    void synchronize();
    void postPins( std::array<std::uint8_t, 16> const &Packet ) const;
    void postLevers( std::array<std::uint8_t, 16> const &Packet ) const;
    void sendState( TTrain const &Train );

// members
    sp_port *port = nullptr;
    inputpin_sequence m_inputbindings;
    command_relay relay;
    std::array<std::uint8_t, 16> old_packet; // the data of the last packet, 16 bytes fixed by the protocol
    std::chrono::time_point<std::chrono::high_resolution_clock> last_update;
    std::chrono::time_point<std::chrono::high_resolution_clock> last_setup;
    std::chrono::time_point<std::chrono::high_resolution_clock> last_port_find;
    conf_t conf;
	bool data_pending = false;
    bool error_notified = false;
    bool controller_percent = false; // the device has set the master controller in per cent
    bool output_stalled = false; // the device didn't take what was sent to it: it's tried again after output_wait
    float output_wait { 0.f }; // seconds, doubled with each try in vain, as a try holds the game up
    std::chrono::time_point<std::chrono::high_resolution_clock> last_stall;
    std::uint8_t m_trainstatecab { 0 }; // helper, keeps track of last active cab. 0: front cab, 1: rear cab
};

uart_status &UartStatus();
