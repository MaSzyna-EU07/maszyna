#include "stdafx.h"
#include "utilities/uart.h"

#include "utilities/Globals.h"
#include "simulation/simulation.h"
#include "vehicle/Train.h"
#include "utilities/parser.h"
#include "utilities/Logs.h"
#include "utilities/utilities.h"
#include "simulation/simulationtime.h"
#include "application/application.h"
#include "physics/vehicle.h"

#include <algorithm>
#include <cstddef>
#include <format>
#include <span>
#include <thread>
#include <utility>

const std::array<const char*, 15> uart_baudrates_list = {
    "300",
    "1200",
    "2400",
    "4800",
    "9600",
    "19200",
    "38400",
    "57600",
    "74880",
    "115200",
    "230400",
    "250000",
    "500000",
    "1000000",
    "2000000"
};

const size_t uart_baudrates_list_num = std::size(uart_baudrates_list);

void uart_status::reset_stats() {
    packets_sent = 0;
    packets_received = 0;
}

uart_status &UartStatus()
{
    static uart_status status;
    return status;
}

uart_input::uart_input()
{
    conf = Global.uart_conf;
    uart_status *status = &UartStatus();

    status->enabled = conf.enable;
    status->port_name = conf.port;
    status->baud = conf.baud;

    const std::string baudStr = std::to_string(status->baud);

    for(int i=0;i<uart_baudrates_list_num;i++) {
        if(baudStr == uart_baudrates_list[i]) {
            status->selected_baud_index = i;
            status->active_port_index = i;
            break;
        }
    }

    old_packet.fill(0);
    last_update = std::chrono::high_resolution_clock::now();
    last_setup = std::chrono::high_resolution_clock::now();

    find_ports();
}

void uart_input::find_ports() {
    uart_status *status = &UartStatus();

    struct sp_port **ports;
    if (sp_list_ports(&ports) == SP_OK) {
        status->available_ports.clear();
        status->active_port_index = -1;
        status->selected_port_index = -1;
        for (int i=0; ports[i]; i++) {
            std::string newport = std::string(sp_get_port_name(ports[i]));
            status->available_ports.emplace_back(newport);
            if(newport == status->port_name) {
                status->active_port_index = i;
                status->selected_port_index = i;
            }
        }
        if(status->selected_port_index > status->available_ports.size()) {
            status->selected_port_index = -1;
        }
        sp_free_port_list(ports);
    } else {
        WriteLog("uart: cannot read serial ports list");
    }
    last_port_find = std::chrono::high_resolution_clock::now();
}

bool uart_input::setup_port()
{
    uart_status *status = &UartStatus();

    if(!port) {
        find_ports();
    }
    close_port();

    last_setup = std::chrono::high_resolution_clock::now();

    if (sp_get_port_by_name(status->port_name.c_str(), &port) != SP_OK) {
        if(!error_notified) {
            status->is_connected = false;
            ErrorLog("uart: cannot find specified port '"+status->port_name+"'");
            find_ports();
        }
        error_notified = true;
        return false;
    }

    if (sp_open(port, (sp_mode)(SP_MODE_READ | SP_MODE_WRITE)) != SP_OK) {
        if(!error_notified) {
            status->is_connected = false;
            ErrorLog("uart: cannot open port '"+status->port_name+"'");
            find_ports();
        }
        error_notified = true;
        sp_free_port(port);
        port = nullptr;
        return false;
    }

	sp_port_config *config{nullptr};
	bool const configured{sp_new_config(&config) == SP_OK &&
		sp_set_config_baudrate(config, status->baud) == SP_OK &&
		sp_set_config_flowcontrol(config, SP_FLOWCONTROL_NONE) == SP_OK &&
		sp_set_config_bits(config, 8) == SP_OK &&
		sp_set_config_stopbits(config, 1) == SP_OK &&
		sp_set_config_parity(config, SP_PARITY_NONE) == SP_OK &&
		sp_set_config(port, config) == SP_OK};
	if (config != nullptr)
		sp_free_config(config);

    if (false == configured) {
        if(!error_notified) {
            status->is_connected = false;
            ErrorLog("uart: cannot set config");
        }
        error_notified = true;
        // left open it couldn't be opened again until the game is closed, not even at a speed it can do
        close_port();
        find_ports();
        return false;
    }

    if (sp_flush(port, SP_BUF_BOTH) != SP_OK) {
        if(!error_notified) {
            status->is_connected = false;
            ErrorLog("uart: cannot flush");
        }
        error_notified = true;
        close_port();
        find_ports();
        return false;
    }

    output_stalled = false;
    output_wait = conf.stallwait;

    if(error_notified || ! status->is_connected) {
        error_notified = false;
        ErrorLog("uart: connected to '"+status->port_name+"'");
        status->reset_stats();
        status->is_connected = true;
        data_pending = false;
    }

    return true;
}

void uart_input::close_port()
{
    if (port == nullptr)
        return;
    sp_close(port);
    sp_free_port(port);
    port = nullptr;
}

void uart_input::releaseController()
{
	if (std::exchange(controller_percent, false) && simulation::Train != nullptr && simulation::Train->Occupied() != nullptr)
		simulation::Train->Occupied()->SetEimicAnalog(0.0);
}

int uart_input::write( std::span<std::uint8_t const> const Bytes )
{
    // ten bits a byte, with those of its start and its end. zero would be to wait for ever, and the game with it
    auto const needed{Bytes.size() * 10 * 1000 / static_cast<std::size_t>(std::max(UartStatus().baud, 1))};
    return static_cast<int>(sp_blocking_write(port, Bytes.data(), Bytes.size(), static_cast<unsigned int>(needed) + 250));
}

uart_input::~uart_input()
{
  if (!port)
    return;

	std::array<std::uint8_t, 52> buffer = { 0 };
	buffer[0] = 0xEF;
	buffer[1] = 0xEF;
	buffer[2] = 0xEF;
	buffer[3] = 0xEF;
	if (false == output_stalled && write(buffer) == static_cast<int>(buffer.size()))
	{
		// until the last bytes are out, but not for ever: sp_drain() alone waits as long as the device doesn't take them
		using namespace std::chrono_literals;
		auto const until{std::chrono::steady_clock::now() + 500ms};
		while (sp_output_waiting(port) > 0 && std::chrono::steady_clock::now() < until)
			std::this_thread::sleep_for(5ms);
		if (sp_output_waiting(port) == 0)
			sp_drain(port);
	}

    close_port();
}

namespace fs = std::filesystem;

// takes the binding of an input pin from its line, if the line holds one, and puts it on the list
void
uart_input::add_binding( cParser &Entry, std::unordered_map<std::string, user_command, string_hash, std::equal_to<>> const &Commands, std::unordered_map<std::string, input_type_t, string_hash, std::equal_to<>> const &Types ) {

    if( false == Entry.getTokens( 2, true, "\n\r\t " ) ) { return; }

    std::size_t bindingpin {};
    std::string bindingtypename {};
    Entry
        >> bindingpin
        >> bindingtypename;

    if( auto const pincount { old_packet.size() * 8 }; bindingpin >= pincount ) {
        // a packet has no such pin
        WriteLog( std::format("Uart binding for input pin {} left out, the pins are 0 to {}", bindingpin, pincount - 1) );
        return;
    }

    auto const typelookup = Types.find( bindingtypename );
    if( typelookup == Types.end() ) {

        WriteLog( std::format("Uart binding for input pin {} specified unknown control type, \"{}\"", bindingpin, bindingtypename) );
        return;
    }

    auto const bindingtype { typelookup->second };
    std::array<user_command, 2> bindingcommands { user_command::none, user_command::none };
    auto const commandcount { ( bindingtype == input_type_t::toggle ? 2 : 1 ) };
    for( int commandidx = 0; commandidx < commandcount; ++commandidx ) {
        // grab command(s) associated with the input pin
        auto const bindingcommandname { Entry.getToken<std::string>() };
        if( true == bindingcommandname.empty() ) {
            // no tokens left, may as well complain then call it a day
            WriteLog( std::format("Uart binding for input pin {} didn't specify associated command(s)", bindingpin) );
            break;
        }
        auto const commandlookup = Commands.find( bindingcommandname );
        if( commandlookup == Commands.end() ) {
            WriteLog( std::format("Uart binding for input pin {} specified unknown command, \"{}\"", bindingpin, bindingcommandname) );
        }
        else {
            bindingcommands[ commandidx ] = commandlookup->second;
        }
    }
    // push the binding on the list
    m_inputbindings.emplace_back( bindingpin, bindingtype, bindingcommands[ 0 ], bindingcommands[ 1 ] );
}

bool
uart_input::recall_bindings() {

    m_inputbindings.clear();
	std::string filePath = "eu07_input-uart.ini";

	if (fs::path appPath = user_config_path("eu07_input-uart.ini"); !appPath.empty() && fs::exists(appPath))
		filePath = appPath.string();
	cParser bindingparser(filePath, cParser::buffer_FILE);
	if (false == bindingparser.ok())
	{
        return false;
    }

    // build helper translation tables
    std::unordered_map<std::string, user_command, string_hash, std::equal_to<>> nametocommandmap;
    std::size_t commandid = 0;
    for( auto const &description : simulation::Commands_descriptions ) {
        nametocommandmap.try_emplace(
            description.name,
            static_cast<user_command>( commandid ) );
        ++commandid;
    }
    std::unordered_map<std::string, input_type_t, string_hash, std::equal_to<>> nametotypemap {
        { "impulse", input_type_t::impulse },
        { "toggle", input_type_t::toggle },
        { "value", input_type_t::value } };

    // NOTE: to simplify things we expect one entry per line, and whole entry in one line
    while( true == bindingparser.getTokens( 1, true, "\n\r" ) ) {

        std::string bindingentry;
        bindingparser >> bindingentry;
        cParser entryparser( bindingentry );

        add_binding( entryparser, nametocommandmap, nametotypemap );
    }

    return true;
}

#define SPLIT_INT16(x) (uint8_t)(x), (uint8_t)((x) >> 8)

namespace {

std::string hexText(std::span<std::uint8_t const> const Bytes)
{
	std::string text;
	for (auto const byte : Bytes)
	{
		text += std::format("{:02X} ", byte);
	}
	return text;
}

float secondsBetween(std::chrono::high_resolution_clock::time_point const Since, std::chrono::high_resolution_clock::time_point const Now)
{
	return std::chrono::duration<float>(Now - Since).count();
}

// the 16 bits of a lever, in the range set for it
double leverPosition(int const Raw, float const Min, float const Max)
{
	auto const raw{static_cast<float>(Raw)};
	auto const range{Max - Min};
	if (false == (std::abs(range) > 0.f))
	{
		// no range set for it (uarttune): at one end or the other, not a number divided by zero
		return raw > Min ? 1.0 : 0.0;
	}
	return (raw - Min) / range;
}

// the reading from none to the end of its scale, and no more than the 16 bits sent
std::uint16_t withinScale(float const Reading, float const End)
{
	if (false == (Reading > 0.f))
	{
		// below the scale, or no number at all, with none set for it (uarttune)
		return 0;
	}
	return static_cast<std::uint16_t>(std::clamp(Reading, 0.f, std::clamp(End, 0.f, 65535.f)));
}

// the reading of a meter which shows Units at the Max
std::uint16_t meterReading(float const Value, float const Max, float const Units)
{
	return withinScale(Value / Max * Units, Units);
}

int joined(std::uint8_t const Low, std::uint8_t const High)
{
	return Low | High << 8;
}

} // namespace

void uart_input::poll()
{
	uart_status *status = &UartStatus();
	auto const now = std::chrono::high_resolution_clock::now();

	applySelection(*status);

	if (secondsBetween(last_port_find, now) > (port ? 5.0 : 1.0))
	{
		find_ports();
	}

	if (!status->enabled)
	{
		close_port();
		releaseController();
		status->is_connected = false;
		return;
	}

	if (secondsBetween(last_update, now) < conf.updatetime)
		return;
	last_update = now;

	if (!port)
	{
		/* if connection error occurred, slow down reconnection tries */
		if (false == error_notified || secondsBetween(last_setup, now) >= 1.0)
		{
			setup_port();
		}
		if (!port)
			releaseController();
		return;
	}

	auto const *t = simulation::Train;
	if (!t)
		return;

	auto const waiting{static_cast<int>(sp_input_waiting(port))}; // a byte count or a negative sp_return
	if (waiting < 0)
	{
		setup_port();
		return;
	}
	if (waiting >= 20 && false == receive())
	{
		return;
	}

	bool const held{output_stalled && secondsBetween(last_stall, now) < output_wait};
	if (!data_pending && !held && sp_output_waiting(port) == 0)
	{
		sendState(*t);
	}
}

// takes over the speed and the port chosen in the settings of the game
void uart_input::applySelection(uart_status &Status)
{
	/* handle baud change */
	if (Status.active_baud_index != Status.selected_baud_index)
	{
		Status.baud = static_cast<int>(std::stoul(uart_baudrates_list[Status.selected_baud_index]));
		Status.active_baud_index = Status.selected_baud_index;
		Status.reset_stats();
		Status.is_connected = false;
		setup_port();
	}

	/* handle port change */
	if (!Status.available_ports.empty() && Status.selected_port_index >= 0 && Status.active_port_index != Status.selected_port_index)
	{
		Status.port_name = Status.available_ports[Status.selected_port_index];
		Status.active_port_index = Status.selected_port_index;
		Status.reset_stats();
		Status.is_connected = false;
		setup_port();
	}
}

// takes a packet waiting at the port. returns: false if there was none to take and the poll is over
bool uart_input::receive()
{
	std::array<uint8_t, 20> received; // a packet of the device: 4 bytes of synchronization and 16 of data, fixed by the protocol
	if (sp_blocking_read(port, received.data(), received.size(), 0) < 0)
	{
		setup_port();
		return false;
	}

	UartStatus().is_synced = std::ranges::all_of(std::span{received}.first<4>(), [](std::uint8_t const Byte) { return Byte == 0xEF; });
	if (conf.debug)
		WriteLog(UartStatus().is_synced ? "uart: sync ok" : "uart: bad sync");
	if (false == UartStatus().is_synced)
	{
		synchronize();
		return false;
	}

	std::array<uint8_t, 16> buffer;
	std::ranges::copy(std::span{received}.last<16>(), buffer.begin());
	UartStatus().packets_received++;

	if (conf.debug)
	{
		WriteLog("uart: rx: " + hexText(buffer));
	}

	data_pending = false;

	postPins(buffer);
	postLevers(buffer);
	controller_percent = conf.mainenable && conf.mainpercentage;

	old_packet = buffer;
	return true;
}

// looks for the preamble of the next packet, and skips that packet
void uart_input::synchronize()
{
	int sync_cnt = 0;
	int sync_fail = 0;
	unsigned char sc = 0;
	while (sync_fail < 60)
	{
		auto const count{static_cast<int>(sp_blocking_read(port, &sc, 1, 10))};
		if (count < 0)
		{
			setup_port();
			return;
		}
		if (count == 0)
		{
			// no byte came in the time: the one before isn't to be counted again
			sync_fail++;
			continue;
		}
		if (conf.debug)
			WriteLog(std::format("uart: read byte: {}", (int)sc));
		if (sc == 0xEF)
			sync_cnt++;
		else
		{
			sync_cnt = 0;
			sync_fail++;
		}
		if (sync_cnt == 4)
		{
			if (conf.debug)
				WriteLog("uart: synced, skipping one packet..");
			if (std::array<uint8_t, 16> skipped; sp_blocking_read(port, skipped.data(), skipped.size(), 500) < 0)
			{
				setup_port();
				return;
			}
			data_pending = false;
			return;
		}
	}
	if (conf.debug)
		WriteLog("uart: tired of trying");
}

// the commands of the pins which changed since the packet before
void uart_input::postPins(std::array<std::uint8_t, 16> const &Packet) const
{
	for (auto const &[pin, type, command1, command2] : m_inputbindings)
	{
		auto const byte{pin / 8};
		auto const mask{std::byte{1} << (pin % 8)};

		bool const state{(std::byte{Packet[byte]} & mask) != std::byte{0}};
		if (bool const before{(std::byte{old_packet[byte]} & mask) != std::byte{0}}; before == state)
		{
			continue;
		}

		auto const action{type != input_type_t::impulse || state ? GLFW_PRESS : GLFW_RELEASE};
		auto const command{type != input_type_t::toggle || state ? command1 : command2};

		if (command == user_command::none)
		{
			// none given in the binding, or an unknown one
			continue;
		}

		relay.post(command, 0, 0, action, 0);
	}
}

// the commands of the levers, those enabled
void uart_input::postLevers(std::array<std::uint8_t, 16> const &Packet) const
{
	auto const post{[this](user_command const Command, double const Value) { relay.post(Command, Value, 0, GLFW_PRESS, 0); }};
	using enum user_command;

	if (conf.mainenable && false == conf.mainpercentage)
	{
		// old method for direct positions of the master controller
		post(mastercontrollerset, Packet[6]);
	}
	else if (conf.mainenable)
	{
		auto const desiredpercent{std::min(Packet[6] * 0.01, 1.0)};
		post(mastercontrollerset, desiredpercent > 0.01 ? 1 + (simulation::Train->Occupied()->MainCtrlPosNo - 1) * desiredpercent : Packet[6]);
		simulation::Train->Occupied()->SetEimicAnalog(desiredpercent);
	}
	if (conf.scndenable)
	{
		post(secondcontrollerset, static_cast<int8_t>(Packet[7]));
	}
	if (conf.trainenable)
	{
		post(trainbrakeset, leverPosition(joined(Packet[8], Packet[9]), conf.mainbrakemin, conf.mainbrakemax));
	}
	if (conf.localenable)
	{
		post(independentbrakeset, leverPosition(joined(Packet[10], Packet[11]), conf.localbrakemin, conf.localbrakemax));
	}
	if (conf.radiochannelenable)
	{
		post(radiochannelset, std::to_integer<int>(std::byte{Packet[12]} & std::byte{0xF}));
	}
	if (conf.radiovolumeenable)
	{
		auto const requested{std::to_integer<int>(std::byte{Packet[12]} >> 4)};
		post(radiovolumeset, requested == 0xF ? 1.0 : requested * (1.0 / 15.0));
	}
	if (conf.dynamicenable)
	{
		// 8 bits only
		post(dynamicbrakecontrollerset, leverPosition(Packet[13], conf.dynamicbrakemin, conf.dynamicbrakemax));
	}
}

// sends the state of the train: the lamps, the meters and the clock of the cab
void uart_input::sendState(TTrain const &Train)
{
	auto const trainstate = Train.get_state();

	SYSTEMTIME const time = simulation::Time.data();
	uint16_t const tacho = Global.iPause ? 0 : withinScale(trainstate.velocity * conf.tachoscale, 65535.f);
	auto tank_press = meterReading(trainstate.reservoir_pressure * 0.1f, conf.tankmax, conf.tankuart);
	auto pipe_press = meterReading(trainstate.pipe_pressure * 0.1f, conf.pipemax, conf.pipeuart);
	auto brake_press = meterReading(trainstate.brake_pressure * 0.1f, conf.brakemax, conf.brakeuart);
	auto pantograph_press = meterReading(trainstate.pantograph_pressure * 0.1f, conf.pantographmax, conf.pantographuart);
	auto hv_voltage = meterReading(trainstate.hv_voltage, conf.hvmax, conf.hvuart);
	auto current1 = meterReading(trainstate.hv_current[0], conf.currentmax, conf.currentuart);
	auto current2 = meterReading(trainstate.hv_current[1], conf.currentmax, conf.currentuart);
	auto current3 = meterReading(trainstate.hv_current[2], conf.currentmax, conf.currentuart);
	auto odometer = static_cast<uint32_t>(trainstate.distance * 10000.0);
	auto lv_voltage = meterReading(trainstate.lv_voltage, conf.lvmax, conf.lvuart);
	if( trainstate.cab > 0 ) {
		// NOTE: moving from a cab to engine room doesn't change cab indicator
		m_trainstatecab = trainstate.cab - 1;
	}

	std::array<uint8_t, 52> buffer {
		//preamble
		0xEF, 0xEF, 0xEF, 0xEF,
		//byte 0-1 (counting without preamble)
		SPLIT_INT16(tacho),
		//byte 2
		std::to_integer<uint8_t>(
			std::byte{ trainstate.epbrake_enabled } << 0
		  | std::byte{ trainstate.ventilator_overload } << 1
		  | std::byte{ trainstate.motor_overload_threshold } << 2
		  | std::byte{ trainstate.emergencybrake } << 3
		  | std::byte{ trainstate.lockpipe } << 4
		  | std::byte{ trainstate.dir_forward } << 5
		  | std::byte{ trainstate.dir_backward } << 6),
		//byte 3
		std::to_integer<uint8_t>(
			std::byte{ trainstate.coupled_hv_voltage_relays } << 0
		  | std::byte{ trainstate.doorleftallowed } << 1
		  | std::byte{ trainstate.doorleftopened } << 2
		  | std::byte{ trainstate.doorrightallowed } << 3
		  | std::byte{ trainstate.doorrightopened } << 4
		  | std::byte{ trainstate.doorstepallowed } << 5
		  | std::byte{ trainstate.battery } << 6
		  | std::byte{ trainstate.radiomessageindicator } << 7),
		//byte 4
		std::to_integer<uint8_t>(
			std::byte{ trainstate.train_heating } << 0
		  | std::byte{ trainstate.motor_resistors } << 1
		  | std::byte{ trainstate.wheelslip } << 2
		  | std::byte{ trainstate.alerter } << 6
		  | std::byte{ trainstate.shp } << 7),
		//byte 5
		std::to_integer<uint8_t>(
			std::byte{ trainstate.motor_connectors } << 0
		  | std::byte{ trainstate.converter_overload } << 2
		  | std::byte{ trainstate.ground_relay } << 3
		  | std::byte{ trainstate.motor_overload } << 4
		  | std::byte{ trainstate.line_breaker } << 5
		  | std::byte{ trainstate.compressor_overload } << 6),
		//byte 6
		std::to_integer<uint8_t>(
			std::byte{ m_trainstatecab } << 2
		  | std::byte{ trainstate.recorder_braking } << 3
		  | std::byte{ trainstate.recorder_power } << 4
		  | std::byte{ trainstate.radio_stop } << 5
		  | std::byte{ trainstate.springbrake_active } << 6
		  | std::byte{ trainstate.alerter_sound } << 7),
		//byte 7-8
		SPLIT_INT16(brake_press),
		//byte 9-10
		SPLIT_INT16(pipe_press),
		//byte 11-12
		SPLIT_INT16(tank_press),
		//byte 13-14
		SPLIT_INT16(hv_voltage),
		//byte 15-16
		SPLIT_INT16(current1),
		//byte 17-18
		SPLIT_INT16(current2),
		//byte 19-20
		SPLIT_INT16(current3),
		//byte 21-22
		SPLIT_INT16((time.wYear - 1) * 12 + time.wMonth - 1),
		//byte 23-24
		SPLIT_INT16((time.wDay - 1) * 1440 + time.wHour * 60 + time.wMinute),
		//byte 25-26
		SPLIT_INT16(time.wSecond * 1000 + time.wMilliseconds),
		//byte 27-30
		SPLIT_INT16((uint16_t)odometer), SPLIT_INT16((uint16_t)(odometer >> 16)),
		//byte 31-32
		SPLIT_INT16(lv_voltage),
		//byte 33
		(uint8_t)trainstate.radio_channel,
		//byte 34-35
		SPLIT_INT16(pantograph_press),
		//byte 36-47
		0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
	};

	if (conf.debug)
	{
		WriteLog("uart: tx: " + hexText(buffer));
	}

	auto const sent{write(buffer)};
	if (sent < 0)
	{
		setup_port();
		return;
	}
	if (sent < static_cast<int>(buffer.size()))
	{
		// what it does is still taken, but each state sent would hold the game up again: it's tried less and less often
		if (output_stalled)
		{
			output_wait *= 2.f;
		}
		else
		{
			ErrorLog("uart: '" + UartStatus().port_name + "' doesn't take the state of the train, it's tried again from time to time");
		}
		output_stalled = true;
		last_stall = std::chrono::high_resolution_clock::now();
		sp_flush(port, SP_BUF_OUTPUT);
		return;
	}
	if (output_stalled)
	{
		WriteLog("uart: '" + UartStatus().port_name + "' takes the state of the train again");
		output_stalled = false;
		output_wait = conf.stallwait;
	}
	UartStatus().packets_sent++;

	data_pending = true;
}

bool uart_input::is_connected() {
    return port != nullptr;
}
