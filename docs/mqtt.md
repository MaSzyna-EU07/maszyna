# MQTT

While driving, the simulator can be an MQTT broker. A control desk, or a program between a desk and the simulator, connects to it,
sets the levers and buttons by name and reads the state of the train. It is off by default. Turn it on in `eu07.ini`:

```
mqtt.enable yes
```

The log then says `mqtt: listening on 127.0.0.1:1883`. The port is `mqtt.port`.

## Connection

- MQTT 3.1.1 or 5, on `127.0.0.1` only: programs on other machines can't connect.
- The broker opens once the player is in a vehicle and closes with the simulator. It isn't there while a scenery loads or in
  the menu, so a client has to keep trying.
- There is no user name or password. What a client gives is ignored, and so is its will.
- A client connecting with the identifier of another one takes its place. The session ends with the connection: subscribe again
  after connecting.
- Messages to the simulator may have QoS 0, 1 or 2. Those from it have QoS 0.
- The broker doesn't pass messages from one client to another.
- Up to 16 clients, 256 subscriptions of each and 16 KB in a packet. A client which sends faster than the simulator takes it (more
  than 256 KB waiting), or doesn't read what it's sent (1 MB), loses its connection.
- The port is open while the player drives. In the editor it's closed and the clients are let go.
- When another program has the port, SimRail or another broker for example, the log says so and the simulator tries again every 5
  seconds. `mqtt.port` sets another one.

## Values

A value is a byte of its kind, then the value itself, the same in both directions:

| Kind | Value |
|---|---|
| `0x01` | a 32-bit float, the lowest byte first (5 bytes together) |
| `0x02` | a text in UTF-8 |
| `0x03` | a boolean, one byte: 1 is on, 0 is off (2 bytes together) |
| `0x04` | a signed 32-bit whole number, the lowest byte first (5 bytes together) |

Each topic has one type, which `request_topics` gives. Those of `command/` and `state/` are in
[hardware-symbols.md](hardware-symbols.md) too; those of the others are in the table below, a float where it names none.
The commands take `0x01` only, the buttons too, and `request_topics` a text. A number written as text, such as `0.75`, is left out.

SimRail's MQTT sends its values this way too, but only as the first two kinds, and takes them without the byte of the kind. A device or a program made for it needs that
byte put before what it sends, and other topics.

The simulator sends a value when it changes, up to 20 times a second and a float rounded to a thousandth
(but for `lever/<name>/value`, which sets the very same position when it is sent back). The last ones are kept: a new
subscription gets them at once. An empty message says that the value is no longer there, for example a lever that the new vehicle
doesn't have, or the high voltage of a diesel.

## Topics

The names of the commands are those of `eu07_input-keyboard.ini`, and they mean the same in every vehicle. All the commands and states,
with their types, units and ranges, are in [hardware-symbols.md](hardware-symbols.md).

| Topic | Direction | Meaning |
|---|---|---|
| `command/<name>` | to | a command, see below |
| `state/<name>` | from | the state of the train and the clock, such as `velocity` (km/h), `pipe_pressure` (bar), `shp`, `alerter`, `line_breaker` |
| `interface/version` | from | 1 (whole number), of these topics and what they carry; it grows when one is removed, renamed or carries something else |
| `vehicle/session` | from | a whole number that grows whenever the player is in another vehicle or cab, see below |
| `vehicle/name` | from | the name of the vehicle in the scenery (text) |
| `vehicle/type` | from | its type (text), the name of its `.fiz` |
| `lever/<name>/low`, `/high` | from | the range of a lever of its cab |
| `lever/<name>/steps` | from | boolean, whether the lever has whole positions |
| `lever/<name>/position` | from | where it stands, from `low` to `high`, whoever moved it |
| `lever/<name>/value` | from | the value that sets it there, for `command/<name>` |
| `lever/mastercontrollerset/nopower` | from | the last position of the controller without power |
| `lever/mastercontrollerset/emergency`, `lever/jointcontrollerset/emergency`, `lever/independentbrakeset/emergency` | from | the end of the lever which is the emergency brake, only where it has one, see below |
| `lever/trainbrakeset/charging`, `/running`, `/braking`, `/full`, `/emergency` | from | the positions of the driver's brake valve, see below |

`<name>` of a lever is that of the command which sets it. The `reverser` has no such command: use `command/reverserforward`,
`command/reverserneutral` and `command/reverserbackward`, or `command/reverserincrease` and `command/reverserdecrease`.

The positions of the brake valve are between `low` and `high`, like `position`, so a lever with a motor can put its clicks there. The
value which sets one is `(position - low) / (high - low)`. `braking` is the first position which brakes, or the one which holds the brake
in a valve that brakes by time, as those of the modern units do: one of those stands at each whole number of its range, so what lies
between the positions named is one too. A position a valve doesn't have is given as one of the others.

Where the end of a controller is the emergency brake, as on the Impuls (`jointcontrollerset`, -10) and the Elf
(`mastercontrollerset`, 0), the full service brake is the position next to it: on the Impuls that is -9, the value 0.05. A lever which
sends the end of its range for full braking brakes such a unit in emergency.

After an emergency brake the brake pipe of such a unit stays locked (`state/lockpipe`). It takes the button which unlocks it, held while
the pipe is charged: one of `universalbrakebutton1` to `universalbrakebutton3`, the first one on the Impuls and the Elf.

The simulator doesn't tell which positions spring back, as it doesn't know it for most vehicles: a desk has to know that by
`vehicle/type`.

`vehicle/session` tells a desk that its levers belong to another cab now, so that it can hold its power back until its lever was at
zero. It comes before the other values of the new cab. Only the order in which a new subscription gets the values kept is not
fixed. Compare it with the last one: it may grow by more than one, as on the way through the engine room. It starts anew with each
run of the simulator, so hold the power back after each connection too.

A value which is the same in the new cab isn't sent again: a desk keeps what it was told, and doesn't put its lamps out for a new
session.

The simulator holds the power back by itself as well: after a connection, and after each change of the cab, it takes no position of a controller
which gives power until the client has sent one without (`mastercontrollerset` up to `nopower`, or `jointcontrollerset` below its first position over 0). Power sent
for a cab the player has left by the time the train comes to it is left out.

More of `state/`:

| Topic | Meaning |
|---|---|
| `state/pantograph_front`, `state/pantograph_rear` | on: raised, or on its way up |
| `state/headlight_left`, `_upper`, `_right`, `state/redmarker_left`, `_right` | the lights switched on at the end of the driver's cab |
| `state/headlight_rear_left`, `_rear_upper`, `_rear_right`, `state/redmarker_rear_left`, `_rear_right` | those of the other end, left and right as in the names of the commands (`headlighttogglerearleft`) |
| `state/lights_position`, `state/dimmer_position` | the selector of the light presets and the one of the dimmed and high beams |
| `state/wiper1_position` to `state/wiper4_position` | the switches of the wipers; all the same where one switch works them all |
| `state/cruise_active`, `state/cruise_speed` | the cruise control, and the speed set (km/h); only in a vehicle with one |
| `state/etcs_level_number` | 0 to 2, 4: NTC, 5: not known |
| `state/etcs_mode_number` | 0: FS, 1: LS, 2: OS, 3: SR, 4: SH, 5: UN, 7: SL, 8: SB, 9: TR, 10: PT, 11: SF, 12: IS, 13: NP, 14: NL, 15: SN |
| `state/etcs_ack_wanted` | on: the ETCS asks for an acknowledgement, given on its screen in the cab |

The ones of the ETCS are there only in a vehicle with it, the pantographs only in an electric one. The numbers of the ETCS are those of
SimRail.

### The list of topics

As in SimRail, a client can ask what there is. Subscribe to `request_topics_response`, then send to `request_topics` the text
(`0x02`) `all`, or the start of the topics wanted, such as `command/head`. The answer is a text (`0x02`) with JSON, about 50 KB for `all`:

```json
[{"topic": "state/velocity", "direction": "from", "type": "float", "unit": "km/h", "min": 0.0, "max": 400.0, "value": 87.5},
 {"topic": "state/shp", "direction": "from", "type": "boolean", "value": false},
 {"topic": "vehicle/name", "direction": "from", "type": "string", "value": "ep07-424"},
 {"topic": "command/mastercontrollerset", "direction": "to", "type": "float", "min": 0.0, "max": 43.0, "button": false},
 {"topic": "command/hornlowactivate", "direction": "to", "type": "float", "button": true}]
```

The answer goes only to the client which asked. The simulator gives one answer in a frame, and one to the same request sent again
before that. At most 8 requests of a client wait.

`type` is `boolean`, `integer`, `float` or `string`. `unit`, `min` and `max` are there only where the topic has them. The range of a
controller is the one of this vehicle, so ask again after a change of `vehicle/session`.

`button` tells the commands that are pressed and let go from those that take a value.

### Commands

**A lever takes its position:**

| Command | Value |
|---|---|
| `mastercontrollerset`, `secondcontrollerset` | the position, from 0 to `lever/<name>/high` |
| `jointcontrollerset` | under 0.5 brakes, 0 the most; over 0.5 drives, 1 the most |
| `trainbrakeset`, `independentbrakeset`, `dynamicbrakecontrollerset` | 0 to 1, over the range of the lever |
| `genericset0` to `genericset29` | 0 to 1, the universal controls of the cab |
| `radiochannelset` | 1 to 10 |
| `radiovolumeset`, `fmradiovolumeset` | 0 to 1 |
| `fmradiotuneset` | 87.5 to 108 MHz |
| `wiper1handleset` to `wiper4handleset`, `wiper1reducerset` to `wiper4reducerset` | 0 to 1 |

**Any other command is a button:** more than 0.5 presses it, less lets it go. Send both: the horn sounds as long as it is held. A command
such as `trainbrakeemergency` acts when it's pressed: the brake stays where it put it. One which is held already isn't pressed again.

An empty message lets a lever go: one with a spring goes back. The simulator does it too when the client leaves.

Which of them work depends on the cab, as with the keyboard. One with a selector of the pantographs takes `pantographselectnext` and
`pantographvalvesupdate`, for example, and not `pantographraisefront`.

These are the commands of what a cab has. Those of the simulator itself (the end of the game, the pause, the weather, the time,
the events, the debug mode), of the camera, of the AI driver and of the couplings aren't offered.

In a pause the commands wait for its end. Of a lever, the simulator takes only the last value sent since the last frame,
or since the last button pressed after it: the controller to zero, the reverser and the controller to power come in that order.

What the simulator can't use (an unknown command, a value that isn't a number of the format above or is out of the range) is left out, and the log
says so once for each topic. The acknowledgement of MQTT (QoS 1 and 2) says only that the message came, not that the lever moved: for
that look at `lever/<name>/position` and `state/`.

## When a connection ends

However it ends (the client says goodbye, crashes, or is silent for one and a half times its keep-alive), the simulator:

- lets go of the buttons and the levers the client held;
- takes the power off, if the client was the last one to give power with one of these: a controller (`mastercontroller...`, `secondcontroller...`,
  `jointcontrollerset`) or the cruise control (`tempomattoggle`), in the vehicle the player is in, and it still gives power, even when the keyboard
  has moved it since. A controller that brakes and the brakes stay as they were.

In a pause this happens once it ends. The client isn't told, as it's gone: when it connects again, its lever may stand at power and the
one of the simulator doesn't. Read `lever/mastercontrollerset/position`, and wait for the lever of the desk to come to zero.

A client of its own machine that crashes is noticed at once. Set a keep-alive of a few seconds for one that hangs; with none the
simulator waits for it forever. Most libraries keep the connection alive on a thread of their own, so a program whose own loop has
stopped looks alive: it has to end the connection by itself. Give each program a client id of its own, as two with the same one take the
connection from each other.

## Example

With [paho-mqtt](https://pypi.org/project/paho-mqtt/):

```python
import struct, time
import paho.mqtt.client as mqtt

def heard(client, data, message):
    if message.payload[:1] == b"\x01":
        print(message.topic, struct.unpack("<f", message.payload[1:])[0])

client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, "example")
client.on_message = heard
client.on_connect = lambda client, *rest: client.subscribe("state/velocity")
client.connect("127.0.0.1", 1883, keepalive=5)
client.loop_start()
client.publish("command/hornlowactivate", b"\x01" + struct.pack("<f", 1))
time.sleep(1)
client.publish("command/hornlowactivate", b"\x01" + struct.pack("<f", 0))
time.sleep(5)
```

The code is in `hardware/mqtt/`, the list of the commands and states in `hardware/registry/`, the tests in `tests/engine/test_mqtt.cpp`.
