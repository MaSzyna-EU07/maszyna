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
- Up to 16 clients, 256 subscriptions of each and 16 KB in a packet.

## Values

They are written as in SimRail's MQTT, so a device or a program made for it needs only other topics:

| Direction | Format |
|---|---|
| from the simulator | a byte of the kind, then the value: `0x01` and a 32-bit float, the lowest byte first (5 bytes together), or `0x02` and a text in UTF-8 |
| to the simulator | a 32-bit float, the lowest byte first (4 bytes), without the byte of the kind |

The simulator sends a value when it changes, up to 20 times a second and rounded to a thousandth. The last ones are kept: a new
subscription gets them at once. An empty message says that the value is no longer there, for example a lever that the new vehicle
doesn't have, or the high voltage of a diesel.

## Topics

The names of the commands are those of `eu07_input-keyboard.ini`, and they mean the same in every vehicle.

| Topic | Direction | Meaning |
|---|---|---|
| `command/<name>` | to | a command, see below |
| `state/<name>` | from | the state of the train and the clock, the names in `hardware/registry/state_registry.cpp`: `velocity` (km/h), `pipe_pressure` (bar), `shp`, `alerter`, `line_breaker` and so on; 1 is on, 0 is off |
| `vehicle/name` | from | the name of the vehicle in the scenery (text) |
| `vehicle/type` | from | its type (text), the name of its `.fiz` |
| `lever/<name>/low`, `/high` | from | the range of a lever of its cab |
| `lever/<name>/steps` | from | 1 when the lever has whole positions |
| `lever/<name>/position` | from | where it stands, from `low` to `high`, whoever moved it |
| `lever/<name>/value` | from | the value that sets it there, for `command/<name>` |
| `lever/mastercontrollerset/nopower` | from | the last position of the controller without power |

`<name>` of a lever is that of the command which sets it. The `reverser` has no such command: use `command/reverserforward`,
`command/reverserneutral` and `command/reverserbackward`, or `command/reverserincrease` and `command/reverserdecrease`.

### Commands

**A lever takes its position:**

| Command | Value |
|---|---|
| `mastercontrollerset`, `secondcontrollerset` | the position, from 0 |
| `jointcontrollerset` | under 0.5 brakes, 0 the most; over 0.5 drives, 1 the most |
| `trainbrakeset`, `independentbrakeset`, `dynamicbrakecontrollerset` | 0 to 1, over the range of the lever |
| `genericset0` to `genericset29` | 0 to 1, the universal controls of the cab |
| `radiochannelset` | 1 to 15 |
| `radiovolumeset`, `fmradiovolumeset` | 0 to 1 |
| `fmradiotuneset` | MHz |
| `wiper1reducerset` to `wiper4reducerset` | the position |

**Any other command is a button:** more than 0.5 presses it, less lets it go. Send both: the horn sounds as long as it is held. A command
such as `pantographraisefront` acts when it's pressed.

What the simulator can't use (an unknown command, a value that isn't 4 bytes long or is out of the range) is left out, and the log
says so once for each topic.

## When a connection ends

However it ends (the client says goodbye, crashes, or is silent for one and a half times its keep-alive), the simulator:

- lets go of the buttons the client held;
- takes the power off, if the client had set a controller (`mastercontrollerset`, `secondcontrollerset`, `jointcontrollerset`) and the
  controller gives power. A controller that brakes and the brakes stay as they were.

A client of its own machine that crashes is noticed at once. Set a keep-alive of a few seconds for one that hangs.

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
client.publish("command/hornlowactivate", struct.pack("<f", 1))
time.sleep(1)
client.publish("command/hornlowactivate", struct.pack("<f", 0))
time.sleep(5)
```

The code is in `hardware/mqtt/`, the tests in `tests/engine/test_mqtt.cpp`.
