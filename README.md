# RadioLibManager

Arduino library for addressed and acknowledged packets over LoRa, built on
[RadioLib](https://github.com/jgromes/RadioLib). It suits a small star network: battery-powered
nodes that send readings to one gateway.

RadioLib sends and receives bytes. RadioLibManager adds:

- **addresses**: each device only handles the packets sent to it;
- **acknowledgments and retries**: the sender knows whether the packet has arrived, and tries
  again if it has not;
- **removal of duplicates**: a packet sent twice because its acknowledgment was lost is handled
  only once;
- **channel activity detection**: the sender waits while another device is transmitting;
- **sleep**: the radio is asleep between one `send()` and the next.

There is no encryption and no authentication: anyone in range can read or forge the packets.

## Requirements

- A radio of the SX126x family (SX1261, SX1262, SX1268).
- RadioLib 7, from version 7.8.1. Version 8 is not supported.
- [CircularBuffer](https://github.com/rlogiacco/CircularBuffer) 1.4.0.

To install, clone this repository in the `libraries` folder of Arduino.

## Examples

Start from the two complete sketches, with every setting explained. In the Arduino IDE they are under
File > Examples > RadioLibManager:

- [Sender](examples/Sender/Sender.ino) sends a temperature every ten seconds and checks that it has
  arrived;
- [Receiver](examples/Receiver/Receiver.ino) prints it, on another board.

They are written for the Heltec Wireless Stick V3: for another board, change the four pin numbers.
In short, once the radio has been started with RadioLib:

```cpp
RadioLibManager<SX1262> manager(radio, 1); // 1 is the address of this device

// sender: deliver a number to device 0, waiting up to 1000 ms for the acknowledgment
int16_t result = manager.send((uint8_t*)&temperature, sizeof(temperature), 0, true, 1000, 1);

// receiver: call print_packet for each new packet
manager.recvContinuous(print_packet);
```

The radio settings must be the same on both sides. Check which frequencies, powers and duty cycles
are allowed in your country.

## Functions

**`RadioLibManager<RADIO>(radio, address, max_retries = 3, detect_channel_activity = true)`**

`max_retries` is the total number of attempts, including the first one.

**`send(data, length, to, confirmed, ack_timeout_ms, userflags, rssi = NULL, snr = NULL)`**

Sends a packet and puts the radio to sleep. It blocks until the end. If `confirmed` is true it
waits for the acknowledgment, and `rssi` and `snr` receive the signal strength and quality of the
acknowledgment. `userflags` is a number from 0 to 15 that the receiver finds in the header, for
example to tell different types of data apart. It returns:

| Code | Meaning |
|---|---|
| `RADIOLIB_ERR_NONE` | acknowledged, or just transmitted if `confirmed` is false |
| `RADIOLIB_ERR_RX_TIMEOUT` | no acknowledgment after all the attempts |
| `RADIOLIB_ERR_CRC_MISMATCH` | the last attempt was answered by a corrupted packet |
| other | error of the radio, see `TypeDef.h` in RadioLib |

**`recvContinuous(callback, ack_delay_ms = 10)`**

Listens forever, sends the acknowledgments and calls `callback` for each new packet. It only
returns if the radio gives an error. While `callback` runs no other packet is handled, so keep it
short: for slow work, such as the network, put the packet in a queue and handle it elsewhere.

## Limits

- Addresses go from 0 to 15.
- There can be only one radio for each program.
- The payload is at most 251 bytes: a LoRa packet has 255, and 4 are used by the header and the
  length.
- The receiver remembers the last `HEADER_CACHE_SIZE` packets (5), from all the senders together,
  to recognise duplicates. The packet id goes from 0 to 255 and then starts again, so the cache
  must stay well below 256, or new packets would be taken for duplicates.
- The first packet id is random, so that after a restart of the sender its packets are unlikely to
  be taken for old ones.

## Debugging

Compile with `-DDEBUGRADIO` to print the states of the manager on the serial port.

## License

MIT, see [LICENSE](LICENSE).
