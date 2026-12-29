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
- RadioLib 7.x. Version 8 is not supported.
- [CircularBuffer](https://github.com/rlogiacco/CircularBuffer) 1.4.0.

To install, clone this repository in the `libraries` folder of Arduino.

## Sender

```cpp
#include "RadioLib.h"
#include "RadioLibManager.h"

SX1262 radio = new Module(SS, DIO0, RST_LoRa, BUSY_LoRa); // pins of the Heltec Wireless Stick V3
RadioLibManager<SX1262> manager(radio, 1);                // this device has address 1

void setup() {
    Serial.begin(115200);

    // frequency, bandwidth, spreading factor, coding rate, sync word, power, preamble length
    int16_t status = radio.begin(869.525, 125.0, 7, 5, RADIOLIB_SX126X_SYNC_WORD_PRIVATE, 14, 8);
    Serial.println(status);
}

void loop() {
    float temperature = 21.5;

    // send to address 0, ask for the acknowledgment and wait up to 1000 ms for it
    int16_t retcode = manager.send((uint8_t*)&temperature, sizeof(temperature), 0, true, 1000, 1);

    // RADIOLIB_ERR_NONE (0) if the packet has been acknowledged
    Serial.println(retcode);

    delay(60000);
}
```

## Receiver

```cpp
#include "RadioLib.h"
#include "RadioLibManager.h"

SX1262 radio = new Module(SS, DIO0, RST_LoRa, BUSY_LoRa);
RadioLibManager<SX1262> manager(radio, 0); // this device has address 0

// called once for each new packet
void print_packet(Packet_t& packet) {
    // never trust the length: the packet comes from the air
    float temperature;
    if (packet.length != sizeof(temperature))
        return;

    memcpy(&temperature, packet.payload, sizeof(temperature));

    Serial.print("from ");          Serial.print(packet.header.src_address);
    Serial.print(", temperature "); Serial.print(temperature);
    Serial.print(", rssi ");        Serial.println(packet.rssi);
}

void setup() {
    Serial.begin(115200);
    radio.begin(869.525, 125.0, 7, 5, RADIOLIB_SX126X_SYNC_WORD_PRIVATE, 14, 8);
}

void loop() {
    // only returns if the radio gives an error: then loop() starts it again
    int16_t retcode = manager.recvContinuous(print_packet);
    Serial.println(retcode);
}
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
- The payload is at most 251 bytes: a LoRa packet has 255, and 4 are used by the header and the
  length.
- The receiver remembers the last `HEADER_CACHE_SIZE` packets (5), from all the senders together,
  to recognise duplicates. The packet id goes from 0 to 255 and then starts again, so the cache
  must stay well below 256, or new packets would be taken for duplicates.
- The first packet id is random, so that after a restart of the sender its packets are unlikely to
  be taken for old ones.

## Debugging

Compile with `-DDEBUGRADIO` to print the states of the manager on the serial port.
