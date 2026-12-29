/*
Receiver: print the temperatures sent by the example Sender, which runs on another board.

You need two boards with a radio of the SX126x family. Load this sketch on one and the example
Sender on the other, then open the serial monitor at 115200 baud.
*/

#include "RadioLib.h"        // driver of the radio chip
#include "RadioLibManager.h" // addresses, acknowledgments and removal of duplicates


// ---- Pins -------------------------------------------------------------------------------------

// The radio is a chip of its own, connected to the processor by some wires. These are the numbers
// of the processor pins at the other end of the wires, for the Heltec Wireless Stick V3. For
// another board, look for them in its schematic or in its documentation
#define RADIO_PIN_SELECT  8 // NSS (or CS): the processor uses it to say "I am talking to you"
#define RADIO_PIN_DIO1   14 // the radio uses it to say "a packet has arrived" or "it has left"
#define RADIO_PIN_RESET  12 // restarts the radio
#define RADIO_PIN_BUSY   13 // the radio uses it to say "wait, I am working"


// ---- Radio settings ---------------------------------------------------------------------------

// They must be the same in Sender and Receiver, except the power: otherwise the two boards do not
// hear each other.
//
// Check which frequencies and powers are allowed in your country, and for how long you can
// transmit. These are for Europe. Your antenna must be made for this frequency
#define FREQUENCY        869.525 // MHz
#define BANDWIDTH        125.0   // kHz. Narrower goes further, but is slower
#define SPREADING_FACTOR 7       // from 7 to 12. Higher goes further, but is slower
#define CODING_RATE      5       // from 5 to 8. Higher resists better to noise, but is slower
#define SYNC_WORD        0x12    // tells networks apart: 0x12 private ones, 0x34 LoRaWAN
#define POWER            14      // dBm, at most 22. More goes further, but uses more battery
#define PREAMBLE_LENGTH  8       // signal that announces a packet. 8 is the usual length


// ---- Addresses --------------------------------------------------------------------------------

// Each device has its own address, from 0 to 15
#define SENDER_ADDRESS   1
#define RECEIVER_ADDRESS 0


// ---- Data -------------------------------------------------------------------------------------

// the type of data that Sender writes in the packet, see there
#define TYPE_TEMPERATURE 1


// ---- Radio and manager ------------------------------------------------------------------------

// the radio chip, an SX1262, driven by RadioLib
SX1262 radio = new Module(RADIO_PIN_SELECT, RADIO_PIN_DIO1, RADIO_PIN_RESET, RADIO_PIN_BUSY);

// the manager, which uses the radio to receive packets. The second argument is the address of this
// device
RadioLibManager<SX1262> manager(radio, RECEIVER_ADDRESS);


// The manager calls this function for each new packet. The packet contains:
//
//   packet.header.src_address  the address of the sender
//   packet.header.userflags    the number chosen by the sender, here the type of data
//   packet.payload             the bytes sent
//   packet.length              how many they are
//   packet.rssi                strength of the signal, in dBm: -50 is strong, -120 is very weak
//   packet.snr                 how much the signal is above the noise, in dB
//
// Keep it short: until it ends, no other packet is handled
void print_packet(Packet_t& packet) {
    float temperature;

    // ignore what we do not expect. The packet comes from the air, and anybody could have sent it
    if (packet.header.userflags != TYPE_TEMPERATURE || packet.length != sizeof(temperature)) {
        Serial.println("Unknown packet");
        return;
    }

    // copy the bytes received into the variable: the opposite of what Sender does
    memcpy(&temperature, packet.payload, sizeof(temperature));

    Serial.print("Device ");
    Serial.print(packet.header.src_address);
    Serial.print(": temperature ");
    Serial.print(temperature);
    Serial.print(", signal ");
    Serial.print(packet.rssi);
    Serial.println(" dBm");
}

void setup() {
    Serial.begin(115200);

    // turn on the radio with the settings above. Without the radio we cannot do anything, so if it
    // does not start print the error and try again. The codes are in the file TypeDef.h of RadioLib
    while (true) {
        int16_t status = radio.begin(FREQUENCY, BANDWIDTH, SPREADING_FACTOR, CODING_RATE,
                                     SYNC_WORD, POWER, PREAMBLE_LENGTH);

        if (status == RADIOLIB_ERR_NONE)
            break;

        Serial.print("The radio does not start, error ");
        Serial.println(status);
        delay(5000);
    }

    Serial.println("The radio is ready");
}

void loop() {
    // Listen, confirm the packets and call print_packet for each new one. This line never ends,
    // unless the radio gives an error. Then print it, and loop() starts again from here
    int16_t error = manager.recvContinuous(print_packet);

    Serial.print("The radio has stopped, error ");
    Serial.println(error);
    delay(1000);
}
