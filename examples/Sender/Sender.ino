/*
Sender: send a temperature to another board every ten seconds, and check that it has arrived.

You need two boards with a radio of the SX126x family. Load this sketch on one and the example
Receiver on the other, then open the serial monitor at 115200 baud.
*/

#include "RadioLib.h"        // driver of the radio chip
#include "RadioLibManager.h" // addresses, acknowledgments and retries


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


// ---- Sending ----------------------------------------------------------------------------------

// ask the receiver to confirm that the packet has arrived
#define WANT_ACK       true

// how long to wait for the confirmation, in milliseconds, before sending the packet again
#define ACK_TIMEOUT_MS 1000

// how many times to send a packet, in total, before giving up
#define MAX_ATTEMPTS   3

// A number from 0 to 15 that travels with the packet. You choose the meaning: here, 1 is for a
// temperature. It is useful when you send different types of data
#define TYPE_TEMPERATURE 1


// ---- Radio and manager ------------------------------------------------------------------------

// the radio chip, an SX1262, driven by RadioLib
SX1262 radio = new Module(RADIO_PIN_SELECT, RADIO_PIN_DIO1, RADIO_PIN_RESET, RADIO_PIN_BUSY);

// the manager, which uses the radio to deliver packets. The second argument is the address of this
// device, the third how many times to send a packet before giving up
RadioLibManager<SX1262> manager(radio, SENDER_ADDRESS, MAX_ATTEMPTS);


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
    // the data to send. It is a fixed number: put here the reading of your sensor
    float temperature = 21.5;

    // The manager sends bytes, whatever they mean. So we give it the place in memory where the
    // number begins, seen as bytes, and how many bytes it takes (4 for a float).
    //
    // This line takes some time: it only ends when the receiver has confirmed, or after the last
    // attempt
    int16_t result = manager.send((uint8_t*)&temperature,
                                  sizeof(temperature),
                                  RECEIVER_ADDRESS,
                                  WANT_ACK,
                                  ACK_TIMEOUT_MS,
                                  TYPE_TEMPERATURE);

    if (result == RADIOLIB_ERR_NONE) {
        Serial.println("Sent, and the receiver has confirmed");
    } else if (result == RADIOLIB_ERR_RX_TIMEOUT) {
        Serial.println("No answer. Is the receiver on?");
    } else {
        Serial.print("Not sent, error ");
        Serial.println(result);
    }

    // the radio is already asleep: the manager puts it to sleep after sending
    delay(10000);
}
