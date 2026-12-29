#ifndef _RADIOLIBMANAGER_H
#define _RADIOLIBMANAGER_H

/*
RadioLibManager: addresses, acknowledgments and retries on top of RadioLib

RadioLib gives access to the radio chip: it transmits and receives bytes. The class in this file
uses it to deliver packets from one device to another. There are two functions:

- send()            sends a packet, and tries again until the other device confirms it (the nodes)
- recvContinuous()  listens forever, and confirms the packets it receives (the gateway)

Both are "state machines": a loop in which the manager is always in one state, such as "I am
transmitting" or "I am waiting for the acknowledgment". Each state does one thing and then
chooses the next one.

    send()             CAD --> TRANSMIT --> RECEIVE --> DONE
                        ^                      |
                        +--- no answer --------+        after max_retries attempts: TIMEDOUT

    recvContinuous()   START --> RECEIVE --> CAD --> TRANSMIT --> START --> PROCESS --> RECEIVE
                                             (the acknowledgment)           (the callback)

Compile with -DDEBUGRADIO to print each state on the serial port.

RULE: whoever uses the radio puts it back to sleep. Both functions wake up the radio when they
start and put it to sleep before returning.

Words used below
- ACK: acknowledgment, the short packet with which the receiver says "it has arrived"
- CAD: channel activity detection, listening for a moment to hear if somebody is transmitting
- CRC: a number sent with the packet, from which the receiver knows if some bytes are corrupted
- DIO1: the pin with which the radio tells the processor that something has happened
*/

/*
    Default settings
*/

// How many packets the receiver remembers, from all the senders together, to recognise those
// that arrive twice. See _header_cache, at the end of this file, before changing it
#define HEADER_CACHE_SIZE 5

#include "CircularBuffer.hpp" // list of fixed size: a new item replaces the oldest
#include "RadioLib.h"         // driver of the radio chip
#include "packet.h"           // the packet: header, length and payload

/// @brief what a ::RadioLibManager is doing
typedef enum {
         CAD, ///< listening to hear if another device is transmitting
        DONE, ///< the packet has been sent, and confirmed if we asked for it
        IDLE, ///< nothing to do, send() has not been called yet
       START, ///< turning on the receiver
       ERROR, ///< the radio has given an error: stop and return it
     PROCESS, ///< giving the packet just received to the callback
     RECEIVE, ///< waiting for a packet, or for the acknowledgment
    TIMEDOUT, ///< no acknowledgment after all the attempts
    TRANSMIT  ///< transmitting a packet, or an acknowledgment
} RadioLibManagerState;

// names of the states, to print them. The order must be the same as above
#ifdef DEBUGRADIO
    const char STATEMAP[9][9] = {"CAD",
                                 "DONE",
                                 "IDLE",
                                 "START",
                                 "ERROR",
                                 "PROCESS",
                                 "RECEIVE",
                                 "TIMEDOUT",
                                 "TRANSMIT"};
#endif

/*
   Interrupts: how the radio tells us that it has finished

   When a packet has arrived or has left, the radio raises the pin DIO1. The processor then stops
   what it is doing and calls one of the two functions below, which only sets a flag to true. The
   manager waits for that flag. See interrupts.cpp

   The flags are global, so there can be only one radio for each program
*/

extern volatile bool __rx_flag__;
extern volatile bool __tx_flag__;

void __set_rx_flag__(void);
void __set_tx_flag__(void);

/*
    The RadioLibManager class!

    RADIO is the type of the radio, for example SX1262. It must be of the SX126x family
*/
template <class RADIO>
class RadioLibManager {
    public:
        /// @brief Construct the radio manager
        /// @param radio [IN] a radio object from RadioLib, subclass of PhysicalLayer
        /// @param address [IN] the address of this device, from 0 to 15. Each device
        /// must have a different one
        /// @param max_retries [IN] how many times to send a packet, including the first one,
        /// before giving up (defaults to 3)
        /// @param detect_channel_activity [IN] before transmitting, wait until no other device is
        /// transmitting (defaults to true)
        RadioLibManager(RADIO& radio, uint8_t address, int max_retries = 3, bool detect_channel_activity = true) 
            : _radio(radio) {
                _max_retries = max_retries;
                _detect_channel_activity = detect_channel_activity;
                _address = address;
                _this_packet_id = 0;
                _has_packet_id = false;
                _state = RadioLibManagerState::IDLE;
        }

    public:
        /// @brief Listen forever, and call a function of the user for each new packet.
        ///
        /// Packets for other devices and corrupted packets are ignored. If the sender wants an
        /// acknowledgment, it is sent before calling the function. A packet that arrives twice is
        /// acknowledged twice, but given to the function only once.
        ///
        /// It only returns if the radio gives an error. Call it again to start again.
        /// @param callback [IN] the function to call. It must be quick: until it ends, no other
        /// packet is handled. It must check packet.length, which comes from the air
        /// @param ack_delay_ms [IN] milliseconds to wait before sending the acknowledgment. The
        /// sender needs a moment to go from transmitting to listening: with zero it might miss it
        /// @return the error code of RadioLib
        int16_t recvContinuous(void (*callback)(Packet_t& packet), uint32_t ack_delay_ms=10) {
            // the last packet received
            Packet_t packet;

            // initially no error
            int16_t retcode = RADIOLIB_ERR_NONE;

            // wake up the radio, which is asleep if a previous call has ended with an error
            _radio.standby();

            // first state. This is a local variable, not the member with the same name, which is
            // only used by send()
            RadioLibManagerState _state = RadioLibManagerState::START;

            // true if there is a packet that still has to be given to the callback
            bool has_packet = false;

            while (true) {
                #ifdef DEBUGRADIO
                    Serial.print("RadioLibManager state: "); Serial.println(STATEMAP[_state]);
                #endif
                switch (_state) {
                    // Turn on the receiver. We come here at the beginning, and every time we have
                    // read a packet or transmitted
                    case RadioLibManagerState::START: {
                        // transmitting the ACK turns the receiver off, so turn it on again. No
                        // timeout here: listen for as long as it takes
                        retcode = _startReceive();

                        // If there is a packet, now is the time to process it: the receiver is
                        // already on, so we do not miss a packet that arrives meanwhile. Do it
                        // even if the radio has given an error: we have already sent the
                        // acknowledgment, so the node will not send this packet again
                        if (has_packet == true) {
                            _state = RadioLibManagerState::PROCESS;
                        } else if (retcode != RADIOLIB_ERR_NONE) {
                            _state = RadioLibManagerState::ERROR;
                        } else {
                            _state = RadioLibManagerState::RECEIVE;
                        }

                        break;
                    }

                    // wait for packets
                    case RadioLibManagerState::RECEIVE: {
                        // stop here until a packet arrives. The receiver is on, because we have
                        // been through START
                        retcode = _receiveWait(packet);

                        switch (retcode) {
                            // corrupted packet: ignore it and listen again. We cannot even
                            // trust the address of the sender. If it does not get an ACK, it
                            // will send the packet again
                            case(RADIOLIB_ERR_CRC_MISMATCH): {
                                _state = RadioLibManagerState::START;
                                break;
                            }

                            // good packet
                            case(RADIOLIB_ERR_NONE): {
                                // is it for us? Everybody in range receives every packet
                                if (packet.header.dest_address == _address){
                                    // remember to run the callback, later
                                    has_packet = true;

                                    // Send the ACK first, if the sender wants it: it is awake
                                    // and waiting. Otherwise go to the callback, through START
                                    if (RADIOLIBMANAGER_MSGTYPE(packet.header.sysflags) == RADIOLIBMANAGER_MSG_CONFIRMED) {
                                        _state = _detect_channel_activity == true ? RadioLibManagerState::CAD : RadioLibManagerState::TRANSMIT;
                                    } else {
                                        _state = RadioLibManagerState::START;
                                    }
                                } else {
                                   _state = RadioLibManagerState::START;
                                }
                                break;
                            }

                            // the radio has given an error
                            default: {
                                _state = RadioLibManagerState::ERROR;
                            }
                        }
                        break; // RECEIVE case
                    }

                    // before sending the ACK, wait until nobody is transmitting
                    case RadioLibManagerState::CAD: {
                        switch (_detectChannelActivity()) {
                            // somebody is transmitting: wait and listen again
                            case RADIOLIB_LORA_DETECTED: {
                                delay(100);
                                _state = RadioLibManagerState::CAD;
                                break;
                            }
                            // nobody is transmitting: go on
                            case RADIOLIB_CHANNEL_FREE: {
                                _state = RadioLibManagerState::TRANSMIT;
                                break;
                            }
                            // the detection has failed: transmit anyway
                            default: {// RADIOLIB_ERR_UNKNOWN or other
                                _state = RadioLibManagerState::TRANSMIT;
                                break;
                            }
                        } 
                        break;
                    }

                    // send the acknowledgment
                    case RadioLibManagerState::TRANSMIT: {
                        // give the sender the time to start listening
                        delay(ack_delay_ms);

                        // The ACK goes back to the sender, without data. It carries the id of the
                        // packet received, so the sender knows which one we are confirming
                        Packet_t ackn = make_packet(packet.header.src_address,
                                                   _address,
                                                   RADIOLIBMANAGER_MSG_ACK,
                                                   packet.header.packet_id);

                        // Send it. We do not look at errors: without the ACK the sender will send
                        // the packet again, and we will confirm it then
                        _transmit(ackn);

                        // turn on the receiver again
                        _state = RadioLibManagerState::START;

                        break; // TRANSMIT case
                    }

                    // give the packet to the callback
                    case RadioLibManagerState::PROCESS: {
                        // Only if it is new. If our ACK was lost, the sender has sent again a
                        // packet that we already have. Then store its header, to recognise it if
                        // it comes back
                        if (!_has_seen_packet(packet)) {
                            if (callback != NULL) {
                                callback(packet);
                                _store_packet(packet);
                            }
                        }

                        // done with this packet
                        has_packet = false;

                        // Listen for the next one. The receiver is already on, because we have
                        // been through START, unless the radio has given an error there
                        _state = retcode == RADIOLIB_ERR_NONE ? RadioLibManagerState::RECEIVE : RadioLibManagerState::ERROR;

                        break;
                    } // PROCESS case

                    // the only way out
                    case RadioLibManagerState::ERROR: {
                        _radio.sleep();
                        return retcode;
                    } // ERROR case
                }
            }
        }

        /// @brief Send data to another device, and wait until it has been delivered.
        ///
        /// If confirmed is true, wait for the acknowledgment, and send the packet again if it does
        /// not arrive, up to max_retries times in total. This can take about
        /// max_retries * ack_timeout_ms, more if other devices are transmitting.
        /// @param data [IN] the bytes to send
        /// @param length [IN] how many they are, at most 251
        /// @param to [IN] the address of the receiver
        /// @param confirmed [IN] true to ask for the acknowledgment. If false, the packet is
        /// transmitted once and nobody knows if it has arrived
        /// @param ack_timeout_ms [IN] milliseconds to wait for the acknowledgment at each attempt.
        /// With 0 it waits forever
        /// @param userflags [IN] a number from 0 to 15 that the receiver finds in the header, for
        /// example to know which type of data is inside
        /// @param rssi [OUT] strength of the signal of the acknowledgment, in dBm. Optional
        /// @param snr [OUT] how much the acknowledgment is above the noise, in dB. Optional
        /// @return RADIOLIB_ERR_NONE if the packet has been acknowledged, or just transmitted if
        /// confirmed is false. RADIOLIB_ERR_RX_TIMEOUT if nobody has answered. Other error codes
        /// are in TypeDef.h of RadioLib
        int16_t send(uint8_t* data, uint8_t length, uint8_t to, bool confirmed, uint32_t ack_timeout_ms, uint8_t userflags, int* rssi=NULL, int* snr=NULL) {

            // wake up the radio, because we put it to sleep at the end of the previous call.
            // Without this, RadioLib cannot talk to it and the first attempt is lost
            _radio.standby();

            // The first time, start from a random packet id. If we always started from 0, after a
            // restart the receiver could take our packets for ones it has already seen, and drop
            // them. The number comes from the radio noise, so it is different at every start. We
            // do it here and not in the constructor because the radio must have been started
            if (_has_packet_id == false) {
                _this_packet_id = _radio.randomByte() % (1 << PACKET_ID_NBITS);
                _has_packet_id = true;
            }

            // Make the packet. The id stays the same at all the attempts, so the receiver knows
            // that it is always the same packet
            Packet_t pckt = make_packet(to,
                                        _address,
                                        (confirmed == true) ? RADIOLIBMANAGER_MSG_CONFIRMED : RADIOLIBMANAGER_MSG_UNCONFIRMED,
                                        _this_packet_id,
                                        userflags,
                                        data,
                                        length);

            // initially no error 
            int16_t retcode = RADIOLIB_ERR_NONE;

            // first state: listen before transmitting, unless the user does not want it
            _state = _detect_channel_activity == true ? RadioLibManagerState::CAD : RadioLibManagerState::TRANSMIT;

            // number of attempts so far
            uint8_t attempt = 0;

            while (true) {
                #ifdef DEBUGRADIO
                    Serial.print("RadioLibManager state: "); Serial.println(STATEMAP[_state]);
                #endif
                switch(_state) {
                    // wait until nobody is transmitting, as in recvContinuous
                    case RadioLibManagerState::CAD: {
                        switch (_detectChannelActivity()) {
                            // somebody is transmitting: wait and listen again
                            case RADIOLIB_LORA_DETECTED: {
                                delay(100);
                                _state = RadioLibManagerState::CAD;
                                break;
                            }
                            // nobody is transmitting: go on
                            case RADIOLIB_CHANNEL_FREE: {
                                _state = RadioLibManagerState::TRANSMIT;
                                break;
                            }
                            // the detection has failed: transmit anyway
                            default: { // RADIOLIB_ERR_UNKNOWN or other
                                _state = RadioLibManagerState::TRANSMIT;
                                break;
                            }
                        } 
                        break;
                    }

                    // send packet
                    case RadioLibManagerState::TRANSMIT: {
                        // one more attempt
                        attempt += 1;

                        // transmit, and stop here until the packet has left
                        retcode = _transmit(pckt);

                        // if the packet has not left there is no acknowledgment to wait for:
                        // try again, but not too many times
                        if (retcode != RADIOLIB_ERR_NONE) {
                            if (attempt >= _max_retries) {
                                _state = RadioLibManagerState::ERROR;
                            } else {
                                _state = _detect_channel_activity == true ? RadioLibManagerState::CAD : RadioLibManagerState::TRANSMIT;
                            }
                            break;
                        }

                        // listen for the acknowledgment, or finish if we do not want it
                        _state = confirmed == true ?  RadioLibManagerState::RECEIVE : RadioLibManagerState::DONE;

                        break;
                    }

                    // wait for the acknowledgment
                    case RadioLibManagerState::RECEIVE: {
                        // the packet that will arrive, hopefully our ACK
                        Packet_t ackn;

                        // turn on the receiver, and stop here until a packet arrives or the time
                        // is over
                        retcode = _startReceiveWait(ackn, ack_timeout_ms);

                        switch (retcode) {
                            // No answer, or a corrupted packet, which might be our ACK: send the
                            // packet again, but not too many times. If the receiver already had
                            // it, it will recognise it and drop it
                            case(RADIOLIB_ERR_RX_TIMEOUT):
                            case(RADIOLIB_ERR_CRC_MISMATCH): {
                                if (attempt >= _max_retries) {
                                    _state = RadioLibManagerState::TIMEDOUT;
                                } else {
                                    _state = _detect_channel_activity == true ? RadioLibManagerState::CAD : RadioLibManagerState::TRANSMIT;
                                }
                                break;
                            }
                            // A good packet. It is our ACK if it is for us, is an ACK and has the
                            // id of the packet we have sent. If not, it belongs to somebody
                            // else: listen again, starting to count the time from zero
                            case(RADIOLIB_ERR_NONE): {
                                if (ackn.header.dest_address  == _address         &&
                                    RADIOLIBMANAGER_MSGTYPE(ackn.header.sysflags) == RADIOLIBMANAGER_MSG_ACK &&
                                    ackn.header.packet_id     == _this_packet_id) {
                                    _state = RadioLibManagerState::DONE;
                                } else {
                                    _state = RadioLibManagerState::RECEIVE;
                                }
                                break;
                            }
                            // the radio has given an error
                            default: {
                                _state = RadioLibManagerState::ERROR;
                            }
                        }
                        break; // RECEIVE case
                    }

                    // ERROR, TIMEDOUT and DONE: the end, good or bad
                    default: {
                        // The next packet will have the next id. After the largest number that
                        // fits in PACKET_ID_NBITS bits (255) start again from 0
                        _this_packet_id = (_this_packet_id + 1) % (1 << PACKET_ID_NBITS);

                        // Signal of the last packet received, if the user wants it. It only makes
                        // sense if retcode is RADIOLIB_ERR_NONE and confirmed is true: otherwise
                        // there is no acknowledgment to measure
                        if (rssi != NULL) {*rssi = _radio.getRSSI();}
                        if (snr  != NULL) {*snr  = _radio.getSNR();}

                        // send radio to sleep. This must come after reading rssi and snr, because
                        // a sleeping radio cannot give them
                        _radio.sleep();

                        // result of the last operation: 0 if all is good
                        return retcode;
                    }
                }
            }
        }


    private:
        /// @brief Check if a packet is one of the last ::HEADER_CACHE_SIZE received. Two packets
        /// are the same if their headers are equal: same sender, same id, same type.
        /// @param packet [IN] the packet just received
        /// @return true if the packet has been seen before
        bool _has_seen_packet(Packet_t& packet) {
            for (int i = 0; i < _header_cache.size(); i++) {
                if (_header_cache[i] == packet.header)
                    return true;
            }
            return false;
        }

        /// @brief Remember the header of a packet. If the cache is full, the oldest is forgotten.
        /// @param packet [IN] the packet just received
        void _store_packet(Packet_t& packet) {
            // add to the head. The oldest falls off the tail
            _header_cache.unshift(packet.header);
        }

        /// @brief Listen for a moment, to hear if another device is transmitting.
        /// @return RADIOLIB_LORA_DETECTED, RADIOLIB_CHANNEL_FREE or an error code of RadioLib
        int16_t _detectChannelActivity() {
            // The detection also raises DIO1 when it ends. Disconnect our functions from the pin,
            // otherwise a flag would be set, and later we would believe that a packet has arrived
            _radio.clearDio1Action();
            return _radio.scanChannel();
        }

        /// @brief Wait until a packet arrives, or the time is over, and read the packet. The
        /// receiver must be on: see _startReceive.
        /// @param packet [OUT] where to write the packet received
        /// @return RADIOLIB_ERR_RX_TIMEOUT if the time is over, otherwise the return code from
        /// RadioLib's readData function
        int16_t _receiveWait(Packet_t& packet) {
            // go round until the interrupt sets the flag to true
            while (true) {
                if (__rx_flag__ == true) {
                    // lower the flag, ready for the next packet
                    __rx_flag__ = false;

                    // The interrupt also fires when the time is over: in that case there is no
                    // packet to read. We look at the flag of the radio (SX126x only) because
                    // readData would not notice: it only recognises the timeout in the answer to
                    // the first command, which here is getPacketLength
                    if (_radio.getIrqFlags() & RADIOLIB_SX126X_IRQ_TIMEOUT) {
                        _radio.clearIrqFlags(RADIOLIB_SX126X_IRQ_TIMEOUT);
                        return RADIOLIB_ERR_RX_TIMEOUT;
                    }

                    // Copy the packet from the radio. The bytes received are written on top of
                    // Packet_t, which has the same layout: header, length, payload
                    int16_t retcode = _radio.readData((uint8_t*)&packet, _radio.getPacketLength());

                    // Strength of the signal and height above the noise. They are measured by our
                    // radio: they are not part of the packet sent
                    packet.rssi = _radio.getRSSI();
                    packet.snr  = _radio.getSNR();

                    // RADIOLIB_ERR_NONE, or RADIOLIB_ERR_CRC_MISMATCH if the packet is corrupted
                    return retcode;
                }
            }
        }

        /// @brief Turn on the receiver and return immediately, without waiting for a packet.
        /// @param timeout_ms [IN] milliseconds after which the radio stops listening, at most
        /// 262000 (its counter has 24 bits). With 0 it listens forever
        /// @return the return code from RadioLib's startReceive function
        int16_t _startReceive(uint32_t timeout_ms=0) {
            // choose the function to call when a packet arrives or the time is over
            _radio.clearDio1Action();
            _radio.setDio1Action(__set_rx_flag__);

            // the radio counts the time in steps of 15.625 microseconds
            uint32_t timeout = timeout_ms == 0 ? RADIOLIB_SX126X_RX_TIMEOUT_INF : 1000 * timeout_ms / 15.625;
            return _radio.startReceive(timeout);
        }

        /// @brief Turn on the receiver, and wait until a packet arrives or the time is over.
        /// @param packet [OUT] where to write the packet received
        /// @param timeout_ms [IN] milliseconds to wait, see _startReceive
        /// @return the return code of _startReceive if it fails, otherwise that of _receiveWait
        int16_t _startReceiveWait(Packet_t& packet, uint32_t timeout_ms=0) {
            int16_t retcode = _startReceive(timeout_ms);
            if (retcode != RADIOLIB_ERR_NONE)
                return retcode;
            return _receiveWait(packet);
        }

        /// @brief Transmit a packet, and wait until it has left.
        /// @param packet [IN] the packet to transmit
        /// @return the return code from RadioLib's startTransmit function if it fails, otherwise
        /// that of finishTransmit
        int16_t _transmit(Packet_t& packet) {
            // choose the function to call when the packet has left
            _radio.clearDio1Action();
            _radio.setDio1Action(__set_tx_flag__);

            // Start transmitting: header, length and only the part of the payload that is used
            int16_t retcode = _radio.startTransmit((uint8_t*)(&packet), packet_nbytes(packet), 0);

            // if it has not started, the interrupt will never come: do not wait for it
            if (retcode != RADIOLIB_ERR_NONE) {
                return retcode;
            }

            // go round until the interrupt sets the flag to true, then turn off the transmitter
            while (true) {
                if (__tx_flag__ == true) {
                    __tx_flag__ = false;
                    return _radio.finishTransmit();
                }
            }
        }

    private:
        uint16_t             _max_retries;                       ///< how many times to send a packet, including the first one
        uint8_t              _address;                           ///< the address of this device
        uint8_t              _this_packet_id;                    ///< id of the packet to be sent
        bool                 _has_packet_id;                     ///< false until the first call to send(), which chooses a random id
        bool                 _detect_channel_activity;           ///< if true, listen before transmitting
        RadioLibManagerState _state;                             ///< what send() is doing
        RADIO&               _radio;                             ///< the RadioLib radio driver

        // Its size must be more than the new packets that other senders can transmit between a
        // packet and its repetition, otherwise the repetition is not recognised. But not too much:
        CircularBuffer<Header, HEADER_CACHE_SIZE> _header_cache; ///< cache for the headers of the last few previously seen packets.
                                                                 ///< it should be smaller than the maximum packet id sent by a node, 
                                                                 ///< otherwise we would be dropping packets because the packet count 
                                                                 ///< was reset, and not because a packet was sent twice
};

#endif