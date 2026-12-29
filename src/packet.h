#ifndef _PACKET_H
#define _PACKET_H

#include "Arduino.h"

/*
    The packet, as it travels through the air:

        header (3 bytes) | length (1 byte) | payload (length bytes)

    All the devices of a network must use the same version of this file, otherwise they do not
    understand each other
*/

/*
    Default settings and parameters
*/

// Number of bits of the fields of the header. With 4 bits the addresses go from 0 to 15, with 8 the
// packet id goes from 0 to 255. More bits allow more devices, but make every packet longer
#define DEST_ADDRESS_NBITS 4
#define  SRC_ADDRESS_NBITS 4
#define    PACKET_ID_NBITS 8

// The size of the payload array. A LoRa packet has at most 255 bytes, and 4 are used by header and
// length: so do not send more than 251
#define MAX_PAYLOAD_LEN  255 

// Packet types: data without acknowledgment, data with acknowledgment, and the acknowledgment
#define RADIOLIBMANAGER_MSG_UNCONFIRMED 1
#define RADIOLIBMANAGER_MSG_CONFIRMED   2
#define RADIOLIBMANAGER_MSG_ACK         3

// get the packet type from the system flags: it is in the two least significant bits
#define RADIOLIBMANAGER_MSGTYPE(sysflags) (sysflags & 0b00000011)

/// @brief Who sends the packet, to whom, and which packet it is.
///
/// The number after the colon is the number of bits of each field: together they take 3 bytes. It
/// also fixes the largest value of the field.
struct Header {
    uint8_t     sysflags : 4;                  ///< the packet type, see above
    uint8_t    userflags : 4;                  ///< free for the user, for example for the type of data
   uint32_t dest_address : DEST_ADDRESS_NBITS; ///< the destination address
   uint32_t  src_address : SRC_ADDRESS_NBITS;  ///< the address of the source device
   uint32_t    packet_id : PACKET_ID_NBITS;    ///< number of the packet, one more at each new packet
} __attribute__((packed)); // without this the compiler could leave gaps between the fields

/// @brief Two headers are equal if all their fields are. Used to recognise a packet seen before
inline bool operator==(const Header& lhs, const Header& rhs) {
    return (lhs.dest_address == rhs.dest_address &&
               lhs.packet_id == rhs.packet_id &&
             lhs.src_address == rhs.src_address &&
                lhs.sysflags == rhs.sysflags &&
               lhs.userflags == rhs.userflags);
}

/// @brief A packet. The callback of recvContinuous receives one of these.
typedef struct {
    Header  header;                   ///< the header
    uint8_t length;                   ///< how many bytes of the payload are used
    uint8_t payload[MAX_PAYLOAD_LEN]; ///< the data. Only the first length bytes are sent
    int16_t rssi, snr;                ///< signal strength and quality, measured on arrival. Never sent
} Packet_t;

/// @brief Number of bytes to transmit: header, length and the used part of the payload.
/// @param packet [IN] the packet
/// @return the number of bytes
uint8_t packet_nbytes(const Packet_t& packet); 

/// @brief Construct a packet.
/// @param dest_address [IN] the address of the destination device
/// @param src_address [IN] the address of the source device
/// @param msgtype [IN] the type of message
/// @param packet_id [IN] the number of the packet
/// @param userflags [IN] a number from 0 to 15, free for the user
/// @param data [IN] the bytes to copy in the payload, or NULL if there are none
/// @param length [IN] how many bytes, at most 251
/// @return a `Packet_t` object
Packet_t make_packet(uint8_t dest_address,
                     uint8_t src_address,
                     uint8_t msgtype,
                     uint8_t packet_id,
                     uint8_t userflags = 0,
                    uint8_t* data = NULL,
                     uint8_t length = 0);

#endif