#include "Arduino.h"

/*
   Interrupt Service Routines and other global flag variables
*/

volatile bool __rx_flag__ = false;
volatile bool __tx_flag__ = false;

// we got a packet, set the rx flag!
#if defined(ESP8266) || defined(ESP32)
    ICACHE_RAM_ATTR
#endif
void __set_rx_flag__(void) {
    __rx_flag__ = true;
}

// we send a packet, set the tx flag!
#if defined(ESP8266) || defined(ESP32)
    ICACHE_RAM_ATTR
#endif
void __set_tx_flag__(void) {
    __tx_flag__ = true;
}
