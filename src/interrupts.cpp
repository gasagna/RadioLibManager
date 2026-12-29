#include "Arduino.h"

/*
   The functions called by the interrupts of the radio, and the flags they set. They are not in
   RadioLibManager.h, so that it can be included in more than one file of the same program.

   An interrupt stops the program at any point, so its function must be as short as possible: it
   only sets a flag, and the manager does the rest.

   - volatile tells the compiler that the flag can change at any time, so it must be read again at
     every turn of the loop that waits for it
   - ICACHE_RAM_ATTR keeps the function in RAM. The ESP boards need it, because the flash memory
     might be busy when the interrupt arrives
*/

// true when a packet has arrived or the time to receive it is over, and when a packet has left
volatile bool __rx_flag__ = false;
volatile bool __tx_flag__ = false;

// the receiver has finished, set the rx flag!
#if defined(ESP8266) || defined(ESP32)
    ICACHE_RAM_ATTR
#endif
void __set_rx_flag__(void) {
    __rx_flag__ = true;
}

// the packet has left, set the tx flag!
#if defined(ESP8266) || defined(ESP32)
    ICACHE_RAM_ATTR
#endif
void __set_tx_flag__(void) {
    __tx_flag__ = true;
}
