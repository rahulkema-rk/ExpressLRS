#pragma once
#if defined(TARGET_TX) && defined(TARGET_ANALOG_HANDSET)
#include <stdint.h>

// USB-C virtual COM port console for the KFT T12 (115200 8N1 is ignored - it is USB CDC).
void kftCliBegin();
void kftCliPoll();                       // call every loop, never blocks
void kftCliPrint(const char *fmt, ...);  // non-blocking printf, silently dropped if no host / queue full
bool kftCliStreamEnabled();              // true while `stream on` is active

// stick calibration (implemented in AnalogHandset.cpp)
bool kftCalStart();      // false if armed
bool kftCalActive();
int  kftCalSave();       // 0 ok, 1 not started, 2 travel too small, 3 flash error
bool kftCalReset();
void kftCalShow();

// runtime configuration of inputs -> channels (implemented in AnalogHandset.cpp)
int  kftCfgSetChannel(const char *input, int channel);              // 0 ok, 1 unknown input, 2 bad channel
int  kftCfgSetButtonMode(const char *button, const char *mode);     // 0 ok, 1 not a button, 2 bad mode
int  kftCfgSetInvert(const char *input, bool on);                   // 0 ok, 1 unknown input
const char *kftCfgChannelClash(const char *input);                  // other input on the same channel, or nullptr
int  kftCfgSave();                                                  // 0 ok, 1 armed, 3 flash error
int  kftCfgReset();                                                 // 0 ok, 1 armed, 3 flash error
void kftCfgShow();
#endif
