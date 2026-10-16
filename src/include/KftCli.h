#pragma once
#if defined(TARGET_TX) && defined(TARGET_ANALOG_HANDSET)
#include <stdint.h>

// USB-C virtual COM port console for the KFT T12 (115200 8N1 is ignored - it is USB CDC).
void kftCliBegin();
void kftCliPoll();                       // call every loop, never blocks
void kftCliPrint(const char *fmt, ...);  // non-blocking printf, silently dropped if no host / queue full
bool kftCliChatActive();                 // true while chat mode is on (stick movements are then printed too)
bool kftCliStreamRaw();                  // `stream raw` = old 5 Hz dump
bool kftCliStreamEnabled();
// MAVLink bridge between the USB-C COM port and the radio link (kft_cli.cpp)
bool kftMavUsbActive();
int  kftMavUplinkTake(uint8_t *dst, int maxBytes);                  // bytes the PC sent, to go over the radio
void kftMavUplinkClear();
int  kftMavUplinkPending();
void kftMavDownlink(const uint8_t *p, int n);                       // bytes that arrived from the receiver, to the PC              // true while `stream on` is active

// stick calibration (implemented in AnalogHandset.cpp)
bool kftCalStart();      // false if armed
bool kftCalActive();
int  kftCalSave();       // 0 ok, 1 not started, 2 travel too small, 3 flash error
bool kftCalReset();
void kftCalShow();

// runtime configuration of inputs -> channels (implemented in AnalogHandset.cpp)
int  kftCfgSetChannel(const char *input, int channel);              // 0 ok, 1 unknown input, 2 bad channel
int  kftCfgSetButtonMode(const char *button, const char *mode);     // 0 ok, 1 not a button, 2 bad mode
int  kftCfgSetUse(const char *input, bool on);                      // 0 ok, 1 unknown, 2 not a stick
void kftStickTest();
int  kftCfgSetInvert(const char *input, bool on);                   // 0 ok, 1 unknown input
const char *kftCfgChannelClash(const char *input);                  // other input on the same channel, or nullptr
int  kftCfgSave();                                                  // 0 ok, 1 armed, 3 flash error
int  kftCfgReset();                                                 // 0 ok, 1 armed, 3 flash error
void kftCfgShow();

// bench-test helpers (implemented in AnalogHandset.cpp)
void kftPinsShow();                                                 // raw level of every input pin
void kftPinWatch(bool on);                                          // print a line whenever a pin changes
int  kftLedTest(const char *name, const char *state);               // name a|b|c|d|wifi|power ; state on|off|auto
void kftBeep(int ms);
#endif
