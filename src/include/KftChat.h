// KFT chat: short text messages between the transmitter console and the receiver console,
// carried on the normal ExpressLRS link (TX->RX in the MSP uplink slots, RX->TX in telemetry slots).
// It does not change the RC channel data; it only uses the data slots ExpressLRS already provides.
#pragma once
#include <stdint.h>
#include <stddef.h>

#define KFT_CHAT_MARK 0xFC      // first byte of a chat frame: [MARK][len][text...]; not used by CRSF/MSP
#define KFT_CHAT_MAX  32        // characters per message

enum { KFT_CHAT_OK = 0, KFT_CHAT_NOLINK = 1, KFT_CHAT_BUSY = 2, KFT_CHAT_EMPTY = 3 };
enum { KFT_CHATEV_NONE = 0, KFT_CHATEV_DELIVERED = 1, KFT_CHATEV_FAILED = 2 };

// ---- console side ----
int      kftChatSubmit(const char *text);          // queue one message for the other board
bool     kftChatTakeIn(char *out, size_t cap);     // next received message, false if none
int      kftChatTakeEvent();                       // KFT_CHATEV_*
uint32_t kftChatSentCount();
uint32_t kftChatRecvCount();

// ---- radio side (called from tx_main.cpp / rx_main.cpp) ----
uint8_t *kftChatOutPending(uint8_t *len);          // frame waiting to be handed to the stubborn sender, or nullptr
void     kftChatOutStarted();
bool     kftChatOutInFlight();
bool     kftChatOutTimedOut();                     // handed over more than 20 s ago and still not confirmed
void     kftChatOutDone(bool ok);
void     kftChatIn(const uint8_t *text, uint8_t n);
