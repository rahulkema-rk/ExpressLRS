#include "KftChat.h"

#if defined(TARGET_TX_KFT_T12) || defined(TARGET_RX_KFT_F405)

#include <Arduino.h>
#include "common.h"

// Everything here runs in the main loop (consoles + the two hooks), never in an interrupt.
static uint8_t  outFrame[2 + KFT_CHAT_MAX];
static uint8_t  outLen = 0;
static bool     outPending = false;
static bool     outInFlight = false;
static uint32_t outStartMs = 0;
static int      pendingEvent = KFT_CHATEV_NONE;

#define IN_SLOTS 4
static char     inBox[IN_SLOTS][KFT_CHAT_MAX + 1];
static uint8_t  inHead = 0, inCount = 0;
static uint32_t sentOk = 0, recvCnt = 0;

int kftChatSubmit(const char *text)
{
    if (!text) return KFT_CHAT_EMPTY;
    while (*text == ' ') text++;
    size_t n = strlen(text);
    while (n > 0 && text[n - 1] == ' ') n--;
    if (n == 0) return KFT_CHAT_EMPTY;
    if (connectionState != connected) return KFT_CHAT_NOLINK;
    if (outPending || outInFlight) return KFT_CHAT_BUSY;
    if (n > KFT_CHAT_MAX) n = KFT_CHAT_MAX;
    outFrame[0] = KFT_CHAT_MARK;
    outFrame[1] = (uint8_t)n;
    memcpy(&outFrame[2], text, n);
    outLen = (uint8_t)(2 + n);
    outPending = true;
    return KFT_CHAT_OK;
}

uint8_t *kftChatOutPending(uint8_t *len)
{
    if (!outPending || outInFlight) return nullptr;
    *len = outLen;
    return outFrame;
}
void kftChatOutStarted() { outPending = false; outInFlight = true; outStartMs = millis(); }
bool kftChatOutInFlight() { return outInFlight; }
bool kftChatOutTimedOut() { return outInFlight && (millis() - outStartMs) > 20000; }
void kftChatOutDone(bool ok)
{
    outInFlight = false;
    if (ok) sentOk++;
    pendingEvent = ok ? KFT_CHATEV_DELIVERED : KFT_CHATEV_FAILED;
}

void kftChatIn(const uint8_t *text, uint8_t n)
{
    if (n > KFT_CHAT_MAX) n = KFT_CHAT_MAX;
    if (inCount >= IN_SLOTS) return;               // box full: drop (console is not reading)
    char *d = inBox[(inHead + inCount) % IN_SLOTS];
    for (uint8_t i = 0; i < n; i++) d[i] = (text[i] >= 32 && text[i] < 127) ? (char)text[i] : '?';
    d[n] = 0;
    inCount++;
    recvCnt++;
}

bool kftChatTakeIn(char *out, size_t cap)
{
    if (inCount == 0 || cap == 0) return false;
    strncpy(out, inBox[inHead], cap - 1);
    out[cap - 1] = 0;
    inHead = (inHead + 1) % IN_SLOTS;
    inCount--;
    return true;
}

int kftChatTakeEvent() { int e = pendingEvent; pendingEvent = KFT_CHATEV_NONE; return e; }
uint32_t kftChatSentCount() { return sentOk; }
uint32_t kftChatRecvCount() { return recvCnt; }

#endif
