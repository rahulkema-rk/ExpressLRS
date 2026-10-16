#pragma once
#if defined(TARGET_RX_KFT_F405)
// UART console of the KFT receiver (USART1 PA9/PA10, 115200 8N1) - see KftConsole.h
void kftRxCliReady();     // call once at the end of setup()
void kftRxCliPoll();      // call every loop(), never blocks
#endif
