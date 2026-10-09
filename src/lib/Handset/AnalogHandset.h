#pragma once

#include "handset.h"
#include "common.h"
#include "crsf_protocol.h"

#if defined(TARGET_TX) && defined(TARGET_ANALOG_HANDSET)

/**
 * @brief Stand-alone transmitter handset: reads gimbals (ADC), 3-position
 * switches and push buttons directly from the STM32 and feeds them to ELRS as
 * if they had arrived from a CRSF radio.
 *
 * Channel map (CRSF order, 16 channels sent to ELRS):
 *   CH1  Aileron  = Right stick X        CH5  AUX1 = SW E  (ARM, high side only)
 *   CH2  Elevator = Right stick Y        CH6  AUX2 = SW F
 *   CH3  Throttle = Left  stick Y        CH7  AUX3 = SW G
 *   CH4  Rudder   = Left  stick X        CH8  AUX4 = SW H
 *   CH9..CH12 = push buttons A..D (momentary, 172 released / 1811 pressed)
 *   CH13..16  = centred (992)
 */
class AnalogHandset final : public Handset
{
public:
    void Begin() override;
    void End() override;
    void handleInput() override;

    bool IsArmed() override { return CRSF_to_BIT(ChannelData[4]); } // AUX1 / SW E
    void setPacketInterval(int32_t PacketInterval) override { RequestedRCpacketInterval = PacketInterval; }
    int getMinPacketInterval() const override { return 1; }
    void sendTelemetryToTX(uint8_t *data) override;

private:
    uint32_t beginMs = 0;
    uint32_t lastSampleUs = 0;
    bool started = false;

    void sampleAll();
    void updateLeds();
};

#endif
