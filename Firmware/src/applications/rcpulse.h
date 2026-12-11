#pragma once
#include "../radioapplication.h"
#include "rccodecs.h"

class RcPulseTransceiver: public RadioApplication {
private:
    uint8_t pulseBuf[200];
    uint8_t bufPos;
    uint8_t bufLen;
    bool lastBit;
    uint32_t f_low;
    uint32_t f_high;
    uint16_t pulseLen;
    enum TxMode {
        TX_IDLE,
        TX_DATA,
        TX_DRAIN
    } txMode;
    uint8_t txRepeats;
    struct TxQueItem {
        String path;
        String payload;
    };
    std::vector<TxQueItem> txQue;
    AsyncEventSource rxEvents;
    uint32_t lastRxKeepaliveMs;
    void rotateBuf(uint8_t pos);
    void publishRxFrame(const uint8_t *pulses, uint8_t len);
    bool canHandle(AsyncWebServerRequest *request __attribute__((unused))) override;
    void handleRequest(AsyncWebServerRequest *request __attribute__((unused))) override;
    void handleBody(AsyncWebServerRequest *request __attribute__((unused)), uint8_t *data __attribute__((unused)), size_t len __attribute__((unused)), size_t index __attribute__((unused)), size_t total __attribute__((unused))) override;
    void sendPulseBuf();
public:
    RcPulseTransceiver(const uint32_t freq, const uint32_t f_low, const uint32_t f_high);
    ~RcPulseTransceiver() override;
    void loop() override;
    void restartReceive() override;
    void announceMdns(MDNSResponder::hMDNSService hHttpService) override;
    bool onMqttMessage(const String topic, const String payload) override;
    bool sendDiscovery(JsonDocument &doc) override;
};