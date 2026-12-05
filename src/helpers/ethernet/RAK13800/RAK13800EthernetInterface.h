#pragma once

#include "../SerialEthernetInterface.h"
#include <SPI.h>
#include <RAK13800_W5100S.h>

class RAK13800EthernetInterface : public SerialEthernetInterface {
  
  bool _isConnected;
  bool _hasLease;          // have an IP (DHCP lease or static)
  bool _serverStarted;
  bool _linkUp;
  unsigned long _nextDhcpAttempt;
  unsigned long _nextLinkCheck;
  uint8_t _mac[6];
  EthernetServer server;
  EthernetClient client;

  bool tryDhcp(unsigned long timeout_ms);
  void startServer();

  public:
    RAK13800EthernetInterface() : server(EthernetServer(ETHERNET_TCP_PORT)) {
      _isConnected = false;
      _hasLease = false;
      _serverStarted = false;
      _linkUp = false;
      _nextDhcpAttempt = 0;
      _nextLinkCheck = 0;
    }
    
    bool begin();
    void loop() override;

    // BaseSerialInterface methods
    bool isConnected() const override;

    int available() override;
    int read() override;
    size_t write(const uint8_t *buf, size_t size) override;
};
