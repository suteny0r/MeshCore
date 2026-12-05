#include "RAK13800EthernetInterface.h"
#include "../../nrf52/EthernetMac.h"
#include <SPI.h>
#include <EthernetUdp.h>

#define PIN_SPI1_MISO (29) // (0 + 29)
#define PIN_SPI1_MOSI (30) // (0 + 30)
#define PIN_SPI1_SCK (3)   // (0 + 3)

SPIClass ETHERNET_SPI_PORT(NRF_SPIM1, PIN_SPI1_MISO, PIN_SPI1_SCK, PIN_SPI1_MOSI);

#define PIN_ETHERNET_POWER_EN WB_IO2    // output, high to enable
#define PIN_ETHERNET_RESET 21
#define PIN_ETHERNET_SS 26

// DHCP must never stall the main loop for long: the library default is a
// 60 s blocking request, and after a failed begin() every maintain() call
// starts another one, so USB/BLE/radio were serviced about once a minute
// whenever the cable was unplugged or no DHCP server answered.
#ifndef ETHERNET_DHCP_BOOT_TIMEOUT_MS
  #define ETHERNET_DHCP_BOOT_TIMEOUT_MS   10000  // first attempt at boot (link up)
#endif
#ifndef ETHERNET_DHCP_RETRY_TIMEOUT_MS
  #define ETHERNET_DHCP_RETRY_TIMEOUT_MS   4000  // background retries and renewals
#endif
#ifndef ETHERNET_DHCP_RESPONSE_MS
  #define ETHERNET_DHCP_RESPONSE_MS        2000
#endif
#ifndef ETHERNET_DHCP_RETRY_INTERVAL_MS
  #define ETHERNET_DHCP_RETRY_INTERVAL_MS 15000
#endif
#define ETHERNET_LINK_CHECK_INTERVAL_MS    1000

#ifndef DHCP_CHECK_REBIND_FAIL
  #define DHCP_CHECK_REBIND_FAIL (3)       // see RAK13800-W5100S Dhcp.h
#endif

bool RAK13800EthernetInterface::begin() {

  // WB_IO2 (power enable) is already driven HIGH by early constructor
  // in RAK4631Board.cpp to support POE boot.
  // Skip hardware reset — the W5100S comes out of power-on reset cleanly,
  // and toggling reset kills the PHY link which breaks POE power.
#ifdef PIN_ETHERNET_RESET
        pinMode(PIN_ETHERNET_RESET, OUTPUT);
        digitalWrite(PIN_ETHERNET_RESET, HIGH);
#endif

  // generate mac address
  generateEthernetMac(_mac);
  ETHERNET_DEBUG_PRINTLN(
      "Ethernet MAC: %02X:%02X:%02X:%02X:%02X:%02X",
      _mac[0],
      _mac[1],
      _mac[2],
      _mac[3],
      _mac[4],
      _mac[5]);
  ETHERNET_SPI_PORT.begin();
  Ethernet.init(ETHERNET_SPI_PORT, PIN_ETHERNET_SS);

  // Use static IP if build flags are defined, otherwise DHCP
  #if defined(ETHERNET_STATIC_IP) && defined(ETHERNET_STATIC_GATEWAY) && defined(ETHERNET_STATIC_SUBNET) && defined(ETHERNET_STATIC_DNS)
  IPAddress ip(ETHERNET_STATIC_IP);
  IPAddress gateway(ETHERNET_STATIC_GATEWAY);
  IPAddress subnet(ETHERNET_STATIC_SUBNET);
  IPAddress dns(ETHERNET_STATIC_DNS);
  Ethernet.begin(_mac, ip, dns, gateway, subnet);
  _hasLease = true;
  startServer();
  return true;
  #else
  if (Ethernet.hardwareStatus() == EthernetNoHardware) {
    ETHERNET_DEBUG_PRINTLN("Ethernet hardware not found.");
    return false;
  }
  _linkUp = (Ethernet.linkStatus() == LinkON);
  _nextLinkCheck = millis() + ETHERNET_LINK_CHECK_INTERVAL_MS;
  if (!_linkUp) {
    // Don't block boot waiting for a cable; loop() retries in the background.
    ETHERNET_DEBUG_PRINTLN("Ethernet cable not connected, will retry DHCP in background.");
    _nextDhcpAttempt = millis() + ETHERNET_DHCP_RETRY_INTERVAL_MS;
    return false;
  }
  return tryDhcp(ETHERNET_DHCP_BOOT_TIMEOUT_MS);
  #endif
}

bool RAK13800EthernetInterface::tryDhcp(unsigned long timeout_ms) {
  if (Ethernet.begin(_mac, timeout_ms, ETHERNET_DHCP_RESPONSE_MS) == 0) {
    ETHERNET_DEBUG_PRINTLN("DHCP failed, will retry in background.");
    _hasLease = false;
    _nextDhcpAttempt = millis() + ETHERNET_DHCP_RETRY_INTERVAL_MS;
    return false;
  }
  _hasLease = true;

  ETHERNET_DEBUG_PRINTLN("Ethernet begin complete");
  ETHERNET_DEBUG_PRINT_IP("IP Address", Ethernet.localIP());
  ETHERNET_DEBUG_PRINT_IP("Subnet Mask", Ethernet.subnetMask());
  ETHERNET_DEBUG_PRINT_IP("Gateway", Ethernet.gatewayIP());
  ETHERNET_DEBUG_PRINT_IP("DNS", Ethernet.dnsServerIP());

  startServer();
  return true;
}

void RAK13800EthernetInterface::startServer() {
  if (_serverStarted) return;   // listening socket survives an IP change
  server.begin();
  _serverStarted = true;
  ETHERNET_DEBUG_PRINTLN("listening on TCP port: %d", ETHERNET_TCP_PORT);
}

int RAK13800EthernetInterface::available() {
  return client.available();
}

int RAK13800EthernetInterface::read() {
  return client.read();
}

size_t RAK13800EthernetInterface::write(const uint8_t *buf, size_t size) {
  return client.write(buf, size);
}

bool RAK13800EthernetInterface::isConnected() const {
  return _isConnected;
}

void RAK13800EthernetInterface::loop() {
  unsigned long now = millis();

  // Poll the PHY link at most once a second (one SPI register read).
  if ((long)(now - _nextLinkCheck) >= 0) {
    _nextLinkCheck = now + ETHERNET_LINK_CHECK_INTERVAL_MS;
    bool up = (Ethernet.linkStatus() == LinkON);
    if (up != _linkUp) {
      ETHERNET_DEBUG_PRINTLN("Ethernet link %s", up ? "up" : "down");
      _linkUp = up;
      if (!up && client) client.stop();
      if (up && !_hasLease) _nextDhcpAttempt = now;   // try right away
    }
  }

  if (!_hasLease) {
    // No IP yet: retry DHCP occasionally, and only while the cable has link.
    if (_linkUp && (long)(now - _nextDhcpAttempt) >= 0) {
      tryDhcp(ETHERNET_DHCP_RETRY_TIMEOUT_MS);
    }
    _isConnected = false;
    if (!_hasLease) return;
  }

  // Renew/rebind only with link; with the cable out a renewal would just block.
  if (_linkUp) {
    if (Ethernet.maintain() == DHCP_CHECK_REBIND_FAIL) {
      // Lease lost. maintain() would now retry (and block) on every call,
      // so fall back to the throttled background retry instead.
      ETHERNET_DEBUG_PRINTLN("DHCP rebind failed, lease lost.");
      _hasLease = false;
      _nextDhcpAttempt = now + ETHERNET_DHCP_RETRY_INTERVAL_MS;
      if (client) client.stop();
      _isConnected = false;
      return;
    }
  }

  auto newClient = server.accept();
  if (newClient) {
    IPAddress remoteIp = newClient.remoteIP();
    uint16_t remotePort = newClient.remotePort();
    ETHERNET_DEBUG_PRINTLN("New client accepted %u.%u.%u.%u:%u", remoteIp[0], remoteIp[1], remoteIp[2], remoteIp[3], remotePort);
    if (client) {
      ETHERNET_DEBUG_PRINTLN("Closing previous client");
      client.stop();
    }
    client = newClient;
    onClientConnected();
  }

  _isConnected = client.connected();

}
