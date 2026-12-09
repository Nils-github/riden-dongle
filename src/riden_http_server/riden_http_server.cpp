// SPDX-FileCopyrightText: 2024 Peder Toftegaard Olsen
//
// SPDX-License-Identifier: MIT

#include <ElegantOTA.h>
#include <WebSerial.h>
#include <RidenStatus.h>
#include <Logger.h>
#include <NetworkUtils.h>
#include <WifiManager.h>
#include <riden_config/riden_config.h>
#include <riden_http_server/http_static.h>
#include <riden_http_server/riden_http_server.h>
#include <riden_logging/riden_logging.h>
#include <vxi11_server/vxi_server.h>
#include <ESPmDNS.h>
#include <TinyTemplateEngineMemoryReader.h>
#include <cstdint>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <list>
#include <pgmspace.h>
#include <sys/time.h>
#include <time.h>

using namespace RidenDongle;

static const String scpi_protocol = "SCPI RAW";
static const String modbustcp_protocol = "Modbus TCP";
static const String vxi11_protocol = "VXI-11";
static constexpr size_t HTTP_SMALL_RESPONSE_BUFFER_SIZE = 4096;
static constexpr size_t HTTP_DETAILS_RESPONSE_BUFFER_SIZE = 12288;
static const std::list<uint32_t> uart_baudrates = {
    9600,
    19200,
    38400,
    57600,
    115200,
    230400,
    250000,
    460800,
    921600,
    1000000,
};

static bool parseFormNumber(AsyncWebServerRequest *request, const char *name, double &value)
{
    if (!request->hasArg(name)) {
        return false;
    }

    String input = request->arg(name);
    const char *start = input.c_str();
    char *end = nullptr;
    value = std::strtod(start, &end);
    return end != start && *end == '\0' && std::isfinite(value);
}

static bool parsePresetIndex(AsyncWebServerRequest *request, uint8_t &index)
{
    double value;
    if (!parseFormNumber(request, "index", value) || value < 1 ||
        value > NUMBER_OF_PRESETS || std::floor(value) != value) {
        return false;
    }
    index = static_cast<uint8_t>(value);
    return true;
}

static String language_to_string(uint16_t language_id)
{
    String language;
    switch (language_id) {
    case 0:
        language = "English";
        break;
    case 1:
        language = "Chinese";
        break;
    case 2:
        language = "German";
        break;
    case 3:
        language = "French";
        break;
    case 4:
        language = "Russian";
        break;
    default:
        language = "Unknown (" + String(language_id, 10) + ")";
        break;
    }
    return language;
}

RidenHttpServer::RidenHttpServer(RidenModbus* modbus, RidenScpi* scpi, RidenModbusBridge* bridge, VXI_Server* vxi_server)
{
    this->_modbus = modbus;
    this->_scpi = scpi;
    this->_bridge = bridge;
    this->_vxi_server = vxi_server;
    this->_server = new AsyncWebServer(port());
}

void RidenHttpServer::advertiseMDNS()
{
    if (/*MDNS.isRunning() && */ _modbus->is_connected()) {
        MDNS.addService("lxi", "tcp", port()); // allows discovery by lxi-tools
        MDNS.addServiceTxt("lxi", "tcp", "path", "/");
        MDNS.addService("http", "tcp", port());
        MDNS.addServiceTxt("http", "tcp",  "path", "/");
    }
}

bool RidenHttpServer::begin()
{
    WifiManager.begin();

    _server->on("/", HTTP_GET, [this](AsyncWebServerRequest *request)
                { this->_handlePage(request, "/html/index.html"); });
    _server->on("/wifi", HTTP_GET, [this](AsyncWebServerRequest *request)
                { this->_handlePage(request, "/html/wifi.html"); });
    _server->on("/savewifi", HTTP_POST, [this](AsyncWebServerRequest *request)
                { this->_handleSaveWiFi(request); });
    _server->on("/clearwifi", HTTP_POST, [this](AsyncWebServerRequest *request)
                { this->_handleClearWiFi(request); });
    _server->serveStatic("/static/", LittleFS, "/html/");

    ElegantOTA.onEnd([this](bool success)
                    { this->_onOTAEnd(success); });

    WebSerial.begin(_server);
    ElegantOTA.begin(_server);
    RidenStatus.begin(_server, _modbus, "/control");
    bool savedNetworkControl;
    if (RidenStatus.loadControlMode(savedNetworkControl)) {
        _modbus->requestNetworkControl(savedNetworkControl);
    }

    _server->on("/info", HTTP_GET, [this](AsyncWebServerRequest *request)
                { this->handle_info_get(request); });
    _server->on("/config", HTTP_GET, [this](AsyncWebServerRequest *request)
                { this->_handlePsuConfigPage(request); });
    _server->on("/config", HTTP_POST, [this](AsyncWebServerRequest *request)
                { this->handle_config_post(request); });
    _server->on("/config/", HTTP_POST, [this](AsyncWebServerRequest *request)
                { this->handle_config_post(request); });
    _server->on("/control", HTTP_GET, [](AsyncWebServerRequest *request)
                { request->redirect("/control"); });
    _server->on("/set_i", HTTP_POST, [this](AsyncWebServerRequest *request)
                { this->handle_set_i(request); });
    _server->on("/set_v", HTTP_POST, [this](AsyncWebServerRequest *request)
                { this->handle_set_v(request); });
    _server->on("/set_m0_ovp", HTTP_POST, [this](AsyncWebServerRequest *request)
                { this->handle_set_m0_ovp(request); });
    _server->on("/set_m0_ocp", HTTP_POST, [this](AsyncWebServerRequest *request)
                { this->handle_set_m0_ocp(request); });
    _server->on("/toggle_out", [this](AsyncWebServerRequest *request)
                { this->handle_toggle_out(request); });
    _server->on("/preset/load", HTTP_POST, [this](AsyncWebServerRequest *request)
                { this->handle_preset_load_post(request); });
    _server->on("/preset/store", HTTP_POST, [this](AsyncWebServerRequest *request)
                { this->handle_preset_store_post(request); });
    _server->on("/controlmode", HTTP_GET, [this](AsyncWebServerRequest *request)
                { this->handle_control_mode_get(request); });
    _server->on("/controlmode", HTTP_POST, [this](AsyncWebServerRequest *request)
                { this->handle_control_mode_post(request); });
    _server->on("/clock", HTTP_POST, [](AsyncWebServerRequest *request) {
        if (!request->hasArg("epoch_ms")) {
            request->send(400, "text/plain", "Missing browser time.");
            return;
        }

        const String input = request->arg("epoch_ms");
        const char *start = input.c_str();
        char *end = nullptr;
        const unsigned long long epochMilliseconds = std::strtoull(start, &end, 10);
        if (start == end || *end != '\0' ||
            epochMilliseconds < 946684800000ULL ||
            epochMilliseconds > 4102444800000ULL) {
            request->send(400, "text/plain", "Invalid browser time.");
            return;
        }

        timeval browserTime{};
        browserTime.tv_sec = static_cast<time_t>(epochMilliseconds / 1000);
        browserTime.tv_usec = static_cast<suseconds_t>((epochMilliseconds % 1000) * 1000);
        const String timezone = riden_config.get_timezone_spec();
        if (setenv("TZ", timezone.isEmpty() ? "UTC0" : timezone.c_str(), 1) != 0) {
            request->send(500, "text/plain", "Unable to set device timezone.");
            return;
        }
        tzset();
        if (settimeofday(&browserTime, nullptr) != 0) {
            request->send(500, "text/plain", "Unable to set device time.");
            return;
        }

        request->send(200, "text/plain", "Clock synchronized.");
    });

    _server->on("/disconnect_client/", HTTP_POST, [this](AsyncWebServerRequest *request)
                { this->handle_disconnect_client_post(request); });
    _server->on("/reboot/dongle/", HTTP_GET, [this](AsyncWebServerRequest *request)
                { this->handle_reboot_dongle_get(request); });
    _server->on("/lxi/identification", HTTP_GET, [this](AsyncWebServerRequest *request)
                { this->handle_lxi_identification(request); });
    _server->on("/qps/modbus/", HTTP_GET, [this](AsyncWebServerRequest *request)
                { this->handle_modbus_qps(request); });
    _server->onNotFound([this](AsyncWebServerRequest *request)
                { this->handle_not_found(request); });
    _server->begin();

    return true;
}


void RidenHttpServer::_onOTAEnd(bool success)
{
  // Log when OTA has finished
  if (success)
  {
    Logger.Log("OTA update complete");
    WifiManager.saveCredentials();
    LittleFS.end();
  }
  else
  {
    Serial.println("There was an error during OTA update!");
    if (Update.hasError()) {        
          uint8_t otaError = Update.getError();
          const char* otaErrorStr = Update.errorString();
          Serial.printf("OTA error %d : %s\n", otaError, otaErrorStr);
          WebSerial.printf("OTA error %d : %s\n", otaError, otaErrorStr);
    }
  }
}

void RidenHttpServer::_handleSaveWiFi(AsyncWebServerRequest *request)
{
  if (request->hasArg("ssid") && request->hasArg("password"))
  {
    String ssid = request->arg("ssid");
    String password = request->arg("password");

    WifiManager.setCredentials(ssid, password);
    if (WifiManager.saveCredentials())
    {
      request->send(200, "text/plain", "Credentials saved. Please restart the device.");
      LittleFS.end();
      ESP.restart();
    }
    else
    {
      request->send(500, "text/plain", "Failed to save credentials.");
    }
  }
  else
  {
    request->send(400, "text/plain", "Invalid request.");
  }
}

void RidenHttpServer::_handleClearWiFi(AsyncWebServerRequest *request)
{    
  if (WifiManager.clearCredentials())
  {
    request->send(200, "text/plain", "Credentials cleared.");
  }
  else
  {
    request->send(500, "text/plain", "Failed to clear credentials.");
  }
}


String RidenHttpServer::_htmlProcessor(const String &var)
{
  if (var == "WIFI_SSID")
    return WifiManager.ssid;

  return String();
}

void RidenHttpServer::_handlePage(AsyncWebServerRequest *request, const char *pagePath)
{
  request->send(LittleFS, pagePath, String(), false, [this](const String &str)
                { return this->_htmlProcessor(str); });
}

void RidenHttpServer::showIp()
{
  if (WifiManager.isEnabled() && WiFi.status() == WL_CONNECTED)
    Logger.Log(WiFi.localIP().toString().c_str());
  if (WifiManager.isEnabled() && RidenDongle::wifiAccessPointActive())
    Logger.Log(WiFi.softAPIP().toString().c_str());
#if defined(ARDUINO_WT32_ETH01)
  if (RidenDongle::ethernetConnected())
    Logger.Log(ETH.localIP().toString().c_str());
#endif
}

void RidenHttpServer::loop(void)
{
    //_server->handleClient();
    WebSerial.loop();
    ElegantOTA.loop();
    RidenStatus.loop();
}

uint16_t RidenHttpServer::port()
{
    return HTTP_RAW_PORT;
}

void RidenHttpServer::handle_info_get(AsyncWebServerRequest *request)
{
    AsyncResponseStream *response = request->beginResponseStream("text/html", HTTP_DETAILS_RESPONSE_BUFFER_SIZE);
    response->print(HTML_INFO_HEADER);

    if (_modbus->is_connected()) {
        send_dongle_info(response);
        send_network_info(response);
        send_power_supply_info(response);
        send_services(response);
        send_connected_clients(response);
    } else {        
        response->print(HTML_NO_CONNECTION_BODY);
    }
    response->print("</main>");
    response->print(HTML_FOOTER);
    request->send(response);
}

String RidenHttpServer::_htmlPsuConfigPageProcessor(const String &var)
{
  if (var == "TIMEZONE") {
    return riden_config.get_timezone_name();
  }
  else if (var == "UARTBAUDRATE") {
    return String(riden_config.get_uart_baudrate());
  }
  return String();
}

void RidenHttpServer::_handlePsuConfigPage(AsyncWebServerRequest *request)
{
  request->send(LittleFS, "/html/config.html", String(), false, [this](const String &str)
                { return this->_htmlPsuConfigPageProcessor(str); });
}

void RidenHttpServer::handle_config_post(AsyncWebServerRequest *request)
{
    String tz = request->arg("timezone");
    String uart_baudrate_string = request->arg("uart_baudrate");
    uint32_t uart_baudrate = std::strtoull(uart_baudrate_string.c_str(), nullptr, 10);
    LOG_F("Selected timezone: %s\r\n", tz.c_str());
    LOG_F("Selected baudrate: %lu\r\n", uart_baudrate);
    riden_config.set_timezone_name(tz);
    riden_config.set_uart_baudrate(uart_baudrate);
    riden_config.commit();

    send_redirect_self(request);
}

void RidenHttpServer::handle_disconnect_client_post(AsyncWebServerRequest *request)
{
    String ip_string = request->arg("ip");
    String protocol = request->arg("protocol");
    IPAddress ip;
    if (ip.fromString(ip_string)) {
        if (protocol == scpi_protocol) {
            _scpi->disconnect_client(ip);
        } else if (protocol == modbustcp_protocol) {
            _bridge->disconnect_client(ip);
        } else if (protocol == vxi11_protocol) {
            _vxi_server->disconnect_client(ip);
        }
    }

    send_redirect_root(request);
}

void RidenHttpServer::handle_reboot_dongle_get(AsyncWebServerRequest *request)
{
    String config_arg = request->arg("config_portal");
    AsyncResponseStream *response = request->beginResponseStream("text/html", HTTP_SMALL_RESPONSE_BUFFER_SIZE);
    response->print(HTML_HEADER);
    if (config_arg == "true") {
        riden_config.set_config_portal_on_boot();
        riden_config.commit();
        response->print(HTML_REBOOTING_DONGLE_CONFIG_PORTAL_BODY_1);
        response->print(WifiManager.isEnabled() ? WiFi.getHostname() : "");
        response->print(HTML_REBOOTING_DONGLE_CONFIG_PORTAL_BODY_2);
    } else {
        response->print(HTML_REBOOTING_DONGLE_BODY);
    }
    response->print(HTML_FOOTER);
    response->print("");
    delay(500);
    LittleFS.end();
    ESP.restart();
    delay(1000);
}

void RidenHttpServer::handle_set_i(AsyncWebServerRequest *request)
{
    double v;
    if (!parseFormNumber(request, "value", v)) {
        request->send(400, "text/plain", "Invalid current value");
        return;
    }
    if (_modbus->is_connected() && RidenStatus.queueSetCurrent(v)) {
        request->send(202, "text/plain", "Command queued");
    } else {
        request->send(503, "text/plain", "Power supply unavailable or command queue full");
    }
}

void RidenHttpServer::handle_set_v(AsyncWebServerRequest *request)
{
    double v;
    if (!parseFormNumber(request, "value", v)) {
        request->send(400, "text/plain", "Invalid voltage value");
        return;
    }
    if (_modbus->is_connected() && RidenStatus.queueSetVoltage(v)) {
        request->send(202, "text/plain", "Command queued");
    } else {
        request->send(503, "text/plain", "Power supply unavailable or command queue full");
    }
}

void RidenHttpServer::handle_set_m0_ovp(AsyncWebServerRequest *request)
{
    double voltage;
    if (!parseFormNumber(request, "value", voltage) || voltage < 0 || voltage > _modbus->get_max_voltage()) {
        request->send(400, "text/plain", "Invalid OVP value");
        return;
    }
    if (_modbus->is_connected() && RidenStatus.queueSetM0Ovp(voltage)) {
        request->send(202, "text/plain", "OVP command queued");
    } else {
        request->send(503, "text/plain", "Power supply unavailable or command queue full");
    }
}

void RidenHttpServer::handle_set_m0_ocp(AsyncWebServerRequest *request)
{
    double current;
    if (!parseFormNumber(request, "value", current) || current < 0 || current > _modbus->get_max_current()) {
        request->send(400, "text/plain", "Invalid OCP value");
        return;
    }
    if (_modbus->is_connected() && RidenStatus.queueSetM0Ocp(current)) {
        request->send(202, "text/plain", "OCP command queued");
    } else {
        request->send(503, "text/plain", "Power supply unavailable or command queue full");
    }
}

void RidenHttpServer::handle_toggle_out(AsyncWebServerRequest *request)
{
    if (_modbus->is_connected() && RidenStatus.queueToggleOutput()) {
        request->send(202, "text/plain", "Command queued");
    } else {
        request->send(503, "text/plain", "Power supply unavailable or command queue full");
    }
}

void RidenHttpServer::handle_preset_load_post(AsyncWebServerRequest *request)
{
    uint8_t index;
    if (!parsePresetIndex(request, index)) {
        request->send(400, "text/plain", "Invalid preset index");
        return;
    }
    if (_modbus->is_connected() && RidenStatus.queueLoadPreset(index)) {
        request->send(202, "text/plain", "Preset load queued");
    } else {
        request->send(503, "text/plain", "Power supply unavailable or command queue full");
    }
}

void RidenHttpServer::handle_preset_store_post(AsyncWebServerRequest *request)
{
    uint8_t index;
    if (!parsePresetIndex(request, index)) {
        request->send(400, "text/plain", "Invalid preset index");
        return;
    }
    if (_modbus->is_connected() && RidenStatus.queueStorePreset(index)) {
        request->send(202, "text/plain", "Preset store queued");
    } else {
        request->send(503, "text/plain", "Power supply unavailable or command queue full");
    }
}

void RidenHttpServer::handle_control_mode_get(AsyncWebServerRequest *request)
{
    request->send(200, "text/plain", _modbus->networkControlRequested() ? "NC" : "LC");
}

void RidenHttpServer::handle_control_mode_post(AsyncWebServerRequest *request)
{
    if (!request->hasArg("mode")) {
        request->send(400, "text/plain", "Missing control mode.");
        return;
    }

    const String mode = request->arg("mode");
    if (mode != "LC" && mode != "NC") {
        request->send(400, "text/plain", "Invalid control mode.");
        return;
    }

    const bool networkControl = mode == "NC";
    if (!RidenStatus.saveControlMode(networkControl)) {
        request->send(503, "text/plain", "Unable to save control mode to MicroSD card.");
        return;
    }

    _modbus->requestNetworkControl(networkControl);
    if (mode == "NC" && !RidenStatus.queueRefreshPresets()) {
        request->send(503, "text/plain", "Command queue full");
        return;
    }

    request->send(202, "text/plain", mode);
}

void RidenHttpServer::send_redirect_root(AsyncWebServerRequest *request)
{
    AsyncResponseStream *response = request->beginResponseStream("text/html", HTTP_SMALL_RESPONSE_BUFFER_SIZE);
    response->print("<body>");
    response->print("<script>");
    response->print("  window.location = '/';");
    response->print("</script>");
    response->print("</body>");
    response->print("</html>");
    response->print("");
    request->send(response);
}

void RidenHttpServer::send_redirect_self(AsyncWebServerRequest *request)
{
    AsyncResponseStream *response = request->beginResponseStream("text/html", HTTP_SMALL_RESPONSE_BUFFER_SIZE);
    response->print("<html>");
    response->print("<body>");
    response->print("<script>");
    response->print("  location.replace('");
    response->print(request->url());
    response->print("');");
    response->print("</script>");
    response->print("</body>");
    response->print("</html>");
    response->print("");
    request->send(response);
}

void RidenHttpServer::send_dongle_info(AsyncResponseStream *response)
{
    response->print("        <div class='box'>");
    response->print("            <h2>Riden Network Controller</h2>");
    response->print("            <table class='info'>");
    response->print("                <tbody>");
    send_info_row(response, "Version", RidenDongle::version_string);
    if (RidenDongle::build_time != nullptr) {
        send_info_row(response, "Build Time", RidenDongle::build_time);
    }
    response->print("                </tbody>");
    response->print("            </table>");
}

void RidenHttpServer::send_power_supply_info(AsyncResponseStream *response)
{
    String type = _modbus->get_type();
    AllValues all_values;

    response->print("        <div class='box'>");
    response->print("            <h2>Power Supply</h2>");
    response->print("            <table class='info'>");
    response->print("                <tbody>");
    send_info_row(response, "Model", type);
    send_info_row(response, "Firmware", get_firmware_version());
    send_info_row(response, "Serial Number", get_serial_number());
    if (RidenStatus.getAllValues(all_values)) {
        send_power_supply_settings(response, all_values);
    }
    response->print("                </tbody>");
    response->print("            </table>");
    response->print("        </div>");
}

void RidenHttpServer::send_power_supply_settings(AsyncResponseStream *response, const AllValues &all_values)
{
    send_info_row(response, "Keypad Locked", all_values.keypad_locked ? "Yes" : "No");
    char clock_string[20];
    sprintf(clock_string, "%04u-%02u-%02u %02u:%02u:%02u",
            all_values.clock.tm_year + 1900,
            all_values.clock.tm_mon + 1,
            all_values.clock.tm_mday,
            all_values.clock.tm_hour,
            all_values.clock.tm_min,
            all_values.clock.tm_sec);
    send_info_row(response, "Time", clock_string);
    send_info_row(response, "Take OK", all_values.is_take_ok ? "Yes" : "No");
    send_info_row(response, "Take Out", all_values.is_take_out ? "Yes" : "No");
    send_info_row(response, "Power on boot", all_values.is_power_on_boot ? "Yes" : "No");
    send_info_row(response, "Buzzer enabled", all_values.is_buzzer_enabled ? "Yes" : "No");
    send_info_row(response, "Logo", all_values.is_logo ? "Yes" : "No");
    send_info_row(response, "Language", language_to_string(all_values.language));
    send_info_row(response, "Brightness", String(all_values.brightness, 10));
}

void RidenHttpServer::send_network_info(AsyncResponseStream *response)
{
    response->print("            <h2 class='network-config'>Network Configuration</h2>");
    response->print("            <table class='info'>");
    response->print("                <tbody>");
    const char *hostname = WifiManager.isEnabled() ? WiFi.getHostname() : "";
    send_info_row(response, "Hostname", hostname);
    send_info_row(response, "MDNS", String(hostname) + ".local");
    if (WifiManager.isEnabled() && WiFi.status() == WL_CONNECTED) {
        send_info_row(response, "WiFi network", WiFi.SSID());
        send_info_row(response, "WiFi IP", WiFi.localIP().toString());
        send_info_row(response, "WiFi subnet", WiFi.subnetMask().toString());
        send_info_row(response, "WiFi default gateway", WiFi.gatewayIP().toString());
        for (int i = 0;; i++) {
            auto dns = WiFi.dnsIP(i);
            if (dns == INADDR_NONE) {
                break;
            }
            send_info_row(response, "WiFi DNS", dns.toString());
        }
    } else if (WifiManager.isEnabled() && RidenDongle::wifiAccessPointActive()) {
        send_info_row(response, "WiFi access point IP", WiFi.softAPIP().toString());
    }
#if defined(ARDUINO_WT32_ETH01)
    if (RidenDongle::ethernetConnected()) {
        send_info_row(response, "Ethernet IP", ETH.localIP().toString());
        send_info_row(response, "Ethernet subnet", ETH.subnetMask().toString());
        send_info_row(response, "Ethernet default gateway", ETH.gatewayIP().toString());
        for (int i = 0;; i++) {
            auto dns = ETH.dnsIP(i);
            if (dns == INADDR_NONE) {
                break;
            }
            send_info_row(response, "Ethernet DNS", dns.toString());
        }
    }
#endif
    response->print("                </tbody>");
    response->print("            </table>");
    response->print("        </div>");
}

void RidenHttpServer::send_services(AsyncResponseStream *response)
{
    response->print("        <div class='box'>");
    response->print("            <h2>Network Services</h2>");
    response->print("            <table class='info'>");
    response->print("                <tbody>");
    send_info_row(response, "Web Server Port", String(this->port(), 10));
    send_info_row(response, "Modbus TCP Port", String(_bridge->port(), 10));
    send_info_row(response, "VXI-11 Port", String(_vxi_server->port(), 10));
    send_info_row(response, "SCPI RAW Port", String(_scpi->port(), 10));
    send_info_row(response, "VISA Resource Address VXI-11", _vxi_server->get_visa_resource());
    send_info_row(response, "VISA Resource Address RAW", _scpi->get_visa_resource());
    response->print("                </tbody>");
    response->print("            </table>");
    response->print("        </div>");
}

void RidenHttpServer::send_connected_clients(AsyncResponseStream *response)
{
    response->print("        <div class='box'>");
    response->print("            <h2>Connected Clients</h2>");
    response->print("            <table class='clients'>");
    response->print("                <thead><tr>");
    response->print("                <th>IP address</th>");
    response->print("                <th>Protocol</th>");
    response->print("                <th></th>");
    response->print("                </tr></thead>");
    response->print("                <tbody>");
    for (auto const &ip : _vxi_server->get_connected_clients()) {
        send_client_row(response, ip, vxi11_protocol);
    }    
    for (auto const &ip : _scpi->get_connected_clients()) {
        send_client_row(response, ip, scpi_protocol);
    }
    for (auto const &ip : _bridge->get_connected_clients()) {
        send_client_row(response, ip, modbustcp_protocol);
    }
    response->print("                </tbody>");
    response->print("            </table>");
    response->print("        </div>");
}

void RidenHttpServer::send_client_row(AsyncResponseStream *response, const IPAddress &ip, const String protocol)
{
    response->print("<tr>");
    response->print("<td>");
    response->print(ip.toString());
    response->print("</td>");
    response->print("<td>");
    response->print(protocol);
    response->print("</td>");
    response->print("<td><form method='post' action='/disconnect_client/'>");
    response->print("<input type='hidden' name='ip' value='" + ip.toString() + "'>");
    response->print("<input type='hidden' name='protocol' value='" + protocol + "'>");
    response->print("<input type='submit' value='Disconnect'>");
    response->print("</form></td>");
    response->print("</tr>");
}

void RidenHttpServer::send_info_row(AsyncResponseStream *response, const String key, const String value)
{
    response->print("                    <tr>");
    response->print("                        <th>");
    response->print(key);
    response->print("</th>");
    response->print("                        <td>");
    response->print(value);
    response->print("</td>");
    response->print("                    </tr>");
}

void RidenHttpServer::handle_not_found(AsyncWebServerRequest *request)
{
    request->send(404, "text/plain", "404: Not found");
}

void RidenHttpServer::handle_modbus_qps(AsyncWebServerRequest *request)
{
    AsyncResponseStream *response = request->beginResponseStream("text/html", HTTP_SMALL_RESPONSE_BUFFER_SIZE);
    response->print(HTML_HEADER);
    unsigned long start = millis();
    double voltage;
    for (int i = 0; i < 200; i++) {
        _modbus->get_voltage_set(voltage);
        yield();
    }
    unsigned long end = millis();
    double qps = 1000.0 * double(100) / double(end - start);
    LOG_F("qps = %f\r\n", qps);
    response->print("<p>Result = ");
    response->print(String(qps, 1));
    response->print(" queries/second</p>");
    response->print(HTML_FOOTER);
    response->print("");
    request->send(response);
}

void RidenHttpServer::handle_lxi_identification(AsyncWebServerRequest *request)
{
    String model = _modbus->get_type();
    String serial_number = get_serial_number();
    String firmware_version = get_firmware_version();
    String ip;
    String subnet_mask;
    String mac_address;
    String gateway;
    const char *hostname = "";
    if (WifiManager.isEnabled()) {
        ip = WiFi.localIP().toString();
        subnet_mask = WiFi.subnetMask().toString();
        mac_address = WiFi.macAddress();
        gateway = WiFi.gatewayIP().toString();
        hostname = WiFi.getHostname();
    }
    // The values to be substituted
    const char *values[] = {
        model.c_str(),
        serial_number.c_str(),
        firmware_version.c_str(),
        hostname,
        ip.c_str(),
        subnet_mask.c_str(),
        mac_address.c_str(),
        gateway.c_str(),
        _vxi_server->get_visa_resource(),
        _scpi->get_visa_resource(),
        0 // Guard against wrong parameters, such as ${9999}
    };
    TinyTemplateEngineMemoryReader reader(LXI_IDENTIFICATION_TEMPLATE);
    reader.keepLineEnds(true);

    AsyncResponseStream *response = request->beginResponseStream("text/html", HTTP_SMALL_RESPONSE_BUFFER_SIZE);
    response->setContentType("text/xml");
    TinyTemplateEngine engine(reader);
    engine.start(values);
    while (const char *line = engine.nextLine()) {
        response->print(line);
    }
    engine.end();
    request->send(response);
}

String RidenHttpServer::get_firmware_version()
{
    uint16_t firmware_version = 0;
    if (!_modbus->get_firmware_version(firmware_version)) {
        return "Unavailable";
    }
    char firmware_version_string[8];
    snprintf(firmware_version_string, sizeof(firmware_version_string), "%u.%02u",
             firmware_version / 100u, firmware_version % 100u);
    return firmware_version_string;
}

String RidenHttpServer::get_serial_number()
{
    uint32_t serial_number = 0;
    if (!_modbus->get_serial_number(serial_number)) {
        return "Unavailable";
    }
    char serial_number_string[11];
    snprintf(serial_number_string, sizeof(serial_number_string), "%08lu",
             static_cast<unsigned long>(serial_number));
    return serial_number_string;
}
