#include "RidenStatus.h"
#include <assert.h>
#include <LittleFS.h>
#include <SD.h>
#include <SPI.h>
#include <NetworkUtils.h>
#include <WifiManager.h>
#include <riden_modbus/riden_modbus_registers.h>
#include <cmath>
#include <cstdio>
#include <memory>
#include <sys/time.h>
#include <time.h>

using namespace RidenDongle;

RidenStatusClass RidenStatus;

namespace
{
constexpr uint8_t SD_MISO_PIN = 36;
constexpr uint8_t SD_MOSI_PIN = 32;
constexpr uint8_t SD_SCLK_PIN = 15;
constexpr uint8_t SD_CS_PIN = 14;
constexpr uint32_t SD_SPI_FREQUENCY = 4000000;
constexpr char CONTROL_MODE_FILE[] = "/.controlmode";

class SdAccessGuard
{
public:
    SdAccessGuard(SemaphoreHandle_t mutex, TickType_t timeout)
        : _mutex(mutex), _locked(mutex && xSemaphoreTake(mutex, timeout) == pdTRUE)
    {
    }

    ~SdAccessGuard()
    {
        if (_locked) {
            xSemaphoreGive(_mutex);
        }
    }

    explicit operator bool() const
    {
        return _locked;
    }

private:
    SemaphoreHandle_t _mutex;
    bool _locked;
};

struct SdDownloadSource
{
    SemaphoreHandle_t mutex = nullptr;
    File file;
    size_t size = 0;

    ~SdDownloadSource()
    {
        if (file) {
            SdAccessGuard lock(mutex, portMAX_DELAY);
            if (lock) {
                file.close();
            }
        }
    }
};

String sdLogFilenameFromPath(const char* path)
{
    String filename(path ? path : "");
    const int separator = filename.lastIndexOf('/');
    if (separator >= 0) {
        filename = filename.substring(separator + 1);
    }
    return filename;
}

bool isSdLogFilename(const String& filename)
{
    if (filename.length() != 12 || filename.substring(0, 3) != "LOG" ||
        filename.substring(8) != ".CSV") {
        return false;
    }
    for (size_t index = 3; index < 8; ++index) {
        if (filename[index] < '0' || filename[index] > '9') {
            return false;
        }
    }
    return true;
}
}

static String jsonNumber(double value)
{
    return std::isfinite(value) ? String(value) : "null";
}

void RidenStatusClass::begin(AsyncWebServer *server, RidenModbus *modbus, const char *url)
{
    _server = server;
    _modbus = modbus;
    if (!_sdAccessMutex) {
        _sdAccessMutex = xSemaphoreCreateMutex();
    }
    if (_sdAccessMutex) {
        _initializeSdCard();
    } else {
        portENTER_CRITICAL(&_graphMux);
        _sdAvailable = false;
        _sdFull = false;
        _sdLogError = SdLogError::WriteFailed;
        portEXIT_CRITICAL(&_graphMux);
        log_printf("Unable to create MicroSD access mutex\n");
    }

    if (_ws) {
        delete _ws;
        _ws = nullptr;
    }
    _ws = new AsyncWebSocket("/ws_ridenstatus");

    _ws->onEvent([this](AsyncWebSocket *server, AsyncWebSocketClient *client, AwsEventType type, void *arg, uint8_t *data, size_t len) {
        switch (type) {
        case WS_EVT_PING:
        case WS_EVT_PONG:
        case WS_EVT_ERROR:
            break;
        case WS_EVT_CONNECT:
            log_printf("WebSocket client #%lu connected from %s\n", client->id(), client->remoteIP().toString().c_str());
            client->setCloseClientOnQueueFull(true);
            break;
        case WS_EVT_DISCONNECT:
            log_printf("WebSocket client #%lu disconnected\n", client->id());
            break;
        case WS_EVT_DATA:
            // AwsFrameInfo *info = (AwsFrameInfo*)arg;
            // if (info->final && info->index == 0 && info->len == len && info->opcode == WS_TEXT) {
            //   data[len] = 0;
            // }
            break;
        }
    });

    if (_ws != nullptr) {
        _server->addHandler(_ws);
    }

    if (url && *url) {
        String statusRoute = String(url);
        String statusHtmlRoute = statusRoute.endsWith(".html") ? statusRoute : statusRoute + ".html";

        _server->on(statusRoute.c_str(), HTTP_GET, [this](AsyncWebServerRequest *request) {
            if (LittleFS.exists("/html/control.html")) {
                request->send(LittleFS, "/html/control.html", "text/html");
            } else {
                request->send(404, "text/plain", "PSU Control page not found.");
            }
        });

        if (statusRoute != statusHtmlRoute) {
            _server->on(statusHtmlRoute.c_str(), HTTP_GET, [this](AsyncWebServerRequest *request) {
                if (LittleFS.exists("/html/control.html")) {
                    request->send(LittleFS, "/html/control.html", "text/html");
                } else {
                    request->send(404, "text/plain", "PSU Control page not found.");
                }
            });
        }
    }

    _server->on("/graph/status", HTTP_GET, [this](AsyncWebServerRequest *request) {
        request->send(200, "application/json", _graphStatusJson());
    });

    _server->on("/sd/files", HTTP_GET, [this](AsyncWebServerRequest *request) {
        const GraphState state = _getGraphState();
        if (!state.sdAvailable) {
            request->send(409, "application/json", "{\"error\":\"MicroSD card not found.\"}");
            return;
        }

        SdAccessGuard lock(_sdAccessMutex, pdMS_TO_TICKS(1000));
        if (!lock) {
            request->send(503, "application/json", "{\"error\":\"MicroSD card is busy.\"}");
            return;
        }
        if (SD.cardType() == CARD_NONE) {
            request->send(409, "application/json", "{\"error\":\"MicroSD card not found.\"}");
            return;
        }

        File root = SD.open("/");
        if (!root || !root.isDirectory()) {
            request->send(500, "application/json", "{\"error\":\"Unable to read the MicroSD card.\"}");
            return;
        }

        String json = "{\"files\":[";
        bool firstFile = true;
        File entry = root.openNextFile();
        while (entry) {
            if (!entry.isDirectory()) {
                const String filename = sdLogFilenameFromPath(entry.name());
                const String path = "/" + filename;
                if (isSdLogFilename(filename) && path != _activeSdLogPath) {
                    if (!firstFile) {
                        json += ',';
                    }
                    json += "{\"name\":\"";
                    json += filename;
                    json += "\",\"size\":";
                    json += String(static_cast<unsigned long>(entry.size()));
                    json += '}';
                    firstFile = false;
                }
            }
            entry.close();
            entry = root.openNextFile();
        }
        root.close();
        const bool activeLog = _activeSdLogPath[0] != '\0';
        json += "],\"active\":";
        json += activeLog ? "true" : "false";
        json += '}';
        request->send(200, "application/json", json);
    });

    _server->on("/sd/download", HTTP_GET, [this](AsyncWebServerRequest *request) {
        const GraphState state = _getGraphState();
        if (!state.sdAvailable) {
            request->send(409, "application/json", "{\"error\":\"MicroSD card not found.\"}");
            return;
        }

        const AsyncWebParameter* parameter = request->getParam("file");
        if (!parameter || !isSdLogFilename(parameter->value())) {
            request->send(400, "application/json", "{\"error\":\"Invalid log file name.\"}");
            return;
        }

        const String filename = parameter->value();
        const String path = "/" + filename;
        std::shared_ptr<SdDownloadSource> source = std::make_shared<SdDownloadSource>();
        source->mutex = _sdAccessMutex;
        {
            SdAccessGuard lock(_sdAccessMutex, pdMS_TO_TICKS(1000));
            if (!lock) {
                request->send(503, "application/json", "{\"error\":\"MicroSD card is busy.\"}");
                return;
            }
            if (SD.cardType() == CARD_NONE) {
                request->send(409, "application/json", "{\"error\":\"MicroSD card not found.\"}");
                return;
            }
            if (path == _activeSdLogPath) {
                request->send(409, "application/json", "{\"error\":\"Stop SD logging before downloading the active log.\"}");
                return;
            }

            source->file = SD.open(path, FILE_READ);
            if (!source->file || source->file.isDirectory()) {
                if (source->file) {
                    source->file.close();
                }
                request->send(404, "application/json", "{\"error\":\"Log file not found.\"}");
                return;
            }
            source->size = source->file.size();
        }

        AsyncWebServerResponse *response = request->beginResponse(
            "text/csv", source->size, [source](uint8_t *buffer, size_t maxLength, size_t index) {
                (void)index;
                SdAccessGuard lock(source->mutex, portMAX_DELAY);
                return lock ? source->file.read(buffer, maxLength) : 0;
            });
        if (!response) {
            request->send(500, "application/json", "{\"error\":\"Unable to start the log download.\"}");
            return;
        }
        String contentDisposition = "attachment; filename=\"";
        contentDisposition += filename;
        contentDisposition += '"';
        response->addHeader("Content-Disposition", contentDisposition);
        request->send(response);
    });

    _server->on("/sd/delete", HTTP_POST, [this](AsyncWebServerRequest *request) {
        const GraphState state = _getGraphState();
        if (!state.sdAvailable) {
            request->send(409, "application/json", "{\"error\":\"MicroSD card not found.\"}");
            return;
        }

        const AsyncWebParameter* parameter = request->getParam("file", true);
        if (!parameter || !isSdLogFilename(parameter->value())) {
            request->send(400, "application/json", "{\"error\":\"Invalid log file name.\"}");
            return;
        }

        const String filename = parameter->value();
        const String path = "/" + filename;
        SdAccessGuard lock(_sdAccessMutex, pdMS_TO_TICKS(1000));
        if (!lock) {
            request->send(503, "application/json", "{\"error\":\"MicroSD card is busy.\"}");
            return;
        }
        if (SD.cardType() == CARD_NONE) {
            request->send(409, "application/json", "{\"error\":\"MicroSD card not found.\"}");
            return;
        }
        if (path == _activeSdLogPath) {
            request->send(409, "application/json", "{\"error\":\"Stop SD logging before deleting the active log.\"}");
            return;
        }
        if (!SD.exists(path)) {
            request->send(404, "application/json", "{\"error\":\"Log file not found.\"}");
            return;
        }
        if (!SD.remove(path)) {
            request->send(500, "application/json", "{\"error\":\"Unable to delete the log file.\"}");
            return;
        }

        request->send(200, "application/json", "{\"deleted\":true}");
    });

    _server->on("/graph/control", HTTP_POST, [this](AsyncWebServerRequest *request) {
        const AsyncWebParameter *parameter = request->getParam("running", true);
        if (!parameter || (parameter->value() != "true" && parameter->value() != "false")) {
            request->send(400, "application/json", "{\"error\":\"Invalid graph state.\"}");
            return;
        }

        const bool running = parameter->value() == "true";
        const GraphState state = _getGraphState();
        if (running && state.loggingEnabled && !state.sdAvailable) {
            request->send(409, "application/json", "{\"error\":\"MicroSD card not found.\"}");
            return;
        }
        if (running && state.loggingEnabled && state.sdFull) {
            request->send(409, "application/json", "{\"error\":\"MicroSD card is full.\"}");
            return;
        }

        _setGraphRunning(running);
        request->send(200, "application/json", _graphStatusJson());
    });

    _server->on("/graph/logging", HTTP_POST, [this](AsyncWebServerRequest *request) {
        const AsyncWebParameter *parameter = request->getParam("enabled", true);
        if (!parameter || (parameter->value() != "true" && parameter->value() != "false")) {
            request->send(400, "application/json", "{\"error\":\"Invalid logging state.\"}");
            return;
        }

        const bool enabled = parameter->value() == "true";
        const GraphState state = _getGraphState();
        if (enabled && !state.sdAvailable) {
            request->send(409, "application/json", "{\"error\":\"MicroSD card not found.\"}");
            return;
        }
        if (enabled && state.sdFull) {
            request->send(409, "application/json", "{\"error\":\"MicroSD card is full.\"}");
            return;
        }

        _setSdLoggingEnabled(enabled);
        request->send(200, "application/json", _graphStatusJson());
    });
}

size_t RidenStatusClass::getConnectionCount()
{
    return _ws->count();
}

static unsigned long lasttime = 0;
void RidenStatusClass::loop()
{
    Command command;
    if (dequeueCommand(command))
        processCommand(command);

    const bool wifiAvailable = WifiManager.isEnabled() &&
        (WiFi.status() == WL_CONNECTED || wifiAccessPointActive());
    const bool networkAvailable = wifiAvailable || ethernetConnected();
    if (!networkAvailable && _ws != nullptr && getConnectionCount() > 0) {
        _ws->closeAll(1001, "Network connection lost");
    }

    unsigned long now = millis();
    const GraphState state = _getGraphState();

    {
        SdAccessGuard lock(_sdAccessMutex, 0);
        if (lock) {
            if (state.loggingEnabled && !state.running) {
                _checkSdCardStatus();
            }

            if (!state.running || !state.loggingEnabled) {
                _closeSdLogFile();
            } else if (!_sdLogFile) {
                _openSdLogFile();
            }
        }
    }

    if (now - lasttime > 200) {
        if (state.statusRunning && updateStatus(false)) {
            if (state.running && state.loggingEnabled) {
                SdAccessGuard lock(_sdAccessMutex, 0);
                if (lock && _sdLogFile) {
                    _writeSdLogSample();
                }
            }
            if (networkAvailable && _ws != nullptr && getConnectionCount() > 0) {
                sendStatus();
            }
        }
        lasttime = now;
    }
}

bool RidenStatusClass::queueSetVoltage(double voltage)
{
    return enqueueCommand(CommandType::SetVoltage, voltage);
}

bool RidenStatusClass::queueSetCurrent(double current)
{
    return enqueueCommand(CommandType::SetCurrent, current);
}

bool RidenStatusClass::queueSetM0Ovp(double voltage)
{
    return enqueueCommand(CommandType::SetM0Ovp, voltage);
}

bool RidenStatusClass::queueSetM0Ocp(double current)
{
    return enqueueCommand(CommandType::SetM0Ocp, current);
}

bool RidenStatusClass::queueToggleOutput()
{
    return enqueueCommand(CommandType::ToggleOutput);
}

bool RidenStatusClass::queueLoadPreset(uint8_t presetIndex)
{
    if (presetIndex < 1 || presetIndex > NUMBER_OF_PRESETS) {
        return false;
    }
    return enqueueCommand(CommandType::LoadPreset, presetIndex);
}

bool RidenStatusClass::queueStorePreset(uint8_t presetIndex)
{
    if (presetIndex < 1 || presetIndex > NUMBER_OF_PRESETS) {
        return false;
    }
    return enqueueCommand(CommandType::StorePreset, presetIndex);
}

bool RidenStatusClass::queueRefreshPresets()
{
    return enqueueCommand(CommandType::RefreshPresets);
}

bool RidenStatusClass::enqueueCommand(CommandType type, double value)
{
    portENTER_CRITICAL(&_commandMux);
    if (_commandCount == COMMAND_QUEUE_CAPACITY) {
        portEXIT_CRITICAL(&_commandMux);
        return false;
    }

    _commandQueue[_commandTail] = {type, value};
    _commandTail = (_commandTail + 1) % COMMAND_QUEUE_CAPACITY;
    ++_commandCount;
    portEXIT_CRITICAL(&_commandMux);
    return true;
}

bool RidenStatusClass::dequeueCommand(Command& command)
{
    portENTER_CRITICAL(&_commandMux);
    if (_commandCount == 0) {
        portEXIT_CRITICAL(&_commandMux);
        return false;
    }

    command = _commandQueue[_commandHead];
    _commandHead = (_commandHead + 1) % COMMAND_QUEUE_CAPACITY;
    --_commandCount;
    portEXIT_CRITICAL(&_commandMux);
    return true;
}

void RidenStatusClass::processCommand(const Command& command)
{
    bool success = false;
    switch (command.type) {
    case CommandType::SetVoltage:
        success = _modbus->set_voltage_set(command.value) &&
            _modbus->set_preset_voltage_out(0, command.value);
        if (success) {
            portENTER_CRITICAL(&_statusMux);
            _allValues.voltage_set = command.value;
            _allValues.preset_m0.voltage = command.value;
            portEXIT_CRITICAL(&_statusMux);
        }
        break;
    case CommandType::SetCurrent:
        success = _modbus->set_current_set(command.value) &&
            _modbus->set_preset_current_out(0, command.value);
        if (success) {
            portENTER_CRITICAL(&_statusMux);
            _allValues.current_set = command.value;
            _allValues.preset_m0.current = command.value;
            portEXIT_CRITICAL(&_statusMux);
        }
        break;
    case CommandType::SetM0Ovp:
        success = _modbus->set_preset_over_voltage_protection(0, command.value);
        if (success) {
            portENTER_CRITICAL(&_statusMux);
            _allValues.preset_m0.over_voltage_protection = command.value;
            portEXIT_CRITICAL(&_statusMux);
        }
        break;
    case CommandType::SetM0Ocp:
        success = _modbus->set_preset_over_current_protection(0, command.value);
        if (success) {
            portENTER_CRITICAL(&_statusMux);
            _allValues.preset_m0.over_current_protection = command.value;
            portEXIT_CRITICAL(&_statusMux);
        }
        break;
    case CommandType::ToggleOutput: {
        bool outputOn;
        if (_modbus->get_output_on(outputOn))
            success = _modbus->set_output_on(!outputOn);
        break;
    }
    case CommandType::LoadPreset: {
        success = _modbus->set_preset(static_cast<uint8_t>(command.value));
        Preset loadedSettings;
        if (success) {
            success = _modbus->get_preset(0, loadedSettings);
        }
        if (success) {
            portENTER_CRITICAL(&_statusMux);
            _allValues.preset_m0 = loadedSettings;
            portEXIT_CRITICAL(&_statusMux);
        }
        break;
    }
    case CommandType::StorePreset: {
        const uint8_t presetIndex = static_cast<uint8_t>(command.value);
        Preset presetSettings;
        double voltageSetpoint;
        double currentSetpoint;
        double m0Ovp;
        double m0Ocp;
        Preset storedSettings;
        success = _modbus->get_preset_over_voltage_protection(0, m0Ovp) &&
            _modbus->get_preset_over_current_protection(0, m0Ocp);
        if (success) {
            success = _modbus->get_voltage_set(voltageSetpoint);
        }
        if (success) {
            success = _modbus->get_current_set(currentSetpoint);
        }
        if (success) {
            success = _modbus->get_preset(presetIndex - 1, presetSettings);
        }
        if (success) {
            presetSettings.voltage = voltageSetpoint;
            presetSettings.current = currentSetpoint;
            presetSettings.over_voltage_protection = m0Ovp;
            presetSettings.over_current_protection = m0Ocp;
            success = _modbus->set_preset(presetIndex - 1, presetSettings);
        }
        if (success) {
            success = _modbus->get_preset(presetIndex - 1, storedSettings);
        }
        if (success) {
            portENTER_CRITICAL(&_statusMux);
            _allValues.presets[presetIndex - 1] = storedSettings;
            portEXIT_CRITICAL(&_statusMux);
        }
        break;
    }
    case CommandType::RefreshPresets:
        if (_modbus->is_connected()) {
            success = updateStatus(true);
        } else if (_modbus->networkControlRequested()) {
            success = enqueueCommand(CommandType::RefreshPresets);
        }
        break;
    }

    if (!success) {
        log_printf("Queued Modbus command failed\n");
    }
}

// Serializes all values from the provided AllValues struct into a JSON string for WebSocket transmission.
// Input: const RidenDongle::AllValues& v - the structure containing all status values.
// Output: String - a JSON representation of all values.
String RidenStatusClass::_serializeAllValues(const RidenDongle::AllValues& v) {
    String json = "{";
    const GraphState state = _getGraphState();

    // Scalars
    json += "\"system_temperature_celsius\":" + jsonNumber(v.system_temperature_celsius) + ",";
    json += "\"system_temperature_fahrenheit\":" + jsonNumber(v.system_temperature_fahrenheit) + ",";
    json += "\"voltage_set\":" + jsonNumber(v.voltage_set) + ",";
    json += "\"current_set\":" + jsonNumber(v.current_set) + ",";
    json += "\"voltage_out\":" + jsonNumber(v.voltage_out) + ",";
    json += "\"current_out\":" + jsonNumber(v.current_out) + ",";
    json += "\"power_out\":" + jsonNumber(v.power_out) + ",";
    json += "\"voltage_in\":" + jsonNumber(v.voltage_in) + ",";
    json += "\"keypad_locked\":" + String(v.keypad_locked ? "true" : "false") + ",";
    json += "\"protection\":" + String(static_cast<int>(v.protection)) + ",";
    json += "\"output_mode\":" + String(static_cast<int>(v.output_mode)) + ",";
    json += "\"output_on\":" + String(v.output_on ? "true" : "false") + ",";
    json += "\"current_range\":" + String(v.current_range) + ",";
    json += "\"is_battery_mode\":" + String(v.is_battery_mode ? "true" : "false") + ",";
    json += "\"voltage_battery\":" + jsonNumber(v.voltage_battery) + ",";
    json += "\"probe_temperature_celsius\":" + jsonNumber(v.probe_temperature_celsius) + ",";
    json += "\"probe_temperature_fahrenheit\":" + jsonNumber(v.probe_temperature_fahrenheit) + ",";
    json += "\"ah\":" + jsonNumber(v.ah) + ",";
    json += "\"wh\":" + jsonNumber(v.wh) + ",";
    json += "\"voltage_max\":" + String(_modbus->get_max_voltage()) + ",";
    json += "\"current_max\":" + String(_modbus->get_max_current()) + ",";
    json += "\"m0_ovp\":" + jsonNumber(v.preset_m0.over_voltage_protection) + ",";
    json += "\"m0_ocp\":" + jsonNumber(v.preset_m0.over_current_protection) + ",";
    json += "\"is_take_ok\":" + String(v.is_take_ok ? "true" : "false") + ",";
    json += "\"is_take_out\":" + String(v.is_take_out ? "true" : "false") + ",";
    json += "\"is_power_on_boot\":" + String(v.is_power_on_boot ? "true" : "false") + ",";
    json += "\"is_buzzer_enabled\":" + String(v.is_buzzer_enabled ? "true" : "false") + ",";
    json += "\"is_logo\":" + String(v.is_logo ? "true" : "false") + ",";
    json += "\"language\":" + String(v.language) + ",";
    json += "\"brightness\":" + String(v.brightness) + ",";
    json += "\"graph_running\":" + String(state.running ? "true" : "false") + ",";
    json += "\"sd_logging\":" + String(state.loggingEnabled ? "true" : "false") + ",";
    json += "\"sd_available\":" + String(state.sdAvailable ? "true" : "false") + ",";
    json += "\"sd_full\":" + String(state.sdFull ? "true" : "false") + ",";
    json += "\"sd_error\":\"" + String(_sdLogErrorMessage(state.error)) + "\",";

    // Presets as array of objects
    json += "\"presets\":[";
    for (size_t i = 0; i < NUMBER_OF_PRESETS; ++i) {
        // Ensure all preset fields are initialized
        float voltage = std::isfinite(v.presets[i].voltage) ? v.presets[i].voltage : 0.0f;
        float current = std::isfinite(v.presets[i].current) ? v.presets[i].current : 0.0f;
        float ovp = std::isfinite(v.presets[i].over_voltage_protection) ? v.presets[i].over_voltage_protection : 0.0f;
        float ocp = std::isfinite(v.presets[i].over_current_protection) ? v.presets[i].over_current_protection : 0.0f;

        if (i > 0) json += ",";
        json += "{";
        json += "\"voltage\":" + String(voltage) + ",";
        json += "\"current\":" + String(current) + ",";
        json += "\"over_voltage_protection\":" + String(ovp) + ",";
        json += "\"over_current_protection\":" + String(ocp);
        json += "}";
    }
    json += "]";

    json += "}";

    return json;
}


void RidenStatusClass::sendStatus()
{
    RidenDongle::AllValues values;
    if (getAllValues(values))
        _ws->textAll(_serializeAllValues(values));
}

bool RidenStatusClass::updateStatus(bool full)
{
    RidenDongle::AllValues values;
    portENTER_CRITICAL(&_statusMux);
    values = _allValues;
    portEXIT_CRITICAL(&_statusMux);

    if (!_modbus->get_all_values(values, !full))
        return false;

    portENTER_CRITICAL(&_statusMux);
    _allValues = values;
    if (full)
        _hasValues = true;
    portEXIT_CRITICAL(&_statusMux);
    return true;
}

bool RidenStatusClass::getAllValues(RidenDongle::AllValues& values)
{
    portENTER_CRITICAL(&_statusMux);
    values = _allValues;
    bool hasValues = _hasValues;
    portEXIT_CRITICAL(&_statusMux);
    return hasValues;
}

void RidenStatusClass::end()
{
    portENTER_CRITICAL(&_graphMux);
    _started = false;
    _graphRunning = false;
    portEXIT_CRITICAL(&_graphMux);
}

void RidenStatusClass::start()
{
    portENTER_CRITICAL(&_graphMux);
    _started = true;
    _graphRunning = true;
    portEXIT_CRITICAL(&_graphMux);
    updateStatus(true);
}

void RidenStatusClass::_setGraphRunning(bool running)
{
    portENTER_CRITICAL(&_graphMux);
    _graphRunning = running;
    portEXIT_CRITICAL(&_graphMux);
}

void RidenStatusClass::_setSdLoggingEnabled(bool enabled)
{
    portENTER_CRITICAL(&_graphMux);
    _sdLoggingEnabled = enabled;
    _sdLogError = SdLogError::None;
    portEXIT_CRITICAL(&_graphMux);
}

RidenStatusClass::GraphState RidenStatusClass::_getGraphState()
{
    GraphState state;
    portENTER_CRITICAL(&_graphMux);
    state.statusRunning = _started;
    state.running = _graphRunning;
    state.loggingEnabled = _sdLoggingEnabled;
    state.sdAvailable = _sdAvailable;
    state.sdFull = _sdFull;
    state.error = _sdLogError;
    portEXIT_CRITICAL(&_graphMux);
    return state;
}

String RidenStatusClass::_graphStatusJson()
{
    const GraphState state = _getGraphState();

    String json = "{\"running\":";
    json += state.running ? "true" : "false";
    json += ",\"logging\":";
    json += state.loggingEnabled ? "true" : "false";
    json += ",\"sdAvailable\":";
    json += state.sdAvailable ? "true" : "false";
    json += ",\"sdFull\":";
    json += state.sdFull ? "true" : "false";
    json += ",\"error\":\"";
    json += _sdLogErrorMessage(state.error);
    json += "\"}";
    return json;
}

const char* RidenStatusClass::_sdLogErrorMessage(SdLogError error)
{
    switch (error) {
    case SdLogError::MissingCard:
        return "MicroSD card not found.";
    case SdLogError::FullCard:
        return "MicroSD card is full.";
    case SdLogError::WriteFailed:
        return "Unable to write to the MicroSD card.";
    case SdLogError::None:
    default:
        return "";
    }
}

RidenStatusClass::SdLogError RidenStatusClass::_currentSdError()
{
    if (SD.cardType() == CARD_NONE) {
        return SdLogError::MissingCard;
    }

    const uint64_t totalBytes = SD.totalBytes();
    return totalBytes == 0 || SD.usedBytes() >= totalBytes
        ? SdLogError::FullCard
        : SdLogError::WriteFailed;
}

void RidenStatusClass::_initializeSdCard()
{
    SPI.begin(SD_SCLK_PIN, SD_MISO_PIN, SD_MOSI_PIN, SD_CS_PIN);
    const bool mounted = SD.begin(SD_CS_PIN, SPI, SD_SPI_FREQUENCY);
    const bool available = mounted && SD.cardType() != CARD_NONE;
    const uint64_t totalBytes = available ? SD.totalBytes() : 0;
    const uint64_t usedBytes = available ? SD.usedBytes() : 0;
    const bool full = available && totalBytes > 0 && usedBytes >= totalBytes;

    portENTER_CRITICAL(&_graphMux);
    _sdAvailable = available;
    _sdFull = full;
    _sdLogError = SdLogError::None;
    portEXIT_CRITICAL(&_graphMux);
    _lastSdStatusCheck = millis();

    if (!available) {
        log_printf("MicroSD card not found or FAT mount failed\n");
    } else if (full) {
        log_printf("MicroSD card is full\n");
    } else {
        log_printf("MicroSD card mounted\n");
    }
}

bool RidenStatusClass::loadControlMode(bool& networkControl)
{
    SdAccessGuard lock(_sdAccessMutex, pdMS_TO_TICKS(1000));
    if (!lock || SD.cardType() == CARD_NONE || !SD.exists(CONTROL_MODE_FILE)) {
        return false;
    }

    File file = SD.open(CONTROL_MODE_FILE, FILE_READ);
    if (!file) {
        return false;
    }

    char mode[3]{};
    const size_t bytesRead = file.readBytes(mode, sizeof(mode));
    file.close();
    if (bytesRead != 2 || (mode[0] != 'L' && mode[0] != 'N') || mode[1] != 'C') {
        log_printf("Invalid control mode file on MicroSD card\n");
        return false;
    }

    networkControl = mode[0] == 'N';
    return true;
}

bool RidenStatusClass::saveControlMode(bool networkControl)
{
    SdAccessGuard lock(_sdAccessMutex, pdMS_TO_TICKS(1000));
    if (!lock || SD.cardType() == CARD_NONE) {
        return false;
    }

    File file = SD.open(CONTROL_MODE_FILE, FILE_WRITE);
    if (!file) {
        return false;
    }

    const char* mode = networkControl ? "NC" : "LC";
    const bool written = file.write(reinterpret_cast<const uint8_t*>(mode), 2) == 2;
    file.flush();
    const bool success = written && !file.getWriteError();
    file.close();
    return success;
}

void RidenStatusClass::_checkSdCardStatus()
{
    if (millis() - _lastSdStatusCheck < 1000) {
        return;
    }
    _lastSdStatusCheck = millis();

    if (SD.cardType() == CARD_NONE) {
        _failSdLogging(SdLogError::MissingCard);
        return;
    }

    const uint64_t totalBytes = SD.totalBytes();
    const uint64_t usedBytes = SD.usedBytes();
    if (totalBytes == 0 || usedBytes >= totalBytes) {
        _failSdLogging(SdLogError::FullCard);
        return;
    }

    portENTER_CRITICAL(&_graphMux);
    _sdAvailable = true;
    _sdFull = false;
    portEXIT_CRITICAL(&_graphMux);
}

bool RidenStatusClass::_openSdLogFile()
{
    const GraphState state = _getGraphState();
    if (!state.running || !state.loggingEnabled) {
        return false;
    }
    if (!state.sdAvailable || SD.cardType() == CARD_NONE) {
        _failSdLogging(SdLogError::MissingCard);
        return false;
    }

    const uint64_t totalBytes = SD.totalBytes();
    const uint64_t usedBytes = SD.usedBytes();
    if (state.sdFull || totalBytes == 0 || usedBytes >= totalBytes) {
        _failSdLogging(SdLogError::FullCard);
        return false;
    }

    char path[20];
    for (uint32_t index = 1; index <= 99999; ++index) {
        snprintf(path, sizeof(path), "/LOG%05lu.CSV", static_cast<unsigned long>(index));
        if (SD.exists(path)) {
            continue;
        }

        _sdLogFile = SD.open(path, FILE_WRITE);
        if (!_sdLogFile) {
            break;
        }
        snprintf(_activeSdLogPath, sizeof(_activeSdLogPath), "%s", path);

        static constexpr char header[] = "elapsed_ms,timestamp_local,voltage_set,voltage_out,current_set,current_out\r\n";
        if (_sdLogFile.write(reinterpret_cast<const uint8_t*>(header), sizeof(header) - 1) != sizeof(header) - 1) {
            _failSdLogging(_currentSdError());
            return false;
        }
        _sdLogFile.flush();
        if (_sdLogFile.getWriteError()) {
            _failSdLogging(_currentSdError());
            return false;
        }

        _logStartMillis = millis();
        _lastSdSpaceCheck = _logStartMillis;
        log_printf("MicroSD logging started: %s\n", path);
        return true;
    }

    _failSdLogging(_currentSdError());
    return false;
}

void RidenStatusClass::_writeSdLogSample()
{
    RidenDongle::AllValues values;
    if (!getAllValues(values)) {
        return;
    }

    char timestamp[30] = "";
    timeval currentTime{};
    if (gettimeofday(&currentTime, nullptr) == 0 && currentTime.tv_sec >= 946684800) {
        struct tm localTime{};
        char dateTime[20]{};
        char offset[6];
        char timezone[7] = "Z";
        if (localtime_r(&currentTime.tv_sec, &localTime) &&
            strftime(dateTime, sizeof(dateTime), "%Y-%m-%dT%H:%M:%S", &localTime) == 19 &&
            strftime(offset, sizeof(offset), "%z", &localTime) == 5) {
            timezone[0] = offset[0];
            timezone[1] = offset[1];
            timezone[2] = offset[2];
            timezone[3] = ':';
            timezone[4] = offset[3];
            timezone[5] = offset[4];
            timezone[6] = '\0';
        }
        if (dateTime[0] != '\0') {
            const unsigned milliseconds = static_cast<unsigned>(currentTime.tv_usec / 1000) % 1000;
            snprintf(timestamp, sizeof(timestamp), "%s.%03u%s", dateTime, milliseconds, timezone);
        }
    }

    char row[128];
    const int rowLength = snprintf(
        row, sizeof(row), "%lu,%s,%.3f,%.3f,%.3f,%.3f\r\n",
        static_cast<unsigned long>(millis() - _logStartMillis),
        timestamp,
        values.voltage_set, values.voltage_out, values.current_set, values.current_out);
    if (rowLength <= 0 || static_cast<size_t>(rowLength) >= sizeof(row) ||
        _sdLogFile.write(reinterpret_cast<const uint8_t*>(row), static_cast<size_t>(rowLength)) != static_cast<size_t>(rowLength)) {
        _failSdLogging(_currentSdError());
        return;
    }

    _sdLogFile.flush();
    if (_sdLogFile.getWriteError()) {
        _failSdLogging(_currentSdError());
        return;
    }

    if (millis() - _lastSdSpaceCheck >= 1000) {
        _lastSdSpaceCheck = millis();
        const uint64_t totalBytes = SD.totalBytes();
        const uint64_t usedBytes = SD.usedBytes();
        if (totalBytes > 0 && usedBytes >= totalBytes) {
            _failSdLogging(SdLogError::FullCard);
        }
    }
}

void RidenStatusClass::_closeSdLogFile()
{
    if (_sdLogFile) {
        _sdLogFile.flush();
        _sdLogFile.close();
        log_printf("MicroSD logging stopped\n");
    }
    _activeSdLogPath[0] = '\0';
}

void RidenStatusClass::_failSdLogging(SdLogError error)
{
    portENTER_CRITICAL(&_graphMux);
    _sdLoggingEnabled = false;
    _sdLogError = error;
    if (error == SdLogError::MissingCard) {
        _sdAvailable = false;
    } else if (error == SdLogError::FullCard) {
        _sdFull = true;
    }
    portEXIT_CRITICAL(&_graphMux);

    _closeSdLogFile();
    log_printf("%s\n", _sdLogErrorMessage(error));
}
