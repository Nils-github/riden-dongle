#ifndef RidenStatus_h
#define RidenStatus_h

#include "Arduino.h"
#include "stdlib_noniso.h"

#include "AsyncTCP.h"
#include "ESPAsyncWebServer.h"
#include "WiFi.h"
#include <FS.h>
#include <freertos/semphr.h>
#include <riden_modbus/riden_modbus.h>

// typedef std::function<void(uint8_t *data, size_t len)> WSLMessageHandler;
// typedef std::function<void(const String& msg)> WSLStringMessageHandler;
namespace RidenDongle
{
class RidenStatusClass
{
  public:
    void begin(AsyncWebServer *server, RidenModbus *modbus, const char *url = "/ridenstatus");
    void start();
    void end();
    size_t getConnectionCount();
    void sendStatus();
    bool updateStatus(bool full=false);
    bool getAllValues(RidenDongle::AllValues& values);
    bool queueSetVoltage(double voltage);
    bool queueSetCurrent(double current);
    bool queueSetM0Ovp(double voltage);
    bool queueSetM0Ocp(double current);
    bool queueToggleOutput();
    bool queueLoadPreset(uint8_t presetIndex);
    bool queueStorePreset(uint8_t presetIndex);
    bool queueRefreshPresets();
    bool loadControlMode(bool& networkControl);
    bool saveControlMode(bool networkControl);
    void loop();

  private:
    enum class SdLogError : uint8_t {
        None,
        MissingCard,
        FullCard,
        WriteFailed,
    };

    struct GraphState {
        bool statusRunning;
        bool running;
        bool loggingEnabled;
        bool sdAvailable;
        bool sdFull;
        SdLogError error;
    };

    enum class CommandType {
        SetVoltage,
        SetCurrent,
        SetM0Ovp,
        SetM0Ocp,
        ToggleOutput,
        LoadPreset,
        StorePreset,
        RefreshPresets,
    };

    struct Command {
        CommandType type;
        double value;
    };

    static constexpr size_t COMMAND_QUEUE_CAPACITY = 8;

    AsyncWebServer *_server;
    RidenModbus *_modbus;
    AsyncWebSocket *_ws;
    TaskHandle_t _xHandle;
    RidenDongle::AllValues _allValues{};
    portMUX_TYPE _statusMux = portMUX_INITIALIZER_UNLOCKED;
    portMUX_TYPE _commandMux = portMUX_INITIALIZER_UNLOCKED;
    portMUX_TYPE _graphMux = portMUX_INITIALIZER_UNLOCKED;
    SemaphoreHandle_t _sdAccessMutex = nullptr;
    Command _commandQueue[COMMAND_QUEUE_CAPACITY]{};
    size_t _commandHead = 0;
    size_t _commandTail = 0;
    size_t _commandCount = 0;
    bool _hasValues = false;
    bool _started = false;
    bool _graphRunning = false;
    bool _sdAvailable = false;
    bool _sdFull = false;
    bool _sdLoggingEnabled = false;
    SdLogError _sdLogError = SdLogError::None;
    File _sdLogFile;
    char _activeSdLogPath[20]{};
    uint32_t _logStartMillis = 0;
    uint32_t _lastSdSpaceCheck = 0;
    uint32_t _lastSdStatusCheck = 0;
    bool enqueueCommand(CommandType type, double value = 0.0);
    bool dequeueCommand(Command& command);
    void processCommand(const Command& command);
    void _setGraphRunning(bool running);
    void _setSdLoggingEnabled(bool enabled);
    GraphState _getGraphState();
    String _graphStatusJson();
    const char* _sdLogErrorMessage(SdLogError error);
    SdLogError _currentSdError();
    void _initializeSdCard();
    void _checkSdCardStatus();
    bool _openSdLogFile();
    void _writeSdLogSample();
    void _closeSdLogFile();
    void _failSdLogging(SdLogError error);
    String _serializeAllValues(const RidenDongle::AllValues& values);
};

} // namespace RidenDongle

extern RidenDongle::RidenStatusClass RidenStatus;

#endif