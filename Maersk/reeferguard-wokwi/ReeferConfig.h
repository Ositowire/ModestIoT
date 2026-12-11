/**
 * @file ReeferConfig.h
 * @brief Pin mapping, thresholds, MQTT endpoint, and device constants.
 * @author Iker Gabriel Barturen Panez (U202312629)
 */
#pragma once
#include <Arduino.h>
#include <ctime>

/** @brief Hardware pins, thresholds, intervals, and text resources. */
namespace ReeferConfig {
constexpr int START_BUTTON_PIN = 25;
constexpr int END_BUTTON_PIN = 26;
constexpr int DHT_PIN = 15;
constexpr int DOOR_TRIGGER_PIN = 5;
constexpr int DOOR_ECHO_PIN = 18;
constexpr int VENT_TRIGGER_PIN = 19;
constexpr int VENT_ECHO_PIN = 23;
constexpr int RELAY_PIN = 4;
constexpr uint8_t LCD_ADDRESS = 0x27;
constexpr uint8_t LCD_COLUMNS = 16;
constexpr uint8_t LCD_ROWS = 2;
constexpr int DEFAULT_I2C_PIN = -1;
constexpr uint32_t I2C_FREQUENCY_HZ = 100000;
constexpr unsigned long SERIAL_BAUD = 115200;
constexpr unsigned long LOOP_YIELD_MS = 60000;
constexpr uint32_t SCHEDULER_TICK_MS = 50;
constexpr uint8_t SCHEDULER_TIMER_GROUP = 0;
constexpr uint8_t QUEUE_DEPTH = 8;
constexpr uint8_t SENSOR_FAULT_THRESHOLD = 3;
constexpr unsigned long BUTTON_DEBOUNCE_MS = 50;

// The two modes use distinct scheduler slots. Only the slot for the current mode reads a sensor.
constexpr uint32_t DHT_ACTIVE_MS = 2000;     ///< DHT22 minimum is 2000 ms.
constexpr uint32_t DHT_STANDBY_MS = 10000;
constexpr uint32_t SONAR_ACTIVE_MS = 200;    ///< HC-SR04 minimum is 60 ms.
constexpr uint32_t SONAR_STANDBY_MS = 1000;
constexpr uint32_t SONAR_MINIMUM_MS = 60;
constexpr uint32_t TELEMETRY_MS = 10000;
constexpr uint32_t BUTTON_POLL_MS = 50;
constexpr uint8_t MAX_MQTT_ATTEMPTS_PER_SNAPSHOT = 2;
constexpr uint32_t WIFI_STARTUP_WAIT_MS = 5000;
constexpr float NOMINAL_TEMPERATURE_C = 8.0f;
constexpr float MINIMUM_TEMPERATURE_C = 1.0f;
constexpr float MAXIMUM_TEMPERATURE_C = 15.0f;
constexpr float CONDENSATION_TEMPERATURE_C = 12.0f;
constexpr float CONDENSATION_HUMIDITY_PCT = 90.0f;
constexpr float HUMIDITY_PENALTY_START_PCT = 70.0f;
constexpr float HUMIDITY_PENALTY_PER_PERCENT = 0.5f;
constexpr float OPEN_DISTANCE_CM = 40.0f;
constexpr float CPI_SCALE = 100.0f;
constexpr float CPI_TEMPERATURE_SPAN_C = 8.0f;
constexpr time_t MINIMUM_VALID_EPOCH = 1700000000;
constexpr size_t MAC_TEXT_SIZE = 18;
constexpr size_t TIMESTAMP_TEXT_SIZE = 21;
constexpr size_t LCD_BUFFER_SIZE = LCD_COLUMNS + 1;

constexpr int EVENT_DHT_ACTIVE = 1000;
constexpr int EVENT_DHT_STANDBY = 1001;
constexpr int EVENT_DOOR_ACTIVE = 1002;
constexpr int EVENT_DOOR_STANDBY = 1003;
constexpr int EVENT_VENT_ACTIVE = 1004;
constexpr int EVENT_VENT_STANDBY = 1005;
constexpr int EVENT_TELEMETRY = 1006;
constexpr int EVENT_BUTTONS = 1007;
constexpr int COMMAND_START_INSPECTION = 1100;
constexpr int COMMAND_END_INSPECTION = 1101;
constexpr int COMMAND_REFRESH_STATE = 1102;

constexpr char WIFI_SSID[] = "Wokwi-GUEST";
constexpr char WIFI_PASSWORD[] = "";
// The case gives no TOS/Captain Peter broker endpoint. This public broker is for the simulation only.
constexpr char MQTT_BROKER[] = "broker.hivemq.com";
constexpr uint16_t MQTT_PORT = 1883;
constexpr char MQTT_TOPIC[] = "maersk/reeferguard/u202312629/telemetry";
constexpr char MQTT_CLIENT_ID[] = "reeferguard-u202312629";
constexpr char NTP_SERVER[] = "pool.ntp.org";
constexpr char UTC_TIMEZONE[] = "UTC";
constexpr char UNSYNCED_TIME[] = "UNSYNCED";
constexpr char ACTIVE_NAME[] = "ACTIVE";
constexpr char STANDBY_NAME[] = "STAND_BY";
constexpr char FAULT_NAME[] = "FAULT";
constexpr char ERROR_NAME[] = "ERROR";
constexpr char FIELD_MAC[] = "deviceMacAddress";
constexpr char FIELD_MODE[] = "operationMode";
constexpr char FIELD_INSPECTION[] = "inspectionActive";
constexpr char FIELD_CPI[] = "cargoPreservationIndex";
constexpr char FIELD_STATE[] = "systemState";
constexpr char FIELD_RELAY[] = "relayEngaged";
constexpr char FIELD_CREATED_AT[] = "createdAt";
}  // namespace ReeferConfig

using namespace ReeferConfig;

