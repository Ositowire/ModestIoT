/**
 * @file ReeferGuardDevice.h
 * @brief Event-driven sensor, state, display, relay, and network orchestration.
 * @author Iker Gabriel Barturen Panez (U202312629)
 */
#pragma once
#include "ReeferStatus.h"
#include <TimeSynchronizationDriver.h>
#include <WiFi.h>
#include <cmath>
#include <cstring>
#include <ctime>
#include <memory>

/**
 * @brief Mediates physical inputs, safety decisions, local outputs, and queued telemetry.
 * @details No inactivity timer exists. Mode changes require an explicit button event.
 */
class ReeferGuardDevice final : public Device, public ReeferStatusQueryHandler {
 public:
  ReeferGuardDevice()
      : Device(SCHEDULER_TICK_MS, SCHEDULER_TIMER_GROUP),
        i2cBus_(),
        climate_(DHT_PIN, DhtSensor::SENSOR_MODEL_DHT22, this),
        door_(DOOR_TRIGGER_PIN, DOOR_ECHO_PIN, this),
        vent_(VENT_TRIGGER_PIN, VENT_ECHO_PIN, this),
        startButton_(START_BUTTON_PIN, BUTTON_DEBOUNCE_MS, this),
        endButton_(END_BUTTON_PIN, BUTTON_DEBOUNCE_MS, this),
        relay_(RELAY_PIN, false, this),
        display_(i2cBus_, LCD_ADDRESS, LCD_COLUMNS, LCD_ROWS, true, this),
        wifi_(WIFI_SSID, WIFI_PASSWORD),
        mqtt_(wifi_, wifi_.getNetworkSocket(), MQTT_BROKER, MQTT_PORT, MQTT_TOPIC, MQTT_CLIENT_ID) {}

  ~ReeferGuardDevice() override { stopAsynchronousEngine(); }

  /** @brief Registers every slot before launching the framework's two worker tasks. */
  [[nodiscard]] bool start() {
    printBanner();

    const I2cBusConfiguration busConfiguration{DEFAULT_I2C_PIN, DEFAULT_I2C_PIN, I2C_FREQUENCY_HZ};
    if (i2cBus_.start(busConfiguration) != I2cStatus::Ok || !display_.start()) {
      Serial.println("[Startup] LCD or I2C initialization failed.");
      return false;
    }

    climate_.setFaultThreshold(SENSOR_FAULT_THRESHOLD);
    door_.setFaultThreshold(SENSOR_FAULT_THRESHOLD);
    vent_.setFaultThreshold(SENSOR_FAULT_THRESHOLD);

    // Eight periodic slots are reserved at startup (SamplingScheduler capacity: eight).
    const bool slotsReady =
        appendSensorToScheduler(this, EVENT_DHT_ACTIVE, DHT_ACTIVE_MS, DHT_ACTIVE_MS) &&
        appendSensorToScheduler(this, EVENT_DHT_STANDBY, DHT_STANDBY_MS, DHT_ACTIVE_MS) &&
        appendSensorToScheduler(this, EVENT_DOOR_ACTIVE, SONAR_ACTIVE_MS, SONAR_MINIMUM_MS) &&
        appendSensorToScheduler(this, EVENT_DOOR_STANDBY, SONAR_STANDBY_MS, SONAR_MINIMUM_MS) &&
        appendSensorToScheduler(this, EVENT_VENT_ACTIVE, SONAR_ACTIVE_MS, SONAR_MINIMUM_MS) &&
        appendSensorToScheduler(this, EVENT_VENT_STANDBY, SONAR_STANDBY_MS, SONAR_MINIMUM_MS) &&
        appendSensorToScheduler(this, EVENT_TELEMETRY, TELEMETRY_MS, TELEMETRY_MS) &&
        appendSensorToScheduler(this, EVENT_BUTTONS, BUTTON_POLL_MS, BUTTON_POLL_MS);
    if (!slotsReady) {
      rollbackSensorRegistrations();
      Serial.println("[Startup] Scheduler registration failed.");
      return false;
    }

    renderDisplay();  // Initial STAND_BY: screen text is buffered, backlight off.
    wifi_.connect();
    if (!wifi_.waitForConnection(WIFI_STARTUP_WAIT_MS)) {
      Serial.println("[Network] WiFi not ready yet; telemetry will retry without blocking the sampler.");
    }
    readMacAddress();
    TimeSynchronizationDriver::initialize(UTC_TIMEZONE, NTP_SERVER);
    setTelemetryGateway(&mqtt_);
    if (!initializeAsynchronousEngine(QUEUE_DEPTH)) {
      rollbackSensorRegistrations();
      Serial.println("[Startup] Asynchronous engine failed.");
      return false;
    }
    Serial.printf("[Network] WiFi %s; MQTT %s:%u topic %s (simulation endpoint).\n",
                  WIFI_SSID, MQTT_BROKER, MQTT_PORT, MQTT_TOPIC);
    return true;
  }

  /** @brief Handles sensor facts, pushbutton events, and scheduled sampler events. */
  void on(Event event) override {
    if (event.identifier == Button::BUTTON_PRESSED_EVENT_IDENTIFIER) {
      if (event.sourceId == START_BUTTON_PIN) handle(Command{COMMAND_START_INSPECTION});
      if (event.sourceId == END_BUTTON_PIN) handle(Command{COMMAND_END_INSPECTION});
      return;
    }
    if (event.identifier == Sensor::DATA_READ_EVENT_IDENTIFIER) {
      acceptSensorReading(event.sourceId);
      handle(Command{COMMAND_REFRESH_STATE});
      return;
    }
    if (event.identifier == Sensor::SENSOR_FAULT_EVENT_IDENTIFIER ||
        event.identifier == Sensor::SENSOR_RECOVERED_EVENT_IDENTIFIER) {
      const bool faulted = event.identifier == Sensor::SENSOR_FAULT_EVENT_IDENTIFIER;
      setSensorFault(event.sourceId, faulted);
      Serial.printf("[%s] sensor GPIO %d.\n", faulted ? "Fault" : "Recovery", event.sourceId);
      handle(Command{COMMAND_REFRESH_STATE});
      return;
    }
    // The active/standby gate changes the real sensor read rate without editing a live scheduler.
    switch (event.identifier) {
      case EVENT_DHT_ACTIVE:   if (inspectionActive_) requestReading(climate_); break;
      case EVENT_DHT_STANDBY:  if (!inspectionActive_) requestReading(climate_); break;
      case EVENT_DOOR_ACTIVE:  if (inspectionActive_) requestReading(door_); break;
      case EVENT_DOOR_STANDBY: if (!inspectionActive_) requestReading(door_); break;
      case EVENT_VENT_ACTIVE:  if (inspectionActive_) requestReading(vent_); break;
      case EVENT_VENT_STANDBY: if (!inspectionActive_) requestReading(vent_); break;
      case EVENT_TELEMETRY:    queueTelemetry(); break;
      case EVENT_BUTTONS:      requestReading(startButton_); requestReading(endButton_); break;
      default: break;
    }
  }

  /** @brief Application commands change session intent; actuator commands remain in actuators. */
  void handle(Command command) override {
    if (command.identifier == COMMAND_REFRESH_STATE) {
      evaluateState();
      return;
    }
    if (command.identifier != COMMAND_START_INSPECTION && command.identifier != COMMAND_END_INSPECTION) return;
    const bool requestedActive = command.identifier == COMMAND_START_INSPECTION;
    if (requestedActive == inspectionActive_) return;
    inspectionActive_ = requestedActive;
    Serial.printf("[Mode] %s: inspectionActive=%s; sampler now uses %s periods.\n",
                  requestedActive ? ACTIVE_NAME : STANDBY_NAME,
                  requestedActive ? "true" : "false",
                  requestedActive ? "ACTIVE" : "STAND_BY");
    evaluateState();
  }

  /** @brief CQRS query used to construct one telemetry package. */
  [[nodiscard]] ReeferStatusSnapshot handle(GetReeferStatusQuery) const override {
    ReeferStatusSnapshot snapshot;
    snprintf(snapshot.deviceMacAddress, sizeof(snapshot.deviceMacAddress), "%s", macAddress_);
    formatCreatedAt(snapshot.createdAt, sizeof(snapshot.createdAt));
    snapshot.operationMode = inspectionActive_ ? ACTIVE_NAME : STANDBY_NAME;
    snapshot.inspectionActive = inspectionActive_;
    snapshot.cargoPreservationIndex = calculateCpi();
    snapshot.systemState = stateName(state_);
    snapshot.relayEngaged = relay_.isActive();
    return snapshot;
  }

 protected:
  /** @brief The network worker prints the JSON and delivers the same package by MQTT. */
  DeliveryDisposition dispatchQueuedTelemetryData(const TelemetryPackage* packet) const override {
    if (packet == nullptr) return DeliveryDisposition::PermanentFailure;
    const auto& livePacket = static_cast<const ReeferTelemetryPackage&>(*packet);
    const bool firstAttempt = livePacket.beginDeliveryAttempt();
    if (firstAttempt) {
      Serial.print("[Telemetry] ");
      Serial.println(packet->toJsonString());
    }
    const DeliveryDisposition disposition = mqtt_.sendTelemetryRecordWithDisposition(*packet);
    if (disposition == DeliveryDisposition::RetryableFailure &&
        livePacket.exhaustedDeliveryAttempts()) {
      Serial.printf("[Network] MQTT unavailable (error %d); expired live snapshot. Next 10 s report remains scheduled.\n",
                    mqtt_.getClientState());
      return DeliveryDisposition::PermanentFailure;
    }
    if (firstAttempt && disposition != DeliveryDisposition::RetryableFailure) {
      Serial.printf("[Network] MQTT delivery result: %d\n", static_cast<int>(disposition));
    }
    return disposition;
  }

  /** @brief MQTT keepalive and reconnect are isolated from sensor decisions. */
  void maintainNetworkServices() const override { mqtt_.service(); }

 private:
  /** @brief A scheduled event requests a reading through the framework Sensor interface. */
  static void requestReading(Sensor& sensor) {
    sensor.on(Event{Sensor::MEASURE_DATA_REQUESTED_EVENT_IDENTIFIER});
  }

  /** @brief Reads cached sensor values only after the corresponding successful event. */
  void acceptSensorReading(int sourceId) {
    if (sourceId == DHT_PIN) {
      temperatureC_ = climate_.getTemperatureInCelsius();
      humidityPct_ = climate_.getRelativeHumidityInPercentage();
      hasClimate_ = true;
      climateFault_ = false;
    } else if (sourceId == DOOR_TRIGGER_PIN) {
      doorDistanceCm_ = door_.getDistanceInCentimeters();
      hasDoor_ = doorDistanceCm_ >= 0.0f;
      doorFault_ = false;
    } else if (sourceId == VENT_TRIGGER_PIN) {
      ventDistanceCm_ = vent_.getDistanceInCentimeters();
      hasVent_ = ventDistanceCm_ >= 0.0f;
      ventFault_ = false;
    }
  }

  /** @brief Faults are latched by each framework Sensor after three failed reads. */
  void setSensorFault(int sourceId, bool faulted) {
    if (sourceId == DHT_PIN) climateFault_ = faulted;
    if (sourceId == DOOR_TRIGGER_PIN) doorFault_ = faulted;
    if (sourceId == VENT_TRIGGER_PIN) ventFault_ = faulted;
  }

  /** @brief The exact case formula, clamped to 0-100 and rounded for JSON/LCD. */
  [[nodiscard]] int calculateCpi() const {
    if (!hasClimate_ || climateFault_) return 0;
    const float baseScore = CPI_SCALE -
        fabsf(temperatureC_ - NOMINAL_TEMPERATURE_C) / CPI_TEMPERATURE_SPAN_C * CPI_SCALE;
    const float excessHumidity = fmaxf(0.0f, humidityPct_ - HUMIDITY_PENALTY_START_PCT);
    const float score = baseScore - excessHumidity * HUMIDITY_PENALTY_PER_PERCENT;
    return static_cast<int>(lroundf(fmaxf(0.0f, fminf(CPI_SCALE, score))));
  }

  [[nodiscard]] bool hasOpening() const {
    return (hasDoor_ && doorDistanceCm_ > OPEN_DISTANCE_CM) ||
           (hasVent_ && ventDistanceCm_ > OPEN_DISTANCE_CM);
  }

  [[nodiscard]] bool hasCondensationRisk() const {
    return hasClimate_ && humidityPct_ > CONDENSATION_HUMIDITY_PCT &&
           temperatureC_ > CONDENSATION_TEMPERATURE_C;
  }

  [[nodiscard]] bool hasCriticalTemperature() const {
    return hasClimate_ && (temperatureC_ > MAXIMUM_TEMPERATURE_C ||
                           temperatureC_ < MINIMUM_TEMPERATURE_C);
  }

  /** @brief Resolve error, fault, then the session mode. Sensor faults are a fail-safe extension. */
  [[nodiscard]] ReeferSystemState resolveState() const {
    if (climateFault_ || doorFault_ || ventFault_ || hasCriticalTemperature() ||
        (hasOpening() && hasCondensationRisk())) return ReeferSystemState::Error;
    if (hasOpening() || hasCondensationRisk()) return ReeferSystemState::Fault;
    return inspectionActive_ ? ReeferSystemState::Active : ReeferSystemState::StandBy;
  }

  [[nodiscard]] static const char* stateName(ReeferSystemState state) {
    switch (state) {
      case ReeferSystemState::Active: return ACTIVE_NAME;
      case ReeferSystemState::StandBy: return STANDBY_NAME;
      case ReeferSystemState::Fault: return FAULT_NAME;
      case ReeferSystemState::Error: return ERROR_NAME;
    }
    return STANDBY_NAME;
  }

  /** @brief Apply relay and LCD commands only when their target state changes. */
  void evaluateState() {
    const ReeferSystemState next = resolveState();
    if (next != state_) {
      Serial.printf("[State] %s -> %s | T=%.1f C H=%.1f%% door=%.1f cm vent=%.1f cm CPI=%d.\n",
                    stateName(state_), stateName(next), temperatureC_, humidityPct_,
                    doorDistanceCm_, ventDistanceCm_, calculateCpi());
      state_ = next;
    }
    const bool shouldEngageRelay = state_ == ReeferSystemState::Error;
    if (shouldEngageRelay != relay_.isActive()) {
      relay_.handle(shouldEngageRelay ? RelayActuator::RELAY_ON_COMMAND
                                       : RelayActuator::RELAY_OFF_COMMAND);
      Serial.printf("[Relay] %s.\n", relay_.isActive() ? "ENERGIZED" : "OFF");
    }
    renderDisplay();
  }

  /** @brief Implement the specified LCD labels; shorten only the impossible 17-char 100% line. */
  void renderDisplay() {
    char line1[LCD_BUFFER_SIZE]{};
    char line2[LCD_BUFFER_SIZE]{};
    const int cpi = calculateCpi();
    if (state_ == ReeferSystemState::Error) {
      const bool temperatureIsCause = hasCriticalTemperature();
      snprintf(line1, sizeof(line1), "%s", temperatureIsCause ? "!! CRIT TEMP !!" : "!! CARGO FAIL !!");
      snprintf(line2, sizeof(line2), "CPI:%3d%% RLY:ON", cpi);
    } else if (state_ == ReeferSystemState::Fault) {
      snprintf(line1, sizeof(line1), "FAULT CPI:%3d%%", cpi);
      snprintf(line2, sizeof(line2), "%s", hasOpening() ? "ALERT: DOOR OPEN" : "ALERT: MOISTURE");
    } else if (state_ == ReeferSystemState::Active) {
      if (cpi == 100) snprintf(line1, sizeof(line1), "INSPECT ON|100%%");
      else snprintf(line1, sizeof(line1), "INSPECT ON | %d%%", cpi);
      snprintf(line2, sizeof(line2), "T:%4.1fC H:%2.0f%%", temperatureC_, humidityPct_);
    } else {
      snprintf(line1, sizeof(line1), "STAND BY | %d%%", cpi);
      snprintf(line2, sizeof(line2), "T:%4.1fC H:%2.0f%%", temperatureC_, humidityPct_);
    }

    const bool shouldLight = state_ != ReeferSystemState::StandBy;
    if (shouldLight != display_.isBacklightOn()) {
      display_.handle(shouldLight ? CharacterLcdDisplay::TURN_BACKLIGHT_ON_COMMAND
                                 : CharacterLcdDisplay::TURN_BACKLIGHT_OFF_COMMAND);
    }
    if (strcmp(line1, displayedLine1_) != 0 || strcmp(line2, displayedLine2_) != 0) {
      display_.setLineBuffer(0, line1);
      display_.setLineBuffer(1, line2);
      display_.handle(CharacterLcdDisplay::UPDATE_TEXT_COMMAND);
      snprintf(displayedLine1_, sizeof(displayedLine1_), "%s", line1);
      snprintf(displayedLine2_, sizeof(displayedLine2_), "%s", line2);
    }
  }

  /** @brief Queue an immutable snapshot; MQTT is never called from the sampler task. */
  void queueTelemetry() {
    auto packet = std::make_unique<ReeferTelemetryPackage>(handle(GetReeferStatusQuery{}));
    if (!enqueueTelemetryPayload(std::move(packet))) Serial.println("[Telemetry] Queue admission failed.");
  }

  /** @brief Format actual UTC date/time; never report uptime as createdAt. */
  static void formatCreatedAt(char* target, size_t capacity) {
    const time_t now = time(nullptr);
    if (now < MINIMUM_VALID_EPOCH) {
      snprintf(target, capacity, "%s", UNSYNCED_TIME);
      return;
    }
    struct tm utc{};
    gmtime_r(&now, &utc);
    strftime(target, capacity, "%Y-%m-%dT%H:%M:%SZ", &utc);
  }

  /** @brief Read the address assigned by diagram.json. */
  void readMacAddress() {
    snprintf(macAddress_, sizeof(macAddress_), "%s", WiFi.macAddress().c_str());
    Serial.printf("[Identity] deviceMacAddress=%s\n", macAddress_);
  }

  /** @brief Explain every operating state at startup for the practical examination. */
  static void printBanner() {
    Serial.begin(SERIAL_BAUD);
    Serial.println("Maersk | ReeferGuard Edge Node");
    Serial.println("Developer: Iker Gabriel Barturen Panez | U202312629 | NRC 8735");
    Serial.println("ACTIVE: Start Inspection; full sampling, LCD on.");
    Serial.println("STAND_BY: initial or End Inspection; slower sampling, LCD off unless alert.");
    Serial.println("FAULT: door/vent >40 cm or humidity >90% with temperature >12 C.");
    Serial.println("ERROR: temperature outside 1..15 C or opening plus condensation; relay on.");
    Serial.println("Priority: ERROR > FAULT > ACTIVE/STAND_BY. MQTT telemetry every 10 s.");
  }

  ArduinoI2cBus i2cBus_;
  DhtSensor climate_;
  UltrasonicSensor door_;
  UltrasonicSensor vent_;
  Button startButton_;
  Button endButton_;
  RelayActuator relay_;
  CharacterLcdDisplay display_;
  WiFiConnectivityDriver wifi_;
  mutable MqttGatewayClient mqtt_;
  char macAddress_[MAC_TEXT_SIZE]{};
  char displayedLine1_[LCD_BUFFER_SIZE]{};
  char displayedLine2_[LCD_BUFFER_SIZE]{};
  bool inspectionActive_ = false;
  bool hasClimate_ = false;
  bool hasDoor_ = false;
  bool hasVent_ = false;
  bool climateFault_ = false;
  bool doorFault_ = false;
  bool ventFault_ = false;
  float temperatureC_ = NOMINAL_TEMPERATURE_C;
  float humidityPct_ = 0.0f;
  float doorDistanceCm_ = 0.0f;
  float ventDistanceCm_ = 0.0f;
  ReeferSystemState state_ = ReeferSystemState::StandBy;
};

