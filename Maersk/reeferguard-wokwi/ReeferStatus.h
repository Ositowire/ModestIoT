/**
 * @file ReeferStatus.h
 * @brief CQRS read model and Modest IoT telemetry package.
 * @author Iker Gabriel Barturen Panez (U202312629)
 */
#pragma once
#include "ReeferConfig.h"
#include <ModestIoT.h>

/** @brief Display priority: Error > Fault > the session's operating mode. */
enum class ReeferSystemState : uint8_t { Active, StandBy, Fault, Error };

/** @brief CQRS query for the current immutable device snapshot. */
struct GetReeferStatusQuery {};

/** @brief The fields required by the case, captured before network transmission. */
struct ReeferStatusSnapshot {
  char deviceMacAddress[MAC_TEXT_SIZE]{};
  char createdAt[TIMESTAMP_TEXT_SIZE]{};
  const char* operationMode = STANDBY_NAME;
  const char* systemState = STANDBY_NAME;
  bool inspectionActive = false;
  int cargoPreservationIndex = 0;
  bool relayEngaged = false;
};

/** @brief Read-side contract: callers receive a value, never mutable device internals. */
class ReeferStatusQueryHandler {
 public:
  virtual ~ReeferStatusQueryHandler() = default;
  [[nodiscard]] virtual ReeferStatusSnapshot handle(GetReeferStatusQuery query) const = 0;
};

/** @brief Snapshot serialized by the framework's network worker. */
class ReeferTelemetryPackage final : public TelemetryPackage {
 public:
  explicit ReeferTelemetryPackage(const ReeferStatusSnapshot& snapshot) : snapshot_(snapshot) {}

  /** @brief A live measurement is logged once and retried only a bounded number of times. */
  [[nodiscard]] bool beginDeliveryAttempt() const { return ++deliveryAttempts_ == 1; }
  [[nodiscard]] bool exhaustedDeliveryAttempts() const {
    return deliveryAttempts_ >= MAX_MQTT_ATTEMPTS_PER_SNAPSHOT;
  }

  void write(TelemetryWriter& writer) const override {
    writer.field(FIELD_MAC, snapshot_.deviceMacAddress);
    writer.field(FIELD_MODE, snapshot_.operationMode);
    writer.field(FIELD_INSPECTION, snapshot_.inspectionActive);
    writer.field(FIELD_CPI, static_cast<int32_t>(snapshot_.cargoPreservationIndex));
    writer.field(FIELD_STATE, snapshot_.systemState);
    writer.field(FIELD_RELAY, snapshot_.relayEngaged);
    writer.field(FIELD_CREATED_AT, snapshot_.createdAt);
  }

 private:
  ReeferStatusSnapshot snapshot_;
  mutable uint8_t deliveryAttempts_ = 0;
};

