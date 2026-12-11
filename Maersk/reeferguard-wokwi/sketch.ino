/**
 * @file sketch.ino
 * @brief Maersk ReeferGuard Edge Node composition root.
 * @author Iker Gabriel Barturen Panez (U202312629)
 * @version 1.0.0
 */
#include "ReeferGuardDevice.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/** @brief Arduino composition root: one Device instance, no application loop logic. */
void setup() {
  static ReeferGuardDevice reeferGuard;
  if (!reeferGuard.start()) Serial.println("[Startup] ReeferGuard could not start.");
}

/** @brief Yield to the framework's FreeRTOS sampler and network tasks. */
void loop() { vTaskDelay(pdMS_TO_TICKS(LOOP_YIELD_MS)); }
