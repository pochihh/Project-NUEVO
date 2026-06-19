/**
 * @file test_debug_log.ino
 * @brief Bounds checks for the production DebugLog buffers.
 *
 * Verifies the small SRAM debug buffers fail by truncating/dropping text, not
 * by corrupting queue counters or hanging flush().
 */

#include <Arduino.h>
#include "src/config.h"
#include "src/modules/DebugLog.h"

static uint8_t g_failures = 0;

static void expectTrue(bool ok, const __FlashStringHelper *name)
{
    Serial.print(ok ? F("PASS ") : F("FAIL "));
    Serial.println(name);
    if (!ok) {
        g_failures++;
    }
}

static void fillQueue()
{
    for (uint16_t i = 0; i < (DEBUG_LOG_BUFFER_SIZE - 1U); ++i) {
        DEBUG_LOG.write('A');
    }
}

static void drainQueue()
{
    const uint32_t startMs = millis();
    while (DebugLog::getQueuedBytes() > 0U && millis() - startMs < 1000UL) {
        DebugLog::flush();
    }
}

void setup()
{
    Serial.begin(DEBUG_BAUD_RATE);
    while (!Serial && millis() < 2000UL) {
    }

    Serial.println(F("DebugLog buffer test"));
    Serial.print(F("ring="));
    Serial.print(DEBUG_LOG_BUFFER_SIZE);
    Serial.print(F(" printf="));
    Serial.println(DEBUG_PRINTF_BUFFER_SIZE);

    DebugLog::init();
    DebugLog::setPassthrough(false);
    expectTrue(DebugLog::getQueuedBytes() == 0U, F("init starts empty"));
    expectTrue(DebugLog::getDroppedBytes() == 0U, F("init starts with no drops"));

    fillQueue();
    expectTrue(DebugLog::getQueuedBytes() == (DEBUG_LOG_BUFFER_SIZE - 1U),
               F("ring fills to usable capacity"));
    expectTrue(DebugLog::getDroppedBytes() == 0U, F("full ring has no drop yet"));

    DEBUG_LOG.write('B');
    expectTrue(DebugLog::getQueuedBytes() == (DEBUG_LOG_BUFFER_SIZE - 1U),
               F("overflow keeps queued byte count bounded"));
    expectTrue(DebugLog::getDroppedBytes() == 1U, F("overflow increments drop counter"));

    drainQueue();
    expectTrue(DebugLog::getQueuedBytes() == 0U, F("flush drains queued bytes"));

    DebugLog::init();
    DebugLog::printf_P(PSTR("01234567890123456789012345678901234567890123456789"
                            "01234567890123456789012345678901234567890123456789"
                            "01234567890123456789012345678901234567890123456789"
                            "01234567890123456789012345678901234567890123456789"
                            "01234567890123456789012345678901234567890123456789"));
    expectTrue(DebugLog::getQueuedBytes() == (DEBUG_PRINTF_BUFFER_SIZE - 1U),
               F("long printf truncates to scratch buffer"));
    expectTrue(DebugLog::getDroppedBytes() == 0U, F("printf truncation is not ring overflow"));

    Serial.println(g_failures == 0U ? F("RESULT PASS") : F("RESULT FAIL"));
}

void loop()
{
}
