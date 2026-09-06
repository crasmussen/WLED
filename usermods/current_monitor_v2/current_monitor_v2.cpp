#include "wled.h"

#ifndef USERMOD_ID_CURRENT_MONITOR
#define USERMOD_ID_CURRENT_MONITOR  9999  // Assign a unique ID for the Current Monitor usermod
#endif

class CurrentMonitorUsermod : public Usermod
{

private:
  static constexpr unsigned long minLoopInterval = 1000;  // minimum allowable interval (ms)
  unsigned long loopInterval = 100;
  unsigned long lastTime = 0;
  bool isEnabled = true;

  static const int PIN_CURRENT = A0;        // ADC pin for current sensor
  static const int SAMPLE_INTERVAL = 10;    // ~10ms between samples

  static constexpr float ADC_TO_AMPS_SLOPE  = 0.012336f;   // calibrated from 3-point fit (322/1.078A, 610/4.382A, 925/8.525A)
  static constexpr float ADC_TO_AMPS_OFFSET = -2.974f;     // y-intercept of linear fit

  float tripCurrentA = 18.0f;     // shut-off threshold in Amps (configurable)
  float tripHysteresis = 0.5f;    // hysteresis below trip point for reset (configurable)

  unsigned long lastSample = 0;
  float currentAverage = 0.0f;
  bool tripped = false;

  // Circular buffer for the moving average used by the over-current trip.
  // NOTE: one sample is taken per loop() pass, i.e. once every loopInterval ms
  // (clamped to minLoopInterval = 1000). The trip therefore reacts over a
  // window of BUFFER_SIZE * loopInterval, not the SAMPLE_INTERVAL below --
  // that constant is unused. At 5 samples / 1000 ms this is a ~5 s window,
  // halved from the previous 10.
  static const uint8_t BUFFER_SIZE = 5;
  float samples[BUFFER_SIZE] = {0};
  int rawSamples[BUFFER_SIZE] = {0};
  uint8_t idx = 0;
  bool bufferFull = false;
  float rawAdcAverage = 0.0f;

  // MQTT publishing
  unsigned long lastMqttPublish = 0;
  static constexpr unsigned long MQTT_PUBLISH_INTERVAL = 10000;  // 10s

  static const char _name[];
  static const char _enabled[];
  static const char _loopInterval[];
  static const char _tripCurrent[];
  static const char _tripHysteresis[];

public:
  void setup()
  {
    pinMode(PIN_CURRENT, INPUT);
  }

  void loop()
  {
    // if usermod is disabled or called during strip updating just exit
    // NOTE: on very long strips strip.isUpdating() may always return true so update accordingly
    if (!isEnabled || millis() - lastTime <= loopInterval)
    {
      return;
    }

    lastTime = millis();

    // Read ADC (0–4095 on ESP32)
    int raw = analogRead(PIN_CURRENT);
    float amps = raw * ADC_TO_AMPS_SLOPE + ADC_TO_AMPS_OFFSET;
    if (amps < 0.0f) amps = 0.0f;  // clamp negative

    samples[idx] = amps;
    rawSamples[idx] = raw;
    idx = (idx + 1) % BUFFER_SIZE;
    if (idx == 0) bufferFull = true;

    float sum = 0.0f;
    float rawSum = 0.0f;
    uint8_t count = bufferFull ? BUFFER_SIZE : idx;
    for (uint8_t i = 0; i < count; i++) {
      sum += samples[i];
      rawSum += rawSamples[i];
    }
    currentAverage = sum / count;
    rawAdcAverage = rawSum / count;

    // Over-current protection
    if (currentAverage > tripCurrentA && !tripped) {
      tripped = true;
      bri = 0;  // turn off LEDs
      colorUpdated(CALL_MODE_DIRECT_CHANGE);
      Serial.printf("CURRENT TRIP! %.2f A > %.1f A\n", currentAverage, tripCurrentA);
    } else if (tripped && currentAverage < tripCurrentA - tripHysteresis) {
      tripped = false;
      Serial.println(F("Current safe again"));
    }

    // Publish to MQTT
    #ifndef WLED_DISABLE_MQTT
    if (WLED_MQTT_CONNECTED && millis() - lastMqttPublish > MQTT_PUBLISH_INTERVAL) {
      lastMqttPublish = millis();
      char topic[64];
      char payload[128];
      snprintf_P(topic, sizeof(topic), PSTR("%s/current"), mqttDeviceTopic);
      snprintf_P(payload, sizeof(payload),
        PSTR("{\"t\":%lu,\"amps\":%.3f,\"raw_adc\":%.1f}"),
        (unsigned long)toki.second(), currentAverage, rawAdcAverage);
      mqtt->publish(topic, 0, false, payload);
    }
    #endif

  }

  void addToJsonInfo(JsonObject& root) {
    if (!isEnabled) return;

    JsonObject user = root["u"];
    if (user.isNull()) user = root.createNestedObject("u");

    // Current + status
    JsonArray currArr = user.createNestedArray(F("Current"));
    currArr.add(roundf(currentAverage * 1000.0f) / 1000.0f);
    currArr.add(tripped ? F("A TRIPPED!") : F("A"));

    JsonArray rawArr = user.createNestedArray(F("ADC Raw Avg"));
    rawArr.add(roundf(rawAdcAverage * 10.0f) / 10.0f);
    rawArr.add(F("counts"));
  }

  void addToJsonState(JsonObject& root) {
    root["current_avg_A"] = roundf(currentAverage * 100.0f) / 100.0f;
    root["current_tripped"] = tripped;
  }

  void addToConfig(JsonObject &root)
  {
    JsonObject top = root.createNestedObject(FPSTR(_name));
    top[FPSTR(_enabled)] = isEnabled;
    top[FPSTR(_loopInterval)] = loopInterval;
    top[FPSTR(_tripCurrent)] = tripCurrentA;
    top[FPSTR(_tripHysteresis)] = tripHysteresis;
  }

  void appendConfigData()
  {
    oappend(F("addInfo('Current Monitor:Loop Interval', 1, 'ms');"));
    oappend(F("addInfo('Current Monitor:Trip Current', 1, 'A');"));
    oappend(F("addInfo('Current Monitor:Trip Hysteresis', 1, 'A');"));
  }

  bool readFromConfig(JsonObject &root)
  {
    JsonObject top = root[FPSTR(_name)];
    bool configComplete = !top.isNull();
    configComplete &= getJsonValue(top[FPSTR(_enabled)], isEnabled);
    configComplete &= getJsonValue(top[FPSTR(_loopInterval)], loopInterval);
    loopInterval = max(loopInterval, minLoopInterval);
    configComplete &= getJsonValue(top[FPSTR(_tripCurrent)], tripCurrentA);
    configComplete &= getJsonValue(top[FPSTR(_tripHysteresis)], tripHysteresis);
    return configComplete;
  }

  uint16_t getId()
  {
    return USERMOD_ID_CURRENT_MONITOR;
  }
};

const char CurrentMonitorUsermod::_name[] PROGMEM = "Current Monitor";
const char CurrentMonitorUsermod::_enabled[] PROGMEM = "Enabled";
const char CurrentMonitorUsermod::_loopInterval[] PROGMEM = "Loop Interval";
const char CurrentMonitorUsermod::_tripCurrent[] PROGMEM = "Trip Current";
const char CurrentMonitorUsermod::_tripHysteresis[] PROGMEM = "Trip Hysteresis";

static CurrentMonitorUsermod current_monitor_v2;
REGISTER_USERMOD(current_monitor_v2);
