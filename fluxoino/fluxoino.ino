//---------------------------------------------------------------------------------------------------------------------
//
//   FLUXOINO - Arduino water flow watchdog (protection against water leaks)
//   - Hall water flow sensor + solenoid valve + Home Assistant (MQTT)
//   - for the Arduino Nano R3 (ATmega328P) and the ENC28J60 Ethernet module
//
//   I made this project after having some leakages and being caught by a very expensive water bill...
//   The goal is not only an Arduino water flow sensor, but a small robot that can close the water by
//   itself when it detects a leakage.
//
//   - settings: config.h
//   - wiring, build instructions, Home Assistant examples: https://github.com/fortalbrz/fluxoino
//
//   Concurrency: the only code that runs in interrupt context is onFlowPulse(), and the only data it shares
//   with the rest of the sketch is pulseCount, which must be read through takePulses(). Interrupts are never
//   left disabled: millis() and every network timeout depend on them.
//
//   Jorge Albuquerque (2022) - jorgealbuquerque@gmail.com
//
//---------------------------------------------------------------------------------------------------------------------
#include "config.h"
#include "flow_monitor.h"
#include "format_decimal.h"

#define USE_NETWORK (USE_HOME_ASSISTANT && !DEBUG_MODE)

#if USE_NETWORK
  #if NETWORK_MODULE == NETWORK_ENC28J60
    #include <EthernetENC.h>
    // With the library defaults the sketch does not fit in the flash, and with more than one TCP connection it
    // compiles but the stack overwrites the heap: the board restarts forever.
    #if defined(__AVR_ATmega328P__) && (UIP_CONF_UDP != 0 || UIP_CONF_MAX_CONNECTIONS != 1)
      #error "Set UIP_CONF_UDP to 0 and UIP_CONF_MAX_CONNECTIONS to 1 in EthernetENC: see 'ENC28J60 library setting' in README.md"
    #endif
  #else
    #include <Ethernet.h>
  #endif
  #include <ArduinoHA.h>
  #if USE_WATER_FLOW_VALVE
    #include <EEPROM.h>
  #endif
#endif
#if USE_LCD_DISPLAY
  #include <LiquidCrystal.h>
#endif

static_assert(LEAKAGE_THRESHOLD > 0 && LEAKAGE_THRESHOLD <= 1, "LEAKAGE_THRESHOLD must be in the range 0 to 1");
static_assert(LEAKAGE_THRESHOLD * MAX_FLOW_L_PER_MIN >= 0.01, "the leakage trip level must be at least 0.01 L/min");
static_assert(LAMBDA_EWMA >= 0.01 && LAMBDA_EWMA <= 1, "LAMBDA_EWMA must be in the range 0.01 to 1");
static_assert(LEAKAGE_INTEGRATION_WINDOW_SECONDS > 0, "LEAKAGE_INTEGRATION_WINDOW_SECONDS must be positive");

const unsigned long SAMPLE_PERIOD_MS = 1000;

volatile uint16_t pulseCount = 0;  // written by onFlowPulse() (interrupt)
unsigned long lastSampleMs = 0;
bool valveClosed = false;
FlowMonitor monitor(PULSES_PER_LITER, LAMBDA_EWMA, LEAKAGE_INTEGRATION_WINDOW_SECONDS,
                    LEAKAGE_THRESHOLD * MAX_FLOW_L_PER_MIN);

#if USE_LCD_DISPLAY
LiquidCrystal lcd(LCD_PIN_RS, LCD_PIN_E, LCD_PIN_DB4, LCD_PIN_DB5, LCD_PIN_DB6, LCD_PIN_DB7);
#endif

#if USE_NETWORK
byte mac[] = DEVICE_MAC_ADDRESS;  // not const: the W5x00 library takes a plain pointer

// unique ids: changing them creates new entities in Home Assistant
const char ID_FLOW[] = "flow_sensor";
const char ID_LEAKAGE[] = "leakage_prob_sensor";
const char ID_VALVE[] = "flow_switch";
const char ID_RESET[] = "flow_reset";
const char ICON[] = "mdi:water";
const char STATE_CLASS[] = "measurement";

const uint16_t NOT_PUBLISHED = 0xFFFF;
uint16_t publishedFlow = NOT_PUBLISHED;
uint16_t publishedLeakage = NOT_PUBLISHED;

const uint16_t MQTT_BUFFER_SIZE = 128;  // enough for the CONNECT packet and the command topics (library default: 256)
const uint8_t MAX_CREDENTIALS_LENGTH = 50;  // user + password that still fit in the CONNECT packet

EthernetClient client;
HADevice device(mac, sizeof(mac));
HAMqtt mqtt(client, device, 4);  // 4 = number of entities below
HASensor flowSensor(ID_FLOW);
HASensor leakageSensor(ID_LEAKAGE);
HAButton resetButton(ID_RESET);
  #if USE_WATER_FLOW_VALVE
HASwitch valveSwitch(ID_VALVE);  // on = valve closed

// valve state saved in the EEPROM
const int EEPROM_ADDRESS = 0;
const uint8_t VALVE_OPEN = 0x00;
const uint8_t VALVE_CLOSED = 0x01;
  #endif
#endif


// Interrupt handler: one pulse of the flow sensor.
void onFlowPulse() {
  pulseCount++;
}


// Returns the pulses counted since the last call.
uint16_t takePulses() {
  noInterrupts();  // a 16 bit access takes two instructions on AVR
  const uint16_t pulses = pulseCount;
  pulseCount = 0;
  interrupts();
  return pulses;
}


#if USE_WATER_FLOW_VALVE
// Moves the valve, saves its state and reports it to Home Assistant.
void setValve(bool closed) {
  if (valveClosed && !closed) monitor.reset();  // reopened: starts a new observation window
  valveClosed = closed;
  digitalWrite(SOLENOIDVALVE_PIN_COIL, closed ? HIGH : LOW);
  #if USE_NETWORK
  EEPROM.update(EEPROM_ADDRESS, closed ? VALVE_CLOSED : VALVE_OPEN);
  if (!valveSwitch.setState(closed)) {
    valveSwitch.setCurrentState(closed);  // offline: published by the library on reconnection
  }
  #endif
}
#endif


// Prints a fixed point number on the LCD or on the serial monitor.
void printDecimal(Print& output, uint16_t value, uint8_t decimals) {
  char text[DECIMAL_TEXT_SIZE];
  output.print(formatDecimal(text, value, decimals));
}


#if USE_NETWORK
// The broker may have been restarted and lost the last values: publishes them again.
void onMqttConnected() {
  publishedFlow = NOT_PUBLISHED;
  publishedLeakage = NOT_PUBLISHED;
}


// Publishes a value with one decimal, only if it is not the one Home Assistant already has.
void publishDecimal(HASensor& sensor, uint16_t value, uint16_t& published) {
  char text[DECIMAL_TEXT_SIZE];
  if (value != published && sensor.setValue(formatDecimal(text, value, 1))) published = value;
}


void onResetCommand(HAButton*) {
  monitor.reset();
}


  #if USE_WATER_FLOW_VALVE
void onValveCommand(bool state, HASwitch*) {
  setValve(state);
}
  #endif


void setupNetwork() {
  Ethernet.begin(mac, DEVICE_IP_ADDRESS);

  device.setName("Fluxoino");
  device.setSoftwareVersion("1.1.0");
  device.enableSharedAvailability();
  device.enableLastWill();  // the broker reports the device as offline if it disappears

  flowSensor.setName(ID_FLOW);
  flowSensor.setIcon(ICON);
  flowSensor.setDeviceClass("volume_flow_rate");
  flowSensor.setStateClass(STATE_CLASS);
  flowSensor.setUnitOfMeasurement("L/min");

  leakageSensor.setName(ID_LEAKAGE);
  leakageSensor.setIcon(ICON);
  leakageSensor.setStateClass(STATE_CLASS);
  leakageSensor.setUnitOfMeasurement("%");

  resetButton.setName(ID_RESET);
  resetButton.setIcon(ICON);
  resetButton.onCommand(onResetCommand);

  #if USE_WATER_FLOW_VALVE
  valveSwitch.setName(ID_VALVE);
  valveSwitch.setIcon(ICON);
  valveSwitch.onCommand(onValveCommand);
  #endif

  mqtt.onConnected(onMqttConnected);
  mqtt.setBufferSize(MQTT_BUFFER_SIZE);
  #ifdef MQTT_USERNAME
  static_assert(sizeof(MQTT_USERNAME) > 1, "MQTT_USERNAME is empty: fill in secrets.h, or delete it if the broker needs no login");
  static_assert(sizeof(MQTT_USERNAME) - 1 + sizeof(MQTT_PASSWORD) - 1 <= MAX_CREDENTIALS_LENGTH,
                "the user and password are too long for MQTT_BUFFER_SIZE");
  mqtt.begin(MQTT_BROKER_ADDRESS, MQTT_USERNAME, MQTT_PASSWORD);
  #else
  mqtt.begin(MQTT_BROKER_ADDRESS);
  #endif
}
#endif


#if USE_LCD_DISPLAY
void printConnectionState() {
  lcd.print(F("HA "));
  #if USE_NETWORK
  lcd.print(mqtt.isConnected() ? MSG_CONNECTED : MSG_DISCONNECTED);
  #else
  lcd.print(MSG_DISABLED);
  #endif
}


// Shows the valve state while it is closed, otherwise 3 pages that change every 10 samples.
void updateDisplay() {
  static uint8_t sample = 0;
  const uint8_t page = sample / 10;
  sample = (sample + 1) % 30;

  lcd.clear();
  if (valveClosed || page == 2) {
    printConnectionState();
    lcd.setCursor(0, 1);
    lcd.print(valveClosed ? MSG_VALVE_CLOSED : MSG_VALVE_OPENED);
  } else if (page == 0) {
    lcd.print(MSG_FLOW);
    printDecimal(lcd, monitor.flowDeciLitersPerMinute(), 1);
    lcd.print(F(" L/min"));
    lcd.setCursor(0, 1);
    lcd.print(monitor.leakageDetected() ? MSG_LEAKAGE_DETECTED : MSG_NO_LEAKAGE);
  } else {
    lcd.print(MSG_FLOW);
    printDecimal(lcd, monitor.flowCentiCubicMetersPerHour(), 2);
    lcd.print(F(" m3/h"));
    lcd.setCursor(0, 1);
    lcd.print(F("Prob: "));
    printDecimal(lcd, monitor.leakageDeciPercent(), 1);
    lcd.print(F("%"));
  }
}
#endif


#if DEBUG_MODE
void printDebug(uint16_t pulses, unsigned long elapsedMs) {
  Serial.print(F("- pulses: "));
  Serial.print(pulses);
  Serial.print(F(" in "));
  Serial.print(elapsedMs);
  Serial.print(F(" ms, flow: "));
  printDecimal(Serial, monitor.flowDeciLitersPerMinute(), 1);
  Serial.print(F(" [L/min], "));
  printDecimal(Serial, monitor.flowCentiCubicMetersPerHour(), 2);
  Serial.print(F(" [m3/h], prob: "));
  printDecimal(Serial, monitor.leakageDeciPercent(), 1);
  Serial.print(F("%, valve: "));
  Serial.println(valveClosed ? F("closed") : F("open"));
}
#endif


void setup() {
  pinMode(LED_BUILTIN, OUTPUT);

  #if USE_WATER_FLOW_VALVE
  pinMode(SOLENOIDVALVE_PIN_COIL, OUTPUT);
    #if USE_NETWORK
  // keeps the valve closed after a power cut
  setValve(EEPROM.read(EEPROM_ADDRESS) == VALVE_CLOSED);
    #else
  // without Home Assistant a reset is the only way to reopen the valve
  setValve(false);
    #endif
  #endif

  #if USE_LCD_DISPLAY
  lcd.begin(16, 2);
  #endif

  #if DEBUG_MODE
  Serial.begin(9600);
  Serial.println(F("starting..."));
  #endif

  #if USE_NETWORK
  setupNetwork();
  #endif

  pinMode(WATERFLOW_5V_PIN_SIG, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(WATERFLOW_5V_PIN_SIG), onFlowPulse, FALLING);
  lastSampleMs = millis();
}


void loop() {
  #if USE_NETWORK
  // must run often: it moves the network packets and serves the valve commands.
  // It may block for some seconds while the broker is unreachable; pulses are still counted meanwhile.
  Ethernet.maintain();
  mqtt.loop();
  #endif

  const unsigned long elapsedMs = millis() - lastSampleMs;
  if (elapsedMs < SAMPLE_PERIOD_MS) return;
  lastSampleMs += elapsedMs;
  const uint16_t pulses = takePulses();
  monitor.update(pulses, elapsedMs);

  digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));  // heartbeat

  #if USE_WATER_FLOW_VALVE && CAN_CLOSE_WATER_FLOW
  if (!valveClosed && monitor.leakageDetected()) setValve(true);
  #endif

  #if USE_NETWORK
  publishDecimal(flowSensor, monitor.flowDeciLitersPerMinute(), publishedFlow);
  publishDecimal(leakageSensor, monitor.leakageDeciPercent(), publishedLeakage);
  #endif
  #if DEBUG_MODE
  printDebug(pulses, elapsedMs);
  #endif
  #if USE_LCD_DISPLAY
  updateDisplay();
  #endif
}
