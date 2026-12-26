//---------------------------------------------------------------------------------------------------------------------
//
//   FLUXOINO wiring test - checks each component on its own, before uploading the real sketch
//
//   1. upload this sketch and open the serial monitor (9600 baud)
//   2. send the number of the component to test; each test runs for 10 seconds, then the menu comes back
//
//   Wiring and build instructions: https://github.com/fortalbrz/fluxoino
//
//   Jorge Albuquerque (2022) - jorgealbuquerque@gmail.com
//
//---------------------------------------------------------------------------------------------------------------------
#include <EthernetENC.h>  // ENC28J60. For a W5100/W5200/W5500 module use <Ethernet.h> instead
#include <LiquidCrystal.h>
//
// pins (Arduino Nano): keep them equal to fluxoino/config.h
//
#define WATERFLOW_5V_PIN_SIG 2    // flow sensor signal: needs an external interrupt pin (D2 or D3)
#define SOLENOIDVALVE_PIN_COIL 4  // MOSFET gate (or relay) of the valve: HIGH = energised = closed
#define LCD_PIN_DB4 5
#define LCD_PIN_DB5 6
#define LCD_PIN_DB6 7
#define LCD_PIN_DB7 8
#define LCD_PIN_E 9
#define LCD_PIN_RS A0

#define PULSES_PER_LITER 450      // from the flow sensor datasheet

const unsigned long TEST_DURATION_MS = 10000;

LiquidCrystal lcd(LCD_PIN_RS, LCD_PIN_E, LCD_PIN_DB4, LCD_PIN_DB5, LCD_PIN_DB6, LCD_PIN_DB7);
byte mac[] = { 0x00, 0x20, 0xFA, 0x6E, 0x34, 0x4A };
IPAddress ip(192, 168, 68, 200);  // a free address of your network

volatile unsigned int pulseCount = 0;  // written by onFlowPulse() (interrupt)
char option = 0;
unsigned long testStartMs = 0;


// Interrupt handler: one pulse of the flow sensor.
void onFlowPulse() {
  pulseCount++;
}


// Returns the pulses counted since the last call.
unsigned int takePulses() {
  noInterrupts();  // a 16 bit access takes two instructions on AVR
  const unsigned int pulses = pulseCount;
  pulseCount = 0;
  interrupts();
  return pulses;
}


void printMenu() {
  Serial.println(F("\nWhich component would you like to test?"));
  Serial.println(F("(1) Ethernet module"));
  Serial.println(F("(2) LCD 16x2"));
  Serial.println(F("(3) 12V solenoid valve"));
  Serial.println(F("(4) Water flow sensor"));
}


// Waits for a valid option on the serial monitor. Line endings and spaces are ignored.
char readOption() {
  printMenu();
  while (true) {
    if (!Serial.available()) continue;
    const char c = Serial.read();
    if (!isAlphaNumeric(c)) continue;
    switch (c) {
      case '1':
        Serial.println(F("Testing Ethernet module"));
        return c;
      case '2':
        Serial.println(F("Testing LCD 16x2"));
        return c;
      case '3':
        Serial.println(F("Testing 12V solenoid valve"));
        return c;
      case '4':
        Serial.println(F("Testing water flow sensor"));
        return c;
      default:
        Serial.println(F("illegal input!"));
        printMenu();
    }
  }
}


void testEthernet() {
  Ethernet.begin(mac, ip);
  delay(2000);  // time for the link to come up
  if (Ethernet.hardwareStatus() == EthernetNoHardware) {
    Serial.println(F("module not found: check the SPI wiring and the 3.3 V supply"));
    return;
  }
  Serial.print(F("module found, cable: "));
  Serial.println(Ethernet.linkStatus() == LinkOFF ? F("disconnected") : F("connected"));
  Serial.print(F("address (try to ping it during this test): "));
  Serial.println(Ethernet.localIP());
  const unsigned long startMs = millis();
  while (millis() - startMs < TEST_DURATION_MS) Ethernet.maintain();  // answers the ping
}


void testLcd() {
  lcd.setCursor(0, 0);
  lcd.print(F("Fluxoino LCD ok!"));
  lcd.noDisplay();
  delay(500);
  lcd.display();
  delay(500);
}


void testValve() {
  Serial.println(F("closing valve (coil on)"));
  digitalWrite(SOLENOIDVALVE_PIN_COIL, HIGH);
  delay(500);
  Serial.println(F("opening valve (coil off)"));
  digitalWrite(SOLENOIDVALVE_PIN_COIL, LOW);
  delay(500);
}


void testFlowSensor() {
  takePulses();  // discards the pulses counted before the test
  const unsigned long startMs = millis();
  delay(1000);
  const unsigned long elapsedMs = millis() - startMs;
  const unsigned int pulses = takePulses();
  Serial.print(F("water flow: "));
  Serial.print(pulses * 60000.0 / (PULSES_PER_LITER * static_cast<double>(elapsedMs)));
  Serial.print(F(" L/min, sensor pulses: "));
  Serial.println(pulses);
}


void setup() {
  pinMode(SOLENOIDVALVE_PIN_COIL, OUTPUT);
  pinMode(WATERFLOW_5V_PIN_SIG, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(WATERFLOW_5V_PIN_SIG), onFlowPulse, FALLING);
  lcd.begin(16, 2);
  Serial.begin(9600);

  option = readOption();
  testStartMs = millis();
}


void loop() {
  switch (option) {
    case '1': testEthernet(); break;
    case '2': testLcd(); break;
    case '3': testValve(); break;
    case '4': testFlowSensor(); break;
  }

  if (millis() - testStartMs >= TEST_DURATION_MS) {
    option = readOption();
    testStartMs = millis();
  }
}
