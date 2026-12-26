// Fluxoino configuration: everything you may want to change lives in this file.
//
// Each setting can also be given on the compiler command line (-DUSE_LCD_DISPLAY=false).
#pragma once

//
// features
//
#ifndef USE_LCD_DISPLAY
#define USE_LCD_DISPLAY true       // 16x2 LCD
#endif
#ifndef USE_HOME_ASSISTANT
#define USE_HOME_ASSISTANT true    // Home Assistant integration (MQTT); needs the Ethernet module
#endif
#ifndef USE_WATER_FLOW_VALVE
#define USE_WATER_FLOW_VALVE true  // solenoid valve
#endif
#ifndef CAN_CLOSE_WATER_FLOW
#define CAN_CLOSE_WATER_FLOW true  // leakage watchdog: lets fluxoino close the valve by itself
#endif
#ifndef DEBUG_MODE
#define DEBUG_MODE false           // true: serial monitor output (9600 baud), Home Assistant disabled
#endif

//
// network (only used with USE_HOME_ASSISTANT)
//
#define NETWORK_ENC28J60 1         // library EthernetENC, needs the settings described in README.md
#define NETWORK_W5X00 2            // library Ethernet (W5100, W5200, W5500)
#ifndef NETWORK_MODULE
#define NETWORK_MODULE NETWORK_ENC28J60
#endif
#ifndef DEVICE_IP_ADDRESS
#define DEVICE_IP_ADDRESS IPAddress(192, 168, 68, 200)   // fixed address of fluxoino: free, and outside the DHCP range
#endif
#ifndef MQTT_BROKER_ADDRESS
#define MQTT_BROKER_ADDRESS IPAddress(192, 168, 68, 93)  // MQTT broker
#endif
// user and password of the broker, if it asks for them: see secrets.example.h
#if !defined(MQTT_USERNAME) && defined(__has_include)
  #if __has_include("secrets.h")
    #include "secrets.h"
  #endif
#endif
#ifndef DEVICE_MAC_ADDRESS
#define DEVICE_MAC_ADDRESS { 0x00, 0x20, 0xFA, 0x6E, 0x34, 0x4A }  // unique per device: also identifies it in Home Assistant
#endif

//
// flow sensor and leakage watchdog
//
#ifndef PULSES_PER_LITER
#define PULSES_PER_LITER 450       // from the flow sensor datasheet
#endif
#ifndef MAX_FLOW_L_PER_MIN
#define MAX_FLOW_L_PER_MIN 30      // highest flow the sensor can measure (datasheet) [L/min]
#endif
#ifndef LEAKAGE_THRESHOLD
#define LEAKAGE_THRESHOLD 0.3      // average flow taken as a leakage, as a fraction of MAX_FLOW_L_PER_MIN (0 to 1)
#endif
#ifndef LEAKAGE_INTEGRATION_WINDOW_SECONDS
#define LEAKAGE_INTEGRATION_WINDOW_SECONDS 600  // time constant of that average (600 = 10 min)
#endif
#ifndef LAMBDA_EWMA
#define LAMBDA_EWMA 0.98           // weight of the newest flow sample (0 to 1); lower = smoother and slower
#endif

//
// LCD messages (pt-BR), 16 columns: keep MSG_FLOW within 6 characters and the states within 13
//
#define MSG_CONNECTED F("conectado")           // "connected"
#define MSG_DISCONNECTED F("desconectado")     // "disconnected"
#define MSG_DISABLED F("desativado")           // "disabled"
#define MSG_FLOW F("Fluxo:")                   // "Flow:"
#define MSG_LEAKAGE_DETECTED F("Vazamento!")   // "Leakage!"
#define MSG_NO_LEAKAGE F("Sem vazamentos")     // "No leakage"
#define MSG_VALVE_OPENED F("Valvula Aberta")   // "Valve open"
#define MSG_VALVE_CLOSED F("Valvula Fechada")  // "Valve closed"

//
// pins (Arduino Nano); the Ethernet module also takes D11, D12 and D13 (SPI)
//
#define WATERFLOW_5V_PIN_SIG 2    // flow sensor signal: needs an external interrupt pin (D2 or D3)
#define SOLENOIDVALVE_PIN_COIL 4  // MOSFET gate (or relay) of the valve: HIGH = energised = closed
#define LCD_PIN_DB4 5
#define LCD_PIN_DB5 6
#define LCD_PIN_DB6 7
#define LCD_PIN_DB7 8
#define LCD_PIN_E 9
#define LCD_PIN_RS A0
