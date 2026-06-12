/***************************************************************
    SMART IRRIGATION SYSTEM USING ESP32 + BLYNK

    Crop            : Onion
    Controller      : ESP32
    Cloud Platform  : Blynk IoT

    Sensors:
      1. Capacitive Soil Moisture Sensor V2.0
      2. DHT22 Temperature & Humidity Sensor
      3. YF-S201 Water Flow Sensor : Measures Water flow through pulse generation

    Actuators:
      1. Water Pump (Relay Channel 1) : Creates pressure and moves water from a source.
      2. 24V Solenoid Valve (Relay Channel 2) : Controls whether water is allowed to pass through a pipe.

    Water pump + solenoid valve : 
    ✔ Even after the pump stops, water may continue flowing.Solenoid valve prevents leakage.
    ✔ One pump can serve multiple fields while different valves control different zones.

    Features:
      ✔ Soil Moisture Calibration
      ✔ Moving Average Filtering
      ✔ Temperature-Based Irrigation
      ✔ Humidity-Based Irrigation
      ✔ Flow Rate Monitoring
      ✔ Flow Fault Detection
      ✔ Maximum Irrigation Timeout
      ✔ Hysteresis Control
      ✔ Manual Override Through Blynk
      ✔ Total Water Consumption Tracking
      ✔ Active LOW Relay Support
      ✔ DHT22 Fault Tolerance
      ✔ Flow Sensor RISING Edge  
      ✔ Blynk Fault Notifications        

****************************************************************/

/******************** BLYNK SETTINGS ************************/

#define BLYNK_TEMPLATE_ID "TEMPLATE_ID"
#define BLYNK_TEMPLATE_NAME "Smart Irrigation"

#include <WiFi.h>   // allows ESP32 to connect to WiFi.   
#include <BlynkSimpleEsp32.h> // enables communication with Blynk cloud.
#include <DHT.h>

/******************** WIFI SETTINGS ************************/

char auth[] = "BLYNK_AUTH_TOKEN";
char ssid[] = "WIFI_NAME";
char pass[] = "WIFI_PASSWORD";

/******************** PIN DEFINITIONS **********************/

const int DHTPIN = 4;            // DHT22 Connected to GPIO4
const int SOIL_SENSOR_PIN = 34;  // Capacitive soil moisture sensor connected to GPIO34
const int FLOW_SENSOR_PIN = 27;  // Water flow sensor connected to GPIO27
const int RELAY1_PIN = 26;       //  water pump connected to GPIO26
const int RELAY2_PIN = 25;       // Solenoid Valve connected to GPIO25

/******************** SENSOR DEFINITIONS *******************/

#define DHTTYPE DHT22
DHT dht(DHTPIN, DHTTYPE);
BlynkTimer timer;  

/******************** RELAY SETTINGS ***********************/

// Relay module is Active LOW
// Low --> ON
// High --> OFF
const bool RELAY_ACTIVE_LOW = true;

/******************** SOIL CALIBRATION *********************/
// replace after physical calibration
const int DRY_SOIL = 3000;  // ADC Value in completely dry soil
const int WET_SOIL = 1300;   // ADC Value in fully saturated soil

/******************** CONTROL THRESHOLDS *******************/

const int MOISTURE_LOW = 35;
const int MOISTURE_HIGH = 70;
const float TEMP_THRESHOLD = 30.0;
const float HUMIDITY_THRESHOLD = 50.0;
const float MIN_FLOW_RATE = 0.05;   // litre/min

/******************** TIMEOUT ******************************/

const unsigned long MAX_IRRIGATION_TIME = 60000UL;  // 60 seconds
// stops irrigation after 1 minute even if soil moisture sensor fails

/******************** FLOW SENSOR VARIABLES ****************/

volatile uint32_t pulseCount = 0;
float flowRate = 0.0; 
float totalLitres = 0.0;  // total amount of water consumed
unsigned long previousFlowMillis = 0;

/******************** IRRIGATION STATE *********************/

bool irrigationState = false;
unsigned long irrigationStartTime = 0;


/***********************************************************
            MANUAL OVERRIDE STATE 
************************************************************/
/*      manualOverride = false  →  System runs on auto-logic
        manualOverride = true   → Auto-logic is suspended;
                                  only Blynk V10 controls pump*/
bool manualOverride = false;

/***********************************************************
            DHT22 LAST-KNOWN GOOD
************************************************************/

float temperature = 25.0;   // °C — safe default
float humidity    = 60.0;   // %  — safe default

/***********************************************************
            DHT22 ERROR TRACKING
************************************************************/
const int DHT_MAX_ERRORS = 5;   // consecutive failures before alerting
int       dhtErrorCount  = 0;   // current consecutive failure count
bool      dhtAlertSent   = false; // prevents repeated Blynk event spam

/******************** MOVING AVERAGE ***********************/
// noise in analog sensors can cause false irrigation
// moving average prevents false triggering
const int SOIL_SAMPLES = 10;
int soilBuffer[SOIL_SAMPLES];
int soilIndex = 0;
bool bufferFilled = false;

/******************** FUNCTION DECLARATIONS ****************/

void readSensors();
void startIrrigation();
void stopIrrigation();
void updateSoilBuffer();
int getSoilRawAverage();
void IRAM_ATTR pulseCounter();

/***********************************************************
                    INTERRUPT FUNCTION
************************************************************/

void IRAM_ATTR pulseCounter() {
  pulseCount++;
}

/***********************************************************
                    RELAY CONTROL
************************************************************/

void relayON(int pin) {
  if (RELAY_ACTIVE_LOW) digitalWrite(pin, LOW);
  else digitalWrite(pin, HIGH);
}

void relayOFF(int pin) {
  if (RELAY_ACTIVE_LOW) digitalWrite(pin, HIGH);
  else digitalWrite(pin, LOW);
}

/***********************************************************
                    START IRRIGATION
************************************************************/

void startIrrigation() {
  if (irrigationState) return;
  irrigationState = true;
  irrigationStartTime = millis();
  relayON(RELAY1_PIN);  // Pump ON
  relayON(RELAY2_PIN);  // Valve OPEN
  Serial.println("IRRIGATION STARTED");
}

/***********************************************************
                    STOP IRRIGATION
************************************************************/

void stopIrrigation() {
  if (!irrigationState)
    return;
  irrigationState = false;
  relayOFF(RELAY1_PIN);  // Pump OFF
  relayOFF(RELAY2_PIN);  // Valve CLOSED
  Serial.println("IRRIGATION STOPPED");
}

/***********************************************************
                SOIL MOVING AVERAGE BUFFER
************************************************************/

void updateSoilBuffer() {
  soilBuffer[soilIndex] = analogRead(SOIL_SENSOR_PIN);
  soilIndex++;
  if (soilIndex >= SOIL_SAMPLES) {
    soilIndex = 0;
    bufferFilled = true;
  }
}

int getSoilRawAverage() {
  long sum = 0;
  for (int i = 0; i < SOIL_SAMPLES; i++) {
    sum += soilBuffer[i];
  }
  return sum / SOIL_SAMPLES;
}

/***********************************************************
                MANUAL OVERRIDE FROM BLYNK
************************************************************/

BLYNK_WRITE(V10) {
  int state = param.asInt();
  if (state == 1) {
    manualOverride = true;
    startIrrigation();
    Serial.println("MANUAL OVERRIDE: ON — auto-logic suspended");
    Blynk.virtualWrite(V6, 1);   // update override indicator on dashboard

  } else {
    // user turned manual off
    manualOverride = false;
    stopIrrigation();
    Serial.println("MANUAL OVERRIDE: OFF — auto-logic resumed");
    Blynk.virtualWrite(V6, 0);   // update override indicator on dashboard
  }
}

/***********************************************************
                    SENSOR READING
************************************************************/
void readSensors() {

  /*******************************************************
                     SOIL MOISTURE
    ********************************************************/
  updateSoilBuffer();
  if (!bufferFilled)return;

  int soilRaw = getSoilRawAverage();
  int soilMoisture = map(soilRaw,DRY_SOIL,WET_SOIL,0,100);
  soilMoisture = constrain(soilMoisture,0,100);

  /*******************************************************
                        DHT22
    ********************************************************/
  float rawHumi = dht.readHumidity();
  float rawTemp = dht.readTemperature();
  if (!isnan(rawTemp) && !isnan(rawHumi)) {

    temperature    = rawTemp;
    humidity       = rawHumi;
    dhtErrorCount  = 0;
    dhtAlertSent   = false;   // reset so future fault streaks alert again
    Blynk.virtualWrite(V7, 0);  // sensor OK indicator on dashboard
  }

  else {
    // ── Failed read: keep last-known-good
    dhtErrorCount++;

    Serial.print("DHT22 READ ERROR — consecutive failures: ");
    Serial.println(dhtErrorCount);
    Serial.print("Using last-known-good → Temp: ");
    Serial.print(temperature);
    Serial.print(" C  Humidity: ");
    Serial.print(humidity);
    Serial.println(" %");

    if (dhtErrorCount >= DHT_MAX_ERRORS && !dhtAlertSent) {
      dhtAlertSent = true;
      Blynk.virtualWrite(V7, 1);  // sensor error indicator on dashboard
      Blynk.logEvent("dht_error","DHT22 sensor failure — check wiring. Using last known values.");
      Serial.println("DHT22 ALERT SENT — sensor may need attention");
    }
  }

  /*******************************************************
                        FLOW RATE
    ********************************************************/
  bool flowUpdated = false; 
  unsigned long currentMillis = millis();

  if (currentMillis - previousFlowMillis >= 1000) {
    noInterrupts();
    uint32_t pulses = pulseCount;
    pulseCount = 0;
    interrupts();

    /* YF-S201 Formula : Flow Rate (L/min) = Pulse Frequency / 7.5*/
    flowRate = ((float)pulses / 7.5);
    totalLitres += (flowRate / 60.0);
    previousFlowMillis = currentMillis;
    flowUpdated = true;
    }

  /*******************************************************
                        AUTO-START & STOP CONDITIONS
    ********************************************************/
  if(!manualOverride) {

    // Condition 1: Soil too dry
    if (!irrigationState && soilMoisture <= MOISTURE_LOW) {
      startIrrigation();
      Serial.println("AUTO START: Soil moisture below threshold");
    }

    // Condition 2: High temp + low humidity + moderately dry
    if (!irrigationState
        && temperature > TEMP_THRESHOLD
        && humidity < HUMIDITY_THRESHOLD
        && soilMoisture < 50) {
      startIrrigation();
      Serial.println("AUTO START: Heat+humidity condition met");
    }
  }

  // Auto stop: soil saturated (respects override)
  if (!manualOverride) {
    if (irrigationState && soilMoisture >= MOISTURE_HIGH) {
      stopIrrigation();
      Serial.println("AUTO STOP: Soil moisture reached target");
    }
  }

  //  SAFETY STOP: flow fault (always active) 
  if (flowUpdated
      && irrigationState
      && millis() - irrigationStartTime > 10000
      && flowRate < MIN_FLOW_RATE) {
    stopIrrigation();

    if (manualOverride) {
      manualOverride = false;
      Blynk.virtualWrite(V10, 0);
      Blynk.virtualWrite(V6,  0);
      Serial.println("MANUAL OVERRIDE CLEARED — flow fault");
    }

    Serial.println("FLOW FAULT DETECTED — pump stopped");
    Blynk.logEvent("flow_fault", "Flow fault detected - pump force-stopped!");
  }
  // SAFETY STOP:max time (always active)
  if (irrigationState
      && millis() - irrigationStartTime > MAX_IRRIGATION_TIME) {
    stopIrrigation();
    if (manualOverride) {
      manualOverride = false;
      Blynk.virtualWrite(V10, 0);
      Blynk.virtualWrite(V6,  0);
      Serial.println("MANUAL OVERRIDE CLEARED — max time timeout");
    }
    Serial.println("MAXIMUM IRRIGATION TIME REACHED — pump stopped");
    Blynk.logEvent("irrigation_timeout", "Max irrigation time reached!");
  }

  /*******************************************************
                    SERIAL MONITOR
    ********************************************************/
  Serial.print("Raw Soil Value: ");
  Serial.println(soilRaw);

  Serial.print("Soil Moisture (%): ");
  Serial.println(soilMoisture);

  Serial.print("Temperature (C): ");
  Serial.print(temperature);

  Serial.println(dhtErrorCount > 0 ? "  [Last-Known Good]" : "  [LIVE]");

  Serial.print("Humidity (%): ");
  Serial.println(humidity);

  Serial.println(dhtErrorCount > 0 ? "  [Last-Known Goo]" : "  [LIVE]");

  if (flowUpdated) {
    Serial.print("Flow Rate (L/min): ");
    Serial.println(flowRate);
    Serial.print("Total Water Used (L): ");
    Serial.println(totalLitres);
  }

  Serial.print("Pump Status: ");
  Serial.println(irrigationState ? "ON" : "OFF");

  Serial.print("Manual Override: ");
  Serial.println(manualOverride ? "ACTIVE" : "OFF");

  Serial.print("DHT22 Status: ");
  Serial.println(dhtErrorCount == 0 ? "OK" : "ERROR (using Last-Known Good)");

  /*******************************************************
                    BLYNK UPDATE
    ********************************************************/
  Blynk.virtualWrite(V0,soilMoisture);
  Blynk.virtualWrite(V1,temperature);
  Blynk.virtualWrite(V2,humidity);
  Blynk.virtualWrite(V3,flowRate);
  Blynk.virtualWrite(V4,totalLitres);
  Blynk.virtualWrite(V5,irrigationState  ? 1 : 0);
  Blynk.virtualWrite(V6, manualOverride  ? 1 : 0);  // Manual irrigation switch
}


/***********************************************************
                        SETUP
************************************************************/
void setup() {
  Serial.begin(115200); // baud rate (COMMUNICATION SPEED)
  
  /*******************************************************
                      ADC SETTINGS
    ********************************************************/
  analogReadResolution(12);  // Resolution determines how many different numbers the ADC Pin can produce

  // The ESP32 ADC cannot directly measure all voltages with maximum accuracy unless its input range is configured.
  analogSetPinAttenuation(SOIL_SENSOR_PIN, ADC_ATTEN_DB_12);  

  /*******************************************************
                      SENSOR INIT
    ********************************************************/

  dht.begin();

  /*******************************************************
                      RELAY PINS
    ********************************************************/

  pinMode(RELAY1_PIN,OUTPUT);
  pinMode(RELAY2_PIN,OUTPUT);
  relayOFF(RELAY1_PIN);
  relayOFF(RELAY2_PIN);

  /*******************************************************
                      FLOW SENSOR
    ********************************************************/
  pinMode(FLOW_SENSOR_PIN,INPUT_PULLUP); 
  // Configures GPIO27 as an input pin.
  // and enables the ESP32's internal pull-up resistor.
  attachInterrupt(digitalPinToInterrupt(FLOW_SENSOR_PIN),pulseCounter,RISING);

  /*******************************************************
                      INITIAL BUFFER
    ********************************************************/

  Overriderride (int i = 0;i < SOIL_SAMPLES;i++) {
    soilBuffer[i] = analogRead(SOIL_SENSOR_PIN);
  }
  bufferFilled = true;

  /*******************************************************
                      BLYNK
    ********************************************************/
  Blynk.begin(auth,ssid,pass);

  Blynk.syncVirtual(V10);

  /*******************************************************
                      TIMER
    ********************************************************/
  timer.setInterval(2000L,readSensors);

  Serial.println("SMART IRRIGATION SYSTEM STARTED");
  Serial.println("Manual Override: OFF — running in auto mode");
  Serial.print(temperature);
  Serial.print(" C  Humidity: ");
  Serial.print(humidity);
  Serial.println(" % (will update on first valid read)");
}

/***********************************************************
                        LOOP
************************************************************/
void loop() {
  Blynk.run();
  timer.run();
}
