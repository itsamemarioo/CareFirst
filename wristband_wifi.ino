

#include <Wire.h>
#include <WiFiS3.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include "MAX30105.h"        // SparkFun library, also works for the MAX30102
#include "heartRate.h"       // checkForBeat()
#include "spo2_algorithm.h"  // SpO2 calculation (keep this include last)

// DRY RUN: connects to WiFi (for the time) and prints the JSON, but does NOT send it.
// Put // in front of the next line (or delete it) to really send data.
// #define DRY_RUN

// Remove the // to print every detected beat (for tuning)
// #define DEBUG_BEATS

// ---------- Settings: change these ----------
const char WIFI_SSID[]   = "placeholder";
const char WIFI_PASS[]   = "placeholder";

const char SERVER_HOST[] = "172.20.10.5";      // IP of the computer running the server
const int  SERVER_PORT   = 4000;                
const char SERVER_PATH[] = "/api/readings";     // endpoint of the app

const uint8_t ONE_WIRE_PIN = 2;                 // DS18B20 data pin
const unsigned long SEND_INTERVAL_MS = 5000;    // "5 seconds passed?"

// Signal level of the MAX30102 (IR). Aim for roughly 50000-200000.
const uint32_t FINGER_IR_MIN = 50000;           // below this = no finger
const uint32_t FINGER_IR_MAX = 250000;          // above this = saturated
const byte LED_BRIGHTNESS = 20;                 // lower if saturated, raise if too weak

// Validity ranges ("Contact and range OK?")
const int HR_MIN = 30,   HR_MAX = 220;
const int SPO2_MIN = 70, SPO2_MAX = 100;
const float TEMP_MIN = 20.0, TEMP_MAX = 45.0;
// --------------------------------------------

// ---------- Small median filter ----------
template <int N>
class MedianFilter {
 public:
  void reset() { count = 0; idx = 0; }
  void add(int v) {
    buf[idx] = v;
    idx = (idx + 1) % N;
    if (count < N) count++;
  }
  int size() const { return count; }
  int median() const {                     // only call when size() > 0
    int t[N];
    for (int i = 0; i < count; i++) t[i] = buf[i];
    for (int i = 1; i < count; i++) {      // insertion sort
      int v = t[i], j = i - 1;
      while (j >= 0 && t[j] > v) { t[j + 1] = t[j]; j--; }
      t[j + 1] = v;
    }
    return t[count / 2];
  }
 private:
  int buf[N];
  int count = 0;
  int idx = 0;
};

// ---------- Globals ----------
MAX30105 particleSensor;
OneWire oneWire(ONE_WIRE_PIN);
DallasTemperature tempSensor(&oneWire);

const unsigned long SAMPLE_MS = 10;             // 100 samples/s
const unsigned long MIN_INTERVAL_MS = 300;      // 200 bpm
const unsigned long MAX_INTERVAL_MS = 2000;     // 30 bpm

// Heart rate (beat to beat)
MedianFilter<8> beatIntervals;                  // milliseconds
unsigned long lastBeatMs = 0;                   // 0 = no reference beat yet
unsigned long lastGoodBeatMs = 0;
int suspectScore = 0;
long lastAccepted = 0;

// SpO2 (BUFFER_SIZE = 100 comes from spo2_algorithm.h: 4 s at 25 samples/s)
const int SPO2_STEP = 25;                       // recalculate every 1 s
uint32_t irBuffer[BUFFER_SIZE];
uint32_t redBuffer[BUFFER_SIZE];
int sampleCount = 0;
uint32_t redAcc = 0, irAcc = 0;
uint8_t accN = 0;
MedianFilter<5> spo2Filter;

// Signal state
enum SignalState { SIGNAL_NONE, SIGNAL_OK, SIGNAL_SATURATED };
SignalState signalState = SIGNAL_NONE;
uint32_t lastIr = 0;
unsigned long lastSampleMs = 0;         
uint32_t sampleTotal = 0;        // when the last sensor sample arrived



// Sending
uint32_t sequenceNumber = 0;
unsigned long lastSend = 0;
bool tempRequested = false;
String deviceId = "00:00:00:00:00:00";

void measure();


// ---------- WiFi ----------
String readDeviceId() {
  byte mac[6];
  WiFi.macAddress(mac);
  char buf[18];
  // WiFi.macAddress returns the bytes in reverse order
  snprintf(buf, sizeof(buf), "%02X:%02X:%02X:%02X:%02X:%02X",
           mac[5], mac[4], mac[3], mac[2], mac[1], mac[0]);
  return String(buf);
}

bool connectWiFi() {
  if (WiFi.status() == WL_CONNECTED) return true;

  Serial.println("Connecting to WiFi...");
  WiFi.begin(WIFI_SSID, WIFI_PASS);

  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < 15000) {
    measure();             // keep reading the MAX30102
    delay(10);
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("Connected, IP: ");
    Serial.println(WiFi.localIP());
    deviceId = readDeviceId();
    return true;
  }

  Serial.println("WiFi connection failed, will retry");
  return false;
}

// ---------- Measure ----------
// Forget everything measured so far (finger removed, or sensor not readable)
void resetMeasurement() {
  beatIntervals.reset();
  spo2Filter.reset();
  lastBeatMs = 0;
  suspectScore = 0;
  sampleCount = 0;
  accN = 0;
  redAcc = 0;
  irAcc = 0;
}

// Call after anything that blocks for a while (WiFi, HTTP): samples were missed
void afterBlocking() {
  particleSensor.clearFIFO();
  lastBeatMs = 0;      // don't measure an interval across the gap
  accN = 0;
  redAcc = 0;
  irAcc = 0;
  lastSampleMs = millis();
}

void handleBeat(unsigned long ts) {
  if (lastBeatMs == 0) {
    lastBeatMs = ts;
    return;
  }

  unsigned long interval = ts - lastBeatMs;

  // Always update reference when a beat is detected
  lastBeatMs = ts;

  if (interval < MIN_INTERVAL_MS ||
      interval > MAX_INTERVAL_MS) {
    return;
  }

  beatIntervals.add((int)interval);

  lastGoodBeatMs = ts;

#ifdef DEBUG_BEATS
  Serial.print("Beat interval: ");
  Serial.print(interval);
  Serial.print(" ms | BPM: ");
  Serial.println(60000 / interval);
#endif
}

void recalculateSpo2() {
  int32_t spo2 = 0, hr = 0;
  int8_t spo2Valid = 0, hrValid = 0;
  maxim_heart_rate_and_oxygen_saturation(
      irBuffer, BUFFER_SIZE, redBuffer,
      &spo2, &spo2Valid, &hr, &hrValid);       // heart rate result is not used

  if (spo2Valid && spo2 >= SPO2_MIN && spo2 <= SPO2_MAX) {
    spo2Filter.add((int)spo2);
  }

  // Slide the window: drop the oldest SPO2_STEP samples
  for (int i = SPO2_STEP; i < BUFFER_SIZE; i++) {
    redBuffer[i - SPO2_STEP] = redBuffer[i];
    irBuffer[i - SPO2_STEP]  = irBuffer[i];
  }
  sampleCount = BUFFER_SIZE - SPO2_STEP;
}

void processSample(uint32_t red, uint32_t ir, unsigned long ts) {
  lastIr = ir;
  if (ir < FINGER_IR_MIN) {
    signalState = SIGNAL_NONE;
    resetMeasurement();
    return;
  }
  if (ir > FINGER_IR_MAX) {
    signalState = SIGNAL_SATURATED;
    resetMeasurement();
    return;
  }
  signalState = SIGNAL_OK;

  // Heart rate: beat detection on every sample (100/s)
  if (checkForBeat((int32_t)ir)) {
    handleBeat(ts);
  }

  // SpO2: average 4 samples -> 25 samples/s
  redAcc += red;
  irAcc  += ir;
  if (++accN >= 4) {
    redBuffer[sampleCount] = redAcc / 4;
    irBuffer[sampleCount]  = irAcc / 4;
    redAcc = 0;
    irAcc = 0;
    accN = 0;
    if (++sampleCount >= BUFFER_SIZE) {
      recalculateSpo2();
    }
  }
}

void measure() {
  particleSensor.check();                      // pull new samples from the sensor
  int n = particleSensor.available();
  if (n <= 0) return;
  lastSampleMs = millis();

  unsigned long now = millis();
  for (int k = 0; k < n; k++) {
    uint32_t red = particleSensor.getFIFORed();
    uint32_t ir  = particleSensor.getFIFOIR();
    particleSensor.nextSample();
    sampleTotal++;
    // Samples arrive in small batches: spread their timestamps 10 ms apart
    processSample(red, ir, now - (unsigned long)(n - 1 - k) * SAMPLE_MS);
  }
}

// ---------- Send ----------
void buildJson(char *out, size_t len, uint32_t seq, int bpm, int spo2Pct, float tempC) {
  int t100 = (int)(tempC * 100.0f + 0.5f);     // temperature as hundredths (avoids %f)
  snprintf(out, len,
           "{\"device_id\":\"%s\",\"sequence\":%lu,\"heart_rate_bpm\":%d,"
           "\"spo2_percent\":%d,\"temperature_c\":%d.%02d}",
           deviceId.c_str(), (unsigned long)seq, bpm, spo2Pct,
           t100 / 100, t100 % 100);
}

bool postJson(const char *body) {
  WiFiClient client;  // use WiFiSSLClient for https
  if (!client.connect(SERVER_HOST, SERVER_PORT)) {
    Serial.print("Cannot reach server ");
    Serial.print(SERVER_HOST);
    Serial.print(":");
    Serial.println(SERVER_PORT);
    return false;
  }

  client.print("POST ");
  client.print(SERVER_PATH);
  client.println(" HTTP/1.1");
  client.print("Host: ");
  client.println(SERVER_HOST);
  client.println("Content-Type: application/json");
  client.print("Content-Length: ");
  client.println(strlen(body));
  client.println("Connection: close");
  client.println();
  client.print(body);

  // Wait for the status line, e.g. "HTTP/1.1 201 CREATED"
  unsigned long start = millis();
  while (!client.available() && millis() - start < 5000) {
    delay(10);
  }
  String statusLine = client.readStringUntil('\n');
  statusLine.trim();
  bool ok = statusLine.indexOf(" 201") > 0;

  Serial.print("Server answered: ");
  Serial.println(statusLine.length() ? statusLine : "(nothing, timeout)");

  if (!ok) {  // print what the app says, it usually explains the error
    String rest;
    start = millis();
    while ((client.connected() || client.available()) &&
           millis() - start < 1000 && rest.length() < 300) {
      if (client.available()) rest += (char)client.read();
    }
    if (rest.length()) {
      Serial.println("Server message:");
      Serial.println(rest);
    }
  }
  client.stop();

  // The app answers 201 when the reading is stored, everything else = failed
  return ok;
}

// ---------- I2C ----------
// Frees the I2C bus if the sensor is holding SDA low after an Arduino reset
void recoverI2CBus() {
  pinMode(SDA, INPUT_PULLUP);
  pinMode(SCL, OUTPUT);
  for (int i = 0; i < 9; i++) {              // clock out whatever the sensor is sending
    digitalWrite(SCL, LOW);
    delayMicroseconds(10);
    digitalWrite(SCL, HIGH);
    delayMicroseconds(10);
  }
  pinMode(SDA, OUTPUT);                       // send a STOP condition
  digitalWrite(SDA, LOW);
  delayMicroseconds(10);
  digitalWrite(SCL, HIGH);
  delayMicroseconds(10);
  digitalWrite(SDA, HIGH);
  delayMicroseconds(10);
  pinMode(SDA, INPUT_PULLUP);
  pinMode(SCL, INPUT_PULLUP);
}
// Starts the MAX30102. Tries several times without printing anything.
// Starts the MAX30102. The first attempt is exactly like the SparkFun example.
// Only after a failure it frees the I2C bus and tries again (silently).
bool initSensor(int attempts) {
  for (int i = 0; i < attempts; i++) {
    if (i > 0) {
      Wire.end();
      recoverI2CBus();
      delay(50);
    }
    if (particleSensor.begin(Wire, I2C_SPEED_STANDARD)) {   // begin() starts Wire itself
      byte sampleAverage = 4, ledMode = 2;
      int sampleRate = 400, pulseWidth = 411, adcRange = 4096;
      particleSensor.setup(LED_BRIGHTNESS, sampleAverage, ledMode,
                           sampleRate, pulseWidth, adcRange);
      lastSampleMs = millis();
      return true;
    }
    delay(100);
  }
  return false;
}

// ---------- Arduino ----------
void setup() {
  Serial.begin(115200);
  unsigned long t = millis();
  while (!Serial && millis() - t < 3000) {}

    // Start the MAX30102 first. It only complains if it is really missing.
  while (!initSensor(5)) {
    Serial.println("MAX30102 not found - check wiring and power");
  }

  tempSensor.begin();
  tempSensor.setWaitForConversion(false);      // never block the sensor reading
  if (tempSensor.getDeviceCount() == 0) {
    Serial.println("DS18B20 not found, check wiring and the 4.7k resistor");
  }
  // "Advertise" step is now: connect to WiFi (also gives us the time)
  
  connectWiFi();
  Serial.print("Device ID: ");
  Serial.println(deviceId);
#ifdef DRY_RUN
  Serial.println("DRY RUN: data is printed but NOT sent to the server");
#endif


  lastSend = millis();
}

void loop() {
  // Measure: keep reading the MAX30102 as fast as possible
  measure();
    // Sensor stopped sending data (glitch)? Restart it automatically.
  if (millis() - lastSampleMs > 5000) {
    Serial.println("Sensor not responding - restarting it");
    if (initSensor(3)) resetMeasurement();
    else lastSampleMs = millis();               // try again in 2 seconds
  }

  unsigned long now = millis();

  // Start the temperature conversion 1 s before it is needed (takes ~750 ms)
  if (!tempRequested && now - lastSend >= SEND_INTERVAL_MS - 1000) {
    tempSensor.requestTemperatures();
    tempRequested = true;
  }

  // 5 seconds passed?
  if (now - lastSend < SEND_INTERVAL_MS) return;
  lastSend = now;
  static uint32_t lastTotal = 0;
  Serial.print("Sensor samples in last 5 s: ");
  Serial.println(sampleTotal - lastTotal);
  lastTotal = sampleTotal;

  // Read temperature
  float tempC = tempSensor.getTempCByIndex(0);
  tempRequested = false;

  // Contact and range OK? Only valid readings are sent.
  bool contact = (signalState == SIGNAL_OK);

  int bpm = 0;
  bool hrOk = false;
  if (contact && beatIntervals.size() >= 2 &&
    now - lastGoodBeatMs < 4000) {

  int medianInterval = beatIntervals.median();

  bpm = 60000 / medianInterval;

  hrOk = (bpm >= HR_MIN && bpm <= HR_MAX);

  Serial.print("HR DEBUG: ");
  Serial.print(bpm);
  Serial.print(" BPM | Interval: ");
  Serial.print(medianInterval);
  Serial.print(" ms | Filter samples: ");
  Serial.println(beatIntervals.size());
}
else {
  Serial.print("HR NOT READY | Samples: ");
  Serial.print(beatIntervals.size());
  Serial.print(" | Last beat age: ");
  Serial.println(now - lastGoodBeatMs);
}

  int spo2Pct = 0;
  bool spo2Ok = false;
  if (contact && spo2Filter.size() >= 3) {
    spo2Pct = spo2Filter.median();
    spo2Ok = true;
  }

  bool tempOk = (tempC != DEVICE_DISCONNECTED_C && tempC >= TEMP_MIN && tempC <= TEMP_MAX);

  if (!(contact && hrOk && spo2Ok && tempOk)) {
    Serial.print("Reading skipped (invalid):");
    if (!contact) {
      Serial.print(signalState == SIGNAL_SATURATED ? " signal-saturated" : " no-contact");
      Serial.print(" IR=");
      Serial.print(lastIr);
    } else {
      if (!hrOk)   Serial.print(" heart-rate");
      if (!spo2Ok) Serial.print(" spo2");
    }
    if (!tempOk) Serial.print(" temperature");
    Serial.println();
    return;  // back to measuring
  }

  // Still connected? Reconnect if not.
  if (!connectWiFi()) {
    Serial.println("WiFi unavailable - measurements continue");
    return;
  }

  // Build the message
  sequenceNumber++;
  char body[256];
  buildJson(body, sizeof(body), sequenceNumber, bpm, spo2Pct, tempC);

#ifdef DRY_RUN
  Serial.print("DRY RUN (not sent): ");
  Serial.println(body);
#else
  Serial.print("Sending: ");
  Serial.println(body);
  bool sent = postJson(body);
  Serial.println(sent ? "Stored (201)" : "FAILED");
  afterBlocking();  // WiFi/HTTP took time, sensor samples were missed
#endif
}
