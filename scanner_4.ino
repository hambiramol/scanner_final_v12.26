#include <I2CKeyPad.h>

// battery_test_fixed.txt
// Fixed sketch for 128 relays + separate LED shift registers + keypad + MAX7219 + printer
// Key fixes:
//  - LEDs no longer reset during relay scanning
//  - LED blinking handled via blinkMask + staticMask
//  - LED updates are done only when needed (once per scan, on blink toggle, or on limit/enable change)

#include <Wire.h>
#include <Keypad_I2C.h>
#include <Keypad.h>
#include <LiquidCrystal_I2C.h>
#include <LedControl.h>
#include <SoftwareSerial.h>

// ---------- I2C Devices ----------
#define I2C_ADDR 0x20
LiquidCrystal_I2C lcd(0x27, 16, 2);

// ---------- Keypad Setup ----------
const byte ROWS = 4;
const byte COLS = 4;
char keys[ROWS][COLS] = {
  { 'F', 'f', '#', 'L' },
  { '1', '2', '3', '.' },
  { '4', '5', '6', '0' },
  { '7', '8', '9', 'E' }   // 'E' triggers printing
};
byte rowPins[ROWS] = {0, 1, 2, 3};
byte colPins[COLS] = {4, 5, 6, 7};
Keypad_I2C keypad(makeKeymap(keys), rowPins, colPins, ROWS, COLS, I2C_ADDR);

// ---------- MAX7219 Setup ----------
#define DIN_PIN   11
#define CLK_PIN   13
#define CS_PIN    12
LedControl lc = LedControl(DIN_PIN, CLK_PIN, CS_PIN, 1);

// ------------------------------------------------------------
// SEPARATE SHIFT REGISTER PINS FOR RELAY AND LED
// ------------------------------------------------------------

// --- Relay Shift Register Pins ---
#define RELAY_DATA_PIN   8
#define RELAY_CLOCK_PIN  9
#define RELAY_LATCH_PIN  10

// --- LED Shift Register Pins ---
#define LED_DATA_PIN     4
#define LED_CLOCK_PIN    5
#define LED_LATCH_PIN    6

// ------------------------------------------------------------
const int NUM_SHIFT_REGS = 16;   // 16 × 8 = 128 relays
const int NUM_RELAYS = 128;

byte relayData[NUM_SHIFT_REGS];
byte ledData[NUM_SHIFT_REGS];         // actual bytes to shift out
byte relayEnabledBits[NUM_RELAYS / 8];
int16_t relayValue[NUM_RELAYS];      // stored millivolts

// Two-layer LED state: static (steady ON) + blinkMask (if bit set -> blinking)
byte ledStatic[NUM_SHIFT_REGS];
byte ledBlinkLowMask[NUM_SHIFT_REGS];    // v < lowerLimit (slow blink)
byte ledBlinkHighMask[NUM_SHIFT_REGS];   // v > upperLimit (fast blink)

int currentRelay = 0;
int relayToDisplay = 0;

// ---------- Voltage Tolerance ----------
float upperLimit = 3.9;
float lowerLimit = 1.30;

// ---------- Timing ----------
unsigned long prevRelayMillis = 0;
unsigned long prevDisplayMillis = 0;
const unsigned long relayInterval = 100;       // 100 ms per channel scan
const unsigned long displayInterval = 1000;    // display change every 1s

// ---------- Blink control ----------
unsigned long prevBlinkLowMillis  = 0;
unsigned long prevBlinkHighMillis = 0;

const unsigned long blinkLowInterval  = 1000; // 1 sec (LOW)
const unsigned long blinkHighInterval = 500;  // 0.5 sec (HIGH)

bool blinkLowState  = false;
bool blinkHighState = false;

bool ledDirty = true;           // indicates we need to push ledData to hardware
unsigned long lastLEDUpdate = 0;
const unsigned long minLEDUpdateGap = 5; // ms

//Exact resistor values in Ohms(measured with multimeter for highest accuracy)
const float vRef = 4.096;

// ---------- Analog ----------
#define ANALOG_PIN A0

// ---------- Printer ----------
#define PRINTER_RX 3
#define PRINTER_TX 2
SoftwareSerial printer(PRINTER_RX, PRINTER_TX);

// ---------- Variables ----------
String batterySr = "";
String chargeDate = "";

// ---------- Function Prototypes ----------
void clearAll();
void nextRelay();
void processRange(bool enable);
void processTolerance();
char getKeypadKey();
int readNumber(const __FlashStringHelper* prompt);
float readFloat(const __FlashStringHelper* prompt);
String readStringInput(const __FlashStringHelper* prompt);
void displayChannelAndVoltage(int channel, float voltage);
bool isRelayEnabled(int i);
void setRelayEnabled(int i, bool val);
void buildLEDDataFromMasks();
void updateLEDs();    // shift out ledData[]
void updateRelays();  // shift out relayData[]
void printReport();
uint16_t readADC_Average(byte pin, byte samples);

// ------------------------------------------------------------
// Setup
// ------------------------------------------------------------
void setup() {
  Wire.begin();
  
  analogReference(EXTERNAL);//Must call before analogRead() to prevent internal shaorting with Aref
  delay(10);
  Serial.begin(9600);
  analogRead(ANALOG_PIN);//this reads the first reading but not used thus discarded
 

  lcd.init();
  lcd.backlight();
  lcd.print(F("Initializing..."));

  keypad.begin(makeKeymap(keys));
  keypad.setDebounceTime(60);

  // Set pin modes for BOTH shift-register groups
  pinMode(RELAY_DATA_PIN, OUTPUT);
  pinMode(RELAY_CLOCK_PIN, OUTPUT);
  pinMode(RELAY_LATCH_PIN, OUTPUT);

  pinMode(LED_DATA_PIN, OUTPUT);
  pinMode(LED_CLOCK_PIN, OUTPUT);
  pinMode(LED_LATCH_PIN, OUTPUT);

  // MAX7219
  lc.shutdown(0, false);
  lc.setIntensity(0, 8);
  lc.clearDisplay(0);

  for (int i = 0; i < NUM_RELAYS; i++) {
    setRelayEnabled(i, true);
    relayValue[i] = 0;
  }

  // Clear everything
  for (int j = 0; j < NUM_SHIFT_REGS; j++) {
    relayData[j] = 0x00;
    ledData[j] = 0x00;
    ledStatic[j] = 0x00;
    
    ledBlinkLowMask[j]  = 0x00;
    ledBlinkHighMask[j] = 0x00;

  }

  updateRelays();
  updateLEDs();

  delay(1000);
  lcd.clear();
  lcd.print(F("F1:Dis F2:Ena"));
  lcd.setCursor(0, 1);
  lcd.print(F("L:Set limit"));
  //prevBlinkMillis = millis();
  prevBlinkLowMillis = millis();
  prevBlinkHighMillis = millis();
}

// ------------------------------------------------------------
// Main Loop
// ------------------------------------------------------------
void loop() {
  char key = getKeypadKey();
  if (key == 'F')       processRange(false);
  else if (key == 'f')  processRange(true);
  else if (key == 'L')  processTolerance();
  else if (key == 'E')  printReport();

  unsigned long now = millis();

  // Blink toggle
  if (now - prevBlinkLowMillis >= blinkLowInterval) {
  prevBlinkLowMillis = now;
  blinkLowState = !blinkLowState;
  ledDirty = true;
  }

  if (now - prevBlinkHighMillis >= blinkHighInterval) {
    prevBlinkHighMillis = now;
    blinkHighState = !blinkHighState;
    ledDirty = true;
  }

 
// Relay scan every relayInterval ms
if (now - prevRelayMillis >= relayInterval)
  {
    prevRelayMillis = now;

    if (currentRelay < 0)
      {
      bool foundEnabled = false;
      for (int i = 0; i < NUM_RELAYS; i++)
        {
        if (isRelayEnabled(i))
          {
          currentRelay = i;
          foundEnabled = true;
          break;
          }
        }
      
      if (!foundEnabled)
        {
        return;
        }
      }

    float adcAvg = readADC_Average(ANALOG_PIN, 16);

    // Step 1: Calculate actual voltage at pin A0 (0.000 V to 4.000 V)
    float vA0 = adcAvg * (vRef / 1023.0);

    // Step 2: Convert A0 voltage back to bipolar input (-5.000 V to +5.000 V)
    float voltage = (vA0 - 2.000) * 2.5 ;

    Serial.println(voltage);
    relayValue[currentRelay] =
    (int16_t)(voltage * 1000.0);
    
    const char* status;

    if (voltage >= lowerLimit && voltage <= upperLimit)
    status = "Normal";
    else if (voltage < lowerLimit)
    status = "LOW";
    else
    status = "HIGH";

    int regIndex = currentRelay / 8;
    int bitIndex = currentRelay % 8;
    byte mask = (1 << bitIndex);

    if (!isRelayEnabled(currentRelay))
      {
      ledStatic[regIndex] &= ~mask;
      ledBlinkLowMask[regIndex] &= ~mask;
      ledBlinkHighMask[regIndex] &= ~mask;
      }
    else if (voltage >= lowerLimit && voltage <= upperLimit)
      {
      ledStatic[regIndex] &= ~mask;
      ledBlinkLowMask[regIndex] &= ~mask;
      ledBlinkHighMask[regIndex] &= ~mask;
      }
    else if (voltage < lowerLimit)
      {
      ledStatic[regIndex] &= ~mask;
      ledBlinkLowMask[regIndex] |= mask;
      ledBlinkHighMask[regIndex] &= ~mask;
      }
    else
      {
      ledStatic[regIndex] &= ~mask;
      ledBlinkLowMask[regIndex] &= ~mask;
      ledBlinkHighMask[regIndex] |= mask;
      }

    ledDirty = true;

    nextRelay();
  }
  // Display update (every displayInterval ms)
  if (now - prevDisplayMillis >= displayInterval) 
  {
    prevDisplayMillis = now;
    // find next enabled relay to display
    int attempts = 0;
    do {
      if (isRelayEnabled(relayToDisplay)) {
        float voltage = relayValue[relayToDisplay] / 1000.0;
        displayChannelAndVoltage(relayToDisplay + 1, voltage);
        // advance for next time
        relayToDisplay++;
        if (relayToDisplay >= NUM_RELAYS) relayToDisplay = 0;
        break;
      }
      relayToDisplay++;
      if (relayToDisplay >= NUM_RELAYS) relayToDisplay = 0;
      attempts++;
      if (attempts > NUM_RELAYS) break; // no enabled relays
    } while (true);
  }

  // Push LED updates when necessary but not on every small change
  if (ledDirty && (millis() - lastLEDUpdate >= minLEDUpdateGap)) {
    buildLEDDataFromMasks();
    updateLEDs();
    lastLEDUpdate = millis();
    ledDirty = false;
  }

  // keep loop responsive
}

// ------------------------------------------------------------
// Relay Update
// ------------------------------------------------------------
// Efficiently maintain relayData so we don't zero all bytes every time.
// We track the previously selected relay bit and clear it, then set new one.
int prevRelay = -1;
void nextRelay() {
  int prev = prevRelay;
  prevRelay = currentRelay;

  // compute new select mask
  int regIndex = currentRelay / 8;
  int bitIndex = currentRelay % 8;
  byte selMask = (1 << bitIndex);

  // clear previous bit if valid
  if (prev >= 0) {
    int prevReg = prev / 8;
    int prevBit = prev % 8;
    relayData[prevReg] &= ~(1 << prevBit);
  }
  // set current bit
  relayData[regIndex] |= selMask;

  // push relay shift registers
  updateRelays();

  // step to next enabled relay
  int attempts = 0;
  do
    {
    currentRelay++;
    if (currentRelay >= NUM_RELAYS)
    currentRelay = 0;
    attempts++;
    } while (!isRelayEnabled(currentRelay) &&
    attempts < NUM_RELAYS);
    if (attempts >= NUM_RELAYS)
    {
    currentRelay = -1;
    return;
    }
}

// ------------------------------------------------------------
// Update Relay Shift Registers (16 bytes)
// ------------------------------------------------------------
void updateRelays() {
  digitalWrite(RELAY_LATCH_PIN, LOW);
  // shiftOut MSB register first so that register[NUM_SHIFT_REGS-1] goes out first
  for (int j = NUM_SHIFT_REGS - 1; j >= 0; j--) {
    shiftOut(RELAY_DATA_PIN, RELAY_CLOCK_PIN, MSBFIRST, relayData[j]);
  }
  digitalWrite(RELAY_LATCH_PIN, HIGH);
}

// ------------------------------------------------------------
// Build ledData[] from ledStatic[] and ledBlinkMask[] and current blinkState
// ------------------------------------------------------------
void buildLEDDataFromMasks() {
  for (int j = 0; j < NUM_SHIFT_REGS; j++) {
    byte b = ledStatic[j];

    if (blinkLowState)  b |= ledBlinkLowMask[j];
    if (blinkHighState) b |= ledBlinkHighMask[j];

    ledData[j] = b;
  }
}

// ------------------------------------------------------------
// LED Update (Separate Pins)
// ------------------------------------------------------------
void updateLEDs() {
  digitalWrite(LED_LATCH_PIN, LOW);
  for (int j = NUM_SHIFT_REGS - 1; j >= 0; j--) {
    shiftOut(LED_DATA_PIN, LED_CLOCK_PIN, MSBFIRST, ledData[j]);
  }
  digitalWrite(LED_LATCH_PIN, HIGH);
}

// ------------------------------------------------------------
// Clear All
// ------------------------------------------------------------
void clearAll() {
  for (int j = 0; j < NUM_SHIFT_REGS; j++) {
    relayData[j] = 0x00;
    ledData[j] = 0x00;
    ledStatic[j] = 0x00;
    //ledBlinkMask[j] = 0x00;
    ledBlinkLowMask[j]  = 0x00;
    ledBlinkHighMask[j] = 0x00;

  }
  updateRelays();
  updateLEDs();
}

// ------------------------------------------------------------
// Relay Enable Bits
// ------------------------------------------------------------
bool isRelayEnabled(int i) { return bitRead(relayEnabledBits[i / 8], i % 8); }
void setRelayEnabled(int i, bool val) { bitWrite(relayEnabledBits[i / 8], i % 8, val); }

// ------------------------------------------------------------
// Display Using MAX7219
// ------------------------------------------------------------
/*
void displayChannelAndVoltage(int channel, float voltage) 
{
  voltage = -1.02;
  Serial.println(voltage,3);
  lc.clearDisplay(0);

  int v = (int)(voltage * 1000.0 + 0.5);

  int d3 =  v % 10;
  int d2 = (v / 10) % 10;
  int d1 = (v / 100) % 10;
  int d0 = (v / 1000) % 10;

  lc.setDigit(0, 0, d3, false);
  lc.setDigit(0, 1, d2, false);
  lc.setDigit(0, 2, d1, false);
  lc.setDigit(0, 3, d0, true);
  lc.setChar (0, 4, ' ', false);

  lc.setDigit(0, 7, (channel / 100) % 10, false);
  lc.setDigit(0, 6, (channel / 10)  % 10, false);
  lc.setDigit(0, 5,  channel % 10, false);
}*/

void displayChannelAndVoltage(int channel, float voltage)
{
  lc.clearDisplay(0);

  bool negative = (voltage < 0);

  // Use absolute value for digit extraction
  int v = (int)(fabs(voltage) * 1000.0 + 0.5);

  int d3 =  v % 10;
  int d2 = (v / 10) % 10;
  int d1 = (v / 100) % 10;
  int d0 = (v / 1000) % 10;

  // Voltage display
  lc.setDigit(0, 0, d3, false);   // thousandths
  lc.setDigit(0, 1, d2, false);   // hundredths
  lc.setDigit(0, 2, d1, false);   // tenths
  lc.setDigit(0, 3, d0, true);    // units + decimal point

  // Minus sign position
  if (negative)
    lc.setChar(0, 4, '-', false);
  else
    lc.setChar(0, 4, ' ', false);

  // Channel number
  lc.setDigit(0, 7, (channel / 100) % 10, false);
  lc.setDigit(0, 6, (channel / 10) % 10, false);
  lc.setDigit(0, 5,  channel % 10, false);
}

// ------------------------------------------------------------
// Print Report
// ------------------------------------------------------------
void printReport() {
  lcd.clear(); lcd.print(F("Prepare to Print"));
  delay(400);

  batterySr = readStringInput(F("Battery SrNo:#ok"));
  chargeDate = readStringInput(F("Date(DD-MM-YY):#ok"));

  printer.println("BATTERY TEST REPORT");
  Serial.println("BATTERY TEST REPORT");
  printer.print("Battery Sr. No: "); printer.println(batterySr);
  Serial.print("Battery Sr. No: "); Serial.println(batterySr);
  printer.print("Date: "); printer.println(chargeDate);
  Serial.print("Date: "); Serial.println(chargeDate);
  printer.println("----------------------------------------");

  char line[64];
  for (int i = 0; i < NUM_RELAYS; i++) {
    if (!isRelayEnabled(i)) continue;
    float voltage = relayValue[i]/1000.0;
    const char* status;

    //if (voltage >= lowerLimit && voltage <= upperLimit) status = "Normal";
    if (voltage >= 1.8 && voltage < upperLimit) status = "SAT";
    else if (voltage >= upperLimit) status = "High";
    else status = "LOW";

    char voltStr[10];
    dtostrf(voltage, 5, 3, voltStr);   // width=5, precision=3
    sprintf(line, "CH%03d: %s V  %-7s", i + 1, voltStr, status);
    Serial.println(line);
    printer.println(line);
    delay(5);
  }

  printer.println("----------------------------------------");
  printer.println("END OF REPORT\n");
  Serial.println("END OF REPORT\n");

  lcd.clear();
  lcd.print(F("Report Printed"));
  delay(2500);
  lcd.clear();
  lcd.print(F("F1:Dis F2:Ena"));
  lcd.setCursor(0, 1);
  lcd.print(F("L:Set limit"));
}

// ------------------------------------------------------------
// Input Functions
// ------------------------------------------------------------
char getKeypadKey() {
  static unsigned long lastKeyTime = 0;
  char key = keypad.getKey();
  if (key) {
    unsigned long now = millis();
    if (now - lastKeyTime > 200) {
      lastKeyTime = now;
      return key;
    }
  }
  return 0;
}

int readNumber(const __FlashStringHelper* prompt) {
  char num[6] = "";
  byte pos = 0;
  lcd.clear(); lcd.print(prompt); lcd.setCursor(0, 1);
  while (true) {
    char k = getKeypadKey();
    if (k >= '0' && k <= '9' && pos < 5) {
      num[pos++] = k; lcd.print(k);
    } else if (k == '#') break;
    else if (k == 'L') {
      pos = 0; num[0] = '\0';
      lcd.setCursor(0, 1); lcd.print(F("                "));
      lcd.setCursor(0, 1);
    }
  }
  return atoi(num);
}

float readFloat(const __FlashStringHelper* prompt) {
  char num[8] = "";
  byte pos = 0;
  lcd.clear(); lcd.print(prompt); lcd.setCursor(0, 1);
  while (true) {
    char k = getKeypadKey();
    if ((k >= '0' && k <= '9') || k == '.') {
      if (pos < 7) { num[pos++] = k; lcd.print(k); }
    } else if (k == '#') break;
    else if (k == 'L') {
      pos = 0; num[0] = '\0';
      lcd.setCursor(0, 1); lcd.print(F("                "));
      lcd.setCursor(0, 1);
    }
  }
  return atof(num);
}

String readStringInput(const __FlashStringHelper* prompt) {
  String input = "";
  lcd.clear(); lcd.print(prompt); lcd.setCursor(0, 1);
  while (true) {
    char k = getKeypadKey();
    if ((k >= '0' && k <= '9') || (k >= 'A' && k <= 'Z') ||
        (k >= 'a' && k <= 'z') || k == '.' || k == '/' || k == '-') {
      if (input.length() < 15) { input += k; lcd.print(k); }
    } else if (k == '#') break;
    else if (k == 'L') {
      input = ""; lcd.setCursor(0, 1); lcd.print(F("                "));
      lcd.setCursor(0, 1);
    }
  }
  return input;
}

// ------------------------------------------------------------
// Process Range (enable/disable)
 // ------------------------------------------------------------
void processRange(bool addMode) {
  // Read start & end channels from keypad
  int startCh = readNumber(F("Start Ch:#ok"));
  int endCh   = readNumber(F("End Ch:#ok"));

  if (startCh < 1) startCh = 1;
  if (endCh > NUM_RELAYS) endCh = NUM_RELAYS;

  if (startCh > endCh) {
    int t = startCh;
    startCh = endCh;
    endCh = t;
  }

  // Apply enable/disable
  for (int i = startCh - 1; i < endCh; i++) {
    setRelayEnabled(i, addMode);
    // When enabling/disabling, update masks to reflect enable state
    int regIndex = i / 8;
    int bitIndex = i % 8;
    byte mask = (1 << bitIndex);
    if (!addMode) {
      // disabled
      ledStatic[regIndex] &= ~mask;
      //ledBlinkMask[regIndex] &= ~mask;
      ledBlinkLowMask[regIndex] &= ~mask;
      ledBlinkHighMask[regIndex] &= ~mask;
    } else {
      // enabled -> leave LED state as-is; it will be updated on next scan
    }
  }

  ledDirty = true; // reflect enable change

  lcd.clear();
  lcd.print(addMode ? "Relays Enabled" : "Relays Disabled");
  delay(800);
  lcd.clear();
  lcd.print(F("F1:Dis F2:Ena"));
  lcd.setCursor(0, 1);
  lcd.print(F("L:Set limit"));

  currentRelay = 0;   // restart scanning
  // set relayData accordingly
  for (int j = 0; j < NUM_SHIFT_REGS; j++) relayData[j] = 0x00;
  prevRelay = -1;
  // ensure first selected relay is valid
  while (!isRelayEnabled(currentRelay) && currentRelay < NUM_RELAYS-1) currentRelay++;
  nextRelay();
}

// ------------------------------------------------------------
// Set new tolerance limits and update LED masks based on stored voltages
// ------------------------------------------------------------
void processTolerance() {
  // Ask user to update limits
  lowerLimit = readFloat(F("Lower Limit:#ok"));
  upperLimit = readFloat(F("Upper Limit:#ok"));

  lcd.clear();
  lcd.print("Limits Updated");
  delay(800);

  // Update LED masks based on stored voltage values
  for (int i = 0; i < NUM_RELAYS; i++) {
    int regIndex = i / 8;
    int bitIndex = i % 8;
    byte mask = (1 << bitIndex);
    float v = relayValue[i] / 1000.0;

    if (!isRelayEnabled(i)) {
          ledStatic[regIndex] &= ~mask;
          ledBlinkLowMask[regIndex]  &= ~mask;
          ledBlinkHighMask[regIndex] &= ~mask;
        }
        else if (v >= lowerLimit && v <= upperLimit) {
          ledStatic[regIndex] &= ~mask;
          ledBlinkLowMask[regIndex]  &= ~mask;
          ledBlinkHighMask[regIndex] &= ~mask;
        }
        else if (v < lowerLimit) {
          ledStatic[regIndex] &= ~mask;
          ledBlinkLowMask[regIndex]  |= mask;
          ledBlinkHighMask[regIndex] &= ~mask;
        }
        else {
          ledStatic[regIndex] &= ~mask;
          ledBlinkLowMask[regIndex]  &= ~mask;
          ledBlinkHighMask[regIndex] |= mask;
        }

      continue;
    }

  ledDirty = true;
}

uint16_t readADC_Average(byte pin, byte samples)
{
uint32_t sum = 0;
for (byte i = 0; i < samples; i++)
{
sum += analogRead(pin);
  }
  return (uint16_t)(sum / samples);
  }

// End of file 