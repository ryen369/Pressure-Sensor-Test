#include <Wire.h>
#include "MS5837.h"

// ==================================================
// MS5837 test jig - FINAL old-jig method with D7/D8
// ==================================================
// Electrical design this sketch expects:
//   D7 -> START pushbutton -> GND
//   D8 -> DUT/load-switch ENABLE, active HIGH
//   A4 -> DUT SDA directly
//   A5 -> DUT SCL directly
//   SDA/SCL have external pullups to switched 3.3 V
//   No PCA9306 / no level translator
//
// Data method:
//   - Read and verify PROM calibration data first.
//   - Then use the proven MS5837 library method for sensor readings:
//       sensor.init(); sensor.read(); sensor.pressure(); sensor.temperature();

// --------------------------------------------------
// User settings
// --------------------------------------------------

#define MS5837_ADDR 0x76

const uint8_t START_BUTTON_PIN = 7;
const uint8_t DUT_ENABLE_PIN   = 8;
const uint8_t BUTTON_PRESSED_STATE = LOW;

//const uint32_t I2C_CLOCK_HZ = 100000UL;
const uint32_t I2C_CLOCK_HZ = 100000UL;

const uint8_t MAX_PROM_ATTEMPTS = 5;
const uint8_t NUM_SAMPLES = 10;

const uint16_t BUTTON_DEBOUNCE_MS = 50;
const uint16_t DUT_POWER_SETTLE_MS = 1000;
const uint16_t SAMPLE_DELAY_MS = 500;

// Normal production behavior: turn the DUT off after each test.
const bool POWER_OFF_AFTER_TEST = true;

// Debug option: leave D8 HIGH after a failed test so you can probe the jig.
// For normal use, leave this false.
const bool HOLD_D8_HIGH_ON_FAILURE = false;

// Broad sanity range used to reject obvious failed library reads.
const float MIN_VALID_PRESSURE_MBAR = 0.0;
const float MAX_VALID_PRESSURE_MBAR = 35000.0;
const float MIN_VALID_TEMP_C = -50.0;
const float MAX_VALID_TEMP_C = 100.0;

// --------------------------------------------------
// MS5837 command constants
// --------------------------------------------------

const uint8_t MS5837_RESET_CMD      = 0x1E;
const uint8_t MS5837_PROM_READ_BASE = 0xA0;

// --------------------------------------------------
// Globals
// --------------------------------------------------

MS5837 sensor;

uint16_t promData[8] = {0};
uint8_t crcStored = 0;
uint8_t crcCalculated = 0;
bool promCrcOK = false;

uint32_t testRunNumber = 0;

// --------------------------------------------------
// Function prototypes
// --------------------------------------------------

void waitForStartButton();
void enableDUT();
void powerDownDUTSafely();
void releaseI2CBusForPowerOff();
void initializeI2CForTest();
void disableAVRInternalI2CPullups();

void clearPROMData();
bool resetMS5837();
bool readPromWord(uint8_t index, uint16_t *value);
bool readCalibrationPROM(uint16_t dest[8]);
uint8_t calculateCRC4(const uint16_t data[8]);
bool readPROMWithRetries();

bool validSample(float pressureMbar, float temperatureC);
bool collectTenSamples(float *avgPressure, float *avgTemperature);

void printHex16(uint16_t value);
void printCalibrationData();
void printCSVHeader();
void printCSVPass(float avgPressure, float avgTemperature);
void printCSVFail(const __FlashStringHelper *status);

void runOneTestCycle();

// --------------------------------------------------
// setup / loop
// --------------------------------------------------

void setup() {
  Serial.begin(115200);
  while (!Serial) {
    ;
  }

  digitalWrite(DUT_ENABLE_PIN, LOW);
  pinMode(DUT_ENABLE_PIN, OUTPUT);

  pinMode(START_BUTTON_PIN, INPUT_PULLUP);

  // Keep A4/A5 released while the DUT is off.
  releaseI2CBusForPowerOff();

  Serial.println();
  Serial.println(F("--- MS5837 Final Test Jig Sketch ---"));
  Serial.println(F("Old working sensor method + D7 START + D8 ENABLE"));
  Serial.println(F("Direct I2C with external pullups to switched 3.3 V"));
  Serial.println(F("I2C clock: 100 kHz"));
  Serial.println();
}

void loop() {
  Serial.println(F("READY - DUT is OFF. Plug in DUT and press D7 START."));
  waitForStartButton();
  runOneTestCycle();
  Serial.println();
  delay(500);
}

// --------------------------------------------------
// Main test cycle
// --------------------------------------------------

void runOneTestCycle() {
  testRunNumber++;
  clearPROMData();
  crcStored = 0;
  crcCalculated = 0;
  promCrcOK = false;

  Serial.println(F("---------------------------------------"));
  Serial.print(F("TEST RUN #"));
  Serial.println(testRunNumber);
  Serial.println(F("---------------------------------------"));

  Serial.println(F("Turning DUT ON..."));
  enableDUT();

  Serial.print(F("Waiting "));
  Serial.print(DUT_POWER_SETTLE_MS);
  Serial.println(F(" ms for DUT power to settle..."));
  delay(DUT_POWER_SETTLE_MS);

  initializeI2CForTest();

  Serial.println(F("Reading calibration PROM..."));

  if (!readPROMWithRetries()) {
    Serial.println(F("TEST STOPPED: valid PROM data was not read."));
    printCSVHeader();
    printCSVFail(F("PROM_FAIL"));

    if (HOLD_D8_HIGH_ON_FAILURE) {
      Serial.println(F("D8 is being held HIGH for probing. Press RESET to retry."));
      while (1) {
        digitalWrite(DUT_ENABLE_PIN, HIGH);
        delay(1000);
      }
    }

    if (POWER_OFF_AFTER_TEST) {
      powerDownDUTSafely();
    }
    return;
  }

  printCalibrationData();

  Serial.println();
  Serial.println(F("Initializing MS5837 library..."));

  Wire.setClock(I2C_CLOCK_HZ);
  disableAVRInternalI2CPullups();

  if (!sensor.init()) {
    Serial.println(F("TEST STOPPED: MS5837 library init failed."));
    printCSVHeader();
    printCSVFail(F("INIT_FAIL"));

    if (HOLD_D8_HIGH_ON_FAILURE) {
      Serial.println(F("D8 is being held HIGH for probing. Press RESET to retry."));
      while (1) {
        digitalWrite(DUT_ENABLE_PIN, HIGH);
        delay(1000);
      }
    }

    if (POWER_OFF_AFTER_TEST) {
      powerDownDUTSafely();
    }
    return;
  }

  Wire.setClock(I2C_CLOCK_HZ);
  disableAVRInternalI2CPullups();

  sensor.setModel(MS5837::MS5837_30BA);
  sensor.setFluidDensity(1029); // seawater, kg/m^3

  float avgPressure = 0.0;
  float avgTemperature = 0.0;

  if (!collectTenSamples(&avgPressure, &avgTemperature)) {
    Serial.println(F("TEST STOPPED: sample read failed or returned invalid values."));
    printCSVHeader();
    printCSVFail(F("SAMPLE_FAIL"));

    if (HOLD_D8_HIGH_ON_FAILURE) {
      Serial.println(F("D8 is being held HIGH for probing. Press RESET to retry."));
      while (1) {
        digitalWrite(DUT_ENABLE_PIN, HIGH);
        delay(1000);
      }
    }

    if (POWER_OFF_AFTER_TEST) {
      powerDownDUTSafely();
    }
    return;
  }

  Serial.println(F("---------------------------------------"));
  Serial.print(F("AVERAGE PRESSURE:    "));
  Serial.print(avgPressure, 2);
  Serial.println(F(" mbar"));

  Serial.print(F("AVERAGE TEMPERATURE: "));
  Serial.print(avgTemperature, 2);
  Serial.println(F(" C"));
  Serial.println(F("---------------------------------------"));

  printCSVHeader();
  printCSVPass(avgPressure, avgTemperature);

  if (POWER_OFF_AFTER_TEST) {
    powerDownDUTSafely();
  } else {
    Serial.println(F("POWER_OFF_AFTER_TEST is false. D8 remains HIGH."));
  }
}

// --------------------------------------------------
// Button / DUT power / I2C bus handling
// --------------------------------------------------

void waitForStartButton() {
  // If the button is already held down, require release first.
  while (digitalRead(START_BUTTON_PIN) == BUTTON_PRESSED_STATE) {
    delay(20);
  }

  delay(BUTTON_DEBOUNCE_MS);

  while (true) {
    if (digitalRead(START_BUTTON_PIN) == BUTTON_PRESSED_STATE) {
      delay(BUTTON_DEBOUNCE_MS);

      if (digitalRead(START_BUTTON_PIN) == BUTTON_PRESSED_STATE) {
        while (digitalRead(START_BUTTON_PIN) == BUTTON_PRESSED_STATE) {
          delay(20);
        }

        delay(BUTTON_DEBOUNCE_MS);
        return;
      }
    }

    delay(20);
  }
}

void enableDUT() {
  digitalWrite(DUT_ENABLE_PIN, HIGH);
  delay(10);
}

void powerDownDUTSafely() {
  Serial.println(F("Powering DUT down safely..."));

  // Prevent back-powering the unpowered DUT through SDA/SCL.
  releaseI2CBusForPowerOff();

  digitalWrite(DUT_ENABLE_PIN, LOW);
  delay(10);

  // Leave A4/A5 released after DUT power is off.
  releaseI2CBusForPowerOff();

  Serial.println(F("DUT is OFF."));
}

void releaseI2CBusForPowerOff() {
#if defined(TWCR) && defined(TWEN)
  TWCR &= ~(_BV(TWEN));
#else
  Wire.end();
#endif

  digitalWrite(A4, LOW);
  pinMode(A4, INPUT);

  digitalWrite(A5, LOW);
  pinMode(A5, INPUT);

  delay(10);
}

void initializeI2CForTest() {
  Wire.begin();
  Wire.setClock(I2C_CLOCK_HZ);
  disableAVRInternalI2CPullups();
  delay(10);
}

void disableAVRInternalI2CPullups() {
#if defined(__AVR__)
  // On Uno/Nano, A4=SDA and A5=SCL.
  // External pullups to switched 3.3 V should define the bus HIGH level.
  digitalWrite(A4, LOW);
  digitalWrite(A5, LOW);
#endif
}

// --------------------------------------------------
// PROM read / CRC
// --------------------------------------------------

void clearPROMData() {
  for (uint8_t i = 0; i < 8; i++) {
    promData[i] = 0;
  }
}

bool resetMS5837() {
  Wire.setClock(I2C_CLOCK_HZ);

  Wire.beginTransmission((uint8_t)MS5837_ADDR);
  Wire.write((uint8_t)MS5837_RESET_CMD);

  uint8_t result = Wire.endTransmission();

  if (result != 0) {
    return false;
  }

  delay(20);
  return true;
}

bool readPromWord(uint8_t index, uint16_t *value) {
  if (index > 6) {
    return false;
  }

  if (value == 0) {
    return false;
  }

  Wire.setClock(I2C_CLOCK_HZ);

  Wire.beginTransmission((uint8_t)MS5837_ADDR);
  Wire.write((uint8_t)(MS5837_PROM_READ_BASE + (index * 2)));

  uint8_t result = Wire.endTransmission();

  if (result != 0) {
    return false;
  }

  uint8_t bytesRead = Wire.requestFrom((uint8_t)MS5837_ADDR, (uint8_t)2);

  if (bytesRead != 2) {
    return false;
  }

  int highByte = Wire.read();
  int lowByte = Wire.read();

  if (highByte < 0 || lowByte < 0) {
    return false;
  }

  *value = ((uint16_t)highByte << 8) | (uint16_t)lowByte;
  return true;
}

bool readCalibrationPROM(uint16_t dest[8]) {
  if (!resetMS5837()) {
    return false;
  }

  for (uint8_t i = 0; i < 7; i++) {
    if (!readPromWord(i, &dest[i])) {
      return false;
    }
  }

  dest[7] = 0; // scratch word for CRC calculation
  return true;
}

bool readPROMWithRetries() {
  for (uint8_t attempt = 1; attempt <= MAX_PROM_ATTEMPTS; attempt++) {
    clearPROMData();

    bool readOK = readCalibrationPROM(promData);

    if (readOK) {
      crcStored = (promData[0] >> 12) & 0x0F;
      crcCalculated = calculateCRC4(promData);
      promCrcOK = (crcStored == crcCalculated);
    } else {
      crcStored = 0;
      crcCalculated = 0;
      promCrcOK = false;
    }

    Serial.print(F("PROM attempt "));
    Serial.print(attempt);
    Serial.print(F(": read="));
    Serial.print(readOK ? F("OK") : F("FAIL"));
    Serial.print(F(" crcStored="));
    Serial.print(crcStored);
    Serial.print(F(" crcCalc="));
    Serial.print(crcCalculated);
    Serial.print(F(" crc="));
    Serial.println(promCrcOK ? F("OK") : F("FAIL"));

    if (readOK && promCrcOK) {
      return true;
    }

    delay(100);
  }

  return false;
}

uint8_t calculateCRC4(const uint16_t data[8]) {
  uint16_t n_prom[8];
  uint16_t n_rem = 0;

  for (uint8_t i = 0; i < 8; i++) {
    n_prom[i] = data[i];
  }

  n_prom[0] &= 0x0FFF;
  n_prom[7] = 0;

  for (uint8_t cnt = 0; cnt < 16; cnt++) {
    if (cnt & 1) {
      n_rem ^= (uint16_t)(n_prom[cnt >> 1] & 0x00FF);
    } else {
      n_rem ^= (uint16_t)(n_prom[cnt >> 1] >> 8);
    }

    for (uint8_t n_bit = 8; n_bit > 0; n_bit--) {
      if (n_rem & 0x8000) {
        n_rem = (n_rem << 1) ^ 0x3000;
      } else {
        n_rem = n_rem << 1;
      }
    }
  }

  return (uint8_t)((n_rem >> 12) & 0x0F);
}

// --------------------------------------------------
// Sampling
// --------------------------------------------------

bool validSample(float pressureMbar, float temperatureC) {
  if (pressureMbar < MIN_VALID_PRESSURE_MBAR) {
    return false;
  }

  if (pressureMbar > MAX_VALID_PRESSURE_MBAR) {
    return false;
  }

  if (temperatureC < MIN_VALID_TEMP_C) {
    return false;
  }

  if (temperatureC > MAX_VALID_TEMP_C) {
    return false;
  }

  return true;
}

bool collectTenSamples(float *avgPressure, float *avgTemperature) {
  if (avgPressure == 0 || avgTemperature == 0) {
    return false;
  }

  float pressureSum = 0.0;
  float tempSum = 0.0;

  Serial.println();
  Serial.println(F("Collecting 10 samples for average..."));
  Serial.println(F("---------------------------------------"));

  for (uint8_t i = 0; i < NUM_SAMPLES; i++) {
    Wire.setClock(I2C_CLOCK_HZ);
    disableAVRInternalI2CPullups();

    sensor.read();

    float currentP = sensor.pressure();
    float currentT = sensor.temperature();

    Serial.print(F("Sample #"));
    Serial.print(i + 1);
    Serial.print(F(": "));
    Serial.print(currentP, 2);
    Serial.print(F(" mbar | "));
    Serial.print(currentT, 2);
    Serial.println(F(" C"));

    if (!validSample(currentP, currentT)) {
      Serial.println(F("Invalid sample range detected."));
      return false;
    }

    pressureSum += currentP;
    tempSum += currentT;

    delay(SAMPLE_DELAY_MS);
  }

  *avgPressure = pressureSum / NUM_SAMPLES;
  *avgTemperature = tempSum / NUM_SAMPLES;

  return true;
}

// --------------------------------------------------
// Printing
// --------------------------------------------------

void printCalibrationData() {
  Serial.println(F("Calibration PROM raw data:"));
  Serial.println(F("---------------------------------------"));

  for (uint8_t i = 0; i < 7; i++) {
    Serial.print(F("PROM["));
    Serial.print(i);
    Serial.print(F("] = "));
    Serial.print(promData[i]);
    Serial.print(F(" decimal, 0x"));
    printHex16(promData[i]);
    Serial.println();
  }

  Serial.println(F("---------------------------------------"));
  Serial.println(F("Decoded calibration data:"));

  Serial.print(F("CRC stored:              "));
  Serial.println(crcStored);

  Serial.print(F("CRC calculated:          "));
  Serial.println(crcCalculated);

  Serial.print(F("CRC status:              "));
  Serial.println(promCrcOK ? F("OK") : F("FAILED"));

  Serial.print(F("C1 Pressure sensitivity: "));
  Serial.println(promData[1]);

  Serial.print(F("C2 Pressure offset:      "));
  Serial.println(promData[2]);

  Serial.print(F("C3 Temp coeff SENS:      "));
  Serial.println(promData[3]);

  Serial.print(F("C4 Temp coeff OFF:       "));
  Serial.println(promData[4]);

  Serial.print(F("C5 Reference temp:       "));
  Serial.println(promData[5]);

  Serial.print(F("C6 Temp coeff TEMP:      "));
  Serial.println(promData[6]);
}

void printCSVHeader() {
  Serial.println(F("CSV_HEADER,status,run,prom0,c1,c2,c3,c4,c5,c6,crc_stored,crc_calculated,crc_status,avg_pressure_mbar,avg_temperature_c"));
}

void printCSVPass(float avgPressure, float avgTemperature) {
  Serial.print(F("MS5837_CAL_DATA,PASS,"));
  Serial.print(testRunNumber);
  Serial.print(F(","));

  Serial.print(promData[0]);
  Serial.print(F(","));
  Serial.print(promData[1]);
  Serial.print(F(","));
  Serial.print(promData[2]);
  Serial.print(F(","));
  Serial.print(promData[3]);
  Serial.print(F(","));
  Serial.print(promData[4]);
  Serial.print(F(","));
  Serial.print(promData[5]);
  Serial.print(F(","));
  Serial.print(promData[6]);
  Serial.print(F(","));

  Serial.print(crcStored);
  Serial.print(F(","));
  Serial.print(crcCalculated);
  Serial.print(F(","));
  Serial.print(promCrcOK ? F("OK") : F("FAIL"));
  Serial.print(F(","));

  Serial.print(avgPressure, 2);
  Serial.print(F(","));
  Serial.println(avgTemperature, 2);
}

void printCSVFail(const __FlashStringHelper *status) {
  Serial.print(F("MS5837_CAL_DATA,"));
  Serial.print(status);
  Serial.print(F(","));
  Serial.print(testRunNumber);
  Serial.print(F(","));

  Serial.print(promData[0]);
  Serial.print(F(","));
  Serial.print(promData[1]);
  Serial.print(F(","));
  Serial.print(promData[2]);
  Serial.print(F(","));
  Serial.print(promData[3]);
  Serial.print(F(","));
  Serial.print(promData[4]);
  Serial.print(F(","));
  Serial.print(promData[5]);
  Serial.print(F(","));
  Serial.print(promData[6]);
  Serial.print(F(","));

  Serial.print(crcStored);
  Serial.print(F(","));
  Serial.print(crcCalculated);
  Serial.print(F(","));
  Serial.print(promCrcOK ? F("OK") : F("FAIL"));
  Serial.println(F(",0.00,0.00"));
}

void printHex16(uint16_t value) {
  if (value < 0x1000) {
    Serial.print(F("0"));
  }
  if (value < 0x0100) {
    Serial.print(F("0"));
  }
  if (value < 0x0010) {
    Serial.print(F("0"));
  }
  Serial.print(value, HEX);
}
