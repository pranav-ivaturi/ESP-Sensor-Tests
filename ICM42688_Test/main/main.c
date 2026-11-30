#include <Wire.h>

// =====================================
// ESP32 I2C CONFIGURATION
// =====================================

#define SDA_PIN 21
#define SCL_PIN 22

#define IMU_ADDR 0x68

// =====================================
// ICM-42688-P REGISTERS
// =====================================

#define WHO_AM_I       0x75
#define PWR_MGMT0      0x4E
#define GYRO_CONFIG0   0x4F
#define ACCEL_CONFIG0  0x50

#define TEMP_DATA1     0x1D
#define ACCEL_DATA_X1  0x1F
#define GYRO_DATA_X1   0x25

// =====================================
// SENSOR CONFIGURATION
// =====================================

#define ACCEL_SCALE 2048.0
#define GYRO_SCALE  16.4
#define TEMP_SCALE  132.48

#define SAMPLE_COUNT 100

// =====================================
// I2C REGISTER FUNCTIONS
// =====================================

void writeRegister(uint8_t reg, uint8_t value)
{
    Wire.beginTransmission(IMU_ADDR);
    Wire.write(reg);
    Wire.write(value);
    Wire.endTransmission();
}

int16_t read16(uint8_t reg)
{
    Wire.beginTransmission(IMU_ADDR);
    Wire.write(reg);

    if (Wire.endTransmission(false) != 0)
        return 0;

    if (Wire.requestFrom(IMU_ADDR, (uint8_t)2) != 2)
        return 0;

    uint8_t msb = Wire.read();
    uint8_t lsb = Wire.read();

    return (int16_t)((msb << 8) | lsb);
}

uint8_t readRegister(uint8_t reg)
{
    Wire.beginTransmission(IMU_ADDR);
    Wire.write(reg);

    if (Wire.endTransmission(false) != 0)
        return 0;

    if (Wire.requestFrom(IMU_ADDR, (uint8_t)1) != 1)
        return 0;

    return Wire.read();
}

// =====================================
// IMU INITIALIZATION
// =====================================

bool initializeIMU()
{
    uint8_t id = readRegister(WHO_AM_I);

    Serial.print("WHO_AM_I: 0x");
    Serial.println(id, HEX);

    if (id != 0x47)
        return false;

    // Enable accelerometer and gyroscope
    writeRegister(PWR_MGMT0, 0x0F);

    delay(100);

    // Gyroscope: +/-2000 dps, 1 kHz
    writeRegister(GYRO_CONFIG0, 0x06);

    // Accelerometer: +/-16g, 1 kHz
    writeRegister(ACCEL_CONFIG0, 0x06);

    delay(100);

    return true;
}

// =====================================
// AVERAGE IMU READINGS
// =====================================

void readAverageIMU()
{
    float sumAX = 0, sumAY = 0, sumAZ = 0;
    float sumGX = 0, sumGY = 0, sumGZ = 0;
    float sumTemp = 0;

    for (int i = 0; i < SAMPLE_COUNT; i++)
    {
        // Accelerometer
        sumAX += read16(ACCEL_DATA_X1) / ACCEL_SCALE;
        sumAY += read16(ACCEL_DATA_X1 + 2) / ACCEL_SCALE;
        sumAZ += read16(ACCEL_DATA_X1 + 4) / ACCEL_SCALE;

        // Gyroscope
        sumGX += read16(GYRO_DATA_X1) / GYRO_SCALE;
        sumGY += read16(GYRO_DATA_X1 + 2) / GYRO_SCALE;
        sumGZ += read16(GYRO_DATA_X1 + 4) / GYRO_SCALE;

        // Temperature
        int16_t tempRaw = read16(TEMP_DATA1);

        sumTemp += (tempRaw / TEMP_SCALE) + 25.0;

        delay(10);
    }

    // Calculate averages

    float avgAX = sumAX / SAMPLE_COUNT;
    float avgAY = sumAY / SAMPLE_COUNT;
    float avgAZ = sumAZ / SAMPLE_COUNT;

    float avgGX = sumGX / SAMPLE_COUNT;
    float avgGY = sumGY / SAMPLE_COUNT;
    float avgGZ = sumGZ / SAMPLE_COUNT;

    float avgTemp = sumTemp / SAMPLE_COUNT;

    // =================================
    // DISPLAY RESULTS
    // =================================

    Serial.println("\n========== IMU AVERAGES ==========");

    Serial.println("\nACCELEROMETER (g)");

    Serial.print("X: ");
    Serial.print(avgAX, 4);

    Serial.print(" | Y: ");
    Serial.print(avgAY, 4);

    Serial.print(" | Z: ");
    Serial.println(avgAZ, 4);

    Serial.println("\nGYROSCOPE (deg/s)");

    Serial.print("X: ");
    Serial.print(avgGX, 4);

    Serial.print(" | Y: ");
    Serial.print(avgGY, 4);

    Serial.print(" | Z: ");
    Serial.println(avgGZ, 4);

    Serial.println("\nTEMPERATURE");

    Serial.print(avgTemp, 2);
    Serial.println(" C");

    Serial.println("==================================");
}

// =====================================
// SETUP
// =====================================

void setup()
{
    Serial.begin(115200);

    Wire.begin(SDA_PIN, SCL_PIN);
    Wire.setClock(400000);

    delay(500);

    Serial.println("\nESP32 + ICM-42688-P");

    if (!initializeIMU())
    {
        Serial.println("IMU initialization failed!");

        while (1)
            delay(1000);
    }

    Serial.println("IMU initialized successfully!");
}

// =====================================
// MAIN LOOP
// =====================================

void loop()
{
    readAverageIMU();

    delay(1000);
}