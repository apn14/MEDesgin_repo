#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <Adafruit_DRV2605.h>
#include <utility/imumaths.h>

// BNO055 I2C address (0x29 if SDO is tied to VCC).
#define BNO055_I2C_ADDRESS 0x28

Adafruit_BNO055 bno055(55, BNO055_I2C_ADDRESS);
Adafruit_DRV2605 haptics;

const uint16_t OUTPUT_PERIOD_MS = 20; // 50 Hz

void setup() {
  Serial.begin(115200);
  delay(500);

  Wire.begin();

  Serial.println("Initializing BNO055...");
  if (!bno055.begin()) {
    Serial.println("Error: BNO055 not detected. Check wiring or I2C address!");
    while (1) {
      delay(10);
    }
  }

  delay(1000);
  bno055.setExtCrystalUse(true);

  Serial.println("Initializing DRV2605L...");
  if (!haptics.begin()) {
    Serial.println("Warning: DRV2605L not detected. Check wiring or I2C address!");
  } else {
    haptics.selectLibrary(1);
    haptics.setMode(DRV2605_MODE_INTTRIG);
  }

  Serial.println("Streaming: gx,gy,gz,heading,roll,pitch");
}

void loop() {
  imu::Vector<3> gyro = bno055.getVector(Adafruit_BNO055::VECTOR_GYROSCOPE);
  imu::Vector<3> euler = bno055.getVector(Adafruit_BNO055::VECTOR_EULER);

  // Gyro in rad/s, Euler angles in degrees.
  Serial.print(gyro.x(), 4);
  Serial.print(',');
  Serial.print(gyro.y(), 4);
  Serial.print(',');
  Serial.print(gyro.z(), 4);
  Serial.print(',');
  Serial.print(euler.x(), 2); // heading
  Serial.print(',');
  Serial.print(euler.y(), 2); // roll
  Serial.print(',');
  Serial.println(euler.z(), 2); // pitch

  delay(OUTPUT_PERIOD_MS);
}
