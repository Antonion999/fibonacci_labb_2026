#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_VL53L0X.h>
#include <SCServo.h>

#define SDA_PIN 0
#define SCL_PIN 1

#define TCA_ADDR 0x70
#define SENSOR_COUNT 4

Adafruit_VL53L0X sensors[SENSOR_COUNT];

bool sensorOK[SENSOR_COUNT];

void tcaSelect(uint8_t channel) {
    if (channel > 7) return;

    Wire.beginTransmission(TCA_ADDR);
    Wire.write(1 << channel);
    Wire.endTransmission();
}



int fd = 19, bd = 18, s=10;
int out = 0;
int tx=5,rx=4;

SCSCL servo;


void setup() {
    Serial.begin(115200);
    pinMode(fd, OUTPUT);
    pinMode(bd, OUTPUT);
    pinMode(s, OUTPUT);

    digitalWrite(s, HIGH);

    Serial1.begin(1000000, SERIAL_8N1, 4, 5);
    servo.pSerial = &Serial1;

}

void loop() {
    out++;
    if (out>255){out=0;}

    digitalWrite(bd, LOW);

    analogWrite(fd, out);
    
    servo.WritePos(3, out*10, 0, 1500);

    delay(40);
}

