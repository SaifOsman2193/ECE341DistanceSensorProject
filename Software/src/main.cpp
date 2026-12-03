#include <Adafruit_VL53L0X.h>
#include <Arduino.h>
#include <U8g2lib.h>
#include <Wire.h>
#include <math.h>

const int BUZZER_PIN      = 23;
const int SDA_PIN         = 21;
const int SCL_PIN         = 22;
const int MIN_DISTANCE_CM = 10;
const int MAX_DISTANCE_CM = 200;
const int CLOSE_TONE_HZ   = 2700;
const int CLEAR_PAUSE_MS  = 3000;

Adafruit_VL53L0X sensor;
U8G2_SSD1309_128X64_NONAME0_F_HW_I2C display(U8G2_R0, U8X8_PIN_NONE);

float distanceCm              = -1;
bool displayReady             = false;
bool beepPlaying              = false;
unsigned long lastMeasurement = 0;
unsigned long lastFrame       = 0;
unsigned long beepStarted     = 0;
unsigned long nextBeep        = 0;
bool closeAlarm               = false;
unsigned int missedReadings   = 0;
const int HISTORY_SIZE = 46;
int distanceHistory[HISTORY_SIZE];
int historyNext = 0;
int historyCount = 0;

// Follow approaching objects quickly; smooth receding readings more heavily.
void filterDistance(float reading)
{
    if (reading < 0 || reading > MAX_DISTANCE_CM)
    {
        // Keep one missed echo from interrupting an active alarm.
        if (++missedReadings >= 3)
        {
            distanceCm = -1;
            closeAlarm = false;
            missedReadings = 3;
        }
        return;
    }

    missedReadings = 0;
    if (distanceCm < 0)
    {
        distanceCm = reading;
        nextBeep = millis();
    }
    else
    {
        float alpha = reading < distanceCm ? 0.7f : 0.25f;
        distanceCm += alpha * (reading - distanceCm);
    }

    // Raw close readings trigger immediately; 2 cm hysteresis prevents chatter.
    if (reading <= MIN_DISTANCE_CM)
    {
        closeAlarm = true;
    }
    else if (distanceCm > MIN_DISTANCE_CM + 2)
    {
        closeAlarm = false;
    }
}

// Start one measurement and poll for the result over I2C.
float readDistanceCM()
{
    VL53L0X_RangingMeasurementData_t measurement = {};
    VL53L0X_Error error                          = sensor.rangingTest(&measurement);
    if (error != VL53L0X_ERROR_NONE || measurement.RangeStatus != 0)
    {
        return -1;
    }
    return measurement.RangeMilliMeter / 10.0;
}

// millis() keeps the display and sensor running during beep pauses.
void updateBuzzer(unsigned long now)
{
    if (closeAlarm)
    {
        ledcWriteTone(BUZZER_PIN, CLOSE_TONE_HZ);
        beepPlaying = false;
        nextBeep    = now;
        return;
    }

    int frequency  = 500;
    int durationMs = 40;
    int pauseMs    = CLEAR_PAUSE_MS;
    if (distanceCm >= 0 && distanceCm <= MAX_DISTANCE_CM)
    {
        long mappedDistance = constrain((long)distanceCm, (long)MIN_DISTANCE_CM, (long)MAX_DISTANCE_CM);
        frequency  = map(mappedDistance, 8, MAX_DISTANCE_CM, 2700, 600);
        durationMs = 50;
        // Spend more of the timing variation in the closest 50 cm.
        pauseMs = mappedDistance <= 50
                      ? map(mappedDistance, MIN_DISTANCE_CM, 50, 25, 350)
                      : map(mappedDistance, 50, MAX_DISTANCE_CM, 350, 1000);
        if (!beepPlaying)
        {
            unsigned long soonerBeep = beepStarted + durationMs + pauseMs;
            if ((long)(soonerBeep - nextBeep) < 0)
            {
                nextBeep = soonerBeep;
            }
        }
    }

    if (beepPlaying)
    {
        if (now - beepStarted >= (unsigned long)durationMs)
        {
            ledcWrite(BUZZER_PIN, 0);
            beepPlaying = false;
            nextBeep    = now + pauseMs;
        }
    }
    else if ((long)(now - nextBeep) >= 0)
    {
        ledcWriteTone(BUZZER_PIN, frequency);
        beepStarted = now;
        beepPlaying = true;
    }
}

// Newest sample is on the right; missing readings leave a gap.
void drawHistory()
{
    display.drawHLine(80, 63, HISTORY_SIZE);
    int previousY = -1;
    for (int i = 0; i < historyCount; i++)
    {
        int index = (historyNext - historyCount + i + HISTORY_SIZE) % HISTORY_SIZE;
        int x = 80 + HISTORY_SIZE - historyCount + i;
        int value = distanceHistory[index];
        if (value < 0)
        {
            previousY = -1;
            continue;
        }
        int y = 62 - constrain(value, 0, MAX_DISTANCE_CM) * 13 / MAX_DISTANCE_CM;
        if (previousY >= 0)
        {
            display.drawLine(x - 1, previousY, x, y);
        }
        else
        {
            display.drawPixel(x, y);
        }
        previousY = y;
    }
}

void drawRadar(unsigned long now)
{
    bool targetFound = distanceCm >= 0 && distanceCm <= MAX_DISTANCE_CM;
    display.clearBuffer();
    display.setFont(u8g2_font_5x7_tf);
    display.drawStr(0, 8, "RADAR");
    display.drawHLine(0, 12, 128);

    // Range rings: 0.5 m, 1 m, 1.5 m and 2 m.
    for (int radius = 8; radius <= 32; radius += 8)
    {
        display.drawCircle(35, 61, radius, U8G2_DRAW_UPPER_LEFT | U8G2_DRAW_UPPER_RIGHT);
    }
    display.drawHLine(3, 61, 65);
    display.drawVLine(35, 29, 33);
    display.drawStr(0, 23, "2m");

    // Decorative sweep. The fixed sensor measures only straight ahead.
    float angle = (now % 2400) * PI / 2400.0;
    int sweepX  = 35 - 32 * cos(angle);
    int sweepY  = 61 - 32 * sin(angle);
    display.drawLine(35, 61, sweepX, sweepY);

    if (targetFound)
    {
        int targetY = 61 - constrain(distanceCm / MAX_DISTANCE_CM, 0.0f, 1.0f) * 32;
        display.drawDisc(35, targetY, 2);
        if (beepPlaying || closeAlarm)
        {
            display.drawCircle(35, targetY, 5);
        }
    }

    display.drawVLine(74, 17, 47);
    display.setFont(u8g2_font_logisoso18_tf);
    display.setCursor(80, 39);
    if (targetFound)
    {
        display.print((int)distanceCm);
    }
    else
    {
        display.print("--");
    }
    display.setFont(u8g2_font_5x7_tf);
    display.drawStr(111, 46, "cm");
    drawHistory();
    display.sendBuffer();
}

void setup()
{
    Serial.begin(115200);
    ledcAttach(BUZZER_PIN, 1000, 8);
    ledcWrite(BUZZER_PIN, 0);
    Wire.begin(SDA_PIN, SCL_PIN);
    Wire.setClock(100000);
    Wire.setTimeOut(50);
    delay(100);

    // Most modules use 0x3C; also check the alternative 0x3D address.
    for (int address = 0x3C; address <= 0x3D; address++)
    {
        Wire.beginTransmission(address);
        if (Wire.endTransmission() == 0)
        {
            display.setI2CAddress(address * 2); // U8g2 uses an 8-bit address.
            display.setBusClock(100000);
            display.begin();
            displayReady = true;
            break;
        }
    }
    if (!displayReady)
    {
        Serial.println("OLED not found");
    }

    if (!sensor.begin(0x29, false, &Wire, Adafruit_VL53L0X::VL53L0X_SENSE_LONG_RANGE))
    {
        Serial.println("Sensor not found");
        if (displayReady)
        {
            display.clearBuffer();
            display.setFont(u8g2_font_6x12_tf);
            display.drawStr(0, 25, "SENSOR NOT FOUND");
            display.sendBuffer();
        }
        while (true)
        {
            delay(1000);
        }
    }
    // Start silently, then allow the normal no-detection beacon after its pause.
    nextBeep = millis() + CLEAR_PAUSE_MS;
}

void loop()
{
    unsigned long now = millis();
    updateBuzzer(now);

    // Measurements briefly block while polling the sensor over I2C.
    if (now - lastMeasurement >= 100)
    {
        lastMeasurement = now;
        filterDistance(readDistanceCM());
        distanceHistory[historyNext] = distanceCm < 0 ? -1 : (int)distanceCm;
        historyNext = (historyNext + 1) % HISTORY_SIZE;
        if (historyCount < HISTORY_SIZE)
        {
            historyCount++;
        }
        Serial.printf("Distance: %.1f cm\n", distanceCm);
    }

    now = millis();
    updateBuzzer(now);
    if (displayReady && now - lastFrame >= 60)
    {
        lastFrame = now;
        drawRadar(now);
    }
}
