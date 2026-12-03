#include <Adafruit_VL53L0X.h>
#include <Arduino.h>
#include <U8g2lib.h>
#include <Wire.h>
#include <math.h>

// The sensor and OLED share the same I2C wires.
const int BUZZER_PIN      = 23;
const int SDA_PIN         = 21;
const int SCL_PIN         = 22;
// Inside 10 cm, leave the alarm on instead of making separate beeps.
const int MIN_DISTANCE_CM = 10;
const int MAX_DISTANCE_CM = 200;
// Keep the close tone near the pitch used just before the continuous alarm.
const int CLOSE_TONE_HZ   = 2600;
const int CLEAR_PAUSE_MS  = 3000;

Adafruit_VL53L0X sensor;
U8G2_SSD1309_128X64_NONAME0_F_HW_I2C display(U8G2_R0, U8X8_PIN_NONE);

// A negative distance means there isn't a usable reading yet.
float distanceCm              = -1;
bool displayReady             = false;
bool beepPlaying              = false;
unsigned long lastMeasurement = 0;
unsigned long lastFrame       = 0;
unsigned long beepStarted     = 0;
unsigned long nextBeep        = 0;
bool closeAlarm               = false;
unsigned int missedReadings   = 0;
// Reuse these 46 slots as a rolling history, about 4.6 seconds at 10 readings/sec.
const int HISTORY_SIZE = 46;
int distanceHistory[HISTORY_SIZE];
int historyNext = 0;
int historyCount = 0;

// Follow approaching objects quickly; smooth receding readings more heavily.
void filterDistance(float reading)
{
    if (reading < 0 || reading > MAX_DISTANCE_CM)
    {
        // The sensor can miss a reading occasionally. Wait for three misses
        // in a row before clearing the last distance and close alarm.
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
        // Start with the actual reading so we don't average against -1.
        distanceCm = reading;
        nextBeep = millis();
    }
    else
    {
        // Use 70% of the new reading when something gets closer, but only
        // 25% when it moves away. This smooths jitter without a slow approach response.
        float alpha = reading < distanceCm ? 0.7f : 0.25f;
        distanceCm += alpha * (reading - distanceCm);
    }

    // Turn the close alarm on right away using the raw reading. Wait until the
    // smoothed distance passes 12 cm to turn it off, so it won't flicker near 10 cm.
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
        // Don't treat a failed measurement as an object sitting at zero cm.
        return -1;
    }
    // The library reports millimeters; the rest of the program uses centimeters.
    return measurement.RangeMilliMeter / 10.0;
}

// millis() keeps the display and sensor running during beep pauses.
void updateBuzzer(unsigned long now)
{
    if (closeAlarm)
    {
        // Skip the normal beep/pause cycle while an object is this close.
        ledcWriteTone(BUZZER_PIN, CLOSE_TONE_HZ);
        beepPlaying = false;
        nextBeep    = now;
        return;
    }

    // With no target, give a short, low beep followed by a long pause.
    int frequency  = 500;
    int durationMs = 40;
    int pauseMs    = CLEAR_PAUSE_MS;
    if (distanceCm >= 0 && distanceCm <= MAX_DISTANCE_CM)
    {
        long mappedDistance = constrain((long)distanceCm, (long)MIN_DISTANCE_CM, (long)MAX_DISTANCE_CM);
        // Keep the original pitch curve: closer objects get a higher tone.
        frequency  = map(mappedDistance, 8, MAX_DISTANCE_CM, 2700, 600);
        durationMs = 50;
        // Spend more of the timing variation in the closest 50 cm.
        pauseMs = mappedDistance <= 50
                      ? map(mappedDistance, MIN_DISTANCE_CM, 50, 25, 350)
                      : map(mappedDistance, 50, MAX_DISTANCE_CM, 350, 1000);
        if (!beepPlaying)
        {
            // If an object moves closer during a pause, bring the next beep
            // forward rather than waiting for the old, longer pause to finish.
            unsigned long soonerBeep = beepStarted + durationMs + pauseMs;
            if ((long)(soonerBeep - nextBeep) < 0)
            {
                nextBeep = soonerBeep;
            }
        }
    }

    if (beepPlaying)
    {
        // End this pulse and schedule the next one without stopping the loop.
        if (now - beepStarted >= (unsigned long)durationMs)
        {
            ledcWrite(BUZZER_PIN, 0);
            beepPlaying = false;
            nextBeep    = now + pauseMs;
        }
    }
    // The signed difference also handles millis() wrapping back to zero.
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
        // Read from oldest to newest, even after the storage wraps around.
        int index = (historyNext - historyCount + i + HISTORY_SIZE) % HISTORY_SIZE;
        int x = 80 + HISTORY_SIZE - historyCount + i;
        int value = distanceHistory[index];
        if (value < 0)
        {
            // Break the line here instead of drawing a made-up distance.
            previousY = -1;
            continue;
        }
        // Fit the full 0-200 cm range into the small area below the number.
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
        // The sensor has no direction information, so keep the dot on the
        // centerline and use its height to show distance.
        int targetY = 61 - constrain(distanceCm / MAX_DISTANCE_CM, 0.0f, 1.0f) * 32;
        display.drawDisc(35, targetY, 2);
        if (beepPlaying || closeAlarm)
        {
            // Make the target pulse along with the sound.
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
    // Temporary inches readout, using the same filtered distance as centimeters.
    display.setCursor(80, 46);
    if (targetFound)
    {
        display.print(distanceCm / 2.54f, 1);
        display.print("in");
    }
    else
    {
        display.print("--in");
    }
    display.drawStr(111, 46, "cm");
    drawHistory();
    // Send the completed frame to the OLED in one go.
    display.sendBuffer();
}

void setup()
{
    Serial.begin(115200);
    // Attach hardware PWM, then keep the buzzer silent during setup.
    ledcAttach(BUZZER_PIN, 1000, 8);
    ledcWrite(BUZZER_PIN, 0);
    Wire.begin(SDA_PIN, SCL_PIN);
    Wire.setClock(100000);
    Wire.setTimeOut(50);
    delay(100);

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
        // There's nothing to measure if the sensor didn't start. Leave an
        // error on the screen and stop here instead of running with bad data.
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
        // Replace the oldest graph sample once the history fills up.
        distanceHistory[historyNext] = distanceCm < 0 ? -1 : (int)distanceCm;
        historyNext = (historyNext + 1) % HISTORY_SIZE;
        if (historyCount < HISTORY_SIZE)
        {
            historyCount++;
        }
        Serial.printf("Distance: %.1f cm\n", distanceCm);
    }

    // Reading the sensor takes time, so get a fresh timestamp before updating
    // the buzzer again and deciding whether the screen needs another frame.
    now = millis();
    updateBuzzer(now);
    if (displayReady && now - lastFrame >= 60)
    {
        lastFrame = now;
        drawRadar(now);
    }
}
