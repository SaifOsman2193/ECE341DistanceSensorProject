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

const int CLOSE_TONE_HZ   = 2600;

const int CLEAR_PAUSE_MS  = 3000;

Adafruit_VL53L0X sensor;
// Use the whole frame buffer, normal rotation, and no separate reset pin
U8G2_SSD1309_128X64_NONAME0_F_HW_I2C display(U8G2_R0, U8X8_PIN_NONE);

// A negative distance means there isn't a usable reading yet
float distanceCm              = -1;
bool displayReady             = false; // Only draw after the OLED answers on I2C
bool beepPlaying              = false; // Tracks a timed pulse, not the steady alarm
unsigned long beepStarted     = 0;     // Used to decide when the current pulse ends
unsigned long nextBeep        = 0;     // Earliest time the next pulse can start
bool closeAlarm               = false; // Stays on until the target clears the release threshold
unsigned int missedReadings   = 0;     // Counts consecutive unusable samples

float recentReadings[3] = {};
int readingNext = 0;
float averagedDistance = -1;

const float STILL_ALPHA = 0.08f;
const float MOVING_ALPHA = 0.65f;
const float STILL_CHANGE_CM = 1.0f;
const float MOVING_CHANGE_CM = 6.0f;
const float DISPLAY_DEADBAND_CM = 0.5f;

// One sample per graph column, leaving a pixel free at each edge
const int HISTORY_SIZE = 126;
int distanceHistory[HISTORY_SIZE];
int historyNext = 0;  // The next sample overwrites this slot
int historyCount = 0; // Avoid drawing unused slots while the history fills

// Filter for smoothing reading output and noise rejection
void filterDistance(float reading)
{
    if (reading < 0 || reading > MAX_DISTANCE_CM)
    {
        // The sensor can miss a reading occasionally Wait for three misses
        // in a row before clearing the last distance and close alarm
        if (++missedReadings >= 3)
        {
            distanceCm = -1;
            averagedDistance = -1; // Seed the filter again when a target returns
            closeAlarm = false;
            missedReadings = 3; // Keep the counter from growing while nothing is detected
        }
        return;
    }

    missedReadings = 0; // A good sample breaks the streak of failed readings
    if (distanceCm < 0)
    {
        // Start with the actual reading so we don't average against the negative sentinel
        distanceCm = reading;
        averagedDistance = reading;
        // Fill the window with this target so old readings cannot pull it back
        for (int i = 0; i < 3; i++)
        {
            recentReadings[i] = reading;
        }
        readingNext = 0;
        nextBeep = millis(); // Announce a newly detected target without the old pause
    }
    else
    {
        recentReadings[readingNext] = reading;
        readingNext = (readingNext + 1) % 3;
        // The middle value ignores one unusually high or low sample
        float smallest = fminf(recentReadings[0], fminf(recentReadings[1], recentReadings[2]));
        float largest = fmaxf(recentReadings[0], fmaxf(recentReadings[1], recentReadings[2]));
        float median = recentReadings[0] + recentReadings[1] + recentReadings[2] - smallest - largest;

        float change = fabsf(median - averagedDistance);
        // Blend smoothly between the still and moving settings
        float movement = constrain((change - STILL_CHANGE_CM) /
                                       (MOVING_CHANGE_CM - STILL_CHANGE_CM), 0.0f, 1.0f);
        float alpha = STILL_ALPHA + movement * (MOVING_ALPHA - STILL_ALPHA);
        averagedDistance += alpha * (median - averagedDistance);

        // Keep averaging inside this band so slow movement can still accumulate
        // Only hold the output, which steadies both the readout and buzzer timing
        if (fabsf(averagedDistance - distanceCm) >= DISPLAY_DEADBAND_CM)
        {
            distanceCm = averagedDistance;
        }
    }

    // Turn the close alarm on right away using the raw reading Wait until the
    // smoothed distance passes 12 cm to turn it off, so it won't flicker near 10 cm
    if (reading <= MIN_DISTANCE_CM)
    {
        closeAlarm = true;
    }
    else if (distanceCm > MIN_DISTANCE_CM + 2)
    {
        closeAlarm = false;
    }
}

// Poll sensor to read distance continiously
float readDistanceCM()
{
    // Reading the result also clears the sensor's data ready flag
    uint16_t distanceMm = sensor.readRangeResult();
    // Reject both I2C errors and measurements the sensor considers unreliable
    if (sensor.Status != VL53L0X_ERROR_NONE || sensor.readRangeStatus() != 0)
    {
        // Don't treat a failed measurement as an object sitting at zero cm
        return -1;
    }
    // The library reports millimeters; the rest of the program uses centimeters
    return distanceMm / 10.0f;
}

// millis() keeps the display and sensor running during beep pauses
void updateBuzzer(unsigned long now)
{
    if (closeAlarm)
    {
        // Skip the normal beep/pause cycle while an object is this close
        ledcWriteTone(BUZZER_PIN, CLOSE_TONE_HZ);
        beepPlaying = false; // The steady tone doesn't have a pulse end time
        nextBeep    = now;   // Resume normal beeping promptly when the alarm clears
        return;
    }

    // With no target, give a short, low beep followed by a long pause
    int frequency  = 500;
    int durationMs = 40;
    int pauseMs    = CLEAR_PAUSE_MS;
    if (distanceCm >= 0 && distanceCm <= MAX_DISTANCE_CM)
    {
        // Keep the input inside the range used by the beep timing curves
        long mappedDistance = constrain((long)distanceCm, (long)MIN_DISTANCE_CM, (long)MAX_DISTANCE_CM);
        // Keep the original pitch curve: closer objects get a higher tone
        frequency  = map(mappedDistance, 8, MAX_DISTANCE_CM, 2700, 600);
        durationMs = 50;
        // Spend more of the timing variation in the closest 50 cm
        pauseMs = mappedDistance <= 50
                      ? map(mappedDistance, MIN_DISTANCE_CM, 50, 25, 350)
                      : map(mappedDistance, 50, MAX_DISTANCE_CM, 350, 1000);
        if (!beepPlaying)
        {
            // If an object moves closer during a pause, bring the next beep
            // forward rather than waiting for the old, longer pause to finish
            unsigned long soonerBeep = beepStarted + durationMs + pauseMs;
            // Only shorten an existing pause; don't keep pushing the beep back
            if ((long)(soonerBeep - nextBeep) < 0)
            {
                nextBeep = soonerBeep;
            }
        }
    }

    if (beepPlaying)
    {
        // End this pulse and schedule the next one without stopping the loop
        if (now - beepStarted >= (unsigned long)durationMs)
        {
            ledcWrite(BUZZER_PIN, 0);
            beepPlaying = false;
            nextBeep    = now + pauseMs;
        }
    }
    // The signed difference also handles millis() wrapping back to zero
    else if ((long)(now - nextBeep) >= 0)
    {
        ledcWriteTone(BUZZER_PIN, frequency);
        beepStarted = now; // Measure the pulse length from when the tone actually starts
        beepPlaying = true;
    }
}

// Newest sample is on the right, missing readings leave a gap
void drawHistory()
{
    display.drawHLine(1, 63, HISTORY_SIZE); // Bottom edge of the graph
    int previousY = -1; // There is no previous point to connect yet
    for (int i = 0; i < historyCount; i++)
    {
        // Read from oldest to newest, even after the storage wraps around
        int index = (historyNext - historyCount + i + HISTORY_SIZE) % HISTORY_SIZE;
        // Right align the trace even before all 126 samples have arrived
        int x = 1 + HISTORY_SIZE - historyCount + i;
        int value = distanceHistory[index];
        if (value < 0)
        {
            // Break the line here instead of drawing a madeup distance
            previousY = -1;
            continue;
        }
        // Fit the full 0 to 200 cm range into the bottom history strip
        int y = 62 - constrain(value, 0, MAX_DISTANCE_CM) * 11 / MAX_DISTANCE_CM;
        // Join valid neighbors, but start with a dot after a gap
        if (previousY >= 0)
        {
            display.drawLine(x - 1, previousY, x, y);
        }
        else
        {
            display.drawPixel(x, y);
        }
        previousY = y; // Save this height for the next line segment
    }
}

void drawRadar(unsigned long now)
{
    bool targetFound = distanceCm >= 0 && distanceCm <= MAX_DISTANCE_CM;
    display.clearBuffer(); // Build a fresh frame so old targets don't leave trails
    display.setFont(u8g2_font_5x7_tf);
    display.drawStr(0, 8, "RADAR");
    display.drawStr(51, 8, "2m");
    display.drawHLine(0, 11, 65);

    // Keep every radar pixel, including the pulsing target, above the graph
    display.setClipWindow(0, 13, 66, 48);

    // Range rings: 50 cm, 100 cm, 150 cm and 200 cm
    for (int radius = 7; radius <= 28; radius += 7)
    {
        display.drawCircle(35, 46, radius, U8G2_DRAW_UPPER_LEFT | U8G2_DRAW_UPPER_RIGHT);
    }
    // Draw the radar's base and straightahead reference line
    display.drawHLine(7, 46, 57);
    display.drawVLine(35, 18, 29);

    // Decorative sweep The fixed sensor measures only straight ahead
    // Sweep through half a circle every two point four seconds, using radians for sin/cos
    float angle = (now % 2400) * PI / 2400.0;
    // Convert that angle into the endpoint of a 28 pixel sweep arm
    int sweepX  = 35 - 28 * cos(angle);
    int sweepY  = 46 - 28 * sin(angle);
    display.drawLine(35, 46, sweepX, sweepY);

    if (targetFound)
    {
        // The sensor has no direction information, so keep the dot on the
        // centerline and use its height to show distance
        int targetY = 46 - constrain(distanceCm / MAX_DISTANCE_CM, 0.0f, 1.0f) * 28;
        display.drawDisc(35, targetY, 2);
        if (beepPlaying || closeAlarm)
        {
            // Make the target pulse along with the sound
            display.drawCircle(35, targetY, 5);
        }
    }

    display.setMaxClipWindow(); // Allow text and the graph outside the radar area again
    display.drawVLine(68, 0, 48);
    // Both units use the same font, wholenumber format, and label position
    for (int row = 0; row < 2; row++)
    {
        int baseline = 20 + row * 24; // Put the two text baselines 24 pixels apart
        char reading[8];
        if (targetFound)
        {
            // The top row uses centimeters; the bottom converts the same average to inches
            float value = row == 0 ? distanceCm : distanceCm / 2.54f;
            // Drop the fractional part so the reading fits beside its unit
            snprintf(reading, sizeof(reading), "%d", (int)value);
        }
        else
        {
            snprintf(reading, sizeof(reading), "--"); // Show no target instead of a false zero
        }
        // Measure each number so three digits still leave a gap before its unit
        display.setFont(u8g2_font_logisoso18_tf);
        int numberWidth = display.getStrWidth(reading);
        display.drawStr(112 - numberWidth, baseline, reading);
        display.setFont(u8g2_font_5x7_tf);
        display.drawStr(117, baseline, row == 0 ? "cm" : "in");
    }
    // Leave two blank rows between the upper panels and the history
    // Use the full screen width for the history below the radar and readouts
    drawHistory();
    // Send the completed frame to the OLED in one go
    display.sendBuffer();
}

void setup()
{
    Serial.begin(115200);
    ledcAttach(BUZZER_PIN, 1000, 8);
    ledcWrite(BUZZER_PIN, 0);
    Wire.begin(SDA_PIN, SCL_PIN);
    Wire.setClock(400000); 
    Wire.setTimeOut(50);   
    delay(100);           

    // Check the two common OLED addresses and use the first one that answers
    for (int address = 0x3C; address <= 0x3D; address++)
    {
        Wire.beginTransmission(address);
        if (Wire.endTransmission() == 0) // Zero means the device acknowledged its address
        {
            display.setI2CAddress(address * 2); // U8g2 uses an 8 bit address
            display.setBusClock(400000); // Keep U8g2 from slowing the shared bus for each frame
            display.begin();
            displayReady = true;
            break;
        }
    }
    if (!displayReady)
    {
        Serial.println("OLED not found");
    }

    // Keep the longrange settings, then shorten the measurement budget below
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
        // Stop here because the rest of the program needs a working sensor
        while (true)
        {
            delay(1000);
        }
    }
    // Use a short measurement budget and let the sensor take back to back
    // readings. Poll readiness over I2C.
    // Allow 20 ms per measurement, select continuous mode, then start it
    if (!sensor.setMeasurementTimingBudgetMicroSeconds(20000) ||
        sensor.setDeviceMode(VL53L0X_DEVICEMODE_CONTINUOUS_RANGING) != VL53L0X_ERROR_NONE ||
        sensor.startMeasurement() != VL53L0X_ERROR_NONE)
    {
        Serial.println("Could not start sensor readings");
        while (true)
        {
            delay(1000);
        }
    }

    // Start quietly; a valid target can bring this first beep forward
    nextBeep = millis() + CLEAR_PAUSE_MS;
}

void loop()
{
    unsigned long now = millis();
    updateBuzzer(now);

    // Check readiness without waiting for a measurement to finish
    bool newReading = sensor.isRangeComplete();
    if (newReading)
    {
        filterDistance(readDistanceCM()); // Update the running average with this sample
        // Replace the oldest graph sample once the history fills up
        distanceHistory[historyNext] = distanceCm < 0 ? -1 : (int)distanceCm;
        historyNext = (historyNext + 1) % HISTORY_SIZE; // Wrap back to the first slot when full
        if (historyCount < HISTORY_SIZE)
        {
            historyCount++;
        }
        Serial.printf("Distance: %.1f cm\n", distanceCm);
    }

    // Refresh the buzzer and screen for every new sample The sensor keeps
    // measuring while the frame is sent over the shared 400 kHz I2C bus
    now = millis(); // Use the current time after the sensor read and serial output
    updateBuzzer(now);
    if (displayReady && newReading)
    {
        drawRadar(now);
    }
}
