#include <Arduino.h>
#include <Servo.h>

// Switch Pins
constexpr uint8_t PIN_TAIL_SWITCH = 2;
constexpr uint8_t PIN_DOOR_SWITCH = 3;

//LED Pins
constexpr uint8_t PIN_LED_RED = 4;
constexpr uint8_t PIN_LED_GREEN = 5;
constexpr uint8_t PIN_LED_BLUE = 6;

//Ultrasonic Distance Sensor PINS
constexpr uint8_t PIN_TRIGGER = 7;
constexpr uint8_t PIN_ECHO = 8;

// Servo Pin and Object
constexpr uint8_t PIN_SERVO = 9;
Servo servo;

// Smaller delay = faster movement (per 1-degree step)
constexpr unsigned long PAW_UP_STEP_DELAY_MS   = 12;
constexpr unsigned long PAW_DOWN_STEP_DELAY_MS = 16;

// Dwell times at the top/bottom of the sweep
constexpr unsigned long PAW_DWELL_TOP_MS    = 120;
constexpr unsigned long PAW_DWELL_BOTTOM_MS = 700;


// Paw positions
constexpr int PAW_DOWN = 20;
constexpr int PAW_UP = 80;


//Buzzer PIN
constexpr uint8_t PIN_BUZZER = 12;


// --- Behaviour tuning ---------------------------------------------------
// Person detection with hysteresis (prevents flicker at the boundary):
// enter "present" at/under NEAR, leave only at/over FAR.
constexpr long          PERSON_NEAR_CM      = 40;
constexpr long          PERSON_FAR_CM       = 60;
// Distance is median-filtered over the last N samples to reject the HC-SR04's
// frequent single-sample spikes / dropouts.
constexpr uint8_t       DIST_MEDIAN_N       = 5;
constexpr long          DIST_NO_ECHO_CM     = 999;  // sentinel: counts as "far"
// How often to ping the distance sensor (its pulseIn is the only slow call).
// N samples at this interval = the median window (here 5 x 100ms = 0.5s).
constexpr unsigned long DIST_INTERVAL_MS    = 100;

// --- Input polarity -----------------------------------------------------
// NC + COM wiring reads LOW at rest and HIGH when actuated. Flip a flag here
// if the Serial readout disagrees with physical reality.
constexpr bool KEY_PRESENT_WHEN_HIGH = true;  // key on the tail presses the switch
constexpr bool DOOR_OPEN_WHEN_HIGH   = true;  // door open releases the switch


void setup() {
    Serial.begin(9600);
    pinMode(PIN_LED_RED, OUTPUT);
    pinMode(PIN_LED_GREEN, OUTPUT);
    pinMode(PIN_LED_BLUE, OUTPUT);

    pinMode(PIN_TAIL_SWITCH, INPUT_PULLUP);
    pinMode(PIN_DOOR_SWITCH, INPUT_PULLUP);

    pinMode(PIN_TRIGGER, OUTPUT);
    pinMode(PIN_ECHO, INPUT);

    pinMode(PIN_BUZZER, OUTPUT);

    servo.attach(PIN_SERVO, 450,2400);
    servo.write(PAW_DOWN);  // start the paw at a known position

    tone(PIN_BUZZER, 660, 500);  // boot beep (non-blocking, plays via Timer2)

    Serial.println(F("READY"));
}

long readCM() {
    digitalWrite(PIN_TRIGGER, LOW);  delayMicroseconds(2);
    digitalWrite(PIN_TRIGGER, HIGH); delayMicroseconds(10);
    digitalWrite(PIN_TRIGGER, LOW);
    const long dur = static_cast<long>(pulseIn(PIN_ECHO, HIGH, 30000)); // 30ms timeout
    return dur == 0 ? -1 : dur / 58;        // -1 = no echo
}

// --- Median-filtered distance (rejects HC-SR04 spikes/dropouts) ---
long    distSamples[DIST_MEDIAN_N] = {0};
uint8_t distCount = 0;   // valid samples so far (until the ring buffer fills)
uint8_t distHead  = 0;   // next write index

void pushDistance(long cm) {
    distSamples[distHead] = (cm < 0) ? DIST_NO_ECHO_CM : cm;  // no echo -> "far"
    distHead = (distHead + 1) % DIST_MEDIAN_N;
    if (distCount < DIST_MEDIAN_N) {
        distCount++;
    }
}

long medianDistance() {
    if (distCount == 0) {
        return DIST_NO_ECHO_CM;
    }
    long tmp[DIST_MEDIAN_N];
    for (uint8_t i = 0; i < distCount; i++) {
        tmp[i] = distSamples[i];
    }
    for (uint8_t i = 1; i < distCount; i++) {   // insertion sort (N is tiny)
        const long key = tmp[i];
        int8_t j = static_cast<int8_t>(i - 1);
        while (j >= 0 && tmp[j] > key) {
            tmp[j + 1] = tmp[j];
            j--;
        }
        tmp[j + 1] = key;
    }
    return tmp[distCount / 2];
}

// --- Non-blocking continuous paw sweep ---
enum PawPhase : uint8_t { PAW_MOVING_UP, PAW_DWELL_TOP, PAW_MOVING_DOWN, PAW_DWELL_BOTTOM };

int           pawPos        = PAW_DOWN;
PawPhase      pawPhase      = PAW_MOVING_UP;
unsigned long pawLastStep   = 0;

// Call this as often as possible; it advances the sweep by at most one
// step per invocation, based on elapsed time. Never blocks.
void updatePaw() {
    const unsigned long now = millis();
    switch (pawPhase) {
        case PAW_MOVING_UP:
            if (now - pawLastStep >= PAW_UP_STEP_DELAY_MS) {
                pawLastStep = now;
                servo.write(++pawPos);
                if (pawPos >= PAW_UP) {
                    pawPhase = PAW_DWELL_TOP;
                }
            }
            break;
        case PAW_DWELL_TOP:
            if (now - pawLastStep >= PAW_DWELL_TOP_MS) {
                pawLastStep = now;
                pawPhase = PAW_MOVING_DOWN;
            }
            break;
        case PAW_MOVING_DOWN:
            if (now - pawLastStep >= PAW_DOWN_STEP_DELAY_MS) {
                pawLastStep = now;
                servo.write(--pawPos);
                if (pawPos <= PAW_DOWN) {
                    pawPhase = PAW_DWELL_BOTTOM;
                }
            }
            break;
        case PAW_DWELL_BOTTOM:
            if (now - pawLastStep >= PAW_DWELL_BOTTOM_MS) {
                pawLastStep = now;
                pawPhase = PAW_MOVING_UP;
            }
            break;
    }
}

// --- Emotions -----------------------------------------------------------
// Common-cathode RGB: HIGH = on. All four colours are pure on/off mixes.
enum Emotion : uint8_t { EMO_OFF, EMO_HAPPY, EMO_SAD, EMO_ANGRY, EMO_FAREWELL };

void setColor(bool r, bool g, bool b) {
    digitalWrite(PIN_LED_RED,   r);
    digitalWrite(PIN_LED_GREEN, g);
    digitalWrite(PIN_LED_BLUE,  b);
}

void showEmotion(Emotion e) {
    switch (e) {
        case EMO_HAPPY:    setColor(true, true, false); break; // yellow  (Gelb)
        case EMO_SAD:      setColor(false, false, true); break; // blue    (Blau)
        case EMO_ANGRY:    setColor(true, false, false); break; // red     (Rot)
        case EMO_FAREWELL: setColor(true, false, true); break; // purple  (Lila)
        case EMO_OFF:
        default:           setColor(false, false, false); break;
    }
}

const __FlashStringHelper* emotionName(Emotion e) {
    switch (e) {
        case EMO_HAPPY:    return F("HAPPY");
        case EMO_SAD:      return F("SAD");
        case EMO_ANGRY:    return F("ANGRY");
        case EMO_FAREWELL: return F("FAREWELL");
        default:           return F("OFF");
    }
}

constexpr unsigned long REPORT_INTERVAL_MS = 250;
unsigned long lastReport = 0;

void loop() {
    updatePaw();            // keep the paw sweeping

    const unsigned long now = millis();

    // --- Read inputs ---
    const bool keyPresent = digitalRead(PIN_TAIL_SWITCH) == (KEY_PRESENT_WHEN_HIGH ? HIGH : LOW);
    const bool doorOpen   = digitalRead(PIN_DOOR_SWITCH) == (DOOR_OPEN_WHEN_HIGH   ? HIGH : LOW);

    // Sample distance ONLY during a dwell phase (top or bottom), never while the
    // servo is stepping: when it's parked there are no current spikes coupling
    // into the sensor, and the blocking pulseIn is "free" since the dwell is idle
    // time anyway. Sampling at BOTH ends refreshes the median twice per sweep, so
    // detection reacts in ~half the time vs. bottom-only.
    static unsigned long lastDist = 0;
    if ((pawPhase == PAW_DWELL_BOTTOM || pawPhase == PAW_DWELL_TOP)
        && now - lastDist >= DIST_INTERVAL_MS) {
        lastDist = now;

        pushDistance(readCM());
    }
    const long cm = medianDistance();  // filtered distance

    // Person detection with hysteresis so it can't flicker at the boundary.
    static bool personPresent = false;
    if (!personPresent && cm <= PERSON_NEAR_CM) {
        personPresent = true;
    } else if (personPresent && cm >= PERSON_FAR_CM) {
        personPresent = false;
    }

    // --- Emotion selection ---
    // Content (yellow) whenever the key is safely on the tail; lonely (blue)
    // once it's gone. Richer greeting/farewell/anxious states arrive with the
    // occupancy logic.
    Emotion emo = keyPresent ? EMO_HAPPY : EMO_SAD;
    showEmotion(emo);

    // --- Throttled status report ---
    if (now - lastReport >= REPORT_INTERVAL_MS) {
        lastReport = now;

        Serial.print(F("KEY="));    Serial.print(keyPresent ? F("yes") : F("no"));
        Serial.print(F(" DOOR="));  Serial.print(doorOpen   ? F("open") : F("closed"));
        Serial.print(F(" PERSON=")); Serial.print(personPresent ? F("yes") : F("no"));

        Serial.print(F(" DIST="));
        if (cm >= DIST_NO_ECHO_CM) {
            Serial.print(F("--"));
        } else {
            Serial.print(cm);
            Serial.print(F("cm"));
        }

        Serial.print(F(" EMO="));   Serial.print(emotionName(emo));
        Serial.println();
    }
}
