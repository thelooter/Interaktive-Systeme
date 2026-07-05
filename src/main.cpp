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
constexpr unsigned int ALERT_TONE_HZ = 660;


// --- Behaviour tuning ---------------------------------------------------
// Person detection with hysteresis (prevents flicker at the boundary):
// enter "present" at/under NEAR, leave only at/over FAR.
constexpr long          PERSON_NEAR_CM      = 40;
constexpr long          PERSON_FAR_CM       = 60;
// Distance is median-filtered over the last N samples to reject the HC-SR04's
// frequent single-sample spikes / dropouts.
constexpr uint8_t       DIST_MEDIAN_N       = 5;
constexpr long          DIST_NO_ECHO_CM     = 999;  // sentinel: counts as "far"
// After the key is removed, stay quiet this long so grabbing your key on the
// way out doesn't trigger an instant beep ("wartezeit um sofortiges piepen zu
// vermeiden").
constexpr unsigned long KEY_GRACE_MS        = 5000;

// How long the greeting / farewell emotions are shown.arity -----------------------------------------------------
//// NC + COM wiring
// --- Input polar
constexpr unsigned long GREETING_MS = 2000;
constexpr unsigned long FAREWELL_MS         = 2000;
// Alert beep cadence (on/off) while anxious.
constexpr unsigned long ALERT_BEEP_ON_MS    = 250;
constexpr unsigned long ALERT_BEEP_OFF_MS   = 250;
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

// --- Non-blocking alert beep (only sounds while alert is active) ---------
bool          alertActive = false;
bool          beepIsOn    = false;
unsigned long beepLast    = 0;

void updateAlertBeep() {
    const unsigned long now = millis();
    if (!alertActive) {
        if (beepIsOn) { noTone(PIN_BUZZER); beepIsOn = false; }
        return;
    }
    if (beepIsOn && now - beepLast >= ALERT_BEEP_ON_MS) {
        noTone(PIN_BUZZER);
        beepIsOn = false;
        beepLast = now;
    } else if (!beepIsOn && now - beepLast >= ALERT_BEEP_OFF_MS) {
        tone(PIN_BUZZER, ALERT_TONE_HZ);
        beepIsOn = true;
        beepLast = now;
    }
}

// --- Non-blocking jingle engine -----------------------------------------
// Plays a short note sequence once, sequenced off millis() so it never blocks
// the paw sweep or the sensor reads. There is a single "active jingle": kicking
// off a new one overrides whatever was playing, so greeting/farewell can't
// overlap. The alarm owns the buzzer -- while an alert is active the jingle is
// cancelled (see loop), so the two never fight over the pin.
struct JingleNote { unsigned int hz; unsigned long ms; };  // hz == 0 -> silent rest

const JingleNote GREETING_JINGLE[] = {
    {523, 160},  // C5
    {659, 160},  // E5
    {784, 240},  // G5  -- ascending: a cheerful hello
};
const JingleNote FAREWELL_JINGLE[] = {
    {784, 160},  // G5
    {659, 160},  // E5
    {523, 240},  // C5  -- descending: a little wave goodbye
};
constexpr uint8_t GREETING_JINGLE_LEN = sizeof(GREETING_JINGLE) / sizeof(GREETING_JINGLE[0]);
constexpr uint8_t FAREWELL_JINGLE_LEN = sizeof(FAREWELL_JINGLE) / sizeof(FAREWELL_JINGLE[0]);

const JingleNote* jingleNotes     = nullptr;
uint8_t           jingleLen       = 0;
uint8_t           jingleIdx       = 0;
bool              jingleActive     = false;
unsigned long     jingleNoteStart = 0;

void playJingleNote() {
    const unsigned int hz = jingleNotes[jingleIdx].hz;
    if (hz) { tone(PIN_BUZZER, hz); } else { noTone(PIN_BUZZER); }
}

void startJingle(const JingleNote* notes, uint8_t len) {
    jingleNotes     = notes;
    jingleLen       = len;
    jingleIdx       = 0;
    jingleActive    = true;
    jingleNoteStart = millis();
    playJingleNote();               // first note sounds immediately
}

void stopJingle() {
    if (jingleActive) { noTone(PIN_BUZZER); jingleActive = false; }
}

// Advance the jingle by at most one note per call, based on elapsed time.
void updateJingle() {
    if (!jingleActive) { return; }
    const unsigned long now = millis();
    if (now - jingleNoteStart < jingleNotes[jingleIdx].ms) { return; }
    if (++jingleIdx >= jingleLen) {
        stopJingle();               // whole jingle done
        return;
    }
    jingleNoteStart = now;
    playJingleNote();
}

// Overflow-safe "is this millis() deadline still in the future?"
inline bool stillActive(unsigned long deadline, unsigned long now) {
    return static_cast<long>(deadline - now) > 0;
}

// --- Occupancy tracking -------------------------------------------------
// HOME/AWAY is inferred from the door + person alone (never the key), so it
// tracks correctly whether or not you take your key with you. It flips only
// when the door CLOSES; see the state machine in loop().
enum Occupancy : uint8_t { OCC_HOME, OCC_AWAY };


constexpr unsigned long REPORT_INTERVAL_MS = 250;
unsigned long lastReport = 0;

void loop() {
    updatePaw();            // keep the paw sweeping
    updateAlertBeep();      // keep the alarm cadence going (owns buzzer when alerting)
    updateJingle();         // play the greeting/goodbye tune, if one is running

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

    // --- Edge detection + timers ---
    static bool prevKey    = false;
    static bool prevPerson = false;
    static bool prevDoor   = false;
    static bool primed     = false;
    if (!primed) { prevKey = keyPresent; prevPerson = personPresent; prevDoor = doorOpen; primed = true; }

    static Occupancy occ         = OCC_HOME;  // assume someone's home at power-on
    static bool      keyExpected = false;     // "you came back but haven't hung the key"

    static unsigned long graceUntil    = 0;
    static unsigned long greetUntil    = 0;
    static unsigned long farewellUntil = 0;

    if (prevKey && !keyPresent) {
        graceUntil = now + KEY_GRACE_MS;  // key just removed
    }
    if (!prevPerson && personPresent) {
        greetUntil = now + GREETING_MS;   // person arrived
    }
    if (prevPerson && !personPresent) {
        farewellUntil = now + FAREWELL_MS;  // person left
    }

    // --- Occupancy state machine + "hang your key" latch ---
    // occ flips only on the door CLOSING: an AWAY house whose door was opened
    // then shut just gained an occupant (someone came in); a HOME house whose
    // door shut with nobody left inside is now empty. keyExpected arms the
    // "came back, didn't hang the key" nag and can ONLY be set by a real
    // AWAY->HOME return -- that's what keeps power-on and idle key-fiddling silent.
    if (prevDoor && !doorOpen) {          // door just closed
        Serial.println(F("[dbg] door-close edge"));  // TEMP: count these per physical close
        if (occ == OCC_AWAY) {
            occ = OCC_HOME;               // empty house opened + shut -> someone came in
            keyExpected = !keyPresent;    // returned empty-handed -> remind to hang it
        } else if (!personPresent) {
            occ = OCC_AWAY;               // last person stepped out -> house empty
            keyExpected = false;
        }
        // else: door shut but someone's still inside -> stay HOME
    }
    if (keyPresent) {
        keyExpected = false;              // key hung -> satisfied
    }

    prevKey    = keyPresent;
    prevPerson = personPresent;
    prevDoor   = doorOpen;

    const bool inGrace  = stillActive(graceUntil, now);
    const bool greeting = stillActive(greetUntil, now);
    const bool farewell = stillActive(farewellUntil, now);

    // --- Anxious states -------------------------------------------------
    // Both reminders only make sense while you're HOME; the occupancy machine
    // guarantees a return is never mistaken for a departure, so neither can
    // sound while you're coming in. They're mutually exclusive on the key
    // (one needs it hung, the other needs it gone), so they never fight.
    const bool leavingForgotKey   = occ == OCC_HOME && doorOpen && keyPresent && !personPresent;  // stepping out, key still hung
    const bool backHomeKeyNotHung = occ == OCC_HOME && keyExpected && !keyPresent;                // returned, key not hung yet
    const bool anxious = (leavingForgotKey || backHomeKeyNotHung) && !inGrace;

    alertActive = anxious;
    if (alertActive) { stopJingle(); }  // an alarm always outranks a greeting/goodbye tune

    // --- Emotion selection (priority order) ---
    Emotion emo;
    if (anxious) {
        emo = EMO_ANGRY;     // Wut + beep
    } else if (greeting) {
        emo = EMO_HAPPY;     // Begrüßung
    } else if (farewell) {
        emo = EMO_FAREWELL;  // Verabschiedung (Lila)
    } else if (keyPresent) {
        emo = EMO_HAPPY;     // content: key safely home
    } else {
        emo = EMO_SAD;       // alone & key gone (Trauer)
    }

    showEmotion(emo);

    // Kick off the goodbye tune the instant the purple emotion appears. Keying
    // off the already-prioritised `emo` means it only fires when farewell is the
    // *displayed* emotion -- never when an alarm or greeting outranks it.
    static Emotion prevEmo = EMO_OFF;
    if (emo == EMO_FAREWELL && prevEmo != EMO_FAREWELL) {
        startJingle(FAREWELL_JINGLE, FAREWELL_JINGLE_LEN);
    }
    prevEmo = emo;

    // Greeting tune, mirror image of the goodbye. EMO_HAPPY is shared between
    // the greeting and the "key safely home" content state, so we can't edge on
    // `emo` here -- gate on the greeting window actually being the shown state
    // (not outranked by an alarm) instead.
    const bool greetingShown = greeting && !anxious;
    static bool prevGreetingShown = false;
    if (greetingShown && !prevGreetingShown) {
        startJingle(GREETING_JINGLE, GREETING_JINGLE_LEN);
    }
    prevGreetingShown = greetingShown;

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
        Serial.print(F(" STATE=")); Serial.print(occ == OCC_HOME ? F("home") : F("away"));
        Serial.print(F(" ALERT=")); Serial.print(anxious ? F("ON") : F("off"));
        if (inGrace) {
            Serial.print(F(" (grace)"));
        }
        Serial.println();
    }
}
