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

// Paw resting position
constexpr int PAW_DOWN = 20;

//Buzzer PIN
constexpr uint8_t PIN_BUZZER = 12;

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

constexpr unsigned long REPORT_INTERVAL_MS = 250;
unsigned long lastReport = 0;

void loop() {
    const unsigned long now = millis();

    // --- Read inputs ---
    const bool keyPresent = digitalRead(PIN_TAIL_SWITCH) == (KEY_PRESENT_WHEN_HIGH ? HIGH : LOW);
    const bool doorOpen   = digitalRead(PIN_DOOR_SWITCH) == (DOOR_OPEN_WHEN_HIGH   ? HIGH : LOW);

    const long cm = readCM();

    // --- Throttled status report ---
    if (now - lastReport >= REPORT_INTERVAL_MS) {
        lastReport = now;

        Serial.print(F("KEY="));    Serial.print(keyPresent ? F("yes") : F("no"));
        Serial.print(F(" DOOR="));  Serial.print(doorOpen   ? F("open") : F("closed"));

        Serial.print(F(" DIST="));
        if (cm < 0) {
            Serial.print(F("--"));
        } else {
            Serial.print(cm);
            Serial.print(F("cm"));
        }
        Serial.println();
    }
}
