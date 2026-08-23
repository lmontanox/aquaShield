// Standard Arduino CNC Shield V3 Pinout - X and Y Axes Only

// Common Enable Pin for all drivers (Active LOW)
#define EN_PIN    8  

// Step Pins
#define X_STEP    2
#define Y_STEP    3

// Direction Pins
#define X_DIR     5
#define Y_DIR     6

void setup() {
  // 1. Set all stepper control pins as outputs
  pinMode(EN_PIN, OUTPUT);
  pinMode(X_STEP, OUTPUT);
  pinMode(Y_STEP, OUTPUT);
  pinMode(X_DIR, OUTPUT);
  pinMode(Y_DIR, OUTPUT);

  // 2. Enable the stepper drivers
  // Note: Drivers like A4988 or DRV8825 require this pin to be LOW to engage the motors
  digitalWrite(EN_PIN, LOW); 
}

void loop() {
  // Move both X and Y motors FORWARD
  digitalWrite(X_DIR, HIGH);
  digitalWrite(Y_DIR, HIGH);

  // Step 200 times (1 full revolution for standard 1.8-degree steppers)
  for(int i = 0; i < 200; i++) {
    digitalWrite(X_STEP, HIGH);
    digitalWrite(Y_STEP, HIGH);
    delayMicroseconds(1000); // Pulse width
    digitalWrite(X_STEP, LOW);
    digitalWrite(Y_STEP, LOW);
    delayMicroseconds(1000); // Speed / delay between pulses
  }

  delay(1000); // Pause for 1 second

  // Move both X and Y motors BACKWARD
  digitalWrite(X_DIR, LOW);
  digitalWrite(Y_DIR, LOW);

  // Step 200 times
  for(int i = 0; i < 200; i++) {
    digitalWrite(X_STEP, HIGH);
    digitalWrite(Y_STEP, HIGH);
    delayMicroseconds(1000);
    digitalWrite(X_STEP, LOW);
    digitalWrite(Y_STEP, LOW);
    delayMicroseconds(1000);
  }

  delay(1000); // Pause before repeating
}
