// Names: Zachary Russell, Elissa Richardson

#include <LiquidCrystal.h>
#include <Servo.h>

#define RDA 0x80
#define TBE 0x20

// UART0 Registers 
volatile unsigned char *myUCSR0A = (unsigned char *)0x00C0;
volatile unsigned char *myUCSR0B = (unsigned char *)0x00C1;
volatile unsigned char *myUCSR0C = (unsigned char *)0x00C2;
volatile unsigned int  *myUBRR0  = (unsigned int *) 0x00C4;
volatile unsigned char *myUDR0   = (unsigned char *)0x00C6;

// ADC Registers 
volatile unsigned char *my_ADMUX    = (unsigned char *)0x7C;
volatile unsigned char *my_ADCSRB   = (unsigned char *)0x7B;
volatile unsigned char *my_ADCSRA   = (unsigned char *)0x7A;
volatile unsigned int  *my_ADC_DATA = (unsigned int *) 0x78;

// GPIO Port
volatile unsigned char *pin_d  = (unsigned char *)0x29;
volatile unsigned char *ddr_d  = (unsigned char *)0x2A;
volatile unsigned char *port_d = (unsigned char *)0x2B;
volatile unsigned char *pin_l  = (unsigned char *)0x109;
volatile unsigned char *ddr_l  = (unsigned char *)0x10A;
volatile unsigned char *port_l = (unsigned char *)0x10B;
volatile unsigned char *pin_b  = (unsigned char *)0x23;
volatile unsigned char *ddr_b  = (unsigned char *)0x24;
volatile unsigned char *port_b = (unsigned char *)0x25;

// LCD Pins
const int RS = 8, EN = 9, D4 = 13, D5 = 12, D6 = 11, D7 = 10;
LiquidCrystal lcd(RS, EN, D4, D5, D6, D7);

Servo hydroServo;
Servo overflowServo;
#define HYDRO_SERVO_PIN           2
#define OVERFLOW_SERVO_PIN        3
#define START_BTN_PIN             21
#define WATER_SENSOR_CH           15 
#define GENERATOR_CH              0 
#define WATER_OVERFLOW_THRESHOLD  444
#define WATER_CRITICAL_THRESHOLD  1015

// Timing (1000UL for fast testing; set to 60000UL for 1-minute requirement)
#define DISPLAY_INTERVAL_MS       1000UL
#define DEBOUNCE_MS               200UL

enum SystemState {
  STATE_DISABLED,   // Yellow LED (Pin 49 / PL0): Hydro closed, Overflow open
  STATE_NORMAL,     // Green LED  (Pin 47 / PL2): Hydro open,   Overflow closed
  STATE_OVERFLOW,   // Blue LED   (Pin 45 / PL4): Hydro open,   Overflow open
  STATE_ERROR       // Red LED    (Pin 51 / PB2): Hydro closed, Overflow open
};

struct SensorReadings {
  unsigned int waterLevel;
  unsigned int generatorRaw;
  int hydroServoAngle;
  int overflowServoAngle;
  bool offPressed;
  bool resetPressed;
};

struct TranslatedData {
  SystemState currentState;
  SystemState previousState;
  bool stateChanged;
  const char *stateLabel;
  unsigned int waterLevel;
  unsigned int generatorMv;
};

volatile bool startRequested = false;
unsigned long lastDisplayMillis = 0;
unsigned long lastButtonMillis = 0;

SensorReadings rawReadings = {0, 0, 0, 90, false, false};
TranslatedData systemData  = {STATE_DISABLED, STATE_DISABLED, false, "OFF", 0, 0};

// 1. Reading Module
void reading_init(void);
void adc_init(void);
unsigned int adc_read(unsigned char adc_channel_num);
void startButtonISR(void);
void readComponents(SensorReadings *readings);

// 2. Translation Module
void translation_init(void);
void translateData(const SensorReadings *readings, TranslatedData *data, unsigned long now);
void applyActuators(SystemState state);
const char* stateToString(SystemState state);

// 3. Display Module
void display_init(void);
void updateDisplayModule(const TranslatedData *data);
void updateStateLEDs(SystemState state);
void updateLCD(const TranslatedData *data);

// 4. Communication (Serial) Module
void comm_init(void);
void U0init(unsigned long U0baud);
unsigned char U0kbhit(void);
unsigned char U0getchar(void);
void U0putchar(unsigned char U0pdata);
void U0printString(const char *str);
void printNumber(unsigned int num);
void printTwoDigits(unsigned int num);
void logTimestamp(void);
void commLogTransition(const TranslatedData *data);
void commLogPeriodic(const TranslatedData *data);

void setup() {
  comm_init();
  reading_init();
  translation_init();
  display_init();

  applyActuators(systemData.currentState);
  updateDisplayModule(&systemData);
  commLogTransition(&systemData);
}

void loop() {
  unsigned long currentMillis = millis();

  // 1. Reading Module
  readComponents(&rawReadings);

  // 2. Translation Module
  translateData(&rawReadings, &systemData, currentMillis);

  // 3. Display & 4. Communication Modules on state change
  if (systemData.stateChanged) {
    applyActuators(systemData.currentState);
    updateDisplayModule(&systemData);
    commLogTransition(&systemData);
    systemData.previousState = systemData.currentState;
    systemData.stateChanged = false;
  }

  // Periodic Display & Serial Logging in all active states
  if (systemData.currentState != STATE_DISABLED) {
    if (currentMillis - lastDisplayMillis >= DISPLAY_INTERVAL_MS) {
      lastDisplayMillis = currentMillis;
      updateDisplayModule(&systemData);
      commLogPeriodic(&systemData);
    }
  }
}

// ============================================================================
// MODULE 1: READING MODULE
// Reads water sensor (A15), hand-spun DC generator (A0), buttons, and servos
// ============================================================================
void reading_init(void) {
  adc_init();

  // Start (Pin 21 = PD0), Off (Pin 20 = PD1), Reset (Pin 19 = PD2) as INPUT + pull-up
  *ddr_d  &= ~((0x01 << 0) | (0x01 << 1) | (0x01 << 2));
  *port_d |=  ((0x01 << 0) | (0x01 << 1) | (0x01 << 2));

  attachInterrupt(digitalPinToInterrupt(START_BTN_PIN), startButtonISR, FALLING);
}

void startButtonISR(void) {
  if (systemData.currentState == STATE_DISABLED) {
    startRequested = true;
  }
}

void readComponents(SensorReadings *readings) {
  if (systemData.currentState == STATE_NORMAL || systemData.currentState == STATE_OVERFLOW) {
    readings->waterLevel   = adc_read(WATER_SENSOR_CH);
    readings->generatorRaw = adc_read(GENERATOR_CH);
  } else {
    readings->generatorRaw = 0;
  }

  readings->offPressed   = ((*pin_d & (0x01 << 1)) == 0); // Pin 20 (PD1)
  readings->resetPressed = ((*pin_d & (0x01 << 2)) == 0); // Pin 19 (PD2)
  readings->hydroServoAngle    = hydroServo.read();
  readings->overflowServoAngle = overflowServo.read();
}

void adc_init(void) {
  *my_ADCSRA |=  (1 << 7);  // Enable ADC
  *my_ADCSRA &= ~(1 << 5);  // Disable auto trigger
  *my_ADCSRA &= ~(1 << 3);  // Disable ADC interrupt
  *my_ADCSRA |=  0x07;      // Prescaler = 128 (125 kHz @ 16 MHz)
  *my_ADCSRB &= ~(1 << 3);
  *my_ADCSRB &= ~0x07;
  *my_ADMUX &= ~(1 << 7);   // AVCC reference
  *my_ADMUX |=  (1 << 6);
  *my_ADMUX &= ~(1 << 5);   // Right-adjust
  *my_ADMUX &= ~0x1F;
}

unsigned int adc_read(unsigned char adc_channel_num) {
  *my_ADMUX &= 0xE0;
  *my_ADCSRB &= ~(1 << 3);         // Clear MUX5

  if (adc_channel_num > 7) {       // Set MUX5 for channels A8-A15 (e.g. A15)
    *my_ADCSRB |= (1 << 3);
  }
  *my_ADMUX |= (adc_channel_num & 0x07);

  // Dummy conversion to let the ADC sample-and-hold capacitor settle
  *my_ADCSRA |= 0x40;
  while ((*my_ADCSRA & 0x40) != 0);

  // Actual conversion
  *my_ADCSRA |= 0x40;
  while ((*my_ADCSRA & 0x40) != 0);
  unsigned int val = *my_ADC_DATA;
  return val;
}

// ============================================================================
// MODULE 2: TRANSLATION MODULE
// Converts raw sensor/generator/button readings into states & servo actions
// ============================================================================
void translation_init(void) {
  hydroServo.attach(HYDRO_SERVO_PIN);
  overflowServo.attach(OVERFLOW_SERVO_PIN);
}

void translateData(const SensorReadings *readings, TranslatedData *data, unsigned long now) {
  SystemState nextState = data->currentState;
  bool justStarted = false;

  if (startRequested) {
    startRequested = false;
    if (data->currentState == STATE_DISABLED && (now - lastButtonMillis >= DEBOUNCE_MS)) {
      lastButtonMillis = now;
      lastDisplayMillis = now;
      nextState = STATE_NORMAL;
      justStarted = true;
    }
  }

  if (data->currentState != STATE_DISABLED && readings->offPressed) {
    if (now - lastButtonMillis >= DEBOUNCE_MS) {
      lastButtonMillis = now;
      nextState = STATE_DISABLED;
    }
  }

  if (data->currentState == STATE_ERROR && readings->resetPressed) {
    if (now - lastButtonMillis >= DEBOUNCE_MS) {
      lastButtonMillis = now;
      lastDisplayMillis = now;
      nextState = STATE_NORMAL;
      justStarted = true;
    }
  }

  if (!justStarted && (nextState == STATE_NORMAL || nextState == STATE_OVERFLOW)) {
    if (readings->waterLevel >= WATER_CRITICAL_THRESHOLD) {
      nextState = STATE_ERROR;
    } else if (readings->waterLevel > WATER_OVERFLOW_THRESHOLD) {
      nextState = STATE_OVERFLOW;
    } else {
      nextState = STATE_NORMAL;
    }
  }

  data->waterLevel   = readings->waterLevel;
  data->generatorMv  = (unsigned int)(((unsigned long)readings->generatorRaw * 5000UL) / 1023UL);
  data->currentState = nextState;
  data->stateLabel   = stateToString(nextState);
  data->stateChanged = (nextState != data->previousState);
}



void applyActuators(SystemState state) {
  switch (state) {
    case STATE_DISABLED:
      hydroServo.write(90);       // Hydro door closed

      overflowServo.write(90);   // Overflow door open
      break;

    case STATE_NORMAL:
      hydroServo.write(160);      // Hydro door open

      overflowServo.write(10);
      delay(1000);
      overflowServo.write(90);    // Overflow door closed
      break;

    case STATE_OVERFLOW:
      hydroServo.write(160);      // Hydro door open

      overflowServo.write(160);   // Overflow door open
      break;

    case STATE_ERROR:
      hydroServo.write(10);
      delay(1000);
      hydroServo.write(90);       // Hydro door closed

      overflowServo.write(160);   // Overflow door open
      break;
  }
}
