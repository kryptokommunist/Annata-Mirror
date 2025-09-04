#include <Adafruit_NeoPixel.h>
#include <Wire.h>
#include <Adafruit_VL53L0X.h>
#include <esp_task_wdt.h>
#include "AiEsp32RotaryEncoder.h"

// Function prototype for ISR
void IRAM_ATTR readEncoderISR();

// Pin and LED strip configuration
#define LED_PIN 16        // ESP32 pin connected to WS2812B
#define NUM_LEDS 630      // Number of LEDs in the strip
#define MIRROR_MIDDLE 313 // Middle point for left/right LED split
#define MAX_BRIGHTNESS 60  // Maximum brightness value
#define ROTARY_BOUNDARY 700
#define MODE_RESET_TIMEOUT 180000 // 3 minutes in milliseconds

// Sensor pins and configuration
#define SENSOR1_XSHUT 19  // XSHUT pin for sensor 1
#define SENSOR2_XSHUT 18  // XSHUT pin for sensor 2
#define MIN_VALID_DIST 70  // Minimum valid distance (mm)
#define MIN_ACTIVE_DIST 40
#define MAX_VALID_DIST 240
#define MAX_ACTIVE_DIST (MAX_VALID_DIST + 200)

// Pulse animation settings
#define PULSE_STEPS 256
#define PULSE_STEP_SIZE 5

// Smoothing filter constant
#define FILTER_ALPHA 0.8

// Flowing Stripes settings
#define MAX_STRIPES 15
#define MIN_STRIPE_WIDTH 3
#define MAX_STRIPE_WIDTH 12
#define MIN_GAP_BETWEEN_STRIPES 30
#define MAX_GAP_BETWEEN_STRIPES 80

Adafruit_NeoPixel strip(NUM_LEDS, LED_PIN, NEO_GRB + NEO_KHZ800);
Adafruit_VL53L0X sensor1 = Adafruit_VL53L0X();
Adafruit_VL53L0X sensor2 = Adafruit_VL53L0X();

bool sensor1_active = false;
bool sensor2_active = false;
float smooth_distance1 = 0.0;
float smooth_distance2 = 0.0;

bool pulsing = false;
int pulse_step = 0;
int pulse_count = 0;
unsigned long last_pulse_time = 0;
int pulseDelay = 5; // Variable for pulse speed (milliseconds), default 5ms

// Rotary Encoder
#define ROTARY_ENCODER_A_PIN 32
#define ROTARY_ENCODER_B_PIN 21
#define ROTARY_ENCODER_BUTTON_PIN 25
#define ROTARY_ENCODER_VCC_PIN -1
#define ROTARY_ENCODER_STEPS 4

AiEsp32RotaryEncoder rotaryEncoder = AiEsp32RotaryEncoder(ROTARY_ENCODER_A_PIN, ROTARY_ENCODER_B_PIN, ROTARY_ENCODER_BUTTON_PIN, ROTARY_ENCODER_VCC_PIN, ROTARY_ENCODER_STEPS);

// Flowing Stripes variables
int numStripes = 10;
int stripeSpeed = 5;
int LEFT_SPAWN_CHANCE = 7;
int RIGHT_SPAWN_CHANCE = 7;
int leftStripePositions[MAX_STRIPES];
int rightStripePositions[MAX_STRIPES];
bool leftStripeActive[MAX_STRIPES];
bool rightStripeActive[MAX_STRIPES];
uint32_t leftStripeColors[MAX_STRIPES];
uint32_t rightStripeColors[MAX_STRIPES];
int leftStripeWidths[MAX_STRIPES];
int rightStripeWidths[MAX_STRIPES];
unsigned long previousMillisFlowingStripes = 0;

// Rainbow mode variables
unsigned long previousMillisRainbow = 0;
int rainbow_firstPixelHue = 0;

// Modes
enum Modes {DistanceFadePrimary, FlowingStripes, Rainbow, Animation};
Modes mode = DistanceFadePrimary;
Modes prevMode = Animation;

// Global variable for last button press or encoder rotation time
static unsigned long lastTimePressed = 0;
static unsigned long lastModeReset = 0; // Track when mode was last reset

void setup() {
  Serial.begin(115200);
  Serial.setDebugOutput(true);
  strip.begin();

  Wire.begin(4, 5);
  Wire.setClock(400000);
  pinMode(SENSOR1_XSHUT, OUTPUT);
  pinMode(SENSOR2_XSHUT, OUTPUT);

  digitalWrite(SENSOR1_XSHUT, LOW);
  digitalWrite(SENSOR2_XSHUT, LOW);
  delay(10);

  digitalWrite(SENSOR1_XSHUT, HIGH);
  delay(50);
  if (sensor1.begin(0x30)) {
    Serial.println("Sensor 1 ready at 0x30");
    sensor1_active = true;
    sensor1.setMeasurementTimingBudgetMicroSeconds(20000);
  } else {
    Serial.println("Sensor 1 not found");
  }

  digitalWrite(SENSOR2_XSHUT, HIGH);
  delay(50);
  if (sensor2.begin(0x31)) {
    Serial.println("Sensor 2 ready at 0x31");
    sensor2_active = true;
    sensor2.setMeasurementTimingBudgetMicroSeconds(20000);
  } else {
    Serial.println("Sensor 2 not found");
  }

  esp_task_wdt_init(5, true);
  esp_task_wdt_add(NULL);

  rotaryEncoder.begin();
  rotaryEncoder.setup(readEncoderISR);
  rotaryEncoder.setBoundaries(0, ROTARY_BOUNDARY, false);
  rotaryEncoder.setAcceleration(250);

  initStripeProperties();
  
  // Initialize timing variables
  lastTimePressed = millis();
  lastModeReset = millis();
}

void loop() {
  rotary_loop();
  esp_task_wdt_reset();

  // Check for mode or pulse delay reset after 3 minutes of no button/encoder input
  if (millis() - lastTimePressed >= MODE_RESET_TIMEOUT) {
    // Only reset once per timeout period to prevent rapid resets
    if (millis() - lastModeReset >= MODE_RESET_TIMEOUT) {
      if (mode != DistanceFadePrimary) {
        Serial.println("Reset to DistanceFadePrimary due to 3-minute inactivity");
        mode = DistanceFadePrimary;
        prevMode = Animation; // Force mode initialization
        // Reset pulse state properly to avoid race conditions
        pulsing = false;
        pulse_step = 0;
        pulse_count = 0;
        strip.clear();
        strip.show();
        lastModeReset = millis();
      }
      // Reset pulse delay in DistanceFadePrimary
      if (pulseDelay != 5) {
        pulseDelay = 5; // Reset pulse delay to 5ms
        Serial.println("Pulse delay reset to 5ms in DistanceFadePrimary");
      }
    }
  }

  VL53L0X_RangingMeasurementData_t measure1, measure2;
  int dist1 = -1, dist2 = -1;

  if (sensor1_active) {
    unsigned long start_time = millis();
    sensor1.rangingTest(&measure1, false);
    if (millis() - start_time > 30) {
      Serial.println("Sensor 1 timeout");
      sensor1_active = false; // Mark sensor as inactive on timeout
    } else {
      dist1 = (measure1.RangeStatus != 4) ? measure1.RangeMilliMeter : -1;
    }
  }

  if (sensor2_active) {
    unsigned long start_time = millis();
    sensor2.rangingTest(&measure2, false);
    if (millis() - start_time > 30) {
      Serial.println("Sensor 2 timeout");
      sensor2_active = false; // Mark sensor as inactive on timeout
    } else {
      dist2 = (measure2.RangeStatus != 4) ? measure2.RangeMilliMeter : -1;
    }
  }

  smooth_distance1 = filter_distance(smooth_distance1, dist1);
  smooth_distance2 = filter_distance(smooth_distance2, dist2);

  // Handle mode transitions and animations
  switch (mode) {
    case DistanceFadePrimary:
      if (prevMode != DistanceFadePrimary) {
        prevMode = DistanceFadePrimary;
        pulseDelay = 5; // Ensure default pulse delay on mode entry
        pulsing = false; // Start in non-pulsing state to avoid race condition
        pulse_step = 0;
        pulse_count = 0;
        strip.clear();
        strip.show();
        Serial.println("Entered DistanceFadePrimary, pulse delay set to 5ms");
      }
      
      // Check if we should start pulsing
      if (!pulsing && !is_valid_distance(smooth_distance1) && !is_valid_distance(smooth_distance2)) {
        pulsing = true;
        pulse_step = 0;
        pulse_count = 0;
        last_pulse_time = millis();
        Serial.println("Starting pulse animation - no valid distance detected");
      }
      
      // Handle current state
      if (pulsing) {
        update_pulse_animation();
      } else {
        distance_fade_primary();
      }
      break;
      
    case FlowingStripes:
      if (prevMode != FlowingStripes) {
        prevMode = FlowingStripes;
        initStripeProperties();
        pulsing = false; // Don't start with pulse animation
        pulse_step = 0;
        pulse_count = 0;
        strip.clear();
        strip.show();
        Serial.println("Entered FlowingStripes mode");
      }
      flowingStripes();
      break;
      
    case Rainbow:
      if (prevMode != Rainbow) {
        prevMode = Rainbow;
        pulsing = false; // Don't start with pulse animation
        pulse_step = 0;
        pulse_count = 0;
        strip.clear();
        strip.show();
        Serial.println("Entered Rainbow mode");
      }
      rainbow();
      break;
      
    case Animation:
      if (prevMode != Animation) {
        prevMode = Animation;
        pulsing = false; // Don't start with pulse animation
        pulse_step = 0;
        pulse_count = 0;
        strip.clear();
        strip.show();
        Serial.println("Entered Animation mode");
      }
      theaterChaseRainbow(rotaryEncoder.readEncoder());
      break;
  }
}

float filter_distance(float smoothed, int raw) {
  if (raw == -1) {
    return smoothed;
  } else if (raw < MIN_ACTIVE_DIST || raw > MAX_ACTIVE_DIST) {
    return -2;
  }
  
  raw = constrain(raw, MIN_VALID_DIST, MAX_VALID_DIST);
  
  // More aggressive outlier rejection to prevent jumpy data from causing strobing
  if (abs(smoothed - raw) > 150 && smoothed != 0.0) {
    // If the change is too large, use a more conservative approach
    return smoothed * 0.95 + raw * 0.05; // Very slow adaptation
  }
  
  // Normal filtering with more smoothing for stability
  return FILTER_ALPHA * raw + (1.0 - FILTER_ALPHA) * smoothed;
}

bool is_valid_distance(float distance) {
  // Handle edge cases that could cause race conditions
  if (distance < 0 || isnan(distance) || isinf(distance)) {
    return false;
  }
  int d = (int)distance;
  return d >= MIN_VALID_DIST && d <= MAX_VALID_DIST;
}

void distance_fade_primary() {
  static float last_left_brightness = -1, last_right_brightness = -1;
  static unsigned long last_update_time = 0;
  static unsigned long last_valid_distance_time = 0;
  int distance = MAX_VALID_DIST;
  int primary = smooth_distance1;
  int secondary = smooth_distance2;

  // Use the first valid distance we find
  if (is_valid_distance(primary)) {
    distance = primary;
  } else if (is_valid_distance(secondary)) {
    distance = secondary;
  }

  int mapped_dist = map(distance, MIN_VALID_DIST, MAX_VALID_DIST, -100, 100);

  float left_brightness = (mapped_dist + 100) / 200.0 * MAX_BRIGHTNESS;
  float right_brightness = (-mapped_dist + 100) / 200.0 * MAX_BRIGHTNESS;

  // Ensure brightness values are within valid range
  left_brightness = constrain(left_brightness, 0, MAX_BRIGHTNESS);
  right_brightness = constrain(right_brightness, 0, MAX_BRIGHTNESS);

  // Add minimum update interval to prevent strobing
  if (millis() - last_update_time < 30) return; // Increased to 30ms between updates

  // Only update if there's a significant change or if we haven't updated recently
  bool should_update = false;
  if (abs(left_brightness - last_left_brightness) > 2 || abs(right_brightness - last_right_brightness) > 2) {
    should_update = true;
  } else if (millis() - last_update_time > 100) { // Force update every 100ms
    should_update = true;
  }

  if (should_update) {
    for (int i = 0; i < MIRROR_MIDDLE; i++) {
      strip.setPixelColor(i,
                          left_brightness * 255.0 / MAX_BRIGHTNESS, // Red
                          left_brightness * 235.0 / MAX_BRIGHTNESS, // Green (increased from 215)
                          left_brightness * 30.0 / MAX_BRIGHTNESS); // Blue (reduced from 50)
    }
    for (int i = MIRROR_MIDDLE; i < NUM_LEDS; i++) {
      strip.setPixelColor(i,
                          right_brightness * 255.0 / MAX_BRIGHTNESS, // Red
                          right_brightness * 235.0 / MAX_BRIGHTNESS, // Green (increased from 215)
                          right_brightness * 30.0 / MAX_BRIGHTNESS); // Blue (reduced from 50)
    }
    strip.show();
    last_left_brightness = left_brightness;
    last_right_brightness = right_brightness;
    last_update_time = millis();
  }
}

void update_pulse_animation() {
  if (millis() - last_pulse_time < pulseDelay) return;
  last_pulse_time = millis();

  float brightness = 0;
  if (pulse_step < PULSE_STEPS / 2) {
    brightness = (float) pulse_step / (PULSE_STEPS / 2) * MAX_BRIGHTNESS;
  } else {
    brightness = (float)(PULSE_STEPS - pulse_step) / (PULSE_STEPS / 2) * MAX_BRIGHTNESS;
  }

  int mapped_dist = map(brightness, 0, MAX_BRIGHTNESS, -100, 100);

  float left_brightness = (mapped_dist + 100) / 200.0 * MAX_BRIGHTNESS;
  float right_brightness = (-mapped_dist + 100) / 200.0 * MAX_BRIGHTNESS;

  // Ensure brightness values are within valid range
  left_brightness = constrain(left_brightness, 0, MAX_BRIGHTNESS);
  right_brightness = constrain(right_brightness, 0, MAX_BRIGHTNESS);

  for (int i = 0; i < MIRROR_MIDDLE; i++) {
    strip.setPixelColor(i,
                        left_brightness * 255.0 / MAX_BRIGHTNESS,
                        left_brightness * 235.0 / MAX_BRIGHTNESS, // Green (increased from 215)
                        left_brightness * 30.0 / MAX_BRIGHTNESS); // Blue (reduced from 50)
  }
  for (int i = MIRROR_MIDDLE; i < NUM_LEDS; i++) {
    strip.setPixelColor(i,
                        right_brightness * 255.0 / MAX_BRIGHTNESS,
                        right_brightness * 235.0 / MAX_BRIGHTNESS, // Green (increased from 215)
                        right_brightness * 30.0 / MAX_BRIGHTNESS); // Blue (reduced from 50)
  }
  strip.show();

  pulse_step += PULSE_STEP_SIZE;
  if (pulse_step >= PULSE_STEPS) {
    pulse_step = 0;
    pulse_count++;
    if (pulse_count >= 1) {
      pulsing = false;
      strip.clear();
      strip.show();
      Serial.println("Pulse animation completed");
    }
  }
}

void initStripeProperties() {
  for (int i = 0; i < MAX_STRIPES; i++) {
    leftStripeColors[i] = strip.Color(random(256), random(256), random(256));
    leftStripeWidths[i] = random(MIN_STRIPE_WIDTH, MAX_STRIPE_WIDTH + 1);
    leftStripePositions[i] = -leftStripeWidths[i];
    leftStripeActive[i] = false;

    rightStripeColors[i] = strip.Color(random(256), random(256), random(256));
    rightStripeWidths[i] = random(MIN_STRIPE_WIDTH, MAX_STRIPE_WIDTH + 1);
    rightStripePositions[i] = MIRROR_MIDDLE;
    rightStripeActive[i] = false;
  }
}

int getMirroredPixel(int pixel, bool leftSide) {
  if (leftSide) {
    return pixel;
  } else {
    return NUM_LEDS - 1 - pixel;
  }
}

void flowingStripes() {
  unsigned long currentMillis = millis();
  if (currentMillis - previousMillisFlowingStripes >= stripeSpeed) {
    previousMillisFlowingStripes = currentMillis;

    strip.clear();

    // Update and draw active stripes for left side (moving downward)
    for (int i = 0; i < MAX_STRIPES; i++) {
      if (leftStripeActive[i]) {
        for (int j = 0; j < leftStripeWidths[i]; j++) {
          int pixelIndex = leftStripePositions[i] + j;
          if (pixelIndex >= 0 && pixelIndex < MIRROR_MIDDLE) {
            strip.setPixelColor(getMirroredPixel(pixelIndex, true), leftStripeColors[i]);
          }
        }
        leftStripePositions[i]++;
        if (leftStripePositions[i] >= MIRROR_MIDDLE) {
          leftStripeActive[i] = false;
        }
      }
    }

    // Update and draw active stripes for right side (moving upward)
    for (int i = 0; i < MAX_STRIPES; i++) {
      if (rightStripeActive[i]) {
        for (int j = 0; j < rightStripeWidths[i]; j++) {
          int pixelIndex = rightStripePositions[i] - j;
          if (pixelIndex >= 0 && pixelIndex < MIRROR_MIDDLE) {
            strip.setPixelColor(getMirroredPixel(pixelIndex, false), rightStripeColors[i]);
          }
        }
        rightStripePositions[i]--;
        if (rightStripePositions[i] < 0) {
          rightStripeActive[i] = false;
        }
      }
    }

    // Spawn new stripes on the left side
    for (int i = 0; i < MAX_STRIPES; i++) {
      if (!leftStripeActive[i] && random(100) < LEFT_SPAWN_CHANCE) {
        leftStripeActive[i] = true;
        leftStripePositions[i] = -leftStripeWidths[i] - random(MIN_GAP_BETWEEN_STRIPES, MAX_GAP_BETWEEN_STRIPES);
        leftStripeColors[i] = strip.Color(random(256), random(256), random(256));
        leftStripeWidths[i] = random(MIN_STRIPE_WIDTH, MAX_STRIPE_WIDTH + 1);
      }
    }

    // Spawn new stripes on the right side
    for (int i = 0; i < MAX_STRIPES; i++) {
      if (!rightStripeActive[i] && random(100) < RIGHT_SPAWN_CHANCE) {
        rightStripeActive[i] = true;
        rightStripePositions[i] = MIRROR_MIDDLE + random(MIN_GAP_BETWEEN_STRIPES, MAX_GAP_BETWEEN_STRIPES);
        rightStripeColors[i] = strip.Color(random(256), random(256), random(256));
        rightStripeWidths[i] = random(MIN_STRIPE_WIDTH, MAX_STRIPE_WIDTH + 1);
      }
    }

    strip.show();

    if (rotaryEncoder.encoderChanged()) {
      int value = rotaryEncoder.readEncoder();
      stripeSpeed = map(value, 0, ROTARY_BOUNDARY, 20, 1);
      Serial.print("FlowingStripes speed: ");
      Serial.println(stripeSpeed);
    }
  }
}

void rainbow() {
  unsigned long currentMillis = millis();
  int rainbowDelay = map(rotaryEncoder.readEncoder(), 0, ROTARY_BOUNDARY, 50, 5);
  
  if (currentMillis - previousMillisRainbow >= rainbowDelay) {
    previousMillisRainbow = currentMillis;

    strip.clear();
    for (int i = 0; i < NUM_LEDS; i++) {
      int hue = rainbow_firstPixelHue + (i * 65536L / NUM_LEDS);
      uint32_t color = strip.gamma32(strip.ColorHSV(hue));
      strip.setPixelColor(i, color);
    }
    strip.show();
    
    rainbow_firstPixelHue += 65536 / 90;
    if (rainbow_firstPixelHue >= 65536) {
      rainbow_firstPixelHue -= 65536;
    }
  }

  if (rotaryEncoder.encoderChanged()) {
    Serial.print("Rainbow speed: ");
    Serial.println(rainbowDelay);
  }
}

void theaterChaseRainbow(int wait) {
  unsigned long currentMillis = millis();
  static int a = 0, b = 0;
  
  if (currentMillis - previousMillisRainbow >= wait) {
    previousMillisRainbow = currentMillis;

    if (b >= 3) {
      b = 0;
      a++;
      if (a >= 30) {
        a = 0;
      }
    }

    strip.clear();
    for (int c = b; c < strip.numPixels(); c += 3) {
      int hue = rainbow_firstPixelHue + c * 65536L / strip.numPixels();
      uint32_t color = strip.gamma32(strip.ColorHSV(hue));
      strip.setPixelColor(c, color);
    }
    strip.show();

    rainbow_firstPixelHue += 65536 / 90;
    b++;
  }
}

void rotary_onButtonClick() {
  if (millis() - lastTimePressed < 500) {
    return;
  }
  lastTimePressed = millis();
  Serial.print("Button pressed at ");
  Serial.print(millis());
  Serial.println(" milliseconds after restart");

  // Cycle to the next mode
  mode = Modes(mode + 1);
  if (mode > Animation) {
    mode = DistanceFadePrimary;
  }

  // Reset all animation states to prevent race conditions
  pulsing = false;
  pulse_step = 0;
  pulse_count = 0;
  rainbow_firstPixelHue = 0;
  
  // Clear the strip immediately to prevent visual artifacts
  strip.clear();
  strip.show();
  
  if (mode == DistanceFadePrimary) {
    pulseDelay = 5; // Reset pulse delay on manual entry to DistanceFadePrimary
    Serial.println("Pulse delay set to 5ms on manual entry to DistanceFadePrimary");
  }

  Serial.print("Mode switched to: ");
  switch (mode) {
    case DistanceFadePrimary: Serial.println("DistanceFadePrimary"); break;
    case FlowingStripes: Serial.println("FlowingStripes"); break;
    case Rainbow: Serial.println("Rainbow"); break;
    case Animation: Serial.println("Animation"); break;
  }
}

void rotary_loop() {
  if (rotaryEncoder.encoderChanged()) {
    lastTimePressed = millis(); // Update last interaction time on encoder rotation
    int value = rotaryEncoder.readEncoder();
    Serial.print("Encoder value: ");
    Serial.println(value);

    // Update mode-specific parameters based on encoder value
    if (mode == DistanceFadePrimary) {
      pulseDelay = map(value, 0, ROTARY_BOUNDARY, 20, 1); // Map to 1ms (fast) to 20ms (slow)
      Serial.print("Pulse speed (delay ms): ");
      Serial.println(pulseDelay);
    } else if (mode == FlowingStripes) {
      stripeSpeed = map(value, 0, ROTARY_BOUNDARY, 20, 1);
      Serial.print("FlowingStripes speed: ");
      Serial.println(stripeSpeed);
    } else if (mode == Rainbow) {
      int rainbowDelay = map(value, 0, ROTARY_BOUNDARY, 50, 5);
      Serial.print("Rainbow speed: ");
      Serial.println(rainbowDelay);
    }
  }
  if (rotaryEncoder.isEncoderButtonClicked()) {
    rotary_onButtonClick();
  }
}

void IRAM_ATTR readEncoderISR() {
  rotaryEncoder.readEncoder_ISR();
}
