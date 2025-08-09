#include <Arduino.h>
#include <sparkmotor.h>
#include <NewPing.h>
#include <Adafruit_NeoPixel.h>
#ifdef _AVR_
#include <avr/power.e> // Required for 16 MHz Adafruit Trinket
#endif

// Which pin on the Arduino is connected to the NeoPixels?
#define PIN 2

// How many NeoPixels are attached to the Arduino?
#define NUMPIXELS 1 // Using a more popular ring size for the example

// When setting up the NeoPixel library, we tell it how many pixels,
// and which pin to use to send signals. Note that for older NeoPixel
// strips you might need to change the third parameter -- see the
// strandtest example for more information on possible values.
Adafruit_NeoPixel pixels(NUMPIXELS, PIN, NEO_GRB + NEO_KHZ800);

#define DELAYVAL 20 // Time (in milliseconds) to pause between color steps

#define TRIGGER_PIN 18   // Arduino pin tied to trigger pin on the ultrasonic sensor.
#define ECHO_PIN 18      // Arduino pin tied to echo pin on the ultrasonic sensor.
#define MAX_DISTANCE 200 // Maximum distance we want to ping for (in centimeters). Maximum sensor distance is rated at 400-500cm.

#define TRIGGER_PIN_R 4 // Arduino pin tied to trigger pin on the ultrasonic sensor.
#define ECHO_PIN_R 4    // Arduino pin tied to echo pin on the ultrasonic sensor.

#define TRIGGER_PIN_L 19 // Arduino pin tied to trigger pin on the ultrasonic sensor.
#define ECHO_PIN_L 19    // Arduino pin tied to echo pin on the ultrasonic sensor.

NewPing sonar(TRIGGER_PIN, ECHO_PIN, MAX_DISTANCE);      // NewPing setup of pins and maximum distance.
NewPing sonarL(TRIGGER_PIN_L, ECHO_PIN_L, MAX_DISTANCE); // NewPing setup of pins and maximum distance.
NewPing sonarR(TRIGGER_PIN_R, ECHO_PIN_R, MAX_DISTANCE); // NewPing setup of pins and maximum distance.
float error = 0, PID_output = 0, integral = 0, derivative = 0, previous_errors = 0, present_position = 0;
int pathlength;
int readpath;
char path[99];
int totall;
char ruls = 0;
uint32_t last_time = 0;
void sw();
void turnleft();
void turnright();
void choosepath();
void shortestpath();
void condition();
void PID();
void shortpath();
uint32_t wheel(byte wheelPos);
void setup()
{
  MotorSetup();         // Initialize motor pins
  Serial.begin(115200); // Start serial communication for debugging
#if defined(_AVR_ATtiny85_) && (F_CPU == 16000000)
  clock_prescale_set(clock_div_1);
#endif
  if (digitalRead(0) == HIGH) // Wait for the button to be pressed
  {
    for (int i = 0; i < NUMPIXELS; i++)
    {
      pixels.setPixelColor(i, wheel((i * 256 / NUMPIXELS) + 256)); // 128 = pure-ish green
    }
    pixels.show(); // Send the updated pixel colors to the hardware.
    sw();
    last_time = millis();
    while (millis() - last_time < 12000)
    {
      pixels.begin();                 // INITIALIZE NeoPixel strip object (REQUIRED)
      pixels.show();                  // Show all pixels set to 'off'
      int fontdist = sonar.ping_cm(); // Get distance from the front sensor
      int leftdist = sonarL.ping_cm();
      int rightdist = sonarR.ping_cm();

      // Calculate error (distance from the target of 9 cm)
      error = rightdist - 4.0;
      Serial.print("error: ");
      Serial.println(error);
      // Proportional and Derivative Constants (tunable)
      float kp = 4.0; // Proportional gain
      float kd = 5.0; // Derivative gain

      // Derivative term (difference between the current and previous error)
      derivative = error - previous_errors;

      // Compute PD output
      PID_output = (kp * error) + (kd * derivative);
      Serial.print(" PID_output: ");
      Serial.println(PID_output);
      // Apply motor control based on the PD output
      Motor(50 + PID_output, 50 - PID_output); // Adjust motor speeds for left/right turning

      // Store the current error for the next iteration
      previous_errors = error;

      // Sensor condition checks
      if (rightdist > 15)
      {
        Motor(60, 60);
        delay(550);
        Motor(0, 0);
        delay(100);
        rightdist = sonarR.ping_cm();

        if (rightdist > 15)
        {
          turnright();
          ruls = 'r';
          // break;
        }
      }
      // if (leftdist > 20)
      // {
      //   Motor(60, 60);
      //   delay(550);
      //   Motor(0, 0);
      //   delay(100);
      //   leftdist = sonarL.ping_cm();

      //   if (leftdist > 15)
      //   {
      //     turnleft();
      //     ruls = 'l';
      //     break;
      //   }
      // }

      else if (fontdist < 4 && fontdist > 0)
      {
        fontdist = sonar.ping_cm();
        leftdist = sonarL.ping_cm();

        if (leftdist > 0 && leftdist < 10)
        {
          Motor(-60, 60);
          delay(700);
          Motor(0, 0);
          delay(100);
          ruls = 'u'; // Set rule for U-turn
          // break;
        }
        else
        {
          Motor(-60, 60);
          delay(350);
          Motor(0, 0);
          delay(100);
          ruls = 'l'; // Set rule for U-turn
          // break;
        }
      }
      // else if (fontdist < 3 && fontdist > 0)
      // {
      //   fontdist = sonar.ping_cm();
      //   rightdist = sonarR.ping_cm();

      //   if (rightdist > 0 && rightdist < 10)
      //   {
      //     Motor(60, -60);
      //     delay(750);
      //     Motor(0, 0);
      //     delay(100);
      //     ruls = 'u'; // Set rule for U-turn
      //     break;
      //   }
      //   else
      //   {
      //     Motor(60, -60);
      //     delay(400);
      //     Motor(0, 0);
      //     delay(100);
      //     ruls = 'r'; // Set rule for U-turn
      //     break;
      //   }
      // }
    }
  }

  // sw(); // Initialize the switch
}

void loop()
{
  // for (int j = 0; j < 256; j++)
  // {
  // For each pixel in the strip, set a new color
  for (int i = 0; i < NUMPIXELS; i++)
  {
    pixels.setPixelColor(i, wheel((i * 256 / NUMPIXELS) + 200)); // 128 = pure-ish green
  }
  pixels.show(); // Send the updated pixel colors to the hardware.
  // delay(DELAYVAL); // Pause for a moment before the next color step
  // }

  PID(); // Call the PID function to control the motors based on sensor readings
  // sw(); // Wait for the button to be pressed
  // condition();
  //   int leftdist = sonarL.ping_cm();
  //   int rightdist = sonarR.ping_cm();

  //     // Calculate error (distance from the target of 9 cm)
  //     error = rightdist - leftdist;
  // Serial.print("error: ");
  //   Serial.println(error);
  //     // Proportional and Derivative Constants (tunable)
  //     float kp = 3.0; // Proportional gain
  //     float kd = 1.0; // Derivative gain

  //     // Derivative term (difference between the current and previous error)
  //     derivative = error - previous_errors;

  //     // Compute PD output
  //     PID_output = (kp * error) + (kd * derivative);
  // Serial.print(" PID_output: ");
  //   Serial.println(PID_output);
  //     // Apply motor control based on the PD output
  //     Motor(50 + PID_output, 50 - PID_output); // Adjust motor speeds for left/right turning

  //     // Store the current error for the next iteration
  //     previous_errors = error;
  //   delay(50);
  // Serial.print("Ping: ");
  // Serial.print(sonar.ping_cm()); // Send ping, get distance in cm and print result (0 = outside set distance range)
  // Serial.println("cm");
  // Move motors forward at speed 50
  // Motor(50, 50);
  // delay(1000); // Run for 1 second

  // Stop motors
  // Motor(0, 0);
  // delay(1000); // Wait for a second before next action
}

void shortestpath()
{
  while (true)
  {

    int fontdist = sonar.ping_cm(); // Get distance from the front sensor
    int leftdist = sonarL.ping_cm();
    int rightdist = sonarR.ping_cm();

    // Calculate error (distance from the target of 9 cm)
    error = rightdist - leftdist;
    Serial.print("error: ");
    Serial.println(error);
    // Proportional and Derivative Constants (tunable)
    float kp = 3.0; // Proportional gain
    float kd = 1.0; // Derivative gain

    // Derivative term (difference between the current and previous error)
    derivative = error - previous_errors;

    // Compute PD output
    PID_output = (kp * error) + (kd * derivative);
    Serial.print(" PID_output: ");
    Serial.println(PID_output);
    // Apply motor control based on the PD output
    Motor(50 + PID_output, 50 - PID_output); // Adjust motor speeds for left/right turning

    // Store the current error for the next iteration
    previous_errors = error;
    delay(50);

    // Sensor condition checks
    if (rightdist > 15 || leftdist > 15)
    {
      Motor(60, 60);
      delay(500);
    }
    else if (fontdist < 10)
    {
      Motor(0, 0);
      delay(100);
      ruls = 'u'; // Set rule for U-turn
      break;
    }

    fontdist = sonar.ping_cm();
    leftdist = sonarL.ping_cm();
    rightdist = sonarR.ping_cm();

    if (rightdist > 10)
    {
      ruls = 'r';
      break;
    }
    else if (leftdist > 10)
    {
      ruls = 'l';
      break;
    }
  }
  switch (ruls)
  {
  case 'l':
    turnleft();
    break;
  case 'r':
    turnright();
    break;
  }
  choosepath();
  shortestpath();
}

void choosepath() // to get rid of the effect of “path[]==0” in the record
{
  if (path[readpath] == 'F')
  {
    Motor(0, 0);
    delay(10);
    sw();
  }
  else if (path[readpath] == 'R')
  {
    turnright();
  }
  else if (path[readpath] == 'S')
  {
    Motor(0, 0);
    delay(10);
  }
  else if (path[readpath] == 'L')
  {
    turnleft();
  }
  else if (path[readpath] == 'U')
  {
    turnright();
  }

  else if (path[readpath] == 'O')
  {
    readpath++;
    choosepath();
  }
  readpath++;
  shortestpath();
}
void shortpath() // calculate the shortest path
{
  // because (..F) is the last and there is no U recorderd before F
  int x = (pathlength - 2);

  while (x > 0)
  {
    if (path[x] == 'U')
    {
      if (path[x - 1] == 'L' && path[x + 1] == 'L')
      {
        path[x - 1] = 'S';
        path[x] = 'O';
        path[x + 1] = 'O';
      }
      else if (path[x - 1] == 'L' && path[x + 1] == 'S')
      {
        path[x - 1] = 'R';
        path[x] = 'O';
        path[x + 1] = 'O';
      }
      else if (path[x - 1] == 'R' && path[x + 1] == 'R')
      {
        path[x - 1] = 'S';
        path[x] = 'O';
        path[x + 1] = 'O';
      }
      else if (path[x - 1] == 'R' && path[x + 1] == 'S')
      {
        path[x - 1] = 'L';
        path[x] = 'O';
        path[x + 1] = 'O';
      }
      else if (path[x - 1] == 'S' && path[x + 1] == 'L')
      {
        path[x - 1] = 'R';
        path[x] = 'O';
        path[x + 1] = 'O';
      }
      else if (path[x - 1] == 'S' && path[x + 1] == 'R')
      {
        path[x - 1] = 'L';
        path[x] = 'O';
        path[x + 1] = 'O';
      }
      else if (path[x - 1] == 'L' && path[x + 1] == 'R')
      {
        path[x - 1] = 'U';
        path[x] = 'O';
        path[x + 1] = 'O';
      }
      else if (path[x - 1] == 'R' && path[x + 1] == 'L')
      {
        path[x - 1] = 'U';
        path[x] = 'O';
        path[x + 1] = 'O';
      }
      else if (path[x - 1] == 'S' && path[x + 1] == 'S')
      {
        path[x - 1] = 'U';
        path[x] = 'O';
        path[x + 1] = 'O';
      }
      //---------------------------------------
      x--;
    }
    else
    {
      x--;
    }
  }
}
void turnright()
{
  Motor(55, -55);
  delay(350);
  Motor(0, 0);
  delay(1);
}
void turnleft()
{
  Motor(-55, 55);
  delay(350);
  Motor(0, 0);
  delay(1);
}

void PID()
{
  while (true)
  {
    int fontdist = sonar.ping_cm(); // Get distance from the front sensor
    int leftdist = sonarL.ping_cm();
    int rightdist = sonarR.ping_cm();

    // Calculate error (distance from the target of 9 cm)
    error = leftdist - 4.0;
    Serial.print("error: ");
    Serial.println(error);
    // Proportional and Derivative Constants (tunable)
    float kp = 4.0; // Proportional gain
    float kd = 5.0; // Derivative gain

    // Derivative term (difference between the current and previous error)
    derivative = error - previous_errors;

    // Compute PD output
    PID_output = (kp * error) + (kd * derivative);
    Serial.print(" PID_output: ");
    Serial.println(PID_output);
    // Apply motor control based on the PD output
    Motor(50 - PID_output, 50 + PID_output); // Adjust motor speeds for left/right turning

    // Store the current error for the next iteration
    previous_errors = error;

    // Sensor condition checks
    // if (rightdist > 15)
    // {
    //   Motor(60, 60);
    //   delay(550);
    //   Motor(0, 0);
    //   delay(100);
    //   rightdist = sonarR.ping_cm();

    //   if (rightdist > 15)
    //   {
    //     turnright();
    //     ruls = 'r';
    //     break;
    //   }
    // }
    if (leftdist > 20)
    {
      Motor(60, 60);
      delay(550);
      Motor(0, 0);
      delay(100);
      leftdist = sonarL.ping_cm();

      if (leftdist > 15)
      {
        turnleft();
        ruls = 'l';
        break;
      }
    }

    // else if (fontdist < 4 && fontdist > 0)
    // {
    //   fontdist = sonar.ping_cm();
    //   leftdist = sonarL.ping_cm();

    //   if (leftdist > 0 && leftdist < 10)
    //   {
    //     Motor(-60, 60);
    //     delay(700);
    //     Motor(0, 0);
    //     delay(100);
    //     ruls = 'u'; // Set rule for U-turn
    //     break;
    //   }
    //   else
    //   {
    //     Motor(-60, 60);
    //     delay(350);
    //     Motor(0, 0);
    //     delay(100);
    //     ruls = 'l'; // Set rule for U-turn
    //     break;
    //   }
    // }
    else if (fontdist < 3 && fontdist > 0)
    {
      fontdist = sonar.ping_cm();
      rightdist = sonarR.ping_cm();

      if (rightdist > 0 && rightdist < 10)
      {
        Motor(60, -60);
        delay(750);
        Motor(0, 0);
        delay(100);
        ruls = 'u'; // Set rule for U-turn
        break;
      }
      else
      {
        Motor(60, -60);
        delay(400);
        Motor(0, 0);
        delay(100);
        ruls = 'r'; // Set rule for U-turn
        break;
      }
    }
  }
}

void condition()
{
  PID();
  // Move forward
  Motor(50, 50);
  delay(120);
  Motor(0, 0);
  delay(1);

  switch (ruls)
  {
  case 'u':
    turnleft();
    path[pathlength++] = 'U';
    break;
  case 'l':
    turnleft();
    break;
  case 'r':
    // turnright();
    break;
  }
  if (totall > 6)
  {
    Motor(0, 0);
    path[pathlength++] = 'F'; // Save forward
    shortpath();
    for (int i = 0; i < 30; i++)
    {
      digitalWrite(2, HIGH); // Turn on the built-in LED
      delay(1000);           // Wait for 100 milliseconds
      digitalWrite(2, LOW);  // Turn off the built-in LED
      delay(100);            // Wait for 100 milliseconds
    }
    sw();
    shortestpath();
  }

  else
  {
    if (ruls == 'l')
    {
      turnleft();
      path[pathlength++] = 'L'; // Save left turn
    }
    else if (ruls == 't') ///////// +
    {
      turnleft();
      path[pathlength++] = 'L'; // Save left turn
    }
    else if (ruls == 'r')
    {
      path[pathlength++] = 'S'; // Save straight
    }
  }
}

void sw()
{
  // Wait for the button to be pressed
  while (digitalRead(0) == LOW)
  {
    delay(10); // Small delay to reduce CPU load
  }

  // Debounce delay to register the button press
  delay(50);

  // Wait for the button to be released
  while (digitalRead(0) == HIGH)
  {
    delay(10); // Small delay to reduce CPU load
  }

  // Final debounce delay to ensure clean button release
  delay(50);
}

// void loop()
// {
//   // Loop through 256 steps of the color wheel to get a smooth transition
//   for (int j = 0; j < 256; j++)
//   {
//     // For each pixel in the strip, set a new color
//     for (int i = 0; i < NUMPIXELS; i++)
//     {
//       // The wheel() function takes a position on a color wheel (0-255)
//       // and returns the corresponding color value.
//       // We offset each pixel's position on the wheel to create a rainbow effect.
//       pixels.setPixelColor(i, wheel((i * 256 / NUMPIXELS) + j));
//     }
//     pixels.show();   // Send the updated pixel colors to the hardware.
//     delay(DELAYVAL); // Pause for a moment before the next color step
//   }
// }

// Input a value 0 to 255 to get a color value.
// The colors are a gradient from red to green to blue, then back to red.
uint32_t wheel(byte wheelPos)
{
  wheelPos = 255 - wheelPos;
  if (wheelPos < 85)
  {
    return pixels.Color(255 - wheelPos * 3, 0, wheelPos * 3);
  }
  if (wheelPos < 170)
  {
    wheelPos -= 85;
    return pixels.Color(0, wheelPos * 3, 255 - wheelPos * 3);
  }
  wheelPos -= 170;
  return pixels.Color(wheelPos * 3, 255 - wheelPos * 3, 0);
}