# Laboratory Report for Lab 8 of BAE305 Spring 2026

# Lab 8 – Take Control: The PID Feedback Controller

By: Evie Hamilton, Cami Morgan, and Grace Benton

Submitted April 6, 2026

# Introduction

The objective of this laboratory was to implement a proportional–integral–derivative (PID) feedback controller on an Arduino-based robotic system. The system uses an ultrasonic sensor to measure distance and adjusts motor output to maintain a desired setpoint distance from an object. The work involved integrating the PID_v2 library into an existing robot control program, configuring control parameters (Kp, Ki, Kd), and mapping the controller output to motor speed. The system was tested and tuned to achieve stable distance regulation. The final system successfully maintained a target distance from a wall. Through iterative tuning, the proportional gain had the most significant effect on system responsiveness, while derivative gain improved stability and reduced oscillations. Integral gain had minimal impact in this setup and was kept low or zero.

# Materials

• Arduino RedBoard

• Ultrasonic sensor (HC-SR04)

• Motor driver

• Two DC motors

• Battery pack

# Methods

Task: Using PID

Assembly: After opening Arduino IDE and downloading the PID_v2 library, we opened our robot code from the previous lab. We then modified this code to include our new PID library, we declared the setpoint, measurement, output, Kp, Ki, and Kd variables, we created the PID instance and initialized the PID as shown in the lab 8 manual, and within our loop function we had the PID run after finding the distance. We set our setpoint equal to 15, which will be the distance that the robot car is trying to get between it and the wall or whatever object is in front of it. We also added lines of code that would print our setpoint, measurement, and output values to see if it was running properly. All of this can be seen in Code 1.

Tests: The only test we did for this part was just to verify our code and make sure it didn't have any errors and that it ran properly. 

Task: Using PID to Maintain a Certain Distance

Assembly: We continued to modify our code from the previous task. We kept the setpoint as 15, and since we already have a variable that measured distance, we set that equal to our "measurement" variable. We then used the map function to make our output value the speed of the motor that goes from 0 to 255 or -255 depending on which direction the robot is moving. We also ended up changing the line where we created the PID instance from DIRECT to REVERSE because our robot was moving in the opposite direction from what it was supposed to.

Tests: First, we made sure the code worked by putting a clipboard in front of the robot and moved it closer and farther away to make sure the robot would go in the right direction to maintain its 15 setpoint. Then, we adjusted the kp, ki, and kd values to fine tune our robot's adjustments, making it get to its setpoint faster and more efficiently. Then we showed our instructor. 

# Results

Task: Using PID

Editing our code from the previous lab, we installed everything needed to use a PID, and we also added the code included in the lab manual. For our setpoint, we were asked to pick a number from 10 to 20, so we decided to go with a setpoint of 15. We also chose an initial value for Kp to be 2, and 0 for both Ki and Kd, as seen in Code 1 below. After some troubleshooting, we were able to verify our code with the PID functions and fix any bugs or error messages to allow us to carry out the tasks outlined in Part 2 of the lab manual.

_Code 1_

```

#include <PID_v2.h>       //add new PID library

double setpoint, measurement, output;   //setting up the variables needed to run the PID library
double Kp = 2, Ki = 0, Kd = 0;          //assigning values to tune car

PID myPID(&measurement, &output, &setpoint, Kp, Ki, Kd, DIRECT);  //Making PID instance pointers for the variables
//the right motor will be controlled by the motor A pins on the motor driver
const int AIN1 = 13;           //control pin 1 on the motor driver for the right motor
const int AIN2 = 12;            //control pin 2 on the motor driver for the right motor
const int PWMA = 11;            //speed control pin on the motor driver for the right motor

//the left motor will be controlled by the motor B pins on the motor driver
const int PWMB = 10;           //speed control pin on the motor driver for the left motor
const int BIN2 = 9;           //control pin 2 on the motor driver for the left motor
const int BIN1 = 8;           //control pin 1 on the motor driver for the left motor

int switchPin = 7;             //switch to turn the robot on and off

const int driveTime = 20;      //this is the number of milliseconds that it takes the robot to drive 1 inch
                               //it is set so that if you tell the robot to drive forward 25 units, the robot drives about 25 inches

const int turnTime = 8;        //this is the number of milliseconds that it takes to turn the robot 1 degree
                               //it is set so that if you tell the robot to turn right 90 units, the robot turns about 90 degrees

                               //Note: these numbers will vary a little bit based on how you mount your motors, the friction of the
                               //surface that your driving on, and fluctuations in the power to the motors.
                               //You can change the driveTime and turnTime to make them more accurate

String botDirection;           //the direction that the robot will drive in (this change which direction the two motors spin in)
String Speed;                  //the distance to travel in each direction

const int trigPin = 6;         //define the Arduino pin connected to the ultrasonic sensor trigger pin
const int echoPin = 7;         //define the Arduino pin connected to the ultrasonic sensor echo pin

float duration, distance;      //variables used to store the echo travel time and calculated distance

/********************************************************************************/
void setup()
{
  setpoint = 15;                    //set the wanted distance between car and wall
  myPID.SetTunings(Kp, Ki, Kd);     //setting up the usage of the variables need to run the PID
  myPID.SetMode(AUTOMATIC);         //setting up the usage of the variables need to run the PID
  pinMode(switchPin, INPUT_PULLUP);   //set this as a pullup to sense whether the switch is flipped

  //set the motor control pins as outputs
  pinMode(AIN1, OUTPUT);              //set right motor control pin 1 as an output
  pinMode(AIN2, OUTPUT);              //set right motor control pin 2 as an output
  pinMode(PWMA, OUTPUT);              //set right motor speed control pin as an output

  pinMode(BIN1, OUTPUT);              //set left motor control pin 1 as an output
  pinMode(BIN2, OUTPUT);              //set left motor control pin 2 as an output
  pinMode(PWMB, OUTPUT);              //set left motor speed control pin as an output

  //Serial.begin(9600);           //begin serial communication with the computer

  pinMode(trigPin, OUTPUT);           //set the ultrasonic trigger pin as an output to send sound pulses
  pinMode(echoPin, INPUT);            //set the ultrasonic echo pin as an input to receive returning signal
  Serial.begin(9600);                 //start serial communication at 9600 baud for displaying data in the Serial Monitor

  //prompt the user to enter a command
  Serial.println("Enter a direction followed by a speed.");  //display instructions to the user in the Serial Monitor
  Serial.println("f = forward, b = backward, r = turn right, l = turn left, s = stop"); //show valid direction commands
  Serial.println("Example command: f 200"); //give an example command format
  Serial.println("speed options: for slow speed enter 85, for medium speed enter 170, for fast speed enter 255, for stop enter 0"); //explain available speed values
  Serial.print(setpoint);        //display the numerical value for setpoint
  Serial.print(measurement);     //display the numerical value the sensor got for measurement distance 
  Serial.print(output);          //display the numerical value for output from the PID
  
}

/********************************************************************************/
void loop()
{
  myPID.Compute();
  digitalWrite(trigPin, LOW);         //ensure the trigger pin starts LOW before sending a pulse
  delayMicroseconds(2);               //wait 2 microseconds to stabilize the signal
  digitalWrite(trigPin, HIGH);        //send a HIGH signal to the trigger pin to start the ultrasonic pulse
  delayMicroseconds(10);              //keep the trigger signal HIGH for 10 microseconds so the sensor emits sound
  digitalWrite(trigPin, LOW);         //set trigger pin LOW to finish the pulse

  duration = pulseIn(echoPin, HIGH);  //measure how long the echo pin stays HIGH (time for sound to travel to object and back)
  distance = (duration*.0343)/2;      //convert travel time into distance using the speed of sound (cm/µs) and divide by 2
  Serial.print("Distance: ");         //print label text to the Serial Monitor
  Serial.println(distance);           //print the calculated distance value in centimeters
  delay(100);                         //wait 100 milliseconds before taking another measurement

  if (distance > 10)                  //check if the detected object is farther than 10 cm away
  {                                   //if the object is far enough, allow the robot to move
    if (Serial.available() > 0)       //check if the user has sent a command through the Serial Monitor
    {
      botDirection = Serial.readStringUntil(' ');       //read the direction command until the first space
      Speed = Serial.readStringUntil(' ');              //read the speed value until the next space
      int TheSpeed = Speed.toInt();                     //convert the speed from a string into an integer value

      //print the command that was just received in the serial monitor
      Serial.print(botDirection);       //print the direction command that was entered
      Serial.print(" ");                //print a space between direction and speed
      Serial.println(Speed.toInt());    //print the numeric speed value

      if (botDirection == "f")                         //if the entered direction is forward
      {
        rightMotor(TheSpeed);                          //run the right motor forward at the selected speed
        leftMotor(TheSpeed);                           //run the left motor forward at the selected speed
      }
      else if (botDirection == "b")                    //if the entered direction is backward
      {
        rightMotor(-TheSpeed);                         //run the right motor backward
        leftMotor(-TheSpeed);                          //run the left motor backward
      }
      else if (botDirection == "r")                     //if the entered direction is right
      {
        rightMotor(-TheSpeed);                          //run the right motor backward
        leftMotor(TheSpeed);                            //run the left motor forward to rotate the robot right
      }
      else if (botDirection == "l")                   //if the entered direction is left
      {
        rightMotor(TheSpeed);                          //run the right motor forward
        leftMotor(-TheSpeed);                          //run the left motor backward to rotate the robot left
      }
      else if (botDirection == "s")                     //if the entered direction is stop
      {
        rightMotor(0);                                  //stop the right motor
        leftMotor(0);                                   //stop the left motor
      }
    }
  }
  else
  {
    rightMotor(0);                                  //stop the right motor if an object is too close
    leftMotor(0);                                   //stop the left motor if an object is too close
  }
}


```

Task: Using PID to Maintain a Certain Distance

This task was all about coding our robot to adjust itself to stop at a certain distance in front of it, moving backward and forward at different speeds depending on how far it was from the measured object. We needed to use a map function to have our output speed range from -255 to 255 depending on how far away the object was from the robot. This told the robot to move forward faster when the object was far away, and forward slower when the distance was not as far away but still larger than our setpoint value. When we were troubleshooting the code, we ended up having to change the DIRECT parameter to REVERSE, which decreased the output when the measured distance was lower than the setpoint.

After troubleshooting until our code worked correctly, we then needed to tune our Kp, Ki, and Kd values at the beginning of our code, since our robot wasn't adjusting its distance very well yet. We followed the guide given to us at the beginning of class that stated whether to increase or decrease each value depending on what was physically happening. We adjusted our values using a guess and check method to see which values produced the best and most efficient functions from our robot, which would be for the robot to self-adjust its distance from an object in front of it to be equal to our defined setpoint. We used a clipboard or a sideways laptop to act as our object, and we moved it forward and backward to allow the robot to sense that the distance was not the setpoint, and adjust its distance to be as close to the setpoint as possible. We had to change our code from DIRECT to REVERSE and vice versa a few times when our robot would go the wrong direction or when something else would go wrong and we didn't know why. The Kp, Ki, and Kd values we saw the best results with are included in Code 2 below. To keep our code concise, we removed the entire if statement "if (distance > 10)" from Code 1, as it was not necessary anymore.

![IMG1](https://github.com/user-attachments/assets/1b460d89-6c17-4526-bebc-296cb9972a49)

_Figure 1: Using a clipboard as an object for the robot to adjust its distance in front of_

![IMG2](https://github.com/user-attachments/assets/51060e52-1291-4b08-8f1f-f936b9011d28)

_Figure 2: Using a computer as an object for the robot to adjust its distance in front of_

_Code 2_

```

#include <PID_v2.h>       //add new PID library

double setpoint, measurement, output;       //setting up the variables needed to run the PID library
double Kp = 27, Ki = 3, Kd = 0.7;           //assigning values to tune car


PID myPID(&measurement, &output, &setpoint, Kp, Ki, Kd, REVERSE); //Making PID instance pointers for the variables
//the right motor will be controlled by the motor A pins on the motor driver
const int AIN1 = 13;           //control pin 1 on the motor driver for the right motor
const int AIN2 = 12;            //control pin 2 on the motor driver for the right motor
const int PWMA = 11;            //speed control pin on the motor driver for the right motor

//the left motor will be controlled by the motor B pins on the motor driver
const int PWMB = 10;           //speed control pin on the motor driver for the left motor
const int BIN2 = 9;           //control pin 2 on the motor driver for the left motor
const int BIN1 = 8;           //control pin 1 on the motor driver for the left motor

int switchPin = 7;             //switch to turn the robot on and off

const int driveTime = 20;      //this is the number of milliseconds that it takes the robot to drive 1 inch
                               //it is set so that if you tell the robot to drive forward 25 units, the robot drives about 25 inches

const int turnTime = 8;        //this is the number of milliseconds that it takes to turn the robot 1 degree
                               //it is set so that if you tell the robot to turn right 90 units, the robot turns about 90 degrees

                               //Note: these numbers will vary a little bit based on how you mount your motors, the friction of the
                               //surface that your driving on, and fluctuations in the power to the motors.
                               //You can change the driveTime and turnTime to make them more accurate

String botDirection;           //the direction that the robot will drive in (this change which direction the two motors spin in)
String Speed;                  //the distance to travel in each direction

const int trigPin = 6;         //define the Arduino pin connected to the ultrasonic sensor trigger pin
const int echoPin = 7;         //define the Arduino pin connected to the ultrasonic sensor echo pin

float duration, distance;      //variables used to store the echo travel time and calculated distance

/********************************************************************************/
void setup()
{
  setpoint = 15;         //set the wanted distance between car and wall
  myPID.SetTunings(Kp, Ki, Kd);     //setting up the usage of the variables needed to run the PID
  myPID.SetMode(AUTOMATIC);         //setting up the usage of the variables needed to run the PID
  pinMode(switchPin, INPUT_PULLUP);   //set this as a pullup to sense whether the switch is flipped

  //set the motor control pins as outputs
  pinMode(AIN1, OUTPUT);              //set right motor control pin 1 as an output
  pinMode(AIN2, OUTPUT);              //set right motor control pin 2 as an output
  pinMode(PWMA, OUTPUT);              //set right motor speed control pin as an output

  pinMode(BIN1, OUTPUT);              //set left motor control pin 1 as an output
  pinMode(BIN2, OUTPUT);              //set left motor control pin 2 as an output
  pinMode(PWMB, OUTPUT);              //set left motor speed control pin as an output

  pinMode(trigPin, OUTPUT);           //set the ultrasonic trigger pin as an output to send sound pulses
  pinMode(echoPin, INPUT);            //set the ultrasonic echo pin as an input to receive returning signal
  Serial.begin(9600);                 //start serial communication at 9600 baud for displaying data in the Serial Monitor
  
}

/********************************************************************************/
void loop()
{
  digitalWrite(trigPin, LOW);         //ensure the trigger pin starts LOW before sending a pulse
  delayMicroseconds(2);               //wait 2 microseconds to stabilize the signal
  digitalWrite(trigPin, HIGH);        //send a HIGH signal to the trigger pin to start the ultrasonic pulse
  delayMicroseconds(10);              //keep the trigger signal HIGH for 10 microseconds so the sensor emits sound
  digitalWrite(trigPin, LOW);         //set trigger pin LOW to finish the pulse

  duration = pulseIn(echoPin, HIGH);  //measure how long the echo pin stays HIGH (time for sound to travel to object and back)
  distance = (duration*.0343)/2;      //convert travel time into distance using the speed of sound (cm/µs) and divide by 2
  measurement = distance;            //making the measurement variable from the PID equal to the distance the sensor is measuring
  myPID.Compute();                   //Read echo signal and compute distance

  int TheSpeed = map(output, 0, 255, -255, 255);    //Scale PID output to motor speed range
  rightMotor(TheSpeed);                          //run the right motor forward at the selected speed
  leftMotor(TheSpeed);                           //run the left motor forward at the selected speed

//Serial debugging output
  Serial.print("setpoint: ");
  Serial.print(setpoint);
  Serial.print(", measurement: ");
  Serial.print(measurement);
  Serial.print(", output: ");
  Serial.print(output);
  Serial.print("TheSpeed ");         //print label text to the Serial Monitor
  Serial.println(TheSpeed);           //print the calculated distance value in centimeters
  delay(100);                         //wait 100 milliseconds before taking another measurement
  
}

```

# Discussion

The PID controller allowed the robot to dynamically adjust its position based on distance measurements. The proportional term provided the primary driving force, but alone caused oscillations when set too high. The derivative term was critical in stabilizing the system by dampening rapid changes in error. The integral term had limited usefulness because the system did not exhibit significant steady-state error. One challenge was tuning the gains. Too much proportional gain caused instability, while too little made the system unresponsive. Another challenge was sensor noise, which slightly affected measurement accuracy. The mapping of PID output to motor speed was essential for converting controller output into meaningful physical motion. Without proper scaling, the robot either moved too aggressively or not enough.

# Conclusion

The main takeaways from this lab are that we learned how to use a PID controller with our Arduino. We learned how to use it with our motor and distance sensor on our robot, allowing us to keep our robot at a maintained distance from any object in front of it. We saw the differences that Kp, Ki, and Kd had on how efficiently the robot would get to its setpoint distance away from an object.