/*
Stepper_Encoder_repeatability_check_V1
V1 - initial version to cycle motor and plot encoder reading 
 
*/
 
// Pins for Motor Controller 
 
#include <Wire.h>
#include <AccelStepper.h>
#include <SPI.h>
/*PINS
   Arduino SPI pins
   MOSI = 11, MISO = 12, SCK = 13, CS = 10
   STM32 SPI pins
   MOSI = PA7, MISO = PA6, SCK = PA5, CS = PA4
   ESP32 SPI pins
   MOSI = 11, MISO = 12, SCK = 13, CS = see below
 
*/
 
// START DEFINE SECTION FOR MOTOR CONTROLLER V3
//#define SLAVE_ADDRESS 0x04 // Nano IoT 2
#define SLAVE_ADDRESS 0x05 //ESP32S3
 
// Define pin connections ESP32
#define stepper_1_stepPin 4
#define stepper_1_dirPin 5
 
#define stepper_2_stepPin 6
#define stepper_2_dirPin 7
 
#define stepper_3_stepPin 43
#define stepper_3_dirPin 44
 
#define stepper_4_stepPin 1
#define stepper_4_dirPin 2
 
#define stepper_5_stepPin 15
#define stepper_5_dirPin 16
 
#define stepper_6_stepPin 17
#define stepper_6_dirPin 18
 
// Define motor interface type
#define motorInterfaceType 1 //AccelStepper::DRIVER (1) means a stepper driver (with Step and Direction pins)
#define no_of_steppers 6
#define max_speed 6000
#define motor_acceleration 8000.0
#define micro_step 16 //e.g. half stepping = 2 
 
static int magnet_direction[no_of_steppers] = {-1, -1, -1, 1, -1, -1};
const byte axis_angle_pins[no_of_steppers] = {47, 48, 45, 36, 37, 38}; //GPIO chip select pins for all 6 encoders
const int windowSize = 6; // Adjust the window size based on your requirements
float sensorValues[no_of_steppers][windowSize];
float start_axis_degAngle[no_of_steppers] = {0, 0, 0, 0, 0, 0}; //Angle in degrees
float axis_degAngle[no_of_steppers] = {0, 0, 0, 0, 0, 0}; //Angle in degrees
float accepted_axis_degAngle[no_of_steppers] = {0, 0, 0, 0, 0, 0}; //Angle in degrees
int currentIndex = 0;
uint16_t rawData = 0; //bits from the encoder (16 bits, but top 2 has to be discarded)
uint16_t command = 0b1111111111111111; //read command (0xFFF)
 
//define an array of stepper pointers. initialize the pointer to NULL (null pointer) for safety (see below)
AccelStepper *steppers[no_of_steppers] = {NULL, NULL, NULL, NULL, NULL, NULL};
 
bool flag = false;
static int home_flag = 0;
 
// https://medium.com/@sandhan.sarma/sending-floats-over-the-i2c-bus-between-two-arduinos-part-2-486db6dc479f
union BytesToFloat {
    // 'converts' incoming bytes to long array
    byte valueBuffer[no_of_steppers*8];
    long valueReading[no_of_steppers];    
} converter;
 
union BytesToInt {
    byte IntBuffer[8];
    long  IntReading[1];    
} convert_int;
 
struct dataStruct {
   long motor_1_stepper_position;          
   long motor_2_stepper_position;  
   long motor_3_stepper_position;          
   long motor_4_stepper_position;          
   long motor_5_stepper_position; 
   long motor_6_stepper_position; 
} stepper_position_data; 
 
// Trial struct with array, and see if this can be sent to Pi
struct trialStruct {
   long angle_array[6];
} encoder; 
 
void setup() {
   
  SPI.begin(13, 12, 11); //SCLK, MISO, MOSI, SS
  Serial.begin(115200);          // start serial for output
  delay(100);
 
  for (int i = 0; i <= (no_of_steppers-1); i++) {
    pinMode(axis_angle_pins[i], OUTPUT); // set all CS pin as output
  }
 
  // Create stepper instances
  steppers[0] = new AccelStepper(motorInterfaceType, stepper_1_stepPin, stepper_1_dirPin);
  steppers[1] = new AccelStepper(motorInterfaceType, stepper_2_stepPin, stepper_2_dirPin);
  steppers[2] = new AccelStepper(motorInterfaceType, stepper_3_stepPin, stepper_3_dirPin);
  steppers[3] = new AccelStepper(motorInterfaceType, stepper_4_stepPin, stepper_4_dirPin);
  steppers[4] = new AccelStepper(motorInterfaceType, stepper_5_stepPin, stepper_5_dirPin);
  steppers[5] = new AccelStepper(motorInterfaceType, stepper_6_stepPin, stepper_6_dirPin);
   
  Wire.begin(SLAVE_ADDRESS);   // initialize i2c as slave
  Wire.onReceive(receiveData); // receive interrupt callback (triggered by I2C-Master)
  Wire.onRequest(sendEncoderData);
  Serial.println("Ready!");
     
  for (int x = 0; x <= (no_of_steppers-1); x++) {
    if (steppers[x]) {
        steppers[x]->setMaxSpeed(max_speed); //steps per second
        //steppers[x]->setSpeed(set_initial_speed); //
        steppers[x]->setAcceleration(motor_acceleration); //desired acceleration in steps per second per second
      //steppers[x]->setCurrentPosition(0); // zero initial stepper position
      //steppers[x]->moveTo(movesteps); // initial
    }
  }
   
  for (int i = 0; i < (windowSize*4); i++) { // this is for taring
    read_angle_Register();
  }
 
  for (int i = 0; i <= (no_of_steppers-1); i++) {
    start_axis_degAngle[i] = accepted_axis_degAngle[i];
  }
 
}
 
 
void loop() {
 
  if(flag) run_stepper();
     
  for (int x = 0; x <= (no_of_steppers-1); x++) {
    steppers[x]->run();
    if ((steppers[0]->distanceToGo() == 0) && (steppers[1]->distanceToGo() == 0) && (steppers[2]->distanceToGo() == 0) && (steppers[3]->distanceToGo() == 0) && (steppers[4]->distanceToGo() == 0) && (steppers[5]->distanceToGo() == 0)) {
          for (int i = 0; i < (windowSize*4); i++) { // this is for reading a few times for moving average
              read_angle_Register();
            }
        report_angle(); //reporting of angles into serial com
        report_stepper_position(); //update struct for stepper position
    }
  }
}
 
 
void report_stepper_position() {
 
    long currentPosition_1 = steppers[0]->currentPosition();
    long currentPosition_2 = steppers[1]->currentPosition();
    long currentPosition_3 = steppers[2]->currentPosition();
    long currentPosition_4 = steppers[3]->currentPosition();
    long currentPosition_5 = steppers[4]->currentPosition();
    long currentPosition_6 = steppers[5]->currentPosition();
     
    stepper_position_data.motor_1_stepper_position = currentPosition_1;
    stepper_position_data.motor_2_stepper_position = currentPosition_2;
    stepper_position_data.motor_3_stepper_position = currentPosition_3;
    stepper_position_data.motor_4_stepper_position = currentPosition_4;
    stepper_position_data.motor_5_stepper_position = currentPosition_5;
    stepper_position_data.motor_6_stepper_position = currentPosition_6;
}
 
void home_stepper() {
 
}
 
 
void run_stepper(){
   
  long motor_steps[no_of_steppers]; 
  float time_travel = 0.1;
  bool speed_flag[no_of_steppers] = {false, false, false, false, false, false};
  // sort and find the shortest time possible
   
  
  for (int x = 0; x < no_of_steppers; x++) {
     
    motor_steps[x] = converter.valueReading[x];
     
    while (speed_flag[x]!= true) {
      float set_speed = (motor_steps[x] - (steppers[x]->currentPosition()))/time_travel;
      if ((set_speed < 24000.0) && (set_speed > -24000.0)) {
        speed_flag[x] = true;}
      else {
        time_travel+=0.1; //add time travel allowed
      }  
    }
      Serial.println((String)"Motor "+x+" steps is: "+motor_steps[x]);
    delay(100);
     
  }
    Serial.println((String)"Time travel allowed is: "+time_travel);
   
  for (int x = 0; x < no_of_steppers; x++) {
     
    motor_steps[x] = converter.valueReading[x];
    steppers[x]->moveTo(motor_steps[x]);
    float set_speed = (motor_steps[x] - (steppers[x]->currentPosition()))/time_travel;
    steppers[x]->setMaxSpeed(set_speed); // first trial, set all movement to 8 seconds
  }
    flag = false;
}
 
void receiveData(int byteCount){
   
  // hint for not triggering onreceive accidentally by onrequest 
  // https://forum.arduino.cc/t/raspberrypi-i2c-arduino-onreceive-onrequest-collision/321731/3
    Serial.println("byteCount recieved");
    Serial.println(byteCount);
   
    if (byteCount>6){
      Serial.println("stepper triggered");
      for(uint8_t index = 0; index<byteCount; index++){
          converter.valueBuffer[index] = Wire.read();
      }
      flag = true;
    }
     
    if (byteCount<6){ // one integer from python is 4 bytes, but an additional dummy byte make it 5 in total
      // Serial.println(byteCount);
      for(uint8_t index = 0; index<byteCount; index++){
          convert_int.IntBuffer[index] = Wire.read();
          //Serial.println(convert_int.IntBuffer[index]);
      }
      if (convert_int.IntReading[0] == 8){
        Serial.println("stepper homing triggered");
        home_flag = 0;
        home_stepper();
      }
    }
}
 
// test reference from https://stackoverflow.com/questions/40196733/how-to-pass-arduino-struct-to-raspberry-pi-via-i2c
void sendEncoderData(){
  Wire.write((byte *)&encoder, sizeof(encoder));
  flag = false;
}
 
void report_angle()
{
  for(int j = 0; j <= (no_of_steppers-1); j++)
    {
      Serial.println(String(j+1) + " " + encoder.angle_array[j]);
    }
    Serial.flush();
}
 
void read_angle_Register()
{
   
  for (int i = 0; i <= (no_of_steppers-1); i++) {
     
    SPI.beginTransaction(SPISettings(4000000, MSBFIRST, SPI_MODE1));
    //SPI.setClockDivider(SPI_CLOCK_DIV64);
       
    //--sending the command
    digitalWrite(axis_angle_pins[i], LOW);
    SPI.transfer16(command);
    digitalWrite(axis_angle_pins[i], HIGH);
   
    //--receiving the reading
    digitalWrite(axis_angle_pins[i], LOW);
    rawData = SPI.transfer16(command);
    digitalWrite(axis_angle_pins[i], HIGH);
     
    SPI.endTransaction();
   
    rawData = rawData & 0b0011111111111111; //removing the top 2 bits (PAR and EF)
   
    axis_degAngle[i] = (float)rawData / 16383.0 * 360.0; //16384 = 2^14, 360 = 360 degrees, however for real resolution, take 2^14 - 1 = 16383
    //axis_degAngle[i] = (axis_degAngle[i] + 180.0) % 360.0 - 180.0 // resolve to be within -180 to 180
    updateMovingAverage(i, axis_degAngle[i]);
    // Note: if getMovingAverage(i) == 360.00, it is likely to be false/no reading
    if ((axis_degAngle[i] != 0.00) && (getMovingAverage(i) != 0.00) && (getMovingAverage(i) != 360.00) && (getMovingAverage(i)<(axis_degAngle[i]+1.0)) && (getMovingAverage(i)>(axis_degAngle[i]-1.0))){
      accepted_axis_degAngle[i] = axis_degAngle[i]-start_axis_degAngle[i];
 
      long convert_angle_float_to_long = accepted_axis_degAngle[i]*100*magnet_direction[i];
      encoder.angle_array[i] = convert_angle_float_to_long;
 
    }
  }
}
 
void updateMovingAverage(int axis, float newValue) {
  // Update the array with the new value
  sensorValues[axis][currentIndex] = newValue;
 
  // Move to the next index in a circular manner
  if (axis==(no_of_steppers-1)){
    currentIndex = (currentIndex + 1) % windowSize;
  }
}
 
float getMovingAverage(int axis) {
  // Calculate the average of the values in the array
  float sum = 0;
  for (int i = 0; i < windowSize; i++) {
    sum += sensorValues[axis][i];
  }
   
  float local_window = windowSize;
   
  return sum / local_window;
}