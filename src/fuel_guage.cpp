/*
Functions for using the oem Hilux fuel guage as a battery guage
*/

#include <Arduino.h>
#include <fuel_guage.h>

//recieves battery percentage and sets the battery guage duty cycle.
void set_battery_guage(float percentage){
    //fuel guage percentage curve in the form y=aexp(bx)+cexp(dx)
    float guage_duty = (A * pow(E, (B * percentage)) + C * pow(E, (D * percentage))) * 2.55; //in range 0-255
    // Serial.println(guage_duty);
    ledcWrite(CHANNEL, guage_duty);
}