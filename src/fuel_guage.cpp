/*
Functions for using the oem Hilux fuel guage as a battery guage
*/

#include <Arduino.h>
#include <fuel_guage.h>

//recieves battery percentage and sets the battery guage duty cycle.
void set_battery_guage(float percent){
    //fuel guage percentage curve in the form y=aexp(bx)+cexp(dx)
    float gaugeDutyPwm = (A * pow(E, (B * percent)) + C * pow(E, (D * percent))) * 2.55; //in range 0-255

    ledcWrite(CHANNEL, gaugeDutyPwm);
}
