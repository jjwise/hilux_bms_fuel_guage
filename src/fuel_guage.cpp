/*
Functions for using the oem Hilux fuel guage as a battery guage
*/

#include <Arduino.h>
#include <fuel_guage.h>
#include "project_constants.h"

//recieves battery percentage and sets the battery guage duty cycle.
void set_battery_guage(float percent){
    //fuel guage percentage curve in the form y=aexp(bx)+cexp(dx)
    float gaugeDutyPwm = (
      projectConstants::fuelGauge::curveA * pow(projectConstants::fuelGauge::euler, (projectConstants::fuelGauge::curveB * percent)) +
      projectConstants::fuelGauge::curveC * pow(projectConstants::fuelGauge::euler, (projectConstants::fuelGauge::curveD * percent))
    ) * projectConstants::fuelGauge::dutyScale; // in range 0-255

    ledcWrite(projectConstants::fuelGauge::channel, gaugeDutyPwm);
}
