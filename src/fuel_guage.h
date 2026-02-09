/*
Functions for using the oem Hilux fuel guage as a battery guage
*/

#ifndef FUEL_GUAGE_h
#define FUEL_GUAGE_h

#include <Arduino.h>

// receives battery percentage and sets the battery gauge.
void set_battery_guage(float percent);

#endif
