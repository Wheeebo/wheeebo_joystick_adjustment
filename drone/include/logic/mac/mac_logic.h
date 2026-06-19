#ifndef MAC_LOGIC_H
#define MAC_LOGIC_H

#include <Arduino.h>
#include <Preferences.h>

//Potential issues with pointer type params
void PrintMacToString(const uint8_t* mac, char* buffer);
void saveMacAddressToMemory(Preferences& preferences, String& preference_name, String& preference_key, String& mac);
String getMacAddressFromMemory(Preferences& preferences, String& preference_name, String& preference_key);

#endif //MAC Logic