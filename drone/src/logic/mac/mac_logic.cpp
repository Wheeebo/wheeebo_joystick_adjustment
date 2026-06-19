#include <Arduino.h>
#include <Preferences.h>

void PrintMacToString(const uint8_t* mac, char* buffer) {
  snprintf(buffer, 18, "%02x:%02x:%02x:%02x:%02x:%02x", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}


void saveMacAddressToMemory(Preferences& preferences, String& preference_name, String& preference_key, String& mac) {
  preferences.begin(preference_name.c_str(), false);
  preferences.putString(preference_key.c_str(), mac.c_str());
  preferences.end();
}

String getMacAddressFromMemory(Preferences& preferences, String& preference_name, String& preference_key) {
  preferences.begin(preference_name.c_str(), true);
  String mac = preferences.getString(preference_key.c_str(), "");
  preferences.end();
  return mac;
}
