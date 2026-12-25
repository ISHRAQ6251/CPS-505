// Wi-Fi access point (the heliostat's own hotspot) and the web interface.
// The page itself is web/index.html, embedded gzipped in web_page.h by
// tools/build_web.py. Handlers only run commands through the shared parser
// while holding the app lock; step pulses come from hardware and are not affected.
#pragma once
#include <Arduino.h>

void webBegin();
String webIp();
int webClientCount();
void webRestartAp();
void webClearSessions();
