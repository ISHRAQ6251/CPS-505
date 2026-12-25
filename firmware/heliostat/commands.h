// One command parser for USB serial and the web page (/api/cmd).
// Grammar: <noun> <verb> [args]. Every command ends with one OK or ERR line.
#pragma once
#include <Arduino.h>

struct Reply {
  String info;  // extra lines shown before the result
  String msg;
  bool ok = true;
  void line(const String& s) {
    info += s;
    info += '\n';
  }
  void fail(const String& m) {
    ok = false;
    msg = m;
  }
};

// Run one command line. fromWeb = true rejects serial-only commands.
// Call with the app lock held.
void runCommand(const String& line, bool fromWeb, Reply& r);
void printReply(const Reply& r);
void commandsTick();      // handles a pending reboot (call without the lock)
String statusJson();      // payload for GET /api/status
String configJson();      // payload for GET /api/config
