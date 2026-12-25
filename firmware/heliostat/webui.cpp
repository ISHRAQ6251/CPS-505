#include "webui.h"
#include <WiFi.h>
#include <ESPAsyncWebServer.h>
#include "app.h"
#include "commands.h"
#include "config.h"
#include "settings.h"
#include "web_page.h"

static AsyncWebServer server(80);

struct Session {
  char tok[33];
  uint32_t last;
};
static Session sessions[4];
static uint32_t lastFailedLogin = 0;

static const char JSON[] = "application/json";

static void startAp() {
  WiFi.mode(WIFI_AP);
  WiFi.softAP(cfg.apSsid.c_str(), cfg.apPass.c_str(), 1, 0, 4);
  WiFi.setSleep(false);
}

String webIp() { return WiFi.softAPIP().toString(); }
int webClientCount() { return WiFi.softAPgetStationNum(); }

void webRestartAp() {
  WiFi.softAPdisconnect(true);
  startAp();
}

void webClearSessions() {
  for (auto& s : sessions) s.tok[0] = 0;
}

// Call with the app lock held.
static bool authed(AsyncWebServerRequest* req) {
  const AsyncWebHeader* h = req->getHeader("Cookie");
  if (!h) return false;
  const String& c = h->value();
  int i = c.indexOf("sid=");
  if (i < 0) return false;
  String tok = c.substring(i + 4, i + 4 + 32);
  uint32_t now = millis();
  for (auto& s : sessions) {
    if (s.tok[0] && tok == s.tok) {
      if (now - s.last > WEB_SESSION_IDLE_MS) {
        s.tok[0] = 0;
        return false;
      }
      s.last = now;
      return true;
    }
  }
  return false;
}

static void deny(AsyncWebServerRequest* req) { req->send(401, JSON, "{\"ok\":false,\"msg\":\"sign in\"}"); }

static void handleLogin(AsyncWebServerRequest* req) {
  AppLock lock;
  if (millis() - lastFailedLogin < 1000) {
    req->send(429, JSON, "{\"ok\":false,\"msg\":\"wait a moment\"}");
    return;
  }
  const AsyncWebParameter* u = req->getParam("u", true);
  const AsyncWebParameter* p = req->getParam("p", true);
  if (!u || !p || u->value() != cfg.webUser || p->value() != cfg.webPass) {
    lastFailedLogin = millis();
    deny(req);
    return;
  }
  Session* slot = &sessions[0];
  for (auto& s : sessions) {
    if (!s.tok[0]) {
      slot = &s;
      break;
    }
    if (s.last < slot->last) slot = &s;
  }
  for (int i = 0; i < 4; i++) snprintf(slot->tok + i * 8, 9, "%08lx", (unsigned long)esp_random());
  slot->last = millis();
  AsyncWebServerResponse* res = req->beginResponse(200, JSON, "{\"ok\":true}");
  String cookie = String("sid=") + slot->tok + "; Path=/; HttpOnly; SameSite=Strict";
  res->addHeader("Set-Cookie", cookie.c_str());
  req->send(res);
}

static void handleCmd(AsyncWebServerRequest* req) {
  AppLock lock;
  if (!authed(req)) return deny(req);
  const AsyncWebParameter* c = req->getParam("c", true);
  if (!c) {
    req->send(400, JSON, "{\"ok\":false,\"msg\":\"missing command\"}");
    return;
  }
  Reply r;
  runCommand(c->value(), true, r);
  String text = r.info;
  text.trim();
  if (text.length()) text += '\n';
  text += r.msg;
  String out = String("{\"ok\":") + (r.ok ? "true" : "false") + ",\"msg\":\"" + jsonEscape(text) + "\"}";
  req->send(200, JSON, out);
}

void webBegin() {
  startAp();

  server.on("/", HTTP_GET, [](AsyncWebServerRequest* req) {
    AsyncWebServerResponse* res = req->beginResponse(200, "text/html", INDEX_HTML_GZ, INDEX_HTML_GZ_LEN);
    res->addHeader("Content-Encoding", "gzip");
    res->addHeader("Cache-Control", "no-cache");
    req->send(res);
  });

  server.on("/api/login", HTTP_POST, handleLogin);
  server.on("/api/cmd", HTTP_POST, handleCmd);

  server.on("/api/status", HTTP_GET, [](AsyncWebServerRequest* req) {
    AppLock lock;
    if (!authed(req)) return deny(req);
    req->send(200, JSON, statusJson());
  });

  server.on("/api/config", HTTP_GET, [](AsyncWebServerRequest* req) {
    AppLock lock;
    if (!authed(req)) return deny(req);
    req->send(200, JSON, configJson());
  });

  server.onNotFound([](AsyncWebServerRequest* req) {
    if (req->method() == HTTP_GET) req->redirect("/");
    else req->send(404, JSON, "{\"ok\":false,\"msg\":\"not found\"}");
  });

  server.begin();
}
