#include "mqtt.h"
#include "wifi.h"
#include "remote_log.h"
#include "../settings.h"
#include "../cli.h"
#include "../profiles.h"
#include "ha_discovery.h"
#include <WiFi.h>
#include <PubSubClient.h>

// All defined in main.ino at GLOBAL scope. These externs MUST sit outside
// namespace netmqtt, or they'd name netmqtt::strikeCount etc. and fail to
// link. lastStrikeMs / lastEnergy already exist; lastDistRaw is the existing
// AS3935 DISTANCE-register global (km, with 0x3F=OOR / 0x01=overhead /
// 0x00=unknown sentinels). strikeCount is `int`; outdoorMode is the AFE state.
extern int      strikeCount;
extern uint32_t lastStrikeMs;
extern uint8_t  lastDistRaw;
extern uint32_t lastEnergy;
extern bool     noiseFault;
extern bool     outdoorMode;

namespace netmqtt {

static WiFiClient    s_tcp;
static PubSubClient  s_mq(s_tcp);
static uint32_t      s_nextTryMs = 0;
static uint32_t      s_backoffMs = 1000;
static uint32_t      s_lastStateMs = 0;
static String        s_pfx;
static bool          s_connected = false;

static String topic(const char* leaf) { String t = s_pfx; t += "/"; t += leaf; return t; }

static void publishAvail(bool online) {
  s_mq.publish(topic("availability").c_str(), online ? "online" : "offline", true);
}

static void publishLog(const char* line, size_t /*len*/) {
  if (!s_connected) return;
  // Rate limit: PubSubClient internal limit is 256 bytes by default; truncate.
  s_mq.publish(topic("log").c_str(), line);
}

void publishEvent(const char* kind, uint8_t dist_km, uint32_t energy) {
  if (!s_connected) return;
  char buf[160];
  snprintf(buf, sizeof(buf),
           "{\"kind\":\"%s\",\"dist_km\":%u,\"energy\":%lu,\"uptime_s\":%lu}",
           kind, dist_km, (unsigned long)energy, (unsigned long)(millis() / 1000));
  s_mq.publish(topic("event").c_str(), buf);
}

void publishStateNow() {
  if (!s_connected) return;
  const auto& k = settings::live;
  char buf[448];
  snprintf(buf, sizeof(buf),
    "{\"uptime_s\":%lu,\"rssi\":%d,\"ip\":\"%s\",\"fw\":\"" __DATE__ "\","
    "\"afe\":\"%s\",\"nf\":%u,\"wd\":%u,\"sr\":%u,\"mnl\":%u,\"mask\":%s,"
    "\"tuncap\":%u,\"pin\":%s,"
    "\"strikes\":%lu,\"last_strike_s\":%lu,\"last_dist_km\":%u,\"last_e\":%lu,"
    "\"noise_fault\":%s,\"profile\":\"%s\",\"profile_mode\":\"%s\"}",
    (unsigned long)(millis() / 1000),
    netwifi::rssi(),
    netwifi::ip().c_str(),
    outdoorMode ? "OUT" : "IN",
    k.nf, k.wd, k.sr, k.mnl, k.mask ? "true" : "false",
    k.tuncap, k.pin ? "true" : "false",
    (unsigned long)strikeCount,
    lastStrikeMs ? (unsigned long)((millis() - lastStrikeMs) / 1000) : 0UL,
    lastDistRaw,
    (unsigned long)lastEnergy,
    noiseFault ? "true" : "false",
    profiles::effectiveName(profiles::effective()),
    profiles::modeName(profiles::mode()));
  s_mq.publish(topic("state").c_str(), buf, true);
  s_lastStateMs = millis();
}

static void onMessage(char* topicC, byte* payload, unsigned len) {
  // We only subscribed to one topic (cmd), so no dispatch by topic.
  String line; line.reserve(len);
  for (unsigned i = 0; i < len; i++) line += (char)payload[i];
  netlog::LOG.print("[mqtt] cmd: "); netlog::LOG.println(line);
  cli::parseAndExec(line, netlog::LOG);
}

static void tryConnect() {
  if (netwifi::state() != netwifi::State::Connected) return;
  String host = settings::getMqttHost();
  if (host.length() == 0) {
    // MQTT host not configured. Back off instead of returning straight
    // to loop(), which (with s_nextTryMs unchanged) re-invokes us every
    // iteration — re-reading NVS and logging "mqtt_host NOT_FOUND" ~16x
    // a second. A minute-scale recheck still picks up creds set later
    // without flooding the log or spinning the CPU.
    s_nextTryMs = millis() + 60000;
    return;
  }
  uint16_t port = settings::getMqttPort();
  String user  = settings::getMqttUser();
  String pw    = settings::getMqttPw();
  s_pfx        = settings::getMqttPfx();

  s_mq.setServer(host.c_str(), port);
  s_mq.setCallback(onMessage);
  s_mq.setBufferSize(512);
  String cid = "flashbee-"; cid += settings::deviceId();
  bool ok;
  if (user.length()) {
    ok = s_mq.connect(cid.c_str(), user.c_str(), pw.c_str(),
                      topic("availability").c_str(), 0, true, "offline");
  } else {
    ok = s_mq.connect(cid.c_str(),
                      topic("availability").c_str(), 0, true, "offline");
  }
  if (ok) {
    s_connected = true;
    s_backoffMs = 1000;
    publishAvail(true);
    publishStateNow();
    s_mq.subscribe(topic("cmd").c_str());
    if (settings::getHaDisc()) ha::publishAll(s_mq, s_pfx);
    netlog::LOG.setPublishCb(publishLog);
    netlog::LOG.replay([](const char* line, size_t, void*) {
      s_mq.publish(topic("log").c_str(), line);
    }, nullptr);
  } else {
    s_nextTryMs = millis() + s_backoffMs;
    s_backoffMs = min<uint32_t>(s_backoffMs * 2, 60000);
  }
}

void begin() {
  // wait for WiFi inside loop()
}

void loop() {
  if (!s_connected) {
    if ((int32_t)(millis() - s_nextTryMs) >= 0) tryConnect();
    return;
  }
  if (!s_mq.connected()) {
    s_connected = false;
    netlog::LOG.setPublishCb(nullptr);
    s_nextTryMs = millis() + s_backoffMs;
    return;
  }
  s_mq.loop();
  if (millis() - s_lastStateMs > 10000) publishStateNow();
}

bool connected() { return s_connected; }

}  // namespace netmqtt
