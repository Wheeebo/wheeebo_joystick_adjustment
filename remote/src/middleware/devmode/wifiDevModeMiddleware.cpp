#include "remote/include/middleware/devmode/wifiDevModeMiddleware.h"
#include "remote/include/constants.h"
#include "remote/include/hardware/powerHardware.h"
#include "remote/include/middleware/joystick/joystickSetupMiddleware.h"

#include <Arduino.h>
#include <DNSServer.h>
#include <NimBLEDevice.h>
#include <Update.h>
#include <WebServer.h>
#include <WiFi.h>

// Watchdog timer owned by remote.cpp. The blocking dev-mode loop and firmware
// upload can take far longer than the watchdog timeout, so it is fed
// throughout.
extern hw_timer_t *timer;

// Firmware identity marker for THIS tool's remote build only. Deliberately
// distinct from the production "WHEEEBO-REMOTE-FW-MARKER-v1" so that this
// bench-test firmware and the real flight firmware can never be cross-flashed
// into one another by mistake over this page.
extern const char WHEEEBO_REMOTETEST_FW_MARKER[] __attribute__((used)) =
    "WHEEEBO-REMOTETEST-FW-MARKER-v1";

#ifndef DEVMODE_FW_VERSION
#define DEVMODE_FW_VERSION "1.0.0"
#endif

namespace {

// 本番ファーム(wheeebo v1.8.0)のWiFi OTAと同じパスワード。覚えるものを増やさない。
const char *AP_PASSWORD = "wheeeboota";

WebServer devServer(80);
DNSServer dnsServer; // captive portal: resolve every host to the AP's own IP

// Marker matching state (streaming substring search across upload chunks).
const char *const MARKER = WHEEEBO_REMOTETEST_FW_MARKER;
const size_t MARKER_LEN = sizeof("WHEEEBO-REMOTETEST-FW-MARKER-v1") - 1;
size_t markerMatchIdx = 0;
bool markerFound = false;
String uploadError;

String g_ssid;

// LED / interaction state (mirrors the WiFi OTA middleware conventions).
const uint8_t BLUE_LEDS[3] = {LED_B1, LED_B2, LED_B3};
bool uploading = false;
unsigned long ledStepMs = 0;
uint8_t chaseIdx = 0;
unsigned long blinkStepMs = 0;
bool blinkOn = false;
bool cancelArmed = false;
unsigned long cancelPressStart = 0;

void feedWatchdog() {
  if (timer != nullptr) {
    timerWrite(timer, 0);
  }
}

void initBlueLeds() {
  for (uint8_t i = 0; i < 3; i++) {
    pinMode(BLUE_LEDS[i], OUTPUT);
    digitalWrite(BLUE_LEDS[i], LOW);
  }
  pinMode(LED_ERR, OUTPUT);
}

void setAllBlue(bool on) {
  for (uint8_t i = 0; i < 3; i++) {
    digitalWrite(BLUE_LEDS[i], on ? HIGH : LOW);
  }
}

void playEntrySweep() {
  for (uint8_t i = 0; i < 3; i++) {
    setAllBlue(false);
    digitalWrite(BLUE_LEDS[i], HIGH);
    feedWatchdog();
    delay(120);
  }
  setAllBlue(false);
  delay(120);
}

void waitingAnimationStep() {
  if (millis() - ledStepMs < 120) {
    return;
  }
  ledStepMs = millis();
  setAllBlue(false);
  if (chaseIdx < 3) {
    digitalWrite(BLUE_LEDS[chaseIdx], HIGH);
  }
  chaseIdx = (chaseIdx + 1) % 4;
}

void transferBlinkStep() {
  if (millis() - blinkStepMs < 80) {
    return;
  }
  blinkStepMs = millis();
  blinkOn = !blinkOn;
  setAllBlue(blinkOn);
}

void playErrorFeedback() {
  setAllBlue(false);
  for (uint8_t i = 0; i < 3; i++) {
    digitalWrite(LED_ERR, HIGH);
    feedWatchdog();
    delay(150);
    digitalWrite(LED_ERR, LOW);
    feedWatchdog();
    delay(150);
  }
}

// Power button held 3s (after being released at least once since dev-mode
// entry) -> deep sleep, matching the rest of the codebase's power conventions.
void checkCancelToSleep() {
  bool pressed = (digitalRead(POWER_BUTTON) == LOW);
  if (!cancelArmed) {
    if (!pressed) {
      cancelArmed = true;
    }
    return;
  }
  if (pressed) {
    if (cancelPressStart == 0) {
      cancelPressStart = millis();
    } else if (millis() - cancelPressStart >= 3000) {
      Serial.println("Dev mode cancelled -> deep sleep");
      setAllBlue(false);
      WiFi.softAPdisconnect(true);
      WiFi.mode(WIFI_OFF);
      while (digitalRead(POWER_BUTTON) == LOW) {
        feedWatchdog();
        delay(10);
      }
      PowerHardware::enterDeepSleep(); // wakes on POWER_BUTTON, normal boot
    }
  } else {
    cancelPressStart = 0;
  }
}

void scanForMarker(const uint8_t *buf, size_t len) {
  if (markerFound) {
    return;
  }
  for (size_t i = 0; i < len; i++) {
    char c = (char)buf[i];
    if (c == MARKER[markerMatchIdx]) {
      markerMatchIdx++;
      if (markerMatchIdx == MARKER_LEN) {
        markerFound = true;
        return;
      }
    } else {
      markerMatchIdx = (c == MARKER[0]) ? 1 : 0;
    }
  }
}

// ---------------------------------------------------------------------------
// Pages
// ---------------------------------------------------------------------------

const char MENU_PAGE_TMPL[] = R"HTML(<!DOCTYPE html><html lang='ja'><head>
<meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>
<title>Wheeebo リモコンテストモード</title><style>
:root{--fg:#1f2328;--muted:#6b7280;--bg:#f4f5f7;--card:#fff;--line:#e5e7eb;--accent:#2563eb}
*{box-sizing:border-box}body{margin:0;font-family:-apple-system,BlinkMacSystemFont,'Segoe UI',Roboto,sans-serif;background:var(--bg);color:var(--fg)}
.wrap{max-width:440px;margin:0 auto;padding:22px 16px}
.card{background:var(--card);border:1px solid var(--line);border-radius:14px;padding:20px;box-shadow:0 1px 3px rgba(0,0,0,.06)}
h1{font-size:19px;margin:0 0 2px}.sub{color:var(--muted);font-size:13px;margin:0 0 16px}
.meta{font-size:13px;color:var(--muted);background:#fafafa;border:1px solid var(--line);border-radius:10px;padding:11px 13px;margin-bottom:16px;line-height:1.8}
.meta b{color:var(--fg);font-weight:600}
a.menuBtn{display:block;text-align:center;text-decoration:none;border-radius:10px;padding:15px;font-size:15px;font-weight:600;margin-bottom:10px}
a.primary{background:var(--accent);color:#fff}
a.secondary{background:#eef1f5;color:var(--fg);border:1px solid var(--line)}
.foot{text-align:center;color:#9ca3af;font-size:11px;margin-top:14px}
</style></head><body><div class='wrap'><div class='card'>
<h1>Wheeebo リモコンテストモード</h1><p class='sub'>実機（ドローン本体）なしでリモコン単体を評価</p>
<div class='meta'>バージョン: <b>v%%VER%%</b><br>接続先: <b>%%SSID%%</b></div>
<a class='menuBtn primary' href='/joystick'>ジョイスティックモニタ</a>
<a class='menuBtn secondary' href='/update'>ファームウェア更新</a>
</div><p class='foot'>Wheeebo Remote Test &middot; v%%VER%%</p></div></body></html>)HTML";

// Live joystick monitor: polls /joystick.json every ~50ms via fetch and draws
// the raw (x,y) as a dot on a canvas, plus the numeric readout. No drone/body
// connection is needed -- values come straight from the remote's own ADC.
const char JOYSTICK_PAGE_TMPL[] = R"HTML(<!DOCTYPE html><html lang='ja'><head>
<meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>
<title>ジョイスティックモニタ</title><style>
:root{--fg:#1f2328;--muted:#6b7280;--bg:#f4f5f7;--card:#fff;--line:#e5e7eb;--accent:#2563eb;--warn:#b91c1c}
*{box-sizing:border-box}body{margin:0;font-family:-apple-system,BlinkMacSystemFont,'Segoe UI',Roboto,sans-serif;background:var(--bg);color:var(--fg)}
.wrap{max-width:440px;margin:0 auto;padding:18px 16px}
.card{background:var(--card);border:1px solid var(--line);border-radius:14px;padding:18px;box-shadow:0 1px 3px rgba(0,0,0,.06)}
h1{font-size:17px;margin:0 0 12px;text-align:center}
.padwrap{display:flex;justify-content:center;margin-bottom:14px}
canvas{background:#fafafa;border:1px solid var(--line);border-radius:12px;touch-action:none}
.readout{display:grid;grid-template-columns:1fr 1fr;gap:8px;font-size:13px;margin-top:4px}
.readout .box{background:#fafafa;border:1px solid var(--line);border-radius:10px;padding:9px 11px;text-align:center}
.readout .box b{display:block;font-size:20px;font-variant-numeric:tabular-nums;color:var(--accent);margin-top:2px}
.readout .box .ax{display:block;font-size:10px;color:var(--muted);margin-top:1px}
.readout .box.p b{color:var(--warn)}
.readout .box.p.off b{color:var(--muted)}
.back{display:block;text-align:center;margin-top:14px;color:var(--muted);font-size:13px;text-decoration:none}
.stale{text-align:center;color:var(--warn);font-size:12px;margin-top:8px;display:none}
</style></head><body><div class='wrap'><div class='card'>
<h1>ジョイスティックモニタ（実機不要・リモコン単体）</h1>
<div class='padwrap'><canvas id='pad' width='240' height='240'></canvas></div>
<div class='readout'>
  <div class='box'>X = 前後 (raw)<b id='vx'>128</b><span class='ax'>255:前 / 0:後</span></div>
  <div class='box'>Y = 左右 (raw)<b id='vy'>128</b><span class='ax'>255:右 / 0:左</span></div>
  <div class='box'>X (center基準)<b id='vcx'>0</b></div>
  <div class='box'>Y (center基準)<b id='vcy'>0</b></div>
  <div class='box p off' id='pbox' style='grid-column:1/3'>押し込み(P)<b id='vp'>OFF</b></div>
</div>
<div class='stale' id='stale'>通信が途切れています…</div>
<a class='back' href='/'>&larr; メニューへ戻る</a>
</div></div>
<script>
(function(){
  var cv=document.getElementById('pad'),ctx=cv.getContext('2d');
  var W=cv.width,H=cv.height,CX=W/2,CY=H/2,R=W/2-14;
  var vx=document.getElementById('vx'),vy=document.getElementById('vy'),
      vcx=document.getElementById('vcx'),vcy=document.getElementById('vcy'),
      vp=document.getElementById('vp'),pbox=document.getElementById('pbox'),
      staleEl=document.getElementById('stale');
  var lastOkTs=Date.now();

  function draw(x,y){ // x,y raw 0-255, 128=center
    ctx.clearRect(0,0,W,H);
    // bezel
    ctx.strokeStyle='#e5e7eb'; ctx.lineWidth=1;
    ctx.beginPath(); ctx.arc(CX,CY,R,0,Math.PI*2); ctx.stroke();
    // crosshair
    ctx.beginPath(); ctx.moveTo(CX,CY-R); ctx.lineTo(CX,CY+R);
    ctx.moveTo(CX-R,CY); ctx.lineTo(CX+R,CY); ctx.stroke();
    // dead-zone ring (approx, purely visual reference)
    ctx.strokeStyle='#f0a020'; ctx.beginPath(); ctx.arc(CX,CY,R*0.12,0,Math.PI*2); ctx.stroke();
    // 方向ラベル（前後=X軸, 左右=Y軸）
    ctx.fillStyle='#9ca3af'; ctx.font='11px sans-serif'; ctx.textAlign='center';
    ctx.fillText('前 X=255',CX,14);
    ctx.fillText('後 X=0',CX,H-5);
    ctx.save(); ctx.textAlign='left';  ctx.fillText('左 Y=0',4,CY-6);      ctx.restore();
    ctx.save(); ctx.textAlign='right'; ctx.fillText('右 Y=255',W-4,CY-6);  ctx.restore();
    // このハードのジョイスティックは軸の割り当てが画面とは入れ替わっている:
    //   X軸 = 前後 (x=255:前進 / x=0:後進)  -> 画面の縦方向
    //   Y軸 = 左右 (y=255:右   / y=0:左  )  -> 画面の横方向
    var nx=(x-128)/128, ny=(y-128)/128; // -1..~1
    var px=CX+ny*R;  // 横 = Y軸(左右)
    var py=CY-nx*R;  // 縦 = X軸(前後)。上が前進になるよう反転
    ctx.fillStyle='#2563eb';
    ctx.beginPath(); ctx.arc(px,py,10,0,Math.PI*2); ctx.fill();
  }

  function update(){
    fetch('/joystick.json',{cache:'no-store'}).then(function(r){return r.json();}).then(function(d){
      lastOkTs=Date.now(); staleEl.style.display='none';
      vx.textContent=d.x; vy.textContent=d.y;
      vcx.textContent=(d.x-128); vcy.textContent=(d.y-128);
      var pressed=!!d.p;
      vp.textContent=pressed?'ON':'OFF';
      pbox.className='box p'+(pressed?'':' off');
      draw(d.x,d.y);
    }).catch(function(){});
  }
  draw(128,128);
  setInterval(update,50);
  setInterval(function(){ if(Date.now()-lastOkTs>500){ staleEl.style.display='block'; } },300);
})();
</script></body></html>)HTML";

// Firmware-update page: same interaction model as the production Wi-Fi OTA UI
// (version display, drag-free file-select button, live progress bar, inline
// success/failure with retry) -- see wheeebo's wifiOtaMiddleware for the
// original design this was carried over from.
const char UPDATE_PAGE_TMPL[] = R"HTML(<!DOCTYPE html><html lang='ja'><head>
<meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>
<title>Wheeebo リモコンテスト用 更新</title><style>
:root{--fg:#1f2328;--muted:#6b7280;--bg:#f4f5f7;--card:#fff;--line:#e5e7eb;--accent:#2563eb;--ok:#15803d;--err:#b91c1c}
*{box-sizing:border-box}body{margin:0;font-family:-apple-system,BlinkMacSystemFont,'Segoe UI',Roboto,sans-serif;background:var(--bg);color:var(--fg);-webkit-text-size-adjust:100%}
.wrap{max-width:440px;margin:0 auto;padding:22px 16px}
.card{background:var(--card);border:1px solid var(--line);border-radius:14px;padding:20px;box-shadow:0 1px 3px rgba(0,0,0,.06)}
h1{font-size:19px;margin:0 0 2px}.sub{color:var(--muted);font-size:13px;margin:0 0 16px}
.meta{font-size:13px;color:var(--muted);background:#fafafa;border:1px solid var(--line);border-radius:10px;padding:11px 13px;margin-bottom:16px;line-height:1.8}
.meta b{color:var(--fg);font-weight:600}.ver{font-weight:700;color:var(--accent)}
.pick{display:block;width:100%;text-align:center;border:1.5px dashed #c7ccd3;border-radius:10px;padding:15px 12px;font-size:14px;font-weight:600;color:var(--accent);background:#fff;cursor:pointer;margin-bottom:8px}
.pick.has{border-style:solid;border-color:var(--accent);background:#eff4ff}
.fname{font-size:12px;color:var(--muted);text-align:center;margin-bottom:14px;word-break:break-all}
button{width:100%;border:0;border-radius:10px;padding:13px;font-size:15px;font-weight:600;color:#fff;background:var(--accent)}
button:disabled{opacity:.5}
.prog{display:none;margin-top:18px}.bar{height:10px;border-radius:6px;background:var(--line);overflow:hidden}
.fill{height:100%;width:0;background:var(--accent);transition:width .15s}
.pct{text-align:center;font-size:13px;color:var(--muted);margin-top:8px}
.result{display:none;margin-top:18px;text-align:center}
.result .ic{font-size:34px;line-height:1}.result h2{font-size:17px;margin:8px 0 4px}
.result p{color:var(--muted);font-size:13px;margin:4px 0}
.ok .ic,.ok h2{color:var(--ok)}.err .ic,.err h2{color:var(--err)}
.retry{margin-top:14px;background:#4b5563}
.back{display:block;text-align:center;margin-top:14px;color:var(--muted);font-size:13px;text-decoration:none}
</style></head><body><div class='wrap'><div class='card'>
<h1>リモコンテスト用ファームウェア更新</h1><p class='sub'>この評価ツール専用のビルドのみ受け付けます</p>
<div class='meta'>現在のバージョン: <span class='ver'>v%%VER%%</span><br>接続先: <b>%%SSID%%</b></div>
<div id='form'><input type='file' id='file' accept='.bin' hidden>
<label for='file' class='pick' id='pick'>ファイルを選択（.bin）</label>
<div class='fname' id='fname'>ファイルが選択されていません</div>
<button id='go'>アップロードして書き込み</button></div>
<div class='prog' id='prog'><div class='bar'><div class='fill' id='fill'></div></div><div class='pct' id='pct'>0%</div></div>
<div class='result' id='res'></div>
<a class='back' href='/'>&larr; メニューへ戻る</a>
</div></div>
<script>
(function(){var f=document.getElementById('file'),go=document.getElementById('go'),
prog=document.getElementById('prog'),fill=document.getElementById('fill'),pct=document.getElementById('pct'),
res=document.getElementById('res'),form=document.getElementById('form'),
fname=document.getElementById('fname'),pick=document.getElementById('pick');
function esc(s){return String(s).replace(/[<>&]/g,function(c){return{'<':'&lt;','>':'&gt;','&':'&amp;'}[c]})}
f.onchange=function(){var has=f.files.length>0;fname.textContent=has?f.files[0].name:'ファイルが選択されていません';pick.classList.toggle('has',has)};
go.onclick=function(){if(!f.files.length){alert('.bin ファイルを選択してください');return}
var fd=new FormData();fd.append('firmware',f.files[0]);
go.disabled=true;f.disabled=true;prog.style.display='block';res.style.display='none';
var x=new XMLHttpRequest();x.open('POST','/update');
x.upload.onprogress=function(e){if(e.lengthComputable){var p=Math.round(e.loaded/e.total*100);
fill.style.width=p+'%';pct.textContent=p<100?p+'%':'書き込み処理中...'}};
x.onload=function(){var t=(x.responseText||'').trim();
if(x.status==200&&t.indexOf('OK')==0){ok()}else{err(t.replace(/^ERR:?/,'')||'不明なエラー')}};
x.onerror=function(){err('通信が切れました。再接続して状態を確認してください')};
x.send(fd)};
function ok(){prog.style.display='none';form.style.display='none';res.className='result ok';res.style.display='block';
res.innerHTML="<div class='ic'>✔</div><h2>書き込み完了</h2><p>新しいバージョン (v%%VER%%) で再起動します</p>"}
function err(m){prog.style.display='none';res.className='result err';res.style.display='block';
res.innerHTML="<div class='ic'>✖</div><h2>書き込み失敗</h2><p>"+esc(m)+"</p>";
var b=document.createElement('button');b.className='retry';b.textContent='やり直す';
b.onclick=function(){res.style.display='none';form.style.display='block';go.disabled=false;f.disabled=false;fill.style.width='0';pct.textContent='0%'};
res.appendChild(b)}
})();
</script></body></html>)HTML";

String applyTokens(const char *tmpl) {
  String p = tmpl;
  p.replace("%%VER%%", DEVMODE_FW_VERSION);
  p.replace("%%SSID%%", g_ssid);
  return p;
}

} // namespace

void WifiDevModeMiddleware::startDevMode() {
  Serial.println("=== Entering Wi-Fi Remote Test Mode ===");

  // Release the radio and RAM used by BLE before bringing up WiFi.
  NimBLEDevice::deinit(true);

  initBlueLeds();
  playEntrySweep();

  uint8_t mac[6];
  WiFi.macAddress(mac);
  char ssid[28];
  snprintf(ssid, sizeof(ssid), "Wheeebo-RemoteTest-%02X%02X", mac[4], mac[5]);
  g_ssid = ssid;

  WiFi.mode(WIFI_AP);
  WiFi.softAP(ssid, AP_PASSWORD);
  IPAddress ip = WiFi.softAPIP();
  Serial.printf("Dev mode AP started. SSID=%s  PASS=%s  URL=http://%s/\n",
                ssid, AP_PASSWORD, ip.toString().c_str());

  // Captive portal: joining the WiFi pops the menu page automatically.
  dnsServer.start(53, "*", ip);

  devServer.on("/", HTTP_GET, []() {
    devServer.send(200, "text/html", applyTokens(MENU_PAGE_TMPL));
  });

  devServer.on("/joystick", HTTP_GET, []() {
    devServer.send(200, "text/html", applyTokens(JOYSTICK_PAGE_TMPL));
  });

  // Live parameter feed. Reads the remote's own ADC directly (same call the
  // flight code uses to build outgoing packets) -- no drone/body needed.
  devServer.on("/joystick.json", HTTP_GET, []() {
    RemoteData d = JoystickSetupMiddleware::getJoystickInformation();
    String body = "{\"x\":";
    body += d.stick_x;
    body += ",\"y\":";
    body += d.stick_y;
    body += ",\"p\":";
    body += (d.stick_p ? "1" : "0");
    body += "}";
    devServer.sendHeader("Cache-Control", "no-store");
    devServer.send(200, "application/json", body);
  });

  devServer.on("/update", HTTP_GET, []() {
    devServer.send(200, "text/html", applyTokens(UPDATE_PAGE_TMPL));
  });

  devServer.on(
      "/update", HTTP_POST,
      []() {
        bool ok = markerFound && !Update.hasError() && uploadError.isEmpty();
        if (ok) {
          devServer.send(200, "text/plain", "OK");
        } else {
          String msg =
              uploadError.isEmpty() ? String("unknown error") : uploadError;
          devServer.send(200, "text/plain", String("ERR:") + msg);
        }
        delay(1000);
        if (ok) {
          ESP.restart();
        } else {
          playErrorFeedback();
          uploading = false;
        }
      },
      []() {
        HTTPUpload &upload = devServer.upload();
        if (upload.status == UPLOAD_FILE_START) {
          Serial.printf("Dev-mode upload start: %s\n",
                        upload.filename.c_str());
          markerMatchIdx = 0;
          markerFound = false;
          uploadError = "";
          uploading = true;
          if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
            uploadError = String("Update.begin failed: ") + Update.errorString();
            Serial.println(uploadError);
            Update.printError(Serial);
          }
        } else if (upload.status == UPLOAD_FILE_WRITE) {
          feedWatchdog();
          scanForMarker(upload.buf, upload.currentSize);
          if (Update.write(upload.buf, upload.currentSize) !=
              upload.currentSize) {
            uploadError = String("write failed: ") + Update.errorString();
            Update.printError(Serial);
          }
          transferBlinkStep();
        } else if (upload.status == UPLOAD_FILE_END) {
          if (!markerFound) {
            Update.abort();
            uploadError = "\xE3\x83\xAA\xE3\x83\xA2\xE3\x82\xB3\xE3\x83\xB3"
                          "\xE3\x83\x86\xE3\x82\xB9\xE3\x83\x88\xE7\x94\xA8"
                          "\xE3\x83\x95\xE3\x82\xA1\xE3\x83\xBC\xE3\x83\xA0"
                          "\xE3\x81\xA7\xE3\x81\xAF\xE3\x81\x82\xE3\x82\x8A"
                          "\xE3\x81\xBE\xE3\x81\x9B\xE3\x82\x93 "
                          "(\xE8\xAD\x98\xE5\x88\xA5\xE3\x83\x9E\xE3\x83\xBC"
                          "\xE3\x82\xAB\xE3\x83\xBC\xE3\x81\xAA\xE3\x81\x97)";
            Serial.println("Dev-mode upload aborted: marker not found");
          } else if (Update.end(true)) {
            Serial.printf("Dev-mode upload success: %u bytes written\n",
                          upload.totalSize);
          } else {
            uploadError = String("finalize failed: ") + Update.errorString();
            Update.printError(Serial);
          }
        }
      });

  // Any other path (including OS captive-portal probe URLs) redirects to the
  // menu -- this is what makes the page pop open automatically on connect.
  devServer.onNotFound([]() {
    devServer.sendHeader(
        "Location", String("http://") + WiFi.softAPIP().toString() + "/",
        true);
    devServer.send(302, "text/plain", "");
  });

  devServer.begin();
  Serial.println("Dev mode web server ready.");

  while (true) {
    dnsServer.processNextRequest();
    devServer.handleClient();
    feedWatchdog();
    if (!uploading) {
      waitingAnimationStep();
      checkCancelToSleep();
    }
    delay(1);
  }
}
