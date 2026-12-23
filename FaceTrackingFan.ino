// GOOUUU ESP32-S3-CAM V1.5 / N16R8
// Arduino ESP32 core 3.0.7; OPI PSRAM; TTL UART
#include <Arduino.h>
#include <WiFi.h>
#include <string.h>
#include "esp_camera.h"
#include "driver/ledc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"
#include "esp_http_server.h"
#include "img_converters.h"
#include "human_face_detect_msr01.hpp"
#include "human_face_detect_mnp01.hpp"

// Set your own 2.4 GHz Wi-Fi credentials.
const char *ssid = "YOUR_WIFI";
const char *password = "YOUR_PASSWORD";

// Match the orientation that worked in the camera test.
const int VFLIP = 1;
const int HMIRROR = 0;
const int DEAD_ZONE = 15;

// GPIO1/2 are free when no external I2C devices are connected.
const int PAN_PIN = 1;
const int TILT_PIN = 2;

// L9110: external 5 V supply, common ground with ESP32.
const int FAN_INA = 14;
const int FAN_INB = 21;
constexpr bool FAN_REVERSE = false;
constexpr unsigned long FAN_HOLD_MS = 3000;
static portMUX_TYPE fanMux = portMUX_INITIALIZER_UNLOCKED;
static bool fanRequested = false;
static unsigned long lastFaceMs = 0;

// HTTP task refreshes the deadline; loop alone writes the fan GPIOs.
static void setFanRequest(bool enabled, bool face) {
  unsigned long now = millis();
  portENTER_CRITICAL(&fanMux);
  if (!enabled) fanRequested = false;
  else if (face) { fanRequested = true; lastFaceMs = now; }
  portEXIT_CRITICAL(&fanMux);
}

static bool fanShouldRun() {
  portENTER_CRITICAL(&fanMux);
  unsigned long now = millis();
  if (fanRequested && (now - lastFaceMs >= FAN_HOLD_MS)) fanRequested = false;
  bool on = fanRequested;
  portEXIT_CRITICAL(&fanMux);
  return on;
}

static void fanOutput(bool on) {
  // Always clear the inactive input first; never reverse while energized.
  digitalWrite(FAN_REVERSE ? FAN_INA : FAN_INB, LOW);
  digitalWrite(FAN_REVERSE ? FAN_INB : FAN_INA, on ? HIGH : LOW);
}
// Change sign independently if an axis moves away from the face.
const int PAN_DIR = -1;
const int TILT_DIR = 1;
const float KP_PAN = 0.04f;
const float KP_TILT = 0.04f;
const float MAX_STEP = 2.0f;
// Home commands in degrees; adjust only within the actual mechanical limits.
constexpr float PAN_HOME = 90;
constexpr float TILT_HOME = 145;
constexpr float PAN_MIN = 40, PAN_MAX = 140; // assumed 40..140, verify on your mount
constexpr float TILT_MIN = 120, TILT_MAX = 170; // provisional, verify before tracking
static_assert(PAN_MIN >= 0 && PAN_MIN <= PAN_HOME && PAN_HOME <= PAN_MAX && PAN_MAX <= 180, "Invalid pan limits");
static_assert(TILT_MIN >= 0 && TILT_MIN <= TILT_HOME && TILT_HOME <= TILT_MAX && TILT_MAX <= 180, "Invalid tilt limits");
const unsigned long UPDATE_MS = 120;
static float pan = PAN_HOME, tilt = TILT_HOME;
static bool servoReady = false;
static unsigned long lastServoUpdate = 0;
static int faceStreak = 0;

// Camera XCLK uses LEDC timer 0 / channel 0.
// Servos use a separate 50 Hz timer and channels 2 + 3.
static uint32_t servoDuty(float angle) {
  float pulse = 1000.0f + angle * (1000.0f / 180.0f);
  return (uint32_t)(pulse * 16384.0f / 20000.0f + 0.5f);
}
static bool initServos() {
  ledc_timer_config_t t = {};
  t.speed_mode = LEDC_LOW_SPEED_MODE;
  t.duty_resolution = LEDC_TIMER_14_BIT;
  t.timer_num = LEDC_TIMER_1;
  t.freq_hz = 50;
  t.clk_cfg = LEDC_AUTO_CLK;
  if(ledc_timer_config(&t) != ESP_OK) return false;
  ledc_channel_config_t c = {};
  c.speed_mode = LEDC_LOW_SPEED_MODE;
  c.timer_sel = LEDC_TIMER_1;
  c.intr_type = LEDC_INTR_DISABLE;
  c.duty = servoDuty(PAN_HOME);
  c.hpoint = 0;
  c.gpio_num = PAN_PIN;
  c.channel = LEDC_CHANNEL_2;
  if(ledc_channel_config(&c) != ESP_OK) return false;
  c.gpio_num = TILT_PIN;
  c.channel = LEDC_CHANNEL_3;
  c.duty = servoDuty(TILT_HOME);
  if(ledc_channel_config(&c) != ESP_OK) {
    ledc_stop(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_2, 0);
    return false;
  }
  return true;
}
static bool writeServo(ledc_channel_t ch,float angle) {
  return ledc_set_duty(LEDC_LOW_SPEED_MODE,ch,servoDuty(angle)) == ESP_OK &&
         ledc_update_duty(LEDC_LOW_SPEED_MODE,ch) == ESP_OK;
}
static bool trackFace(bool enabled,bool found,int ex,int ey) {
  if(!enabled || !found || !servoReady){faceStreak=0;return false;}
  if(faceStreak<2)faceStreak++;
  if(faceStreak<2)return false;
  unsigned long now=millis();
  if(now-lastServoUpdate<UPDATE_MS)return true;
  lastServoUpdate=now;
  float dx=(abs(ex)<=DEAD_ZONE)?0:constrain(PAN_DIR*KP_PAN*ex,-MAX_STEP,MAX_STEP);
  float dy=(abs(ey)<=DEAD_ZONE)?0:constrain(TILT_DIR*KP_TILT*ey,-MAX_STEP,MAX_STEP);
  float nextPan=constrain(pan+dx,PAN_MIN,PAN_MAX);
  float nextTilt=constrain(tilt+dy,TILT_MIN,TILT_MAX);
  if(nextPan!=pan){
    if(!writeServo(LEDC_CHANNEL_2,nextPan)){servoReady=false;return false;}
    pan=nextPan;
  }
  if(nextTilt!=tilt){
    if(!writeServo(LEDC_CHANNEL_3,nextTilt)){servoReady=false;return false;}
    tilt=nextTilt;
  }
  return true;
}

static httpd_handle_t server = nullptr;

static const char PAGE[] = R"HTML(
<!doctype html>
<html lang="zh-Hant">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>ESP32-S3 人臉追蹤</title>
<style>
*{box-sizing:border-box}
body{margin:0;background:#111b28;color:#e5edf5;font:16px system-ui,sans-serif}
main{max-width:740px;margin:0 auto;padding:20px}
h1{font-size:24px;margin:0 0 8px}
p{color:#a7b6c8;margin:0 0 16px}
canvas{display:block;width:100%;height:auto;background:#090e15;border:1px solid #34465a;border-radius:10px}
.toolbar{display:flex;flex-wrap:wrap;gap:10px;align-items:center;margin:14px 0}
button{border:0;border-radius:7px;padding:10px 20px;font:inherit;cursor:pointer;background:#50da9a;color:#10271e;font-weight:bold}
button.secondary{background:#314258;color:white}
button:disabled{opacity:.45;cursor:default}
#status{color:#a7b6c8}
.stats{display:grid;grid-template-columns:repeat(auto-fit,minmax(135px,1fr));gap:10px}
.stat{padding:12px;background:#1c293b;border:1px solid #34465a;border-radius:8px}
.stat span{display:block;color:#a7b6c8;font-size:13px;margin-bottom:6px}
.stat strong{font-size:20px;font-variant-numeric:tabular-nums}
</style>
</head>
<body>
<main>
<h1>ESP32-S3 人臉追蹤</h1>
<p>綠色：偵測人臉　藍色：影像中心與死區　黃色：偏差</p>
<canvas id="view" width="320" height="240"></canvas>
<div class="toolbar"><button id="start">開始偵測</button><button class="secondary" id="stop" disabled>停止</button><span id="status">等待開始</span></div>
<label class="toolbar"><input type="checkbox" id="track"> 啟用自動追蹤與風扇（先確認雲台及扇葉無障礙）</label>
<div class="stats">
<div class="stat"><span>人臉數量</span><strong id="count">—</strong></div>
<div class="stat"><span>第一階段候選</span><strong id="cand">—</strong></div>
<div class="stat"><span>人臉中心 X, Y</span><strong id="center">—</strong></div>
<div class="stat"><span>Error X / Y</span><strong id="error">—</strong></div>
<div class="stat"><span>推論時間</span><strong id="ms">—</strong></div>
<div class="stat"><span>畫面更新率</span><strong id="fps">—</strong></div>
<div class="stat"><span>Pan / Tilt 指令角度</span><strong id="angles">—</strong></div>
<div class="stat"><span>馬達狀態</span><strong id="motor">—</strong></div>
<div class="stat"><span>風扇控制</span><strong id="fan">關閉</strong></div>
</div>
</main>
<script>
const byId=id=>document.getElementById(id);
const canvas=byId('view'), ctx=canvas.getContext('2d');
let active=false, busy=false, generation=0, lastFrame=0, averageFPS=0;
function buttons(){
  byId('start').disabled=active||busy;
  byId('stop').disabled=!active;
}
function displayImage(blob) {
  return new Promise((resolve,reject)=>{
    const url=URL.createObjectURL(blob), img=new Image();
    img.onload=()=>{URL.revokeObjectURL(url);resolve(img)};
    img.onerror=()=>{URL.revokeObjectURL(url);reject(new Error('影像解碼失敗'))};
    img.src=url;
  });
}
function render(img,m){
  const [n,candidates,x1,y1,x2,y2,cx,cy,ex,ey,ms,dead,pan,tilt,motor,fan]=m;
  canvas.width=img.naturalWidth;canvas.height=img.naturalHeight;
  const w=canvas.width,h=canvas.height,mx=w/2,my=h/2;
  ctx.drawImage(img,0,0,w,h);
  ctx.lineWidth=1.3;ctx.strokeStyle='#62baff';
  ctx.strokeRect(mx-dead,my-dead,dead*2,dead*2);
  ctx.beginPath();ctx.moveTo(mx-8,my);ctx.lineTo(mx+8,my);
  ctx.moveTo(mx,my-8);ctx.lineTo(mx,my+8);ctx.stroke();
  if(n>0){
    ctx.strokeStyle='#40ef8c';ctx.lineWidth=2;
    ctx.strokeRect(x1,y1,x2-x1+1,y2-y1+1);
    ctx.fillStyle='#40ef8c';ctx.font='12px sans-serif';
    ctx.fillText('FACE',x1,Math.max(12,y1-4));
    ctx.strokeStyle='#ffda68';ctx.lineWidth=1.5;
    ctx.setLineDash([3,3]);ctx.beginPath();ctx.moveTo(mx,my);ctx.lineTo(cx,cy);ctx.stroke();ctx.setLineDash([]);
    ctx.fillStyle='#40ef8c';ctx.beginPath();ctx.arc(cx,cy,3,0,Math.PI*2);ctx.fill();
  }
  byId('count').textContent=n;
  byId('cand').textContent=candidates;
  byId('center').textContent=n?cx+', '+cy:'—';
  byId('error').textContent=n?ex+' / '+ey:'—';
  byId('ms').textContent=ms+' ms';
  byId('angles').textContent=pan.toFixed(1)+'° / '+tilt.toFixed(1)+'°';
  byId('motor').textContent=motor===2?'追蹤中':motor===1?'保持角度':'PWM 異常';
  byId('fan').textContent=fan?'開啟':'關閉';
  byId('status').textContent=n?'偵測到人臉':'未偵測到人臉';
  const now=performance.now();
  if(lastFrame){
    const instant=1000/(now-lastFrame);
    averageFPS=averageFPS?averageFPS*.8+instant*.2:instant;
    byId('fps').textContent=averageFPS.toFixed(1)+' FPS';
  }
  lastFrame=now;
}
async function next(token){
  if(!active||token!==generation)return;
  busy=true;buttons();
  let retry=20;
  try{
    const r=await fetch('/frame?track='+(byId('track').checked?'1':'0'),{cache:'no-store'});
    if(!r.ok)throw new Error('HTTP '+r.status);
    const header=r.headers.get('X-Detection');
    if(!header)throw new Error('未收到偵測資料');
    const m=header.split(',').map(Number);
    if(m.length!==16||m.some(v=>!Number.isFinite(v)))throw new Error('偵測資料格式錯誤');
    const img=await displayImage(await r.blob());
    if(active&&token===generation)render(img,m);
  }catch(e){
    if(active&&token===generation)byId('status').textContent=e.message+'；重試中';
    retry=500;
  }finally{
    busy=false;buttons();
    if(active&&token===generation)setTimeout(()=>next(token),retry);
  }
}
byId('start').onclick=()=>{
  if(active||busy)return;
  active=true;generation++;lastFrame=0;averageFPS=0;
  byId('status').textContent='擷取中';byId('fps').textContent='—';
  buttons();next(generation);
};
function stopFan(){
  byId('fan').textContent='關閉中';
  fetch('/off',{method:'POST',cache:'no-store'})
    .then(r=>{if(!r.ok)throw new Error('stop failed');if(!byId('track').checked)byId('fan').textContent='關閉';})
    .catch(()=>{if(!byId('track').checked)byId('fan').textContent='逾時自動關閉';});
}
byId('track').onchange=()=>{if(!byId('track').checked)stopFan();};
byId('stop').onclick=()=>{
  active=false;generation++;byId('track').checked=false;
  byId('status').textContent='已停止';byId('motor').textContent='保持角度';buttons();stopFan();
};
</script>
</body>
</html>
)HTML";

static esp_err_t indexHandler(httpd_req_t *req) {
  httpd_resp_set_type(req, "text/html; charset=utf-8");
  return httpd_resp_send(req, PAGE, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t offHandler(httpd_req_t *req) {
  setFanRequest(false,false);
  faceStreak = 0;
  return httpd_resp_send(req, "OK", HTTPD_RESP_USE_STRLEN);
}

static esp_err_t frameHandler(httpd_req_t *req) {
  char query[40] = {}, value[8] = {};
  bool enabled = httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK &&
    httpd_query_key_value(query,"track",value,sizeof(value)) == ESP_OK &&
    strcmp(value,"1")==0;
  if (!enabled) setFanRequest(false,false);
  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Capture failed");
  }
  if (fb->format != PIXFORMAT_RGB565 || fb->len < fb->width * fb->height * 2) {
    esp_camera_fb_return(fb);
    return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Unexpected frame format");
  }

  // Same model and threshold configuration as the working serial test.
  static HumanFaceDetectMSR01 detector1(0.1F, 0.5F, 10, 0.2F);
  static HumanFaceDetectMNP01 detector2(0.3F, 0.3F, 5);

  unsigned long start = millis();
  auto &candidates = detector1.infer(
    (uint16_t *)fb->buf, {(int)fb->height, (int)fb->width, 3});
  int candidateCount = (int)candidates.size();
  auto &results = detector2.infer(
    (uint16_t *)fb->buf, {(int)fb->height, (int)fb->width, 3}, candidates);
  unsigned long inferenceMs = millis() - start;

  int count = (int)results.size();
  int w = (int)fb->width, h = (int)fb->height;
  int x1=0,y1=0,x2=0,y2=0,cx=0,cy=0,ex=0,ey=0;
  int bestArea=-1;
  for (auto &face : results) {
    int a=constrain((int)face.box[0],0,w-1);
    int b=constrain((int)face.box[1],0,h-1);
    int c=constrain((int)face.box[2],0,w-1);
    int d=constrain((int)face.box[3],0,h-1);
    if(c<a || d<b) continue;
    int area=(c-a+1)*(d-b+1);
    if(area>bestArea){bestArea=area;x1=a;y1=b;x2=c;y2=d;}
  }
  if(bestArea>=0){
    cx=(x1+x2)/2;cy=(y1+y2)/2;ex=cx-w/2;ey=cy-h/2;
    Serial.printf("Faces: %d Center: (%d,%d) Error: (%d,%d) AI: %lu ms\n",
                  count,cx,cy,ex,ey,inferenceMs);
  }else{
    count=0;
    Serial.printf("No face | Candidates: %d | AI: %lu ms\n",candidateCount,inferenceMs);
  }

  // Hold current angles on no face or disabled tracking.
  bool tracking = trackFace(enabled, count>0, ex, ey);
  int motorState = !servoReady ? 0 : (tracking ? 2 : 1);
  // Start on a confirmed face. Keep running through brief detection gaps.
  setFanRequest(enabled && servoReady, tracking && count>0);
  Serial.printf("Pan: %.1f Tilt: %.1f Tracking: %d\n",pan,tilt,(int)tracking);

  // Encode exactly the frame used for inference, so the box matches the image.
  uint8_t *jpg=nullptr;
  size_t jpgLen=0;
  bool converted=frame2jpg(fb,80,&jpg,&jpgLen);
  esp_camera_fb_return(fb);
  if(!converted || !jpg || !jpgLen){
    free(jpg);
    return httpd_resp_send_err(req,HTTPD_500_INTERNAL_SERVER_ERROR,"JPEG encoding failed");
  }
  char meta[160];
  snprintf(meta,sizeof(meta),"%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%lu,%d,%.1f,%.1f,%d,%d",
           count,candidateCount,x1,y1,x2,y2,cx,cy,ex,ey,inferenceMs,DEAD_ZONE,pan,tilt,motorState,(int)fanShouldRun());
  httpd_resp_set_type(req,"image/jpeg");
  httpd_resp_set_hdr(req,"Cache-Control","no-store");
  httpd_resp_set_hdr(req,"X-Detection",meta);
  esp_err_t err=httpd_resp_send(req,(const char *)jpg,jpgLen);
  free(jpg);
  return err;
}

static bool initCamera() {
  camera_config_t c = {};
  c.ledc_channel=LEDC_CHANNEL_0;
  c.ledc_timer=LEDC_TIMER_0;
  c.pin_d0=11;c.pin_d1=9;c.pin_d2=8;c.pin_d3=10;
  c.pin_d4=12;c.pin_d5=18;c.pin_d6=17;c.pin_d7=16;
  c.pin_xclk=15;c.pin_pclk=13;c.pin_vsync=6;c.pin_href=7;
  c.pin_sccb_sda=4;c.pin_sccb_scl=5;
  c.pin_pwdn=-1;c.pin_reset=-1;
  c.xclk_freq_hz=20000000;
  c.pixel_format=PIXFORMAT_RGB565;
  c.frame_size=FRAMESIZE_QVGA;
  c.jpeg_quality=12;
  c.fb_count=1;
  c.fb_location=CAMERA_FB_IN_PSRAM;
  c.grab_mode=CAMERA_GRAB_WHEN_EMPTY;
  esp_err_t err=esp_camera_init(&c);
  if(err!=ESP_OK){
    Serial.printf("Camera init failed: 0x%x\n",(unsigned)err);
    return false;
  }
  sensor_t *s=esp_camera_sensor_get();
  if(s){
    s->set_vflip(s,VFLIP);
    s->set_hmirror(s,HMIRROR);
  }
  Serial.println("Camera initialized");
  return true;
}

static bool startServer() {
  httpd_config_t config=HTTPD_DEFAULT_CONFIG();
  // Inference and JPEG conversion run in the HTTP task.
  config.stack_size=16384;
  config.lru_purge_enable=true;
  if(httpd_start(&server,&config)!=ESP_OK)return false;
  httpd_uri_t root={};
  root.uri="/";root.method=HTTP_GET;root.handler=indexHandler;
  httpd_uri_t frame={};
  frame.uri="/frame";frame.method=HTTP_GET;frame.handler=frameHandler;
  httpd_uri_t off={};
  off.uri="/off";off.method=HTTP_POST;off.handler=offHandler;
  if(httpd_register_uri_handler(server,&root)!=ESP_OK ||
     httpd_register_uri_handler(server,&frame)!=ESP_OK ||
     httpd_register_uri_handler(server,&off)!=ESP_OK){
    httpd_stop(server);server=nullptr;return false;
  }
  return true;
}

void setup() {
  pinMode(FAN_INA, OUTPUT);
  pinMode(FAN_INB, OUTPUT);
  fanOutput(false);
  Serial.begin(115200);
  delay(1500);
  Serial.printf("PSRAM: %u bytes, free: %u bytes\n",
                (unsigned)ESP.getPsramSize(),(unsigned)ESP.getFreePsram());
  if(!psramFound()){Serial.println("Enable OPI PSRAM");return;}
  if(!initCamera())return;
  servoReady=initServos();
  Serial.println(servoReady?"Servos at home; tracking disabled until enabled on web":"Servo PWM initialization failed");
  if(servoReady) Serial.printf("Home Pan: %.1f Tilt: %.1f\n",pan,tilt);
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid,password);
  WiFi.setSleep(false);
  Serial.print("WiFi connecting");
  unsigned long t=millis();
  while(WiFi.status()!=WL_CONNECTED){
    if(millis()-t>30000){Serial.println("\nWiFi timeout: check SSID/password");return;}
    delay(500);Serial.print(".");
  }
  Serial.println();
  if(!startServer()){Serial.println("HTTP server failed");return;}
  Serial.print("Camera Ready! http://");
  Serial.println(WiFi.localIP());
}

void loop(){
  // Independent expiry continues even when browser closes or capture stalls.
  if (WiFi.status()!=WL_CONNECTED) setFanRequest(false,false);
  fanOutput(fanShouldRun());
  delay(20);
}
