#include "WebDisplay.h"
#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include "Foot.h"
#include "Position.h"
#include "DualFoot.h"
#include "Motor.h"

static const char* WIFI_SSID = "YOUR_HOTSPOT";
static const char* WIFI_PASSWORD = "replace-this-password";
static WebServer server(80);
static uint8_t g_controlMode=0;
static float g_strideLengthCm=60.0f;
static IPAddress webIp(){return WiFi.getMode()==WIFI_AP?WiFi.softAPIP():WiFi.localIP();}
static const char INDEX_HTML[] PROGMEM = R"HTML(
<!doctype html><html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Device 03 Dual-Leg Gait Monitor</title>
<style>
:root{--ink:#102a43;--muted:#627d98;--line:#d9e2ec;--paper:#f7f9fc;--accent:#e76f51;--ok:#2a9d8f}
.mode button,.stride button,.rec-bar button{border:1px solid var(--ink);background:#fff;padding:6px 10px;margin-left:5px;cursor:pointer}.mode button.active{background:var(--ink);color:#fff}.stride input{width:65px;padding:5px;border:1px solid var(--line)}
.rec-bar{margin-top:10px;display:flex;align-items:center;gap:10px;justify-content:flex-end}
*{box-sizing:border-box}body{margin:0;background:linear-gradient(135deg,#edf6f9,#fff8f0);color:var(--ink);font:16px/1.45 Georgia,"Times New Roman",serif}
main{max-width:1050px;margin:auto;padding:24px 18px 44px}header{display:flex;justify-content:space-between;align-items:flex-end;gap:16px;min-width:620px;border-bottom:2px solid var(--ink);padding-bottom:16px;margin-bottom:18px}h1{font-size:clamp(30px,6vw,52px);font-weight:400;letter-spacing:0;margin:0}.headerInfo{display:flex;flex-direction:column;align-items:flex-end;gap:2px}.status{color:var(--muted);text-align:right;font:16px Georgia,serif;white-space:nowrap}.grid{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:14px;margin-bottom:14px}.panel{background:rgba(255,255,255,.8);border:1px solid var(--line);padding:16px;box-shadow:0 8px 24px rgba(16,42,67,.06)}.wide{grid-column:span 2}.value{font-size:28px;color:var(--accent);margin:4px 0 12px}.rows{display:grid;grid-template-columns:1fr 1fr;gap:9px}.label{color:var(--muted);font-size:13px}.metric{font-size:19px;font-weight:bold}.bar{height:8px;background:#e5ecf2;margin-top:5px}.bar i{display:block;height:100%;background:var(--ok);width:0;transition:width .25s}.points{display:grid;grid-template-columns:repeat(9,1fr);gap:5px}.point{background:#eef4f7;padding:6px 2px;text-align:center;font:12px ui-monospace,Consolas,monospace}.point b{display:block;font-size:14px;color:var(--accent)}@media(max-width:700px){.grid{grid-template-columns:1fr}.wide{grid-column:auto}.points{grid-template-columns:repeat(6,1fr)}}
</style></head><body><main><header><h1>Dual-Leg Gait Monitor</h1><div class="headerInfo"><div class="status">WiFi: YOUR_HOTSPOT<br>Device IP: <span id="ip">Loading...</span><br><span id="age">Waiting for data...</span></div><div class="mode">Mode <button id="mode0" onclick="setMode(0)">Compat Mode</button><button id="mode1" onclick="setMode(1)">Closed-Loop</button></div><div class="rec-bar"><span id="recStatus" style="font-size:14px;color:var(--muted)"></span><button id="recBtn" onclick="toggleRecord()">Start Recording</button><button id="expBtn" onclick="exportData()" disabled>Export CSV</button></div></div></header>
<section class="grid"><article class="panel"><h2>Foot Status</h2><div class="value" id="posture">--</div><div class="rows"><div><div class="label">Gait</div><div class="metric" id="gait">--</div></div><div><div class="label">Swing</div><div class="metric" id="swing">--</div></div><div><div class="label">Total Press</div><div class="metric" id="total">--</div></div><div><div class="label">Phase Dur</div><div class="metric"><span id="duration">--</span> ms</div></div></div></article>
<article class="panel"><h2>Posture & Motion</h2><div class="rows"><div><div class="label">Roll</div><div class="metric" id="roll">--</div></div><div><div class="label">Pitch</div><div class="metric" id="pitch">--</div></div><div><div class="label">Yaw</div><div class="metric" id="yaw">--</div></div><div><div class="label">Knee Ang Vel</div><div class="metric" id="knee">--</div></div><div><div class="label">Turn Ang Vel</div><div class="metric" id="turn">--</div></div></div></article>
<article class="panel"><h2>Coordination</h2><div class="value" id="cop">--</div><div class="rows"><div><div class="label">Symmetry</div><div class="metric" id="symmetry">--</div></div><div><div class="label">FOG Joint</div><div class="metric" id="fog">--</div></div><div><div class="label">Peer Press</div><div class="metric" id="peer">--</div></div><div><div class="label">Phase Error</div><div class="metric" id="phaseError">--</div></div><div><div class="label">Distance Est</div><div class="metric" id="phaseDistance">--</div></div></div><div class="stride">Avg Stride <input id="strideInput" type="number" min="20" max="200" step="1" value="60"> cm <button onclick="setStride()">Save</button></div></article>
<article class="panel wide"><h2>Pressure Dist</h2><div class="rows"><div><div class="label">Front Ratio</div><div class="metric" id="front">--</div><div class="bar"><i id="frontBar"></i></div></div><div><div class="label">Heel Ratio</div><div class="metric" id="heel">--</div><div class="bar"><i id="heelBar"></i></div></div></div><div class="points" id="points"></div></article></section></main>
<script>
const $=id=>document.getElementById(id);const text=(id,v)=>$(id).textContent=v;const pct=v=>Math.round(v*100)+'%';function setMode(mode){fetch('/api/mode?set='+mode).then(update);}
function setStride(){const value=Number($('strideInput').value);if(value>=20&&value<=200)fetch('/api/stride?cm='+value).then(update);}
let recording=false,recordedData=[],startTime=0;
function toggleRecord(){recording=!recording;if(recording){recordedData=[];startTime=Date.now();$('recBtn').textContent='Stop Recording';$('recBtn').style.background='var(--accent)';$('recBtn').style.color='#fff';$('expBtn').disabled=true;$('recStatus').textContent='Recording...';}else{$('recBtn').textContent='Start Recording';$('recBtn').style.background='#fff';$('recBtn').style.color='var(--ink)';$('expBtn').disabled=false;$('recStatus').textContent=`Recorded ${recordedData.length} rows`;}}
function exportData(){if(!recordedData.length)return;let headers=Object.keys(recordedData[0]);let csv=headers.join(',')+'\n';recordedData.forEach(r=>{csv+=headers.map(h=>r[h]).join(',')+'\n';});let blob=new Blob(['\uFEFF'+csv],{type:'text/csv;charset=utf-8;'});let url=URL.createObjectURL(blob);let a=document.createElement('a');a.href=url;a.download='experiment_data.csv';a.click();URL.revokeObjectURL(url);}
function render(d){text('ip',d.ip);text('posture',d.posture);text('gait',d.gait);text('swing',d.swing);text('total',d.total+' g');text('duration',d.duration);text('roll',d.roll.toFixed(1)+'°');text('pitch',d.pitch.toFixed(1)+'°');text('yaw',d.yaw.toFixed(1)+'°');text('knee',d.knee.toFixed(1)+'°/s');text('turn',d.turn.toFixed(1)+'°/s');text('front',pct(d.front));text('heel',pct(d.heel));text('cop',d.peerFresh?d.cop:'Waiting Peer');text('symmetry',d.peerFresh?d.symmetry:'Disconnected');text('fog',d.peerFresh?d.fog:'Disconnected');text('peer',d.peerFresh?d.peerTotal+' g':'--');text('phaseError',d.peerFresh?(d.phaseError*100).toFixed(1)+'%':'--');text('phaseDistance',d.peerFresh?d.phaseDistanceCm.toFixed(1)+' cm':'--');if(document.activeElement!==$('strideInput'))$('strideInput').value=d.strideLengthCm.toFixed(0);$('mode0').classList.toggle('active',d.mode===0);$('mode1').classList.toggle('active',d.mode===1);$('frontBar').style.width=(d.front*100)+'%';$('heelBar').style.width=(d.heel*100)+'%';$('points').innerHTML=d.points.map((v,i)=>'<div class="point">'+(i+1)+'<b>'+v+'</b></div>').join('');text('age',(d.peerFresh?'Updated at ':'Peer Disconnected · ')+new Date().toLocaleTimeString());
if(recording){let t=((Date.now()-startTime)/1000).toFixed(2);let row={Time_s:t,Posture:d.posture,Gait:d.gait,Swing:d.swing,TotalPress_g:d.total,PhaseDur_ms:d.duration,Roll_deg:d.roll.toFixed(2),Pitch_deg:d.pitch.toFixed(2),Yaw_deg:d.yaw.toFixed(2),Knee_degs:d.knee.toFixed(2),Turn_degs:d.turn.toFixed(2),FrontRatio:d.front.toFixed(3),HeelRatio:d.heel.toFixed(3),COP:d.cop,Symmetry:d.symmetry,FOG:d.fog,PeerPress_g:d.peerTotal,PhaseError:d.phaseError.toFixed(3),DistanceEst_cm:d.phaseDistanceCm.toFixed(2)};d.points.forEach((p,i)=>row['P'+(i+1)]=p);recordedData.push(row);$('recStatus').textContent=`Recording... ${recordedData.length} rows`;}}
async function update(){try{render(await (await fetch('/api/data',{cache:'no-store'})).json())}catch(e){text('age','Device connection lost')}}update();setInterval(update,500);
</script></body></html>

)HTML";

static void handleRoot() { String page = INDEX_HTML; page.replace("<h1>Dual-Leg Gait Monitor</h1>", "<h1>Device 03 Dual-Leg Gait Monitor</h1>"); server.send(200, "text/html; charset=utf-8", page); }

static void handleMode() {
    if (server.hasArg("set")) g_controlMode = server.arg("set").toInt() == 1 ? 1 : 0;
    server.send(200, "text/plain; charset=utf-8", g_controlMode ? "mode 1" : "mode 0");
}

static void handleStride() {
    if (server.hasArg("cm")) {
        float value = server.arg("cm").toFloat();
        if (value >= 20.0f && value <= 200.0f) g_strideLengthCm = value;
    }
    server.send(200, "text/plain; charset=utf-8", String(g_strideLengthCm, 1) + " cm");
}

static void handleMotorTest() {
    Motor_StartPulse(0xFF, 255, 1000);
    Serial.println(F("[MOTOR TEST] 8路马达全开1秒"));
    server.send(200, "text/plain; charset=utf-8", "motor test started");
}

static void handleData() {
    const uint16_t* points = Foot_GetPoints();
    float localMotion = fabsf(Position_GetKneeGyro()) + fabsf(Position_GetTurnGyro());
    bool distanceValid = DualFoot_IsPeerFresh() &&
                         (localMotion >= 8.0f || DualFoot_GetPeerMotion() >= 8.0f) &&
                         (Position_GetFootTotal() >= 20 || DualFoot_GetPeerTotal() >= 20);
    String json;
    json.reserve(1800);
    json += "{\"ip\":\"" + webIp().toString() + "\",\"posture\":\"" + Position_GetFootPostureStr();
    json += "\",\"gait\":\"" + String(Position_GetGaitPhaseStr()) + "\",\"swing\":\"" + Position_GetSwingStateStr();
    json += "\",\"total\":" + String(Position_GetFootTotal());
    json += ",\"front\":" + String(Position_GetFootFrontRatio(), 3) + ",\"heel\":" + String(Position_GetFootHeelRatio(), 3);
    json += ",\"duration\":" + String(Position_GetGaitPhaseDuration());
    json += ",\"roll\":" + String(Position_GetRoll(), 2) + ",\"pitch\":" + String(Position_GetPitch(), 2) + ",\"yaw\":" + String(Position_GetYaw(), 2);
    json += ",\"knee\":" + String(Position_GetKneeGyro(), 2) + ",\"turn\":" + String(Position_GetTurnGyro(), 2);
    json += ",\"mode\":" + String(g_controlMode) + ",\"phase\":" + String(Position_GetContinuousPhase(), 3);
    json += ",\"phaseConfidence\":" + String(Position_GetPhaseConfidence(), 3);
    json += ",\"phaseError\":" + String(DualFoot_GetPhaseError(), 3);
    json += ",\"stability\":" + String(DualFoot_GetStability(), 3);
    
    float displayDistanceCm = 0.0f;
    if (g_controlMode == 1 && distanceValid) {
        displayDistanceCm = DualFoot_GetPhaseSeparation() * g_strideLengthCm;
    }
    json += ",\"phaseDistanceCm\":" + String(displayDistanceCm, 2);
    
    json += ",\"strideLengthCm\":" + String(g_strideLengthCm, 1);
    json += ",\"peerFresh\":" + String(DualFoot_IsPeerFresh() ? "true" : "false");
    json += ",\"distanceValid\":" + String(distanceValid ? "true" : "false");
    json += String(",\"cop\":\"") + DualFoot_GetCopStr() + "\",\"symmetry\":\"" + DualFoot_GetSymmetryStr();
    json += "\",\"fog\":\"" + String(DualFoot_GetFogJointStr()) + "\",\"peerTotal\":" + String(DualFoot_GetPeerTotal()) + ",\"points\":[";
    for (uint8_t i = 0; i < FOOT_POINT_COUNT; i++) { if (i) json += ','; json += String(points[i]); }
    json += "]}";
    server.sendHeader("Cache-Control", "no-store, no-cache, must-revalidate");
    server.send(200, "application/json; charset=utf-8", json);
}

void WebDisplay_Begin(void) {
    WiFi.mode(WIFI_STA);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    Serial.print(F("[WIFI] 连接 ESP"));
    uint32_t started = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - started < 15000) { delay(250); Serial.print('.'); }
    if (WiFi.status() != WL_CONNECTED) {
        WiFi.mode(WIFI_AP);
        WiFi.softAP(WIFI_SSID, WIFI_PASSWORD, 1);
        Serial.println(F(" 失败，已启动 ESP 热点"));
    } else { Serial.println(); }
    server.on("/", HTTP_GET, handleRoot);
    server.on("/api/data", HTTP_GET, handleData);
    server.on("/api/mode", HTTP_GET, handleMode);
    server.on("/api/stride", HTTP_GET, handleStride);
    server.on("/api/motor-test", HTTP_GET, handleMotorTest);
    server.begin();
    Serial.print(F("[WIFI] 网页地址: http://"));
    Serial.println(webIp());
}

void WebDisplay_Loop(void) {
    server.handleClient();
    if (Serial.available()) {
        String command = Serial.readStringUntil('\n');
        command.trim();
        if (command.startsWith("mode")) {
            g_controlMode = command.endsWith("1") ? 1 : 0;
            Serial.printf("[MODE] %u\r\n", g_controlMode);
        }
    }
}

uint8_t WebDisplay_GetMode(void) { return g_controlMode; }

float WebDisplay_GetStrideLengthCm(void) { return g_strideLengthCm; }

