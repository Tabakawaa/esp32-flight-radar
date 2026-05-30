#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <ArduinoJson.h>
#include <TFT_eSPI.h>
#include <math.h>

// ── Label collision detection (must be immediately after #include) ────
struct LabelRect { int x, y, w, h; };
bool labelOverlaps(LabelRect* pl, int n, int x, int y, int w, int h) {
  for (int i = 0; i < n; i++) {
    if (x < pl[i].x+pl[i].w+3 && x+w+3 > pl[i].x &&
        y < pl[i].y+pl[i].h+2 && y+h+2 > pl[i].y) return true;
  }
  return false;
}

// ══ USER CONFIG ══════════════════════════════════════════════════════
#define WIFI_SSID             "YOUR_SSID"
#define WIFI_PASS             "YOUR_PASSWORD"
#define OPENSKY_CLIENT_ID     "YOUR_CLIENT_ID"      // opensky-network.org
#define OPENSKY_CLIENT_SECRET "YOUR_CLIENT_SECRET"

#define CTR_LAT    50.0755f   // radar centre latitude  (Prague)
#define CTR_LON    14.4378f   // radar centre longitude (Prague)
#define RANGE_KM   200        // radar radius in km (100–400)
#define UPDATE_SEC  30        // OpenSky poll interval in seconds
#define SWEEP_MS    20        // animation frame interval (ms)
#define SWEEP_STEP  2.0f      // degrees per animation frame
#define MAX_AC      20        // max simultaneous aircraft displayed
// ════════════════════════════════════════════════════════════════════

TFT_eSPI    tft;
TFT_eSprite spr(&tft);

// ── Colour palette (RGB565) ──────────────────────────────────────────
#define C_BG     0x0000   // black background
#define C_RING   0x0320   // dark green rings
#define C_GRID   0x0140   // grid lines
#define C_SWEEP  0x07E0   // bright green sweep line
#define C_PLANE  0xFFE0   // yellow  — commercial
#define C_HELO   0x001F   // blue    — rotorcraft
#define C_GLDR   0xF81F   // magenta — glider
#define C_UAV    0xFD20   // orange  — UAV / drone
#define C_INFO   0x7BEF   // grey    — info text
#define C_HEAD   0x07FF   // cyan    — header
#define C_WARN   0xF800   // red     — offline / emergency
#define C_RNG    0x02A0   // range label
#define C_BORDER 0x18C3   // dim grey — country border
#define C_ARPT   0x0410   // dark cyan — airport symbol
#define C_RWY    0x07BF   // runway line
#define C_WAYPT  0x780F   // dim purple — VOR waypoint

#define CX 120
#define CY 120
#define R  108

// ── Data structures ───────────────────────────────────────────────────
struct AC {
  char  cs[9];        // callsign
  char  country[4];   // first 3 chars of registration country
  char  squawk[5];    // 4-digit squawk code
  float lat, lon;
  float alt;          // baro altitude (metres)
  float spd;          // velocity (m/s)
  float hdg;          // true track (degrees)
  float vrate;        // vertical rate (m/s)
  int   cat;          // ICAO emitter category
  int   sx, sy;       // screen coordinates
  bool  emergency;    // squawk 7500/7600/7700
};

struct Airport  { const char* icao; float lat, lon, rwy; };
struct Waypoint { const char* name; float lat, lon; };

// Major airports within ~400 km of Prague
const Airport AIRPORTS[] = {
  {"LKPR", 50.1008f, 13.7683f,  60.0f},  // Prague
  {"LKTB", 49.1513f, 16.6944f, 100.0f},  // Brno
  {"LKMT", 49.6963f, 18.1111f,  40.0f},  // Ostrava
  {"LKVO", 50.2167f, 14.3958f,  90.0f},  // Vodochody
  {"LKPD", 50.0134f, 15.7386f,  90.0f},  // Pardubice
  {"LKKU", 49.0294f, 17.4397f,  30.0f},  // Kunovice
  {"LKLN", 49.6752f, 13.2747f,  50.0f},  // Plzen-Line
  {"LKKV", 50.2030f, 12.9147f, 110.0f},  // Karlovy Vary
  {"LOWW", 48.1103f, 16.5697f, 110.0f},  // Vienna
  {"LZIB", 48.1702f, 17.2127f, 130.0f},  // Bratislava
  {"EDDB", 52.3667f, 13.5033f,  80.0f},  // Berlin
  {"EDDM", 48.3538f, 11.7861f,  80.0f},  // Munich
  {"EPWA", 52.1657f, 20.9671f, 110.0f},  // Warsaw
  {"EPKK", 50.0777f, 19.7848f,  70.0f},  // Krakow
};
const int N_AIRPORTS = sizeof(AIRPORTS)/sizeof(AIRPORTS[0]);

// VOR/NDB waypoints
const Waypoint WAYPOINTS[] = {
  {"OKL", 50.050f, 14.233f},
  {"TBV", 49.150f, 16.683f},
  {"OTR", 49.683f, 18.117f},
  {"KLO", 49.433f, 13.317f},
  {"HOL", 49.317f, 17.567f},
  {"FME", 50.283f, 14.550f},
  {"MST", 49.833f, 18.150f},
};
const int N_WAYPOINTS = sizeof(WAYPOINTS)/sizeof(WAYPOINTS[0]);

// Czech Republic border — simplified closed polygon
#define CZ_N 21
const float CZ_BORDER[CZ_N][2] = {
  {50.22f,12.19f},{50.55f,12.72f},{50.78f,13.04f},{51.00f,13.58f},
  {50.93f,14.30f},{50.87f,15.05f},{50.73f,15.73f},{50.42f,16.50f},
  {50.25f,17.22f},{50.00f,17.90f},{49.90f,18.56f},{49.55f,18.85f},
  {49.20f,18.60f},{48.86f,17.57f},{48.82f,16.63f},{48.62f,15.80f},
  {48.56f,14.23f},{48.68f,13.88f},{48.77f,13.52f},{49.67f,12.18f},
  {50.22f,12.19f}
};

// ── Global state ──────────────────────────────────────────────────────
AC       fleet[MAX_AC];
int      fleetN  = 0;
float    swpDeg  = 0.0f;
bool     wifiOk  = false;
uint32_t tFetch  = 0;
uint32_t tSweep  = 0;

char     oskyToken[2048] = "";
uint32_t tokenExpiry     = 0;

TaskHandle_t fetchTask = NULL;
volatile bool fetching  = false;

// ── Utility ───────────────────────────────────────────────────────────
bool toScreen(float lat, float lon, int &sx, int &sy) {
  float dx = (lon-CTR_LON)*cosf(CTR_LAT*DEG_TO_RAD)*111.32f;
  float dy = -(lat-CTR_LAT)*111.32f;
  float nx = dx/(float)RANGE_KM, ny = dy/(float)RANGE_KM;
  sx = CX+(int)(nx*R); sy = CY+(int)(ny*R);
  return (nx*nx+ny*ny) <= 0.97f;
}

uint16_t planeColor(int cat) {
  switch(cat){case 8:return C_HELO;case 9:return C_GLDR;case 14:return C_UAV;}
  return C_PLANE;
}

const char* catLabel(int cat) {
  switch(cat){
    case 2:return "LGT"; case 3:return "SML"; case 4:return "LRG";
    case 5:return "HVL"; case 6:return "HVY"; case 7:return "HPS";
    case 8:return "RTC"; case 9:return "GLR"; case 10:return "LTA";
    case 11:return "SKY"; case 12:return "ULT"; case 14:return "UAV";
    default:return "---";
  }
}

// ── Drawing ───────────────────────────────────────────────────────────
void drawBase() {
  spr.fillSprite(C_BG);
  for(int r=R/4;r<=R;r+=R/4) spr.drawCircle(CX,CY,r,C_RING);
  spr.drawLine(CX-R,CY,CX+R,CY,C_GRID);
  spr.drawLine(CX,CY-R,CX,CY+R,C_GRID);
  int d=(int)(R*0.707f);
  spr.drawLine(CX-d,CY-d,CX+d,CY+d,C_GRID);
  spr.drawLine(CX+d,CY-d,CX-d,CY+d,C_GRID);
  spr.fillCircle(CX,CY,2,C_RING);
  spr.setTextColor(C_RNG,C_BG); spr.setTextSize(1);
  spr.setCursor(CX+3,CY-R/2-7); spr.printf("%dkm",RANGE_KM/2);
  spr.setTextColor(C_RING,C_BG);
  spr.setCursor(CX-3,CY-R-10); spr.print("N");
  spr.setCursor(CX-3,CY+R+2);  spr.print("S");
  spr.setCursor(CX+R+2,CY-3);  spr.print("E");
  spr.setCursor(CX-R-9,CY-3);  spr.print("W");
}

void drawSweep() {
  for(int i=55;i>0;i--){
    float a=(swpDeg-i*0.9f-90.0f)*DEG_TO_RAD;
    spr.drawLine(CX,CY,CX+(int)(cosf(a)*R),CY+(int)(sinf(a)*R),
                 (uint16_t)(((55-i)/2+1)<<5));
  }
  float a=(swpDeg-90.0f)*DEG_TO_RAD;
  spr.drawLine(CX,CY,CX+(int)(cosf(a)*R),CY+(int)(sinf(a)*R),C_SWEEP);
}

void drawPlaneIcon(int sx,int sy,float hdg,uint16_t col){
  float h=hdg*DEG_TO_RAD,s=sinf(h),c=cosf(h);
  spr.drawLine(sx-(int)(s*4),sy+(int)(c*4),sx+(int)(s*5),sy-(int)(c*5),col);
  spr.drawLine(sx+(int)(c*4),sy+(int)(s*4),sx-(int)(c*4),sy-(int)(s*4),col);
  spr.fillCircle(sx,sy,2,col);
}

void drawAircraft() {
  LabelRect placed[MAX_AC]; int placedN=0;
  uint8_t page=(millis()/3000)%2; // flip info page every 3 s

  for(int i=0;i<fleetN;i++){
    AC &a=fleet[i];
    uint16_t col=a.emergency?C_WARN:planeColor(a.cat);

    // Heading trail — dotted line ahead of aircraft
    float sh=sinf(a.hdg*DEG_TO_RAD),ch=cosf(a.hdg*DEG_TO_RAD);
    for(int d=5;d<=20;d+=3)
      spr.drawPixel(a.sx+(int)(sh*d),a.sy-(int)(ch*d),col);

    drawPlaneIcon(a.sx,a.sy,a.hdg,col);

    // Emergency label above aircraft
    if(a.emergency){
      spr.setTextColor(C_WARN,C_BG); spr.setTextSize(1);
      spr.setCursor(a.sx-5,a.sy-16); spr.print("EM");
    }

    // Choose first free label position from 4 candidates
    const int LW=56,LH=28;
    int tries[4][2]={
      {a.sx+8,a.sy-14},{a.sx-LW-8,a.sy-14},
      {a.sx-LW/2,a.sy+10},{a.sx-LW/2,a.sy-LH-10}
    };
    int lx=-1,ly=-1;
    for(int t=0;t<4;t++){
      int tx=constrain(tries[t][0],CX-R+2,CX+R-LW-2);
      int ty=constrain(tries[t][1],CY-R+2,CY+R-LH-2);
      if(!labelOverlaps(placed,placedN,tx,ty,LW,LH)){lx=tx;ly=ty;break;}
    }
    if(lx<0) continue;
    placed[placedN++]={lx,ly,LW,LH};

    spr.setTextSize(1);
    if(page==0){
      // Page 0: callsign + altitude + speed
      spr.setTextColor(col,C_BG);    spr.setCursor(lx,ly);    spr.print(a.cs);
      spr.setTextColor(C_INFO,C_BG); spr.setCursor(lx,ly+9);  spr.printf("%.0fft",a.alt*3.28084f);
                                     spr.setCursor(lx,ly+18); spr.printf("%.0fkt",a.spd*1.94384f);
    } else {
      // Page 1: category + country + squawk + vertical rate
      spr.setTextColor(col,C_BG);    spr.setCursor(lx,ly);    spr.printf("%s %s",catLabel(a.cat),a.country);
      spr.setTextColor(C_INFO,C_BG); spr.setCursor(lx,ly+9);  spr.printf("SQ:%s",a.squawk);
      int vr=(int)(a.vrate*196.85f); // m/s → ft/min
      spr.setCursor(lx,ly+18);
      if(vr>100) spr.printf("+%d",vr); else if(vr<-100) spr.printf("%d",vr); else spr.print("level");
    }
  }
}

void drawHUD() {
  spr.setTextSize(1);
  // Positioned within visible circle area of circular display
  spr.setTextColor(wifiOk?C_SWEEP:C_WARN,C_BG);
  spr.setCursor(95,14); spr.print(wifiOk?"LIVE":"OFFL");
  spr.setTextColor(C_INFO,C_BG);
  spr.setCursor(70,24); spr.printf("AC:%d  R:%dkm",fleetN,RANGE_KM);
}

void drawBorder() {
  float cosLat=cosf(CTR_LAT*DEG_TO_RAD);
  for(int i=1;i<CZ_N;i++){
    int x1=constrain(CX+(int)(((CZ_BORDER[i-1][1]-CTR_LON)*cosLat*111.32f/RANGE_KM)*R),0,239);
    int y1=constrain(CY+(int)((-(CZ_BORDER[i-1][0]-CTR_LAT)*111.32f/RANGE_KM)*R),0,239);
    int x2=constrain(CX+(int)(((CZ_BORDER[i][1]-CTR_LON)*cosLat*111.32f/RANGE_KM)*R),0,239);
    int y2=constrain(CY+(int)((-(CZ_BORDER[i][0]-CTR_LAT)*111.32f/RANGE_KM)*R),0,239);
    spr.drawLine(x1,y1,x2,y2,C_BORDER);
  }
}

void drawGeoFeatures() {
  drawBorder();
  for(int i=0;i<N_AIRPORTS;i++){
    int sx,sy; if(!toScreen(AIRPORTS[i].lat,AIRPORTS[i].lon,sx,sy)) continue;
    float sh=sinf(AIRPORTS[i].rwy*DEG_TO_RAD),ch=cosf(AIRPORTS[i].rwy*DEG_TO_RAD);
    spr.drawLine(sx-(int)(sh*6),sy+(int)(ch*6),sx+(int)(sh*6),sy-(int)(ch*6),C_RWY);
    spr.drawLine(sx-(int)(ch*3),sy-(int)(sh*3),sx+(int)(ch*3),sy+(int)(sh*3),C_ARPT);
    spr.setTextColor(C_ARPT,C_BG); spr.setTextSize(1);
    spr.setCursor(sx+4,sy-7); spr.print(AIRPORTS[i].icao);
  }
  for(int i=0;i<N_WAYPOINTS;i++){
    int sx,sy; if(!toScreen(WAYPOINTS[i].lat,WAYPOINTS[i].lon,sx,sy)) continue;
    spr.drawTriangle(sx,sy-4,sx-3,sy+3,sx+3,sy+3,C_WAYPT);
    spr.setTextColor(C_WAYPT,C_BG); spr.setTextSize(1);
    spr.setCursor(sx+5,sy-3); spr.print(WAYPOINTS[i].name);
  }
}

void renderFrame(){
  drawBase();
  drawGeoFeatures();  // drawn first — aircraft render on top
  drawSweep();
  drawAircraft();
  drawHUD();
  spr.pushSprite(0,0);
}

// ── OpenSky OAuth2 token refresh ──────────────────────────────────────
bool refreshToken(){
  WiFiClientSecure client; client.setInsecure();
  HTTPClient http;
  http.begin(client,
    "https://auth.opensky-network.org/auth/realms/"
    "opensky-network/protocol/openid-connect/token");
  http.addHeader("Content-Type","application/x-www-form-urlencoded");
  String body="grant_type=client_credentials&client_id=";
  body+=OPENSKY_CLIENT_ID; body+="&client_secret="; body+=OPENSKY_CLIENT_SECRET;
  body+="&scope=openid";
  int code=http.POST(body);
  Serial.printf("Token HTTP:%d\n",code);
  if(code==HTTP_CODE_OK){
    DynamicJsonDocument doc(4096);
    WiFiClient* stream=http.getStreamPtr();
    if(!deserializeJson(doc,*stream)){
      const char* tok=doc["access_token"];
      int exp=doc["expires_in"]|300;
      strncpy(oskyToken,tok?tok:"",sizeof(oskyToken)-1);
      tokenExpiry=millis()+(uint32_t)(exp-30)*1000UL;
      Serial.printf("Token OK len:%d\n",(int)strlen(oskyToken));
      http.end(); return true;
    }
  }
  Serial.println("Token FAIL");
  http.end(); return false;
}

// ── OpenSky states/all fetch ──────────────────────────────────────────
void fetchOpenSky(){
  if(WiFi.status()!=WL_CONNECTED){wifiOk=false;return;}

  if(oskyToken[0]==''||millis()>=tokenExpiry){
    if(!refreshToken()){wifiOk=false;return;}
  }

  float dlat=(float)RANGE_KM/111.32f;
  float dlon=(float)RANGE_KM/(111.32f*cosf(CTR_LAT*DEG_TO_RAD));
  char url[256];
  snprintf(url,sizeof(url),
    "https://opensky-network.org/api/states/all"
    "?lamin=%.3f&lomin=%.3f&lamax=%.3f&lomax=%.3f",
    CTR_LAT-dlat,CTR_LON-dlon,CTR_LAT+dlat,CTR_LON+dlon);

  WiFiClientSecure client; client.setInsecure();
  HTTPClient http; http.begin(client,url); http.setTimeout(10000);
  char authHdr[2100];
  snprintf(authHdr,sizeof(authHdr),"Bearer %s",oskyToken);
  http.addHeader("Authorization",authHdr);

  int code=http.GET();
  Serial.printf("HTTP:%d heap:%d\n",code,ESP.getFreeHeap());

  if(code==HTTP_CODE_OK){
    wifiOk=true;
    String payload=http.getString();
    http.end();                          // free HTTP before parsing
    DynamicJsonDocument doc(32000);
    DeserializationError err=deserializeJson(doc,payload);
    payload="";                          // free string after parsing
    if(!err){
      JsonArray states=doc["states"].as<JsonArray>();
      int n=0;
      for(JsonArray s:states){
        if(n>=MAX_AC) break;
        if(s[8].as<bool>()) continue;   // skip on-ground
        if(s[6].isNull())   continue;   // skip no-GPS
        float lat=s[6].as<float>(),lon=s[5].as<float>();
        int sx,sy; if(!toScreen(lat,lon,sx,sy)) continue;
        fleet[n].lat=lat; fleet[n].lon=lon;
        fleet[n].alt  =s[7].isNull() ?0.f:s[7].as<float>();
        fleet[n].spd  =s[9].isNull() ?0.f:s[9].as<float>();
        fleet[n].hdg  =s[10].isNull()?0.f:s[10].as<float>();
        fleet[n].vrate=s[11].isNull()?0.f:s[11].as<float>();
        fleet[n].cat  =s[17].isNull()?0  :s[17].as<int>();
        fleet[n].sx=sx; fleet[n].sy=sy;
        // Callsign
        const char* cs=s[1].as<const char*>();
        strncpy(fleet[n].cs,cs?cs:"??????",8); fleet[n].cs[8]='\0';
        for(int k=7;k>=0&&fleet[n].cs[k]==' ';k--) fleet[n].cs[k]='\0';
        // Squawk
        const char* sq=s[14].isNull()?nullptr:s[14].as<const char*>();
        strncpy(fleet[n].squawk,sq?sq:"----",4); fleet[n].squawk[4]='\0';
        // Country (first 3 chars)
        const char* co=s[2].isNull()?nullptr:s[2].as<const char*>();
        fleet[n].country[0]=co&&co[0]?co[0]:'?';
        fleet[n].country[1]=co&&co[1]?co[1]:'?';
        fleet[n].country[2]=co&&co[2]?co[2]:'\0';
        fleet[n].country[3]='\0';
        // Emergency squawk detection
        fleet[n].emergency=(strcmp(fleet[n].squawk,"7700")==0||
                            strcmp(fleet[n].squawk,"7600")==0||
                            strcmp(fleet[n].squawk,"7500")==0);
        n++;
      }
      fleetN=n;
      Serial.printf("AC:%d\n",fleetN);
    } else {
      Serial.printf("JSON err:%s\n",err.c_str());
    }
  } else {
    wifiOk=false;
    http.end();
  }
}

// ── Dual-core background fetch (core 0 = fetch, core 1 = animation) ──
void fetchTaskFn(void*){fetchOpenSky();fetching=false;vTaskDelete(NULL);}
void triggerFetch(){
  if(fetching) return;
  fetching=true;
  xTaskCreatePinnedToCore(fetchTaskFn,"fetch",8192,NULL,1,&fetchTask,0);
}

// ── Arduino entry points ──────────────────────────────────────────────
void setup(){
  Serial.begin(115200);

  // Sprite MUST be created before tft.init()
  // — ensures contiguous heap block before WiFi/TFT allocate memory
  spr.setColorDepth(8);
  spr.createSprite(240,240);

  tft.init(); tft.setRotation(0); tft.fillScreen(C_BG);
  tft.setTextColor(C_SWEEP,C_BG); tft.setTextSize(3);
  tft.setCursor(22,80);  tft.print("FLIGHT");
  tft.setCursor(30,115); tft.print("RADAR");
  tft.setTextSize(1); tft.setTextColor(C_INFO,C_BG);
  tft.setCursor(45,155); tft.print("Connecting WiFi");

  WiFi.begin(WIFI_SSID,WIFI_PASS);
  for(int i=0;WiFi.status()!=WL_CONNECTED&&i<40;i++){delay(500);tft.print(".");}
  wifiOk=(WiFi.status()==WL_CONNECTED);
  tft.fillScreen(C_BG);
  triggerFetch(); tFetch=millis();
}

void loop(){
  uint32_t now=millis();
  if(now-tFetch>=(uint32_t)(UPDATE_SEC*1000UL)){triggerFetch();tFetch=now;}
  if(now-tSweep>=SWEEP_MS){
    swpDeg+=SWEEP_STEP; if(swpDeg>=360.0f) swpDeg-=360.0f;
    renderFrame(); tSweep=now;
  }
}