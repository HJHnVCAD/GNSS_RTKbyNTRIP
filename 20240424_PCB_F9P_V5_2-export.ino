/*Programme F9P by HNVCAD avec:
- envoi trame GPS UDP sur 2 IP définit
- connexion TCP port 5017 pour Qfield
- reception NTRIP correction par ethernet et si echec par WIFI 
- page WEB de configuration=> obligatoire au premier démarrage pour configuration

 DIP switch configuration on PCB HNV CAD (tous OFF pour programation)
    DIP 01 OFF
    DIP 02 OFF
    DIP 03 ON
    DIP 04 OFF
    DIP 05 OFF
    DIP 06 OFF
    DIP 07 OFF
    DIP 08 ON
*/

//Library
#include <WiFi.h>                  //Need for ESP32
#include "NTRIPClient.h"           //Need to NTRIP wifi
#include <WiFiClient.h>            //Need to web server wifi
#include <BluetoothSerial.h>       //Need to BLE
#include <AsyncUDP.h>              // Need to UDP
#include <ETH.h>                   // need to http client
#include <HTTPClient.h>
#include <WebServer.h>
#include <ESP32Ping.h>
#include <AsyncTCP.h>
#include <String.h>
#include <ESPAsyncWebServer.h>
#include <Preferences.h>

///// WEB SERVER ASYNC PARAM
AsyncWebServer serverwebpar(80);  //AsyncWebServer serverwebpar(80);
Preferences configweb;
const char* PARAM_INPUT_1 = "input1";     // nom du paramètre sur le webconfig
const char* PARAM_INPUT_2 = "input2";     // nom du paramètre sur le webconfig
const char* PARAM_INPUT_3 = "input3";     // nom du paramètre sur le webconfig
const char* PARAM_INPUT_4 = "input4";     // nom du paramètre sur le webconfig
const char* PARAM_INPUT_5 = "input5";     // nom du paramètre sur le webconfig

char VAL_INPUT_1[40];
char VAL_INPUT_2[10];
char VAL_INPUT_3[6];
char VAL_INPUT_4[40];
char VAL_INPUT_5[40];
int inputMessage_len = 0;
String inputMessage;
String inputParam;

//STORAGE by librarie Preferences
int valconfig = 1;
char* hostweb;    // adresse IP ou nom, sans valeur par défaut sinon pb a chaque redemarrage
String str_hostweb;
char* httpPortweb; // 2101;                 //port 2101 is default port of NTRIP caster, 9999 for Basevar conversion 
String str_httpPortweb;
char* mntpntweb; //"COMBE";
String str_mntpntweb;              //RBRNY  or COMBE  oe ME for Basevar
char* ssidweb;    // reseau wifi a parametrer
String str_ssidweb;
char* mdpssidweb;    // reseau wifi a parametrer
String str_mdpssidweb;

////// WEB PAGE CONFIG///////
// HTML web page to handle 3 input fields (input1, input2, input3)
const char index_html[] PROGMEM = R"rawliteral(
<!DOCTYPE HTML><html><head>
  <title>GNSS Parameter HnV CAD</title>
  <meta name="viewport" content="width=device-width, initial-scale=1">
  </head>
  <body>
  <h1 style="background-color:DodgerBlue;">CONFIGURATION to GNSS RTK by HnV CAD</h1>
  <h2>Ntrip Configuration</h2>
  <hr>
  <form action="/get">
    Adresse Caster NTRIP = <b>%IPNTRIP% </b>
    <p><input type="text" name="input1">
    <input type="submit" value="Save">  <i>(ex: 147.100.179.214; caster.centipede.fr)</i>
    </p>
  </form><br>
  <form action="/get">
    Port Caster NTRIP = <b>%PORTNTRIP% </b> <i>(ex: 2101; 9999)</i>
    <p><input type="text" name="input3">
    <input type="submit" value="Save">
    </p>
  </form><br>
  <form action="/get">
    Montpoint Caster NTRIP = <b> %MNTNTRIP% </b> <i>(ex: HNVA; RBRNY; ME)</i> 
    <p><input type="text" name="input2">
    <input type="submit" value="Save">
    </p>
  </form><br>
  <h2>Wifi Configuration </h2>
  <hr>
  <form action="/get">
    Connection to Wifi = <b> %WIFIWEB% </b> <i>(ex: box1522, ... )</i> 
    <p><input type="text" name="input4">
    <input type="submit" value="Save">
    </p>
    </form><br>
      <form action="/get">
    Password to Wifi connection = <b> %PASSWIFIWEB% </b> <i>(ex: 12345,toto ... )</i> 
    <p><input type="text" name="input5">
    <input type="submit" value="Save">
    </p>
    </form><br>
  <br>
  <h2>IP adress info</h2>
  <hr>
    <p>TCP connexion on adress IP local = 192.168.5.71 port <i>5017</i> </p>
    <p>UDP send port on adress IP = 192.168.5.40 and 192.168.5.41 = <i> 9999 </i>  </p>
    <p>Gateway connexion on adress IP = 192.168.5.1 </p>
    <br>
    <p><b>Restart GNSS antenna to take configuration in case </b></p>
  </form>

  <a href="https://hnvcad.fr">Web site HnV CAD </a>
</body></html>
)rawliteral";

// Intialisation
bool eth_cable = false;
bool tcpconnected = false;
bool ntrip_connected = false;
bool eth_connected = false;
bool wifi_connected = false;
#define Debug 1                   // debug NTRIP client

// INTERFACE
int LED_NTRIP = 33;  // controle etat NTRIP
int LED_GPS = 32;    // controle etat GPS
int Ils = 39;   // controle contact Configuration

bool IlsState = false;
bool ledStateNtrip =  false;
bool ledStateGps =  false;
unsigned long currentTimeNtrip;                 //timer state led NTRIP
unsigned long currentTimeGps;                   //timer state led GPS
unsigned long EspTime;                     //timer global for start

//Serial pour Com F9P to UART2 (NMEA + UBX / RTCM3)
#define RXD2 36  // IO5 ou RXD => RX(f9p) UART 2
#define TXD2 4  // IO17 ou TXD => TX(f9p) UART 2

long baudOut = 460800;     // 38400/57600 by defaut Baudrate of RTCM Port and UART Port on F9P
const int portWeb = 80;       // Port of server web

// TCP port GNSS
const uint16_t portTcp = 5017; // Port of server TCP - System Ports 0-1023, User Ports 1024-49151, dynamic and/or Private Ports 49152-65535

// Gestion du temps
unsigned long gpsMillis = 0;                  //  timeur task  gps
const unsigned int gpsdefauttime = 2000;     // temps ms defaut gps autorise
unsigned long CurrentGpsMillis = 0;             //  timeur task  GPS
unsigned long startMillis = 0;               //some global variables available anywhere in the program
unsigned long currentMillis = 0;             //  timeur task  ntrip
unsigned long ntripokMillis = 0;             // pointeur time defaut
const unsigned int ntripdefauttime = 15000;  // temps ms defaut ntrip autorise
const unsigned int ntripping = 30000;         // temps ms ping ntrip autorise
//unsigned long currentTimentrip=0;
const unsigned int period = 1000;            //the value is a number of milliseconds => 1 seconds
unsigned long start = 0;                      // init timer tinygps

// NTRIP send GGA for RTK BASE VAR
unsigned long repeatGGA = 0;                  // init timer Send GGA to Ntrip
byte GGAfreq =10;                           // time in seconds between GGA Packets to NTRIP VRS for BaseVar for example
bool sendGGAsentence = 0;                   // 0 = No Sentence will be sended   - 1 = GGA from GPS will be sended to the NTRIP Caster how BaseVar centipede
bool GGAvalid = 0;                          //  State of  GGA : 1 = valide sinon 0
char GGAsentence[100] = "$GPGGA,203434.053,4556.590,N,00503.897,E,1,12,1.0,0.0,M,0.0,M,,*69"; //hc create via www.nmeagen.org position for position


// Ethernet IP address
IPAddress myIP(192, 168, 5, 71);
IPAddress myGW(192, 168, 5, 1);
IPAddress mySN(255, 255, 0, 0);
// DNS Server IP
IPAddress myDNS(8, 8, 8, 8);

// Wifi connexion
char ssid[40] ;
char password[40] ;


// Wifi connection Acces Point
const char* apssid = "GNSS-HNVCAD";    
const char* appassword = "xxxxxx";   

//WiFiServer server(portWeb);                    // server at port 80 will respond to HTTP requests
//WebServer server(portWeb);

// TCP Server
WiFiServer servertcp(portTcp);
WiFiClient clienttcp;

//IP address to send UDP data to:
IPAddress ipDestination(192, 168, 5, 40);  // UDP send to Machine destination AOG  57 pc HNVCAD01
IPAddress ipDestination2(192, 168, 5, 41);  // UDP send to Machine destination AOG  57 pc HNVCAD01
unsigned int portDestination = 9999;       // Port of AOG that listens non modifiable

//Caster connection

char host[40] ;             //"caster.centipede.fr";  // "147.100.179.214";  IP centipede  ; for baseVar "192.168.5.70";
int httpPort;               // 2101;                 //port 2101 is default port of NTRIP caster, 9999 for Basevar
char mntpnt[10] ;           //"COMBE";              //RBRNY  or COMBE  oe ME for Basevar
//char* host; //"caster.centipede.fr";  // "147.100.179.214";  IP centipede  ; for baseVar "192.168.5.70";
//int httpPort = 2101; // 2101;                 //port 2101 is default port of NTRIP caster, 9999 for Basevar
//char* mntpnt = "HNVA"; //"COMBE";              //RBRNY  or COMBE  oe ME for Basevar
char* usern = "";                    //"ntrip caster's client user";
char* passwd = "";                   //"ntrip caster's client password";

//Instance
AsyncUDP udpRoof;                              // UDP process
NTRIPClient ntrip_c;                           //NTRIP Process wifi
#define DEBUG_ETHERNET_WEBSERVER_PORT Serial  // http process
#define _ETHERNET_WEBSERVER_LOGLEVEL_ 3        // http Debug Level from 0 to 4
static int taskCore = 0;                       // NTRIP TASK core
static int taskCore2 = 1;                      // GNSS TASK core

// Gestion enregistrement trame NMEA sur UART
byte gpsBuffer[128], c;         // buffer array for data NMEA serial port
bool newSentence = false;       //init
int i = 0;                      //init
char lastSentence[100]="";       // dernier sequence GGA 

//Web gestion
uint32_t TcpUpdate = 50;       // timer actualisation
uint32_t TimerTcp = 0;       // compteur timer TCP
byte n;

///////////////////////////////// APPLI TASK /////////////////////////

//////////////////////////WIFI CONNEXION/////////
// void WiFiConnexion()
// {   
//   WiFi.begin(ssid, password);
//   while (WiFi.status() != WL_CONNECTED) 
//     {
//       delay(500);
//       //Serial.print(".");
//     }
//   wifi_connected = true;
// }

///////////////////////////////// TCP TASK /////////////////////////
void TCPsend ()
{ 

  if (!tcpconnected)
  {
    // listen for incoming clients
    
    clienttcp = servertcp.available();
    if (clienttcp) {
      //Serial.println("\n Got a client connected to my WiFi !");
      if (clienttcp.connected()) {
        tcpconnected = true;
      } else {
        clienttcp.stop();  // close the connection:
        tcpconnected = false;
      }
    }
  } 
  else {
    if (clienttcp.connected()) {
      clienttcp.write(gpsBuffer, i); // send character over TCP to client
      }
    else {
      clienttcp.stop();  // close the connection:
      tcpconnected = false;
    }
  }
}


///////////////////////////////// NTRIP TASK /////////////////////////
void ntriptask(void* parameter) {

//  if (!eth_connected)
//   {WiFiConnexion();}

  for (;;) {

    WiFiClient client;
    currentMillis = millis();                                           //timetemps task ntrip

    //if (eth_connected || wifi_connected)                                // sinon Bluetooth
    //{
     if ((currentMillis - ntripokMillis) >= ntripdefauttime)            // controle defaut d'acces
      {        
        GGAvalid = 0;
        ledStateNtrip=false;
        digitalWrite(LED_NTRIP, ledStateNtrip);
        ntrip_c.stop();
        if (!ntrip_c.reqRaw(host, httpPort, mntpnt, usern, passwd))
        {
          delay(ntripdefauttime);                                          // 15000 defaut
          ntrip_connected = false;
        }
        bool internetconnexion = Ping.ping(host, 4);
        // if (!eth_connected && wifi_connected && !internetconnexion)
        // {
        //   wifi_connected = false;
        //   delay (3000);
        //   //WiFiConnexion();
        // }
      }

      //Reception RTMC3 et envoi sur port serie (UART2)  controle de connexion de connexion ethernet/WIFI
     while (ntrip_c.available()) 
     {
       char ntrip = ntrip_c.read();  
       Serial1.write(ntrip);        
       GGAvalid = 1;
       ntripokMillis = millis();
       currentMillis = millis();
       ntrip_connected = true;
      } 

     if ((currentMillis - repeatGGA > (GGAfreq * 1000)) && sendGGAsentence && GGAvalid)                   // send GGA to NTRIP Base
      {
        ntrip_c.print(lastSentence);
        repeatGGA = millis();
        //Serial.print("Envoi trame a Basevar-----------------------------------------------------------------------------------------");
      }

      if ((currentMillis - currentTimeNtrip > 10) && (ledStateNtrip == true) && GGAvalid)                             // impulse toute les 2 secondes
        {ledStateNtrip=!ledStateNtrip;
        digitalWrite(LED_NTRIP, ledStateNtrip);
        currentTimeNtrip = millis();
        }
      else if ((currentMillis - currentTimeNtrip > 1990) && (ledStateNtrip == false) && GGAvalid)                             // impulse toute les 2 secondes
        {ledStateNtrip=!ledStateNtrip;
        digitalWrite(LED_NTRIP, ledStateNtrip);
        currentTimeNtrip = millis();
        }    
    //}  
    client.stop();   
  }  
}


///////////////////////////////// GNSS TASK /////////////////////////

void gnsstask(void* parameter) {

  delay (5000);
  
  for (;;) {

    CurrentGpsMillis = millis();
    //Trame NMEA record and envoi
    if (Serial.available()) {
      c = Serial.read();

      if (c == '$')  //if character is $=0x24 start new sentence
      {
        newSentence = true;  // only store sentence, if time is over
        gpsBuffer[0] = '$';  //'/0';
        i = 0;
      }

      if (c == 0x0D && newSentence)  //if character is CR, build trame NMEA send buffer
      { 
        gpsBuffer[i++] = 0x0D;  //last-1 byte =CR \r
        gpsBuffer[i++] = 0x0A;  //last-1 byte =CR \n

        Serial.write(gpsBuffer, i);  // envoi sur port com Serial TRAME complete GNSS
        
        // filtrage trame NMEA recu pour UDP/TCP/BLE
        char Sent_Buffer[] = "???";
        Sent_Buffer[0] = (char)gpsBuffer[3];
        Sent_Buffer[1] = (char)gpsBuffer[4];
        Sent_Buffer[2] = (char)gpsBuffer[5];
             
        if (strcmp(Sent_Buffer, "RMC") == 0 || strcmp(Sent_Buffer, "GGA") == 0 || strcmp(Sent_Buffer, "VTG") == 0 || strcmp(Sent_Buffer, "ZDA") == 0) 
        { TCPsend();                                                              //   envoi trame TCP
          WiFiClient client;
          udpRoof.writeTo(gpsBuffer, i, ipDestination, portDestination);          //   envoi trame UDP1
          udpRoof.writeTo(gpsBuffer, i, ipDestination2, portDestination);         //   envoi trame UDP2
          client.stop();

        }
        if (strcmp(Sent_Buffer, "GGA") == 0)
        { if ((CurrentGpsMillis - gpsMillis > 10) && (ledStateGps == true))                             // impulse toute les secondes
            {ledStateGps=!ledStateGps;
            digitalWrite(LED_GPS, ledStateGps);
            gpsMillis = millis();
            }
          else if ((CurrentGpsMillis - gpsMillis > 990) && (ledStateGps == false))                             // impulse toute les secondes
            {ledStateGps=!ledStateGps;
            digitalWrite(LED_GPS, ledStateGps);
            gpsMillis = millis();
            }    
                                                      
          GGAvalid = 1;
          for (byte n = 0; n <= i; n++){
            lastSentence[n] = gpsBuffer[n];
            }
        } 

        if (CurrentGpsMillis - gpsMillis > gpsdefauttime )                       //  etat signal GPS valide en sortie antenne
        {
          ledStateGps =false;
          digitalWrite(LED_GPS, ledStateGps);
        }

       n = 0;       
       i = 0;
       newSentence = false;
      }

      if (newSentence && i < 128)  // comptage buffer
      {
        gpsBuffer[i++] = c;
      }
    }
  }
}


////////////////////////////////// WEB CONFIG  TASK//////////////////////////////////

void notFound(AsyncWebServerRequest *request) {
  request->send(404, "text/plain", "No Connection - Contact for Help contact@hnvcad.fr");
}

String processor(const String& var){
    if(var == "IPNTRIP") return hostweb;
    if(var == "MNTNTRIP") return mntpntweb;
    if(var == "PORTNTRIP") return httpPortweb;
    if(var == "WIFIWEB") return ssidweb;
    if(var == "PASSWIFIWEB") return mdpssidweb;
    return String();
}


//////////////////////////////////////////////////SETUP//////////////////////////////////////////
void setup() {

  pinMode(LED_NTRIP, OUTPUT);
  //digitalWrite(LED_NTRIP,LOW);
  pinMode(LED_GPS, OUTPUT);
  digitalWrite(LED_GPS,true);
  pinMode(Ils,INPUT_PULLDOWN);
 

  //  desactivation du "watch dog timer" sur Core 0 et 1
  disableCore0WDT();disableCore1WDT();

  // Web config
  configweb.begin("config1", false);
  configweb.putString("hostweb", hostweb);
  str_hostweb = configweb.getString("hostweb", "");
  configweb.putString("mntpntweb", mntpntweb);
  str_mntpntweb = configweb.getString("mntpntweb", "");
  configweb.putString("httpPortweb", httpPortweb);
  str_httpPortweb = configweb.getString("httpPortweb", "");
  configweb.putString("ssidweb", ssidweb);
  str_ssidweb = configweb.getString("ssidweb", "");
  configweb.putString("mdpssidweb", mdpssidweb);
  str_mdpssidweb = configweb.getString("mdpssidweb", "");
  configweb.end();
  strlcpy(VAL_INPUT_1,str_hostweb.c_str(),sizeof(VAL_INPUT_1));
  strlcpy(VAL_INPUT_2,str_mntpntweb.c_str(),sizeof(VAL_INPUT_2));
  strlcpy(VAL_INPUT_3,str_httpPortweb.c_str(),sizeof(VAL_INPUT_3));
  strlcpy(VAL_INPUT_4,str_ssidweb.c_str(),sizeof(VAL_INPUT_4));
  strlcpy(VAL_INPUT_5,str_mdpssidweb.c_str(),sizeof(VAL_INPUT_5));

  // Serial COM begin
  Serial1.begin(baudOut, SERIAL_8N1, RXD2, TXD2);  //UART port on F9P
  Serial.begin(baudOut);
  //while (!Serial && !Serial1 && millis() < 5000);  // retirer Serial de debugg
  delay(5);
  Serial.println(" ");
  Serial.println(".....................Starting..........................");
  delay(2000);

  valconfig = hallRead();     // lecture mode configuration
  IlsState = digitalRead(Ils);

////// LECTURE DE LA CONFIGURATION STOCKEE///////
  strlcpy(host,str_hostweb.c_str(),sizeof(host));
  strlcpy(mntpnt,str_mntpntweb.c_str(),sizeof(mntpnt));
  httpPort = str_httpPortweb.toInt();
  strlcpy(ssid,str_ssidweb.c_str(),sizeof(ssid));
  strlcpy(password,str_mdpssidweb.c_str(),sizeof(password));

 ///// Connection Ethernet sinon wifi////

  ETH.begin(ETH_PHY_ADDR, ETH_PHY_POWER);
  ETH.config(myIP, myGW, mySN, myDNS);
  ETH.setHostname("GNSS-RTK_HnVCAD");
  EspTime = millis();
  eth_cable = (Ping.ping(myGW, 4));
  while ( eth_cable == 0)   
  { delay(1000);
    Serial.println("wait for LAN connection");
    eth_cable = (Ping.ping(myGW, 4));
    if (millis() > (EspTime + 60000))   // timeout de 60s au démarrage pour la connexion Ethernet
      {WiFi.begin(ssid, password);
        // WiFi.begin("Nordnet_175D", "QQJC6FQD");
        EspTime = millis();
        while (WiFi.status() != WL_CONNECTED) 
        {
          delay(1000);
          Serial.print("wait for WIFI connection on ");
          Serial.println(ssid);
            if (millis() > (EspTime + 20000))    // timeout de 20s au démarrage pour la connexion wifi
            {break;} 
        }
        if (WiFi.status() == WL_CONNECTED) 
        {
        Serial.println("");
        Serial.println("WiFi connected");
        Serial.println("IP address: ");
        Serial.println(WiFi.localIP());
        }
            
        break;
      } 
  }
  if (eth_cable == 1) 
  {  
      Serial.print("ETH MAC: ");
      Serial.print(ETH.macAddress());
      Serial.print(", IPv4: ");
      Serial.print(ETH.localIP());
    if (ETH.fullDuplex()) {
        Serial.print(", FULL_DUPLEX");
     }
      Serial.print(", ");
      Serial.print(ETH.linkSpeed());
      Serial.println("Mbps");
  } 
  // else
  // {
  //   WiFi.begin(ssid, password);
  //   // WiFi.begin("Nordnet_175D", "QQJC6FQD");
  //   EspTime = millis();
  //   while (WiFi.status() != WL_CONNECTED) 
  //   {
  //     delay(1000);
  //     Serial.print("wait for WIFI connection on ");
  //     Serial.println(ssid);
  //       if (millis() > (EspTime + 20000))    // timeout de 20s au démarrage pour la connexion wifi
  //       {break;} 
  //   }
  //   if (WiFi.status() == WL_CONNECTED) 
  //   {
  //   Serial.println("");
  //   Serial.println("WiFi connected");
  //   Serial.println("IP address: ");
  //   Serial.println(WiFi.localIP());
  //   }
  }


/////////////////////////////// MODE PRODUCTION ////////////////////

/////////////TEST CONNEXION   NTRIP////////////
Serial.print("Caster ");
Serial.print(host);
Serial.print(" on port ");
Serial.print(httpPort);
Serial.print(" with mountpoint ");
Serial.println(mntpnt);
delay (50);


eth_connected = Ping.ping(host, 4);

if(!eth_connected)
 {Serial.println("No connection NTRIP on internet");}
 else
 {Serial.println("Connection NTRIP succesful by internet");}
 delay (3000);

//////////////Task core GNSS//////
 Serial.print("Starting to create task GNSS on core ");
 Serial.println(taskCore2);

  xTaskCreatePinnedToCore(
    gnsstask,   /* Function to implement the task */
    "gnsstask", /* Name of the task */
    10000,       /* Stack size in words */
    NULL,        /* Task input parameter */
    2,           /* Priority of the task */
    NULL,        /* Task handle. */
    taskCore2);   /* Core where the task should run */

  Serial.println("Task GNSS created...");

//////Task core NTRIP//////
 Serial.print("Starting to create task NTRIP on core ");
 Serial.println(taskCore);
 
  xTaskCreatePinnedToCore(
    ntriptask,   /* Function to implement the task */
    "ntriptask", /* Name of the task */
    10000,       /* Stack size in words */
    NULL,        /* Task input parameter */
    2,           /* Priority of the task */
    NULL,        /* Task handle. */
    taskCore);   /* Core where the task should run */

  Serial.println("Task NTRIP created...");
  delay(4000);
  Serial.println("...................CPU operationnel ...................");
  digitalWrite(LED_GPS,false);
  digitalWrite(LED_NTRIP,false);

  ///////    WEB SERVER TCP //////////
  servertcp.begin();
  delay(1000);
 
  ////////////////////////////////// WEB ASYNC CONFIG  FONCTION ////////////////////////////////// 

  // Send web page with input fields to client config
  serverwebpar.on("/", HTTP_GET, [](AsyncWebServerRequest *request){
    request->send_P(200, "text/html", index_html, processor);
    Serial.println("...................MODE CONFIGURATION ...................");
    digitalWrite(LED_NTRIP,true);
    digitalWrite(LED_GPS,true);
  });

  // Send a GET request to <ESP_IP>/get?input1=<inputMessage>
  serverwebpar.on("/get", HTTP_GET, [] (AsyncWebServerRequest *request) {

    digitalWrite(LED_NTRIP,true);
    digitalWrite(LED_GPS,true);

    // GET input1 value on <ESP_IP>/get?input1=<inputMessage>
    if (request->hasParam(PARAM_INPUT_1)) {
      inputMessage = request->getParam(PARAM_INPUT_1)->value();
      inputParam = PARAM_INPUT_1;
          inputMessage_len = inputMessage.length()+1;
          inputMessage.toCharArray(VAL_INPUT_1,inputMessage_len);
          configweb.begin("config1", false);
          hostweb = VAL_INPUT_1;
              Serial.println(hostweb);                                                 // pour debug
          configweb.putString("hostweb", hostweb);
          configweb.end();
          delay(1);
          inputMessage_len = 0;
    }
    // GET input2 value on <ESP_IP>/get?input2=<inputMessage>
    else if (request->hasParam(PARAM_INPUT_2)) {
      inputMessage = request->getParam(PARAM_INPUT_2)->value();
      inputParam = PARAM_INPUT_2;
          inputMessage_len = inputMessage.length()+1;
          inputMessage.toCharArray(VAL_INPUT_2,inputMessage_len);
          configweb.begin("config1", false);
          mntpntweb = VAL_INPUT_2;
              Serial.println(mntpntweb);                                                 // pour debug
          configweb.putString("mntpntweb", mntpntweb);
          configweb.end();
          delay(1);
          inputMessage_len = 0;
    }
    // GET input3 value on <ESP_IP>/get?input3=<inputMessage>
    else if (request->hasParam(PARAM_INPUT_3)) {
      inputMessage = request->getParam(PARAM_INPUT_3)->value();
      inputParam = PARAM_INPUT_3;
          inputMessage_len = inputMessage.length()+1;
          inputMessage.toCharArray(VAL_INPUT_3,inputMessage_len);
          configweb.begin("config1", false);
          httpPortweb = VAL_INPUT_3;
              Serial.println(httpPortweb);                                                 // pour debug
          configweb.putString("httpPortweb", httpPortweb);
          configweb.end();
          delay(1);
          inputMessage_len = 0;
    }
    // GET input4 value on <ESP_IP>/get?input4=<inputMessage>
    else if (request->hasParam(PARAM_INPUT_4)) {
      inputMessage = request->getParam(PARAM_INPUT_4)->value();
      inputParam = PARAM_INPUT_4;
          inputMessage_len = inputMessage.length()+1;
          inputMessage.toCharArray(VAL_INPUT_4,inputMessage_len);
          configweb.begin("config1", false);
          ssidweb = VAL_INPUT_4;
              Serial.println(ssidweb);                                                 // pour debug
          configweb.putString("ssidweb", ssidweb);
          configweb.end();
          delay(1);
          inputMessage_len = 0;
    }
    // GET input5 value on <ESP_IP>/get?input5=<inputMessage>
    else if (request->hasParam(PARAM_INPUT_5)) {
      inputMessage = request->getParam(PARAM_INPUT_5)->value();
      inputParam = PARAM_INPUT_5;
          inputMessage_len = inputMessage.length()+1;
          inputMessage.toCharArray(VAL_INPUT_5,inputMessage_len);
          configweb.begin("config1", false);
          mdpssidweb = VAL_INPUT_5;
              Serial.println(mdpssidweb);                                                 // pour debug
          configweb.putString("mdpssidweb", mdpssidweb);
          configweb.end();
          delay(1);
          inputMessage_len = 0;
    }
    else {
      inputMessage = "No message sent";
      inputParam = "none";
    }

     delay(3000);
     request->send_P(200, "text/html", index_html, processor);
   
  });
  serverwebpar.onNotFound(notFound);
  serverwebpar.begin();

}

///////////////////////////////////////////   VOID LOOP ///////////////////////////////////////////////////
void loop() 
{
//serverwebpar.handleClient();

}
