// 6 Achsen Roboter Arm  / Programm von Amin Hesso / Datum 31.10.2026 / V0.5 #################################################################################################


//Bibliotheken ###############################################################################################################################################################
#include <Adafruit_PCF8574.h>
#include <Wire.h>
#include <Adafruit_AS5600.h>
#include <AccelStepper.h>
#include <SPI.h>



// Pin diffinitionen #########################################################################################################################################################

const int TMC_CS = 17;
const int TMC_SCK = 6969;
const int TMC_MOSI = 6969;    
const int TMC_MISO = 6969;
const int DIAG_PIN = 40;

int STEP_PIN_G = 1000; int DIR_PIN_G = 4000;

int STEP_PIN_1 = 100; int DIR_PIN_1 = 101; 

int STEP_PIN_2 = 200; int DIR_PIN_2 = 201; 

int STEP_PIN_3 = 300; int DIR_PIN_3 = 301; 

int STEP_PIN_4 = 400; int DIR_PIN_4 = 401; 

int STEP_PIN_5 = 500; int DIR_PIN_5 = 501; 

int STEP_PIN_6 = 600; int DIR_PIN_6 = 601; 

#define ENA_PIN  14


// Motor Initialisierung -----------------------------------------

AccelStepper Greifer(AccelStepper::DRIVER, STEP_PIN_G, DIR_PIN_G);
AccelStepper X1(AccelStepper::DRIVER, STEP_PIN_1, DIR_PIN_1);
AccelStepper X2(AccelStepper::DRIVER, STEP_PIN_2, DIR_PIN_2);
AccelStepper X3(AccelStepper::DRIVER, STEP_PIN_3, DIR_PIN_3);
AccelStepper X4(AccelStepper::DRIVER, STEP_PIN_4, DIR_PIN_4);
AccelStepper X5(AccelStepper::DRIVER, STEP_PIN_5, DIR_PIN_5);
AccelStepper X6(AccelStepper::DRIVER, STEP_PIN_6, DIR_PIN_6);



// Sensoren Initialisierung ----------------------------------------

Adafruit_AS5600 Sensor1; 
Adafruit_AS5600 Sensor2; 
Adafruit_AS5600 Sensor3; 
Adafruit_AS5600 Sensor4; 
Adafruit_AS5600 Sensor5; 
Adafruit_AS5600 Sensor6; 

Adafruit_PCF8574 Board1;
Adafruit_PCF8574 Board2;



// Multiplexer Void und Kanal Diffinierung ###################################################################################################################################

const int Kanal_B1 = 0;
const int Kanal_B2 = 1;
const int Kanal_B3 = 2;
const int Kanal_B4 = 3;
const int Kanal_B5 = 4;
const int Kanal_B6 = 5;
const int Kanal_P1 = 6;
const int Kanal_P2 = 7;

void Multiplexer(uint8_t Kanal){
  if(Kanal > 7) return;
  Wire.beginTransmission(0x70); 
  Wire.write(1<< Kanal);
  Wire.endTransmission();
}



// TMC 2240 Initialisierung und Stallguard Aktivierung  ###################################################################################################################### 

void tmc2240_schreiben(uint8_t registerAdresse, uint32_t registerWert){
  digitalWrite(TMC_CS, LOW);
  SPI.transfer(registerAdresse | 0x80); 
  SPI.transfer((registerWert >> 24) & 0xFF);
  SPI.transfer((registerWert >> 16) & 0xFF);
  SPI.transfer((registerWert >> 8) & 0xFF);
  SPI.transfer(registerWert & 0xFF);
  digitalWrite(TMC_CS, HIGH);
}

// Greifer Werter Diffinieren ----------------------------------------------------------------

void TMC_Greifer_Init(){
  pinMode(TMC_CS, OUTPUT);
  digitalWrite(TMC_CS, HIGH);
  delay(50);

  uint32_t stromKonfig = 0x0006150A;
  tmc2240_schreiben(0x10, stromKonfig);

  uint32_t chopConf = 0x10000053;
  tmc2240_schreiben(0x6C, chopConf);

  uint32_t stallGuardSensibilitaet = 0x00000014;
  tmc2240_schreiben(0x40, stallGuardSensibilitaet);
  Serial.println("Greifer-TMC2240 erfolgreich initialisiert (2A Strom + StallGuard aktiv)!");
}



// Sensoren Initialisieren ###################################################################################################################################################

void Sensor_Ini(){
  Serial.println("Sensoren Initisialisieren beginnt");

  if(!Sensor1.begin()){Serial.println("Sensor 1 nicht gefunden");}
  else{Serial.println("Sensor 1 gefunden");}

  if(!Sensor2.begin()){Serial.println("Sensor 2 nicht gefunden");}
  else{Serial.println("Sensor 2 gefunden");}

  if(!Sensor3.begin()){Serial.println("Sensor 3 nicht gefunden");}
  else{Serial.println("Sensor 3 gefunden");}

  if(!Sensor4.begin()){Serial.println("Sensor 4 nicht gefunden");}
  else{Serial.println("Sensor 4 gefunden");}

  if(!Sensor5.begin()){Serial.println("Sensor 5 nicht gefunden");}
  else{Serial.println("Sensor 5 gefunden");} 

  if(!Sensor6.begin()){Serial.println("Sensor 6 nicht gefunden");}
  else{Serial.println("Sensor 6 gefunden");}

  Serial.println("Sensoren Initisialisieren beendet");
  delay(500);    
}



// Sensoren Werte Auslesen ###################################################################################################################################################

void SensorenAuslesen() {
  Multiplexer(Kanal_B1);
  int rohWert1 = Sensor1.getAngle();
  float grad1 = (rohWert1 * 360.0) / 4096.0;

  Multiplexer(Kanal_B2);
  int rohWert2 = Sensor2.getAngle();
  float grad2 = (rohWert2 * 360.0) / 4096.0;

  Multiplexer(Kanal_B3);
  int rohWert3 = Sensor3.getAngle();
  float grad3 = (rohWert3 * 360.0) / 4096.0;

  Multiplexer(Kanal_B4);
  int rohWert4 = Sensor4.getAngle();
  float grad4 = (rohWert4 * 360.0) / 4096.0;

  Multiplexer(Kanal_B5);
  int rohWert5 = Sensor5.getAngle();
  float grad5 = (rohWert5 * 360.0) / 4096.0;

  Multiplexer(Kanal_B6);
  int rohWert6 = Sensor6.getAngle();
  float grad6 = (rohWert6 * 360.0) / 4096.0;

  Serial.print("Winkel [°] -> X1: "); Serial.print(grad1);
  Serial.print(" | X2: "); Serial.print(grad2);
  Serial.print(" | X3: "); Serial.print(grad3);
  Serial.print(" | X4: "); Serial.print(grad4);
  Serial.print(" | X5: "); Serial.print(grad5);
  Serial.print(" | X6: "); Serial.println(grad6);
}



// Sensoren Magneten Diagnose ob Abstand stimmt ##############################################################################################################################

void MagnetDiagnose(){
  Multiplexer(Kanal_B1);
  if (Sensor1.getMagnitude() == 0) {
    Serial.println("Fehler [X1]: Kein Magnet gefunden!");
  } else if (Sensor1.isAGCminGainOverflow()) {
    Serial.println("Warnung [X1]: Magnet zu nah (zu stark)!");
  } else if (Sensor1.isAGCmaxGainOverflow()) {
    Serial.println("Warnung [X1]: Magnet zu weit weg (zu schwach)!");
  }

  Multiplexer(Kanal_B2);
  if (Sensor2.getMagnitude() == 0) {
    Serial.println("Fehler [X2]: Kein Magnet gefunden!");
  } else if (Sensor2.isAGCminGainOverflow()) {
    Serial.println("Warnung [X2]: Magnet zu nah (zu stark)!");
  } else if (Sensor2.isAGCmaxGainOverflow()) {
    Serial.println("Warnung [X2]: Magnet zu weit weg (zu schwach)!");
  }

  Multiplexer(Kanal_B3);
  if (Sensor3.getMagnitude() == 0) {
    Serial.println("Fehler [X3]: Kein Magnet gefunden!");
  } else if (Sensor3.isAGCminGainOverflow()) {
    Serial.println("Warnung [X3]: Magnet zu nah (zu stark)!");
  } else if (Sensor3.isAGCmaxGainOverflow()) {
    Serial.println("Warnung [X3]: Magnet zu weit weg (zu schwach)!");
  }

  Multiplexer(Kanal_B4);
  if (Sensor4.getMagnitude() == 0) {
    Serial.println("Fehler [X4]: Kein Magnet gefunden!");
  } else if (Sensor4.isAGCminGainOverflow()) {
    Serial.println("Warnung [X4]: Magnet zu nah (zu stark)!");
  } else if (Sensor4.isAGCmaxGainOverflow()) {
    Serial.println("Warnung [X4]: Magnet zu weit weg (zu schwach)!");
  }

  Multiplexer(Kanal_B5);
  if (Sensor5.getMagnitude() == 0) {
    Serial.println("Fehler [X5]: Kein Magnet gefunden!");
  } else if (Sensor5.isAGCminGainOverflow()) {
    Serial.println("Warnung [X5]: Magnet zu nah (zu stark)!");
  } else if (Sensor5.isAGCmaxGainOverflow()) {
    Serial.println("Warnung [X5]: Magnet zu weit weg (zu schwach)!");
  }

  Multiplexer(Kanal_B6);
  if (Sensor6.getMagnitude() == 0) {
    Serial.println("Fehler [X6]: Kein Magnet gefunden!");
  } else if (Sensor6.isAGCminGainOverflow()) {
    Serial.println("Warnung [X6]: Magnet zu nah (zu stark)!");
  } else if (Sensor6.isAGCmaxGainOverflow()) {
    Serial.println("Warnung [X6]: Magnet zu weit weg (zu schwach)!");
  }
}



// PCM Pin erweiterungs Board 1 und 2  Initialisieren und Pin Diffinitionen (Board 1 Lesen , Board 2 Schreiben) ###############################################################

const int P10 = 0;  const int P20 = 20;
const int P11 = 1;  const int P21 = 21;
const int P12 = 2;  const int P22 = 22;
const int P13 = 3;  const int P23 = 23;
const int P14 = 4;  const int P24 = 24;
const int P15 = 5;  const int P25 = 25;
const int P16 = 6;  const int P26 = 26;
const int P17 = 7;  const int P27 = 27;

bool Board1lesen(uint8_t pin) {
  if (pin >= 20) pin -= 20; 
  if (pin > 7) return false;

  Multiplexer(Kanal_P1);
  Board1.pinMode(pin, INPUT);
  return Board1.digitalRead(pin);
}

void Board2schreiben(uint8_t pin, bool zustand) {
  if (pin >= 20) pin -= 20;
  if (pin > 7) return;

  Multiplexer(Kanal_P2);
  Board2.pinMode(pin, OUTPUT);
  Board2.digitalWrite(pin, zustand);
}



// Achsen Sperrberecihe Diffinieren und Positionen Auswerten ##################################################################################################################

int lastRohWert1 = 0; int umdrehungen1 = 0;
int lastRohWert3 = 0; int umdrehungen3 = 0;
int lastRohWert6 = 0; int umdrehungen6 = 0;

const float limitAchse1 = 720.0; 
const float limitAchse3 = 540.0; 
const float limitAchse6 = 720.0; 

void AchsenAuswertenUndSichern() {
  Multiplexer(Kanal_B1);
  int aktuellerRohWert1 = Sensor1.getAngle();
  if (lastRohWert1 > 3000 && aktuellerRohWert1 < 1000) { umdrehungen1++; }
  else if (lastRohWert1 < 1000 && aktuellerRohWert1 > 3000) { umdrehungen1--; }
  lastRohWert1 = aktuellerRohWert1;
  float gesamtGrad1 = (umdrehungen1 * 360.0) + ((aktuellerRohWert1 * 360.0) / 4096.0);
  if (abs(gesamtGrad1) > limitAchse1) {
    Serial.println("WARNUNG: Soft-Limit Achse 1 erreicht!");
  }

  Multiplexer(Kanal_B2);
  float grad2 = (Sensor2.getAngle() * 360.0) / 4096.0;
  if (grad2 > 160.0) {
    Serial.println("WARNUNG: Limit Achse 2 (160°) erreicht!");
  }

  Multiplexer(Kanal_B3);
  int aktuellerRohWert3 = Sensor3.getAngle();
  if (lastRohWert3 > 3000 && aktuellerRohWert3 < 1000) { umdrehungen3++; }
  else if (lastRohWert3 < 1000 && aktuellerRohWert3 > 3000) { umdrehungen3--; }
  lastRohWert3 = aktuellerRohWert3;
  float gesamtGrad3 = (umdrehungen3 * 360.0) + ((aktuellerRohWert3 * 360.0) / 4096.0);
  if (abs(gesamtGrad3) > limitAchse3) {
    Serial.println("WARNUNG: Soft-Limit Achse 3 erreicht!");
  }

  Multiplexer(Kanal_B4);
  float grad4 = (Sensor4.getAngle() * 360.0) / 4096.0;
  if (grad4 > 160.0) {
    Serial.println("WARNUNG: Limit Achse 4 (160°) erreicht!");
  }

  Multiplexer(Kanal_B5);
  float grad5 = (Sensor5.getAngle() * 360.0) / 4096.0;
  if (grad5 > 160.0) {
    Serial.println("WARNUNG: Limit Achse 5 (160°) erreicht!");
  }

  Multiplexer(Kanal_B6);
  int aktuellerRohWert6 = Sensor6.getAngle();
  if (lastRohWert6 > 3000 && aktuellerRohWert6 < 1000) { umdrehungen6++; }
  else if (lastRohWert6 < 1000 && aktuellerRohWert6 > 3000) { umdrehungen6--; }
  lastRohWert6 = aktuellerRohWert6;
  float gesamtGrad6 = (umdrehungen6 * 360.0) + ((aktuellerRohWert6 * 360.0) / 4096.0);
  if (abs(gesamtGrad6) > limitAchse6) {
    Serial.println("WARNUNG: Soft-Limit Achse 6 erreicht!");
  }
}



// Serielle Eingabe eines Zielwertes und Greifer Zustand #####################################################################################################################

float Serial_Zielwert[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0}; 
bool Usereingabe = false;
char Greifer_zustand = 'A';

void Serial_Sollwert_Decoder() {
  if (Serial.available() > 0) {
    String Eingabe = Serial.readStringUntil('\n');

    int index = 0;
    int letzterindex = 0;

    for (int i = 0; i < Eingabe.length(); i++) {
      if (Eingabe.charAt(i) == ',' && index < 6) {
        Serial_Zielwert[index] = Eingabe.substring(letzterindex, i).toFloat();
        letzterindex = i + 1;
        index++;
      }
    }

    if (index < 6) {
      Serial_Zielwert[index] = Eingabe.substring(letzterindex).toFloat();
    }

    int letztekomma = Eingabe.lastIndexOf(',');
    if (letztekomma != -1 && letztekomma + 1 < Eingabe.length()) {
      Greifer_zustand = Eingabe.charAt(letztekomma + 1);
    }

    Serial.print("Befehl empfangen -> ");
    for (int i = 0; i < 6; i++) {
      Serial.print("X"); Serial.print(i + 1); Serial.print(": ");
      Serial.print(Serial_Zielwert[i]);
      if (i < 5) Serial.print(" ° | ");
    }
    Serial.println(" ° | Greifer : ");
  }
  Serial.println(Greifer_zustand);
  Usereingabe = true;
}



// Void Greifer Auf und Zu mit hilfer erkennung von StallGuard 4 ###########################################################################################################


// Greifer Auf -------------------------------------------------------------

void Greifer_Auf() {
  Serial.println("Greifer öffnet");
  if (digitalRead(DIAG_PIN) == HIGH) {
    Greifer.moveTo(Greifer.currentPosition() + 100);
    while (Greifer.distanceToGo() != 0) {
      Greifer.run();
    }
  }
  Greifer.moveTo(Greifer.currentPosition() + 4000);
  while (Greifer.distanceToGo() != 0) {
    Greifer.run();
    if (digitalRead(DIAG_PIN) == HIGH) {
      Greifer.stop();
      Greifer.setCurrentPosition(Greifer.currentPosition());
      Serial.println("Greifer vollständig geöffnet / Anschlag erreicht!");
      break;
    }
  }
}

// Greifer Zu ---------------------------------------------------------------------

void Greifer_ZU() {
  Serial.println("Greifer Schließt");
  if (digitalRead(DIAG_PIN) == HIGH) {
    Greifer.moveTo(Greifer.currentPosition() - 100);
    while (Greifer.distanceToGo() != 0) {
      Greifer.run();
    }
  }
  Greifer.moveTo(Greifer.currentPosition() - 4000);
  while (Greifer.distanceToGo() != 0) {
    Greifer.run();
    if (digitalRead(DIAG_PIN) == HIGH) {
      Greifer.stop();
      Greifer.setCurrentPosition(Greifer.currentPosition());
      Serial.println("Greifer hat gegriffen / Anschlag erreicht!");
      break;
    }
  }
}



// Getriebe Werter und Umdrehungs Faktoren Berechnung  #####################################################################################################################

// Motor Eigenschaften --------------------------
const float MOTOR_SCHRITTE_REV = 1600.0; 
const int MICROSTEPS_AXIS = 16;

// Übersetzungsverhältnis -------------------------------------------
const float GETRIEBE_1 = 2.0; 
const float GETRIEBE_2 = 17.395; 
const float GETRIEBE_3 = 2.8; 
const float GETRIEBE_4 = 39.6355; 
const float GETRIEBE_5 = 1.0; 
const float GETRIEBE_6 = 1.0; 

// Faktoren Berechnung --------------------------------------------------------------------

const float FAKTOR_1 = (MOTOR_SCHRITTE_REV * MICROSTEPS_AXIS * GETRIEBE_1) / 360.0;
const float FAKTOR_2 = (MOTOR_SCHRITTE_REV * MICROSTEPS_AXIS * GETRIEBE_2) / 360.0;
const float FAKTOR_3 = (MOTOR_SCHRITTE_REV * MICROSTEPS_AXIS * GETRIEBE_3) / 360.0;
const float FAKTOR_4 = (MOTOR_SCHRITTE_REV * MICROSTEPS_AXIS * GETRIEBE_4) / 360.0;
const float FAKTOR_5 = (MOTOR_SCHRITTE_REV * MICROSTEPS_AXIS * GETRIEBE_5) / 360.0;
const float FAKTOR_6 = (MOTOR_SCHRITTE_REV * MICROSTEPS_AXIS * GETRIEBE_6) / 360.0;



// Aufgaben Aufteilung Zwischen Core 1 und 0 ##################################################################################################################################

void backgroundTask(void * pvParameters) {
  while(true) {
    AchsenAuswertenUndSichern();
    MagnetDiagnose();
    Serial_Sollwert_Decoder();
    Serial_Storage_Manager();
    vTaskDelay(50 / portTICK_PERIOD_MS); 
  }
}



// Programm Speicherplätze für 3 zusätliche Programme und Teach In Programm ###################################################################################################

float P1pos[32][7] = {0};
float P2pos[32][7] = {0};
float P3pos[32][7] = {0};
float Tpos[32][7] = {0};
int aktivesProgramm = 1;



// Speicher Verwaltung und Überschreiben der Zusätzlichen Speicherplätze Pos 1-3 ##############################################################################################

enum StorageState {
  STORAGE_IDLE,         
  STORAGE_WAIT_TARGET,  
  STORAGE_WAIT_CONFIRM  
};

StorageState serialStorageState = STORAGE_IDLE;
int auswahlSpeicherPlatz = 0;

void Serial_Storage_Manager() {
  if (Serial.available() > 0) {
    String eingabe = Serial.readStringUntil('\n');
    eingabe.trim();

    if (serialStorageState == STORAGE_IDLE) {
      if (eingabe.equalsIgnoreCase("S")) {
        serialStorageState = STORAGE_WAIT_TARGET;
        Serial.println("S ");
      }
    } else if (serialStorageState == STORAGE_WAIT_TARGET) {
      if (eingabe.equalsIgnoreCase("TtoP1")) {
        auswahlSpeicherPlatz = 1;
        serialStorageState = STORAGE_WAIT_CONFIRM;
        Serial.println("TtoP1?");
        Serial.println("Sure? Y/n :");
      } else if (eingabe.equalsIgnoreCase("TtoP2")) {
        auswahlSpeicherPlatz = 2;
        serialStorageState = STORAGE_WAIT_CONFIRM;
        Serial.println("TtoP2?");
        Serial.println("Sure? Y/n :");
      } else if (eingabe.equalsIgnoreCase("TtoP3")) {
        auswahlSpeicherPlatz = 3;
        serialStorageState = STORAGE_WAIT_CONFIRM;
        Serial.println("TtoP3?");
        Serial.println("Sure? Y/n :");
      } else {
        serialStorageState = STORAGE_IDLE;
      }
    } else if (serialStorageState == STORAGE_WAIT_CONFIRM) {
      if (eingabe.equalsIgnoreCase("Y")) {
        for (int i = 0; i < 32; i++) {
          for (int j = 0; j < 7; j++) {
            if (auswahlSpeicherPlatz == 1) { P1pos[i][j] = Tpos[i][j]; }
            if (auswahlSpeicherPlatz == 2) { P2pos[i][j] = Tpos[i][j]; }
            if (auswahlSpeicherPlatz == 3) { P3pos[i][j] = Tpos[i][j]; }
          }
        }
        Serial.print("SUCCESS: Teach-In Daten erfolgreich in PROGRAMM ");
        Serial.print(auswahlSpeicherPlatz);
        Serial.println(" gespeichert!");
      } else {
        Serial.println("Speicher-Vorgang abgebrochen.");
      }
      serialStorageState = STORAGE_IDLE;
      auswahlSpeicherPlatz = 0;
    }
  }
}



// Teach In Manager und Aktuelle Sensoren Position in Teach In Speicher Schreiben #############################################################################################

bool teachModusAktiv = false;
unsigned long taster10GedruecktZeit = 0;
bool taster10WarGedrueckt = false;
bool taster11WarGedrueckt = false;
int teachIndex = 0;

bool programmLaeuft = false;
int aktuellerWegpunktIndex = 0;
bool greiferMussNochFahren = false; 
char aktuellerGreiferZustand = 'A';

void Teach_In_Manager() {
  bool taster10 = Board1lesen(P10); 
  bool taster11 = Board1lesen(P11); 

  if (teachModusAktiv && taster11 == 0 && !taster11WarGedrueckt) {
    taster11WarGedrueckt = true;

    if (aktuellerGreiferZustand == 'A') {
      aktuellerGreiferZustand = 'Z';
      Greifer_ZU(); 
      Serial.println("Teach-In: Greifer auf ZU geschaltet.");
    } else {
      aktuellerGreiferZustand = 'A';
      Greifer_Auf(); 
      Serial.println("Teach-In: Greifer auf AUF geschaltet.");
    }
    delay(200); 
  }
  if (taster11 == 1) {
    taster11WarGedrueckt = false;
  }

  if (taster10 == 0 && !taster10WarGedrueckt) {
    taster10WarGedrueckt = true;
    taster10GedruecktZeit = millis(); 

    if (!teachModusAktiv) {
      teachModusAktiv = true;
      teachIndex = 0;                    
      digitalWrite(ENA_PIN, HIGH);     
      
      aktuellerGreiferZustand = 'A';
      Greifer_Auf();                     
      
      Serial.println("TEACH-IN MODUS AKTIVIERT: Alle Motoren frei, Greifer offen. <<<");
    }
  }

  if (taster10 == 0 && tasterWarGedrueckt_Hilf(taster10GedruecktZeit)) { 
    if (millis() - taster10GedruecktZeit > 3000) {
      Serial.println("TEACH-IN BEENDET & GESPEICHERT");
      teachModusAktiv = false;
      digitalWrite(ENA_PIN, LOW); 
      taster10WarGedrueckt = false;
      delay(1000);
    }
  }

  if (taster10 == 1 && taster10WarGedrueckt) {
    unsigned long dauerDruecken = millis() - taster10GedruecktZeit;
    taster10WarGedrueckt = false;

    if (teachModusAktiv && dauerDruecken < 3000) {
      if (teachIndex < 32) {
        Multiplexer(Kanal_B1); float g1 = (Sensor1.getAngle() * 360.0) / 4096.0;
        Multiplexer(Kanal_B2); float g2 = (Sensor2.getAngle() * 360.0) / 4096.0;
        Multiplexer(Kanal_B3); float g3 = (Sensor3.getAngle() * 360.0) / 4096.0;
        Multiplexer(Kanal_B4); float g4 = (Sensor4.getAngle() * 360.0) / 4096.0;
        Multiplexer(Kanal_B5); float g5 = (Sensor5.getAngle() * 360.0) / 4096.0;
        Multiplexer(Kanal_B6); float g6 = (Sensor6.getAngle() * 360.0) / 4096.0;

        Tpos[teachIndex][0] = g1;
        Tpos[teachIndex][1] = g2;
        Tpos[teachIndex][2] = g3;
        Tpos[teachIndex][3] = g4;
        Tpos[teachIndex][4] = g5;
        Tpos[teachIndex][5] = g6;

        if (aktuellerGreiferZustand == 'Z' || aktuellerGreiferZustand == 'z') {
          Tpos[teachIndex][6] = 1.0;
        } else {
          Tpos[teachIndex][6] = 0.0;
        }

        Serial.print("Wegpunkt gespeichert auf Index ");
        Serial.print(teachIndex);
        Serial.print(" | Greifer: ");
        Serial.println(aktuellerGreiferZustand);

        teachIndex++; 
        delay(300);  
      } else {
        Serial.println("WARNUNG: Alle 32 Speicherplätze sind voll!");
      }
    }
  }
} 

// Hilfs Funktion für Taster  --------------------------------------------------------------

bool tasterWarGedrueckt_Hilf(unsigned long startZeit) {
  return (millis() - startZeit > 50);
}



// Teach In Programm In Loop Wiederholen Taster P17 ##########################################################################################################################

void Start_Button_Manager() {
  if (Board1lesen(P17) == 0 && !teachModusAktiv && !programmLaeuft) {
    if (teachIndex > 0) {
      programmLaeuft = true;
      aktuellerWegpunktIndex = 0;
      greiferMussNochFahren = false;
      Serial.println("PROGRAMM STARTET: Fahre eingelernte Punkte ab!");
      delay(500);
    } else {
      Serial.println("Keine Wegpunkte im Speicher vorhanden!");
      delay(500);
    }
  }
}



// Teach In Programm Löschen (Cash Leeren) ####################################################################################################################################

bool Serial_Cashleeren = false;

void Teach_Cash_leeren(){
  Serial.println("Cash wird gelöscht");
  X1.stop(); X2.stop(); X3.stop(); X4.stop(); X5.stop(); X6.stop(); Greifer.stop();     
  for (int i = 0; i < 32; i++) {                                           
    for (int j = 0; j < 7; j++) {                                            
      Tpos[i][j] = 0.0; 
    }
  }                                                                
  teachIndex = 0; 
  Serial.println("Cash wurde gelöscht");
  Serial_Cashleeren = false;
}



// Weg Zum Ziel funktions Rechner ############################################################################################################################################
// Alle am Langsamsten Motor Orientieren das alle gleichzeitig ans Ziel ankommen und im anschluss Greifer zustand herstellen

void GeheZuZiel(float g0, float g1, float g2, float g3, float g4, float g5) {
  long ziel1 = g0 * FAKTOR_1;
  long ziel2 = g1 * FAKTOR_2;
  long ziel3 = g2 * FAKTOR_3;
  long ziel4 = g3 * FAKTOR_4;
  long ziel5 = g4 * FAKTOR_5;
  long ziel6 = g5 * FAKTOR_6;

  X1.moveTo(ziel1);
  X2.moveTo(ziel2);
  X3.moveTo(ziel3);
  X4.moveTo(ziel4);
  X5.moveTo(ziel5);
  X6.moveTo(ziel6);

  long d1 = abs(ziel1 - X1.currentPosition());
  long d2 = abs(ziel2 - X2.currentPosition());
  long d3 = abs(ziel3 - X3.currentPosition());
  long d4 = abs(ziel4 - X4.currentPosition());
  long d5 = abs(ziel5 - X5.currentPosition());
  long d6 = abs(ziel6 - X6.currentPosition());

  long maxD = max({d1, d2, d3, d4, d5, d6});

// Alle gleich schnell schalten ------------------------------------------

  if (maxD > 0) {
    float maxV = 2000.0; 

    X1.setMaxSpeed(maxV * (d1 / (float)maxD));
    X2.setMaxSpeed(maxV * (d2 / (float)maxD));
    X3.setMaxSpeed(maxV * (d3 / (float)maxD));
    X4.setMaxSpeed(maxV * (d4 / (float)maxD));
    X5.setMaxSpeed(maxV * (d5 / (float)maxD));
    X6.setMaxSpeed(maxV * (d6 / (float)maxD));
    
    X1.setAcceleration(500);
    X2.setAcceleration(500);
    X3.setAcceleration(500);
    X4.setAcceleration(500);
    X5.setAcceleration(500);
    X6.setAcceleration(500);
  }
}



// Void Setup #################################################################################################################################################################

void setup() {

// Kommunitkaion Aufbauen ------------------------------------------------------------

  Serial.begin(115200); 
  Serial.println("Setup Beginnt");
  SPI.begin(TMC_SCK, TMC_MISO, TMC_MOSI); 
  Serial.print("SPI kommunitiation Aufbauen");

// Prozessor Cores Unterteilen -------------------------------------------------------

  xTaskCreatePinnedToCore(backgroundTask,"Background_Task",4096,NULL,1,NULL,0);

  TMC_Greifer_Init();

  pinMode(ENA_PIN, OUTPUT); digitalWrite(ENA_PIN, LOW);

// Sensoren Anfragen ------------------------------------------------------------------

  Serial.println("Sensoren Kommunikation begin()");

  Multiplexer(Kanal_B1);
  Sensor1.begin();

  Multiplexer(Kanal_B2);
  Sensor2.begin();

  Multiplexer(Kanal_B3);
  Sensor3.begin();

  Multiplexer(Kanal_B4);
  Sensor4.begin();

  Multiplexer(Kanal_B5);
  Sensor5.begin();

  Multiplexer(Kanal_B6);
  Sensor6.begin();

  Multiplexer(Kanal_P1);

// PCM Boards Anfragen -----------------------------------------------------------------

  Board1.begin();
  if (!Board1.begin()) {
    Serial.println("Fehler: Board 1 nicht gefunden!");
  } else {
    Serial.println("Board 1 bereit.");
  }

  Multiplexer(Kanal_P2);
  Board2.begin();
  if (!Board2.begin()) {
    Serial.println("Fehler: Board 2 nicht gefunden!");
  } else {
    Serial.println("Board 2 bereit.");
  }

  delay(500);

// Sensoren AUswerten -----------------------------------------------------------------

  Sensor_Ini(); 

  Serial.println("Initialisierung abgeschlossen");
  Serial.println("Setup Beendet");
}



// Void Loop #################################################################################################################################################################

void loop() {

//  voids am anfang Starten --------------------------------------------------

  Teach_In_Manager();
  Start_Button_Manager();

// Prüfen ob User eingabe bestäht ---------------------------------------------------------------------------------------------------------

  if(Usereingabe == true){
    GeheZuZiel(Serial_Zielwert[0], Serial_Zielwert[1], Serial_Zielwert[2], Serial_Zielwert[3], Serial_Zielwert[4], Serial_Zielwert[5]);
   
    if(Greifer_zustand == 'A' || Greifer_zustand == 'a'){ Greifer_Auf(); }
    else if(Greifer_zustand == 'Z' || Greifer_zustand == 'z'){ Greifer_ZU(); }
    else if(Greifer_zustand == 'C' || Greifer_zustand == 'c'){ Teach_Cash_leeren(); }
    
    Usereingabe = false;
  }

// Fahrt Logic ----------------------------------------------------------------------------------------------------------------------------

  if (programmLaeuft && !teachModusAktiv) {
    if (X1.distanceToGo() == 0 && X2.distanceToGo() == 0 && 
        X3.distanceToGo() == 0 && X4.distanceToGo() == 0 && 
        X5.distanceToGo() == 0 && X6.distanceToGo() == 0) {

      if (greiferMussNochFahren) {
        float zielGreiferZustand = 0.0;
        
        if (aktivesProgramm == 1) { zielGreiferZustand = P1pos[aktuellerWegpunktIndex][6]; }
        else if (aktivesProgramm == 2) { zielGreiferZustand = P2pos[aktuellerWegpunktIndex][6]; }
        else if (aktivesProgramm == 3) { zielGreiferZustand = P3pos[aktuellerWegpunktIndex][6]; }

        if (zielGreiferZustand == 1.0) { Greifer_ZU(); }
        else { Greifer_Auf(); }

        greiferMussNochFahren = false;
        aktuellerWegpunktIndex++; 
      } else if (aktuellerWegpunktIndex < 32) {
        float g0=0, g1=0, g2=0, g3=0, g4=0, g5=0;

        if (aktivesProgramm == 1) {
          g0 = P1pos[aktuellerWegpunktIndex][0]; g1 = P1pos[aktuellerWegpunktIndex][1];
          g2 = P1pos[aktuellerWegpunktIndex][2]; g3 = P1pos[aktuellerWegpunktIndex][3];
          g4 = P1pos[aktuellerWegpunktIndex][4]; g5 = P1pos[aktuellerWegpunktIndex][5];
        } else if (aktivesProgramm == 2) {
          g0 = P2pos[aktuellerWegpunktIndex][0]; g1 = P2pos[aktuellerWegpunktIndex][1];
          g2 = P2pos[aktuellerWegpunktIndex][2]; g3 = P2pos[aktuellerWegpunktIndex][3];
          g4 = P2pos[aktuellerWegpunktIndex][4]; g5 = P2pos[aktuellerWegpunktIndex][5];
        } else if (aktivesProgramm == 3) {
          g0 = P3pos[aktuellerWegpunktIndex][0]; g1 = P3pos[aktuellerWegpunktIndex][1];
          g2 = P3pos[aktuellerWegpunktIndex][2]; g3 = P3pos[aktuellerWegpunktIndex][3];
          g4 = P3pos[aktuellerWegpunktIndex][4]; g5 = P3pos[aktuellerWegpunktIndex][5];
        }

        if (g0 == 0.0 && g1 == 0.0 && g2 == 0.0 && g3 == 0.0 && g4 == 0.0 && g5 == 0.0 && aktuellerWegpunktIndex > 0) {
          Serial.println("Programmdurchlauf beendet (Ende der gespeicherten Punkte erreicht).");
          programmLaeuft = false;
        } else {
          GeheZuZiel(g0, g1, g2, g3, g4, g5);

          Serial.print("Fahre Programmpunkt Index: ");
          Serial.println(aktuellerWegpunktIndex);

          greiferMussNochFahren = true;
        }
      } else {
        Serial.println("Programmdurchlauf beendet.");
        programmLaeuft = false;
      }
    }
  }

// StallGuard erkennung ---------------------------------------------------------------------------

  if (digitalRead(DIAG_PIN) == HIGH) {
    if (Greifer.distanceToGo() != 0) {
      Serial.println("StallGuard greift ein!!");
      Greifer.stop();
      Greifer.setCurrentPosition(Greifer.currentPosition());
    }
  }

// Motor .run() Kommandos -------------------------------------------------------------------------

  X1.run();
  X2.run();
  X3.run();
  X4.run();
  X5.run();
  X6.run();
  Greifer.run();
}

// Datum : 31.10.2026 / Programmiert von Amin Hesso / V0.5 #####################################################################################################################
