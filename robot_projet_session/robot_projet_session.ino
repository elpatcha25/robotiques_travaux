// Numero DA : 2407822
// NOM : TEMATIO TSAKENG
// Projet de session 

#include <MeAuriga.h>
#include <Adafruit_seesaw.h>
#include <ArduinoJson.h>

const bool DEBUG_SERIE = false;
const bool MODE_MISSION = true;
const bool SEQUENCE_DEMARRAGE = true;
const bool UTILISER_SERIAL1 = true;

#define DBG_PRINT(...) do { if (DEBUG_SERIE) Serial.print(__VA_ARGS__); } while (0)
#define DBG_PRINTLN(...) do { if (DEBUG_SERIE) Serial.println(__VA_ARGS__); } while (0)

MeEncoderOnBoard Encoder_1(SLOT1);
MeEncoderOnBoard Encoder_2(SLOT2);
MeGyro gyro(0, 0x69);
MeUltrasonicSensor sonar(PORT_10);
MeRGBLed led(0, 12);
Adafruit_seesaw lyneTracker;

enum Etat { ATTENTE, CALIBRATION, DEMARRAGE, SUIVI_LIGNE, MANUEL, ARRIVEE_OBJET, TERMINE };
Etat etatActuel = ATTENTE;

enum PhaseSuivi {
  SUIVI_NORMAL, RECUPERATION_COURBE, CONFIRMATION_PERTE, DEMI_TOUR_LIGNE,
  VERIFICATION_T, STATIONNEMENT, RECHERCHE_LIGNE, PREMIER_VIRAGE,
  APPROCHE_COLIS, DEMI_TOUR_COLIS
};
PhaseSuivi phaseSuivi = SUIVI_NORMAL;

enum EtapeVerif {
  AVANCE_AVANT_PIVOT, PIVOT_PREMIER_COTE, MESURE_PREMIER_COTE,
  PIVOT_AUTRE_COTE, MESURE_AUTRE_COTE
};
EtapeVerif etapeVerif = AVANCE_AVANT_PIVOT;

enum EtapeVirage { VIRAGE_AVANCE, VIRAGE_PIVOT };
EtapeVirage etapeVirage = VIRAGE_AVANCE;

enum EtapeParking { PARKING_PIVOT_RETOUR, PARKING_AVANCE, PARKING_DEPOT };
EtapeParking etapeParking = PARKING_PIVOT_RETOUR;

const int BROCHE_LED = 44;
const int BROCHE_KLAXON = 45;
const int NOMBRE_CAPTEURS = 5;

const int VITESSE_CALIBRATION = 90;
const double ANGLE_CALIBRATION = 360.0;
const unsigned long INTERVALLE_LECTURE_CALIB = 20;
const unsigned long INTERVALLE_AFFICHAGE_CALIB = 300;
const unsigned long DUREE_MAX_CALIBRATION = 15000;

const int VITESSE_CROISIERE_DEFAUT = 70;
const int VITESSE_MIN_COMMANDE = 50;
const int VITESSE_MAX_COMMANDE = 255;
const int VITESSE_REFERENCE = 70;
const int VITESSE_MAX_PIVOT_MANUEL = 120;

const unsigned long INTERVALLE_SUIVI = 10;
const unsigned long INTERVALLE_AFFICHAGE_LIGNE = 200;
const unsigned long INTERVALLE_TELEMETRIE = 1000;

const float KP_LIGNE = 0.040f;
const float KI_LIGNE = 0.0f;
const float KD_LIGNE = 0.060f;
const float LIMITE_INTEGRALE_LIGNE = 10000.0f;
const float CORRECTION_MAXIMALE_LIGNE = 60.0f;
const float VALEUR_NORMALISEE_MAX = 1000.0f;
const float SEUIL_DETECTION_LIGNE = 150.0f;
const int INDEX_CAPTEUR_CENTRAL = 2;
const int POIDS_CAPTEURS[NOMBRE_CAPTEURS] = { -2000, -1000, 0, 1000, 2000 };
const int SENS_CORRECTION_LIGNE = 1;

const float SEUIL_COURBE = 600.0f;
const int VITESSE_RECUPERATION = 80;
const unsigned long DUREE_MAX_RECUPERATION = 1500;
const double ANGLE_MAX_RECUPERATION = 60.0;

const int VITESSE_DEMI_TOUR_FIXE = 90;
const double MIN_DEG_DEMI_TOUR = 160.0;
const double MAX_DEG_DEMI_TOUR = 200.0;
const unsigned long DUREE_CONFIRMATION_PERTE = 120;
const unsigned long DUREE_MAX_DEMI_TOUR = 8000;

const float TICKS_PAR_TOUR = 9 * 39.267;
const float CIRCONFERENCE_ROUE = 6.5 * 3.1416;

const double KP_AVANCE = 8.5;
const double KI_AVANCE = 0.2;
const double KD_AVANCE = 5.5;
const double CORRECTION_MAXIMALE_AVANCE = 60.0;
const unsigned long INTERVALLE_CORRECTION = 20;

const float SEUIL_T_CAPTEUR = 700.0f;
const int NOMBRE_MIN_CAPTEURS_T = 4;
const int CYCLES_CONFIRMATION_T = 3;
const unsigned long DUREE_INHIBITION_T = 1500;
const int NUMERO_CHECKPOINT_T = 3;

const float DISTANCE_AVANCE_T_CM = 3.0f;
const int VITESSE_AVANCE_T = 70;
const unsigned long DUREE_MAX_AVANCE = 2000;

const bool REGARDER_DROITE_EN_PREMIER = true;
const float DISTANCE_COTE_BLOQUE = 30.0f;

const float DISTANCE_ATTENTIF = 50.0f;
const float DISTANCE_SORTIE_ATTENTIF = 80.0f;
const int VITESSE_ATTENTIVE = 70;
const unsigned long INTERVALLE_MESURE_ULTRASON = 100;

// Pivots de verification : limite de 15 secondes pour tous les pivots
const double ANGLE_PIVOT_VERIF = 90.0;
const double ANGLE_DEMI_TOUR_VERIF = 180.0;
const double TOLERANCE_PIVOT_VERIF = 3.0;
const double ANGLE_RALENTISSEMENT_VERIF = 30.0;
const int VITESSE_PIVOT_VERIF_RAPIDE = 85;
const int VITESSE_PIVOT_VERIF_LENTE = 65;
const unsigned long DUREE_MAX_PIVOT_VERIF = 15000;
const int VITESSE_PIVOT_180_RAPIDE = 100;
const int VITESSE_PIVOT_180_LENTE = 75;
const unsigned long DUREE_MAX_PIVOT_180 = 15000;
const unsigned long DELAI_STABILISATION_MESURE = 300;
const unsigned long INTERVALLE_MESURE_COTE = 50;
const float DISTANCE_MIN_VALIDE = 3.0f;

const float DISTANCE_AVANCE_VIRAGE_CM = 2.5f;
const double ANGLE_MIN_VIRAGE = 45.0;
const double ANGLE_MAX_VIRAGE = 150.0;
const int VITESSE_VIRAGE = 65;
const unsigned long DUREE_MAX_VIRAGE = 4000;
const float SEUIL_CENTRAGE_LIGNE = 500.0f;

const float DISTANCE_BOITE_DETECTION = 50.0f;
const float DISTANCE_COLIS = 20.0f;
const float MARGE_APPROCHE_DIRECTE = 5.0f;
const int VITESSE_APPROCHE = 60;
const int VITESSE_APPROCHE_LENTE = 50;
const float DISTANCE_RALENTISSEMENT_APPROCHE = 35.0f;
const unsigned long DUREE_MAX_APPROCHE = 8000;
const int CONFIRMATIONS_BOITE = 2;
const int CONFIRMATIONS_APPROCHE = 1;

const float DISTANCE_STATIONNEMENT_CM = 10.0f;
const int VITESSE_STATIONNEMENT = 60;
const unsigned long DELAI_DEPOT = 1000;

// Arrivee a l'objet en mode manuel
const float DISTANCE_ARRIVEE_MANUEL = 10.0f;
const int CONFIRMATIONS_ARRIVEE = 2;
const bool FREINAGE_AUTO_OBJET = true;
const float DISTANCE_PRISE_CONTROLE = 15.0f;
const float DISTANCE_ARRET_OBJET = 10.0f;
const float MARGE_FREINAGE_OBJET = 1.0f;
const int VITESSE_ARRIVEE = 50;
const int CONFIRMATIONS_ARRET_OBJET = 2;
const unsigned long INTERVALLE_MESURE_MANUEL = 50;
const unsigned long INTERVALLE_MESURE_ARRIVEE = 40;
const unsigned long DUREE_MAX_ARRIVEE = 4000;
const float DISTANCE_RALENTISSEMENT_MANUEL = 30.0f;
const int VITESSE_MANUEL_PRUDENTE = 80;
const float DISTANCE_MAX_COMMANDE_F = 40.0f;

const int NOMBRE_LED_ANNEAU = 12;
const int NOMBRE_LED_DEVANT = 6;
const unsigned long DUREE_ALERTE_LED = 3000;
const unsigned long DUREE_ARC_EN_CIEL = 3000;
const unsigned long DUREE_COULEUR_DEMARRAGE = 1000;
const unsigned long INTERVALLE_ARC_EN_CIEL = 50;
const float VITESSE_ARC_EN_CIEL = 10.0;
const float ECART_TEINTE_LED = 30.0;

const unsigned long DUREE_KLAXON = 300;
const unsigned long DEMI_PERIODE_KLAXON_US = 500;

bool lyneTrackerPret = false;
bool estCalibre = false;
int valeursCapteurs[NOMBRE_CAPTEURS] = {0};
int valeursMin[NOMBRE_CAPTEURS];
int valeursMax[NOMBRE_CAPTEURS];
double anglePrecedentCalib = 0;
double rotationCumuleeCalib = 0;
unsigned long derniereLectureCalib = 0;
unsigned long dernierAffichageCalib = 0;
unsigned long debutCalibration = 0;

int vitesseCroisiere = VITESSE_CROISIERE_DEFAUT;
float valeursNoir[NOMBRE_CAPTEURS] = {0};
float positionLigne = 0;
float dernierePositionValide = 0;
float erreurPrecedenteLigne = 0;
float integraleLigne = 0;
float correctionLigne = 0;
bool premiereCorrectionLigne = true;

unsigned long dernierSuivi = 0;
unsigned long dernierAffichageLigne = 0;
unsigned long debutPhaseSuivi = 0;
double anglePrecedentDemiTour = 0;
double rotationDemiTour = 0;
double anglePrecedentRecuperation = 0;
double rotationRecuperation = 0;

double anglePrecedentVerif = 0;
double rotationVerif = 0;
double angleCibleVerif = 0;
unsigned long debutEtapeVerif = 0;
bool regardeDroite = true;
float mesuresCote[3];
int nombreMesuresCote = 0;
unsigned long derniereMesureCote = 0;

double angleDepartDroit = 0;
double erreurPrecedenteDroit = 0;
double sommeErreursDroit = 0;
unsigned long derniereCorrectionDroit = 0;

bool modeAttentif = false;
int compteurDetectionT = 0;
int compteurT = 0;
unsigned long finInhibitionT = 0;

bool premierVirageFait = false;
bool boiteDetectee = false;
bool colisRecupere = false;
int compteurBoite = 0;
int etatColis = 0;
bool cpFEnvoye = false;
int compteurArrivee = 0;

bool arriveeTerminee = false;
unsigned long debutArrivee = 0;
int compteurArret = 0;

int nbLedCheckpoint = 0;
bool anneauAChanger = true;
bool alerteLedActive = false;
unsigned long debutAlerteLed = 0;
bool animationAnneau = false;

unsigned long debutDemarrage = 0;
int etapeDemarrage = 0;
unsigned long debutAnimationFin = 0;
char commandeManuelle = 'T';

bool klaxonActif = false;
bool brocheKlaxonHaute = false;
unsigned long debutKlaxon = 0;
unsigned long dernierToggleKlaxonUs = 0;

bool nouvelleMesureUltrason = false;
float derniereDistanceAvant = 400.0f;
int dernierPwmGauche = 0;
int dernierPwmDroit = 0;

bool chronoActif = false;
unsigned long debutChrono = 0;
unsigned long chronoFige = 0;
unsigned long dernierEnvoiTelemetrie = 0;
int dernierEtatEnvoye = -1;

String tamponUSB = "";
String tamponBLE = "";

void changerEtat(Etat nouvelEtat, unsigned long maintenant);

void isr_process_encoder1(void) {
  if (digitalRead(Encoder_1.getPortB()) == 0) Encoder_1.pulsePosMinus();
  else Encoder_1.pulsePosPlus();
}

void isr_process_encoder2(void) {
  if (digitalRead(Encoder_2.getPortB()) == 0) Encoder_2.pulsePosMinus();
  else Encoder_2.pulsePosPlus();
}

void configurationEncodeurs() {
  TCCR1A = _BV(WGM10);
  TCCR1B = _BV(CS11) | _BV(WGM12);
  TCCR2A = _BV(WGM21) | _BV(WGM20);
  TCCR2B = _BV(CS21);
  Encoder_1.setPulse(9);
  Encoder_2.setPulse(9);
  Encoder_1.setRatio(39.267);
  Encoder_2.setRatio(39.267);
  Encoder_1.setPosPid(1.8, 0, 1.2);
  Encoder_2.setPosPid(1.8, 0, 1.2);
  Encoder_1.setSpeedPid(0.18, 0, 0);
  Encoder_2.setSpeedPid(0.18, 0, 0);
}

void appliquerPwm(int pwmEncodeur1, int pwmEncodeur2) {
  Encoder_1.setMotorPwm(pwmEncodeur1);
  Encoder_2.setMotorPwm(pwmEncodeur2);
  dernierPwmGauche = -pwmEncodeur1;
  dernierPwmDroit = pwmEncodeur2;
}

void arreterRobot() { appliquerPwm(0, 0); }

// PWM positif = pivot a droite, PWM negatif = pivot a gauche
void commanderPivot(int pwm) { appliquerPwm(pwm, pwm); }

void eteindreLed() {
  led.setColor(0, 0, 0);
  led.show();
}

double variationAngle(double actuel, double precedent) {
  double variation = actuel - precedent;
  while (variation > 180.0) variation -= 360.0;
  while (variation < -180.0) variation += 360.0;
  return variation;
}

void envoyerLigne(const char *texte) {
  Serial.println(texte);
  if (UTILISER_SERIAL1) Serial1.println(texte);
}

void repondre(const String &message) { envoyerLigne(message.c_str()); }

void envoyerDocument(JsonDocument &doc) {
  char tampon[200];
  serializeJson(doc, tampon, sizeof(tampon));
  envoyerLigne(tampon);
}

int numeroEtat() {
  switch (etatActuel) {
    case ATTENTE: return 0;
    case CALIBRATION: return 1;
    case DEMARRAGE: return 2;
    case SUIVI_LIGNE:
      switch (phaseSuivi) {
        case RECHERCHE_LIGNE: return 3;
        case RECUPERATION_COURBE:
        case PREMIER_VIRAGE: return 5;
        case APPROCHE_COLIS: return 6;
        case DEMI_TOUR_LIGNE:
        case DEMI_TOUR_COLIS: return 7;
        case VERIFICATION_T: return 9;
        case STATIONNEMENT: return 10;
        default:
          if (modeAttentif) return 8;
          return 4;
      }
    case MANUEL: return 11;
    case ARRIVEE_OBJET: return 11;
    case TERMINE: return 12;
  }
  return 0;
}

void actualiserValeursNoir() {
  for (int i = 0; i < NOMBRE_CAPTEURS; i++) {
    int brut = lyneTracker.analogRead(i);
    int plage = valeursMax[i] - valeursMin[i];
    if (plage <= 0) {
      valeursNoir[i] = 0;
      continue;
    }
    float noir = ((float)valeursMax[i] - brut) * VALEUR_NORMALISEE_MAX / plage;
    valeursNoir[i] = constrain(noir, 0.0f, VALEUR_NORMALISEE_MAX);
  }
}

unsigned long chronoMission(unsigned long maintenant) {
  if (chronoActif) return maintenant - debutChrono;
  return chronoFige;
}

void demarrerChrono(unsigned long maintenant) {
  chronoActif = true;
  debutChrono = maintenant;
  chronoFige = 0;
}

void arreterChrono(unsigned long maintenant) {
  if (chronoActif) {
    chronoFige = maintenant - debutChrono;
    chronoActif = false;
  }
}

void envoyerTelemetrie(unsigned long maintenant, bool complet) {
  StaticJsonDocument<256> doc;
  doc["ts"] = maintenant;
  doc["chrono"] = chronoMission(maintenant);
  if (complet) {
    if (lyneTrackerPret && estCalibre && etatActuel != SUIVI_LIGNE) actualiserValeursNoir();
    doc["gz"] = gyro.getGyroZ();
    JsonObject pwm = doc.createNestedObject("pwm");
    pwm["l"] = dernierPwmGauche;
    pwm["r"] = dernierPwmDroit;
    JsonArray capt = doc.createNestedArray("capt");
    for (int i = 0; i < NOMBRE_CAPTEURS; i++) capt.add((int)valeursNoir[i]);
  } else {
    doc["etat"] = numeroEtat();
  }
  envoyerDocument(doc);
}

void envoyerCheckpoint(unsigned long maintenant, int numero) {
  StaticJsonDocument<256> doc;
  doc["ts"] = maintenant;
  doc["chrono"] = chronoMission(maintenant);
  doc["cp"] = numero;
  envoyerDocument(doc);
}

void validerCheckpoint(unsigned long maintenant, int numero) {
  envoyerCheckpoint(maintenant, numero);
  int nombre = constrain(numero, 0, NOMBRE_LED_DEVANT);
  if (nombre > nbLedCheckpoint) nbLedCheckpoint = nombre;
  anneauAChanger = true;
}

void afficherEtat() {
  dernierEtatEnvoye = numeroEtat();
  envoyerTelemetrie(millis(), false);
  DBG_PRINT("etat : ");
  DBG_PRINTLN(dernierEtatEnvoye);
}

void verifierChangementEtat() {
  if (numeroEtat() != dernierEtatEnvoye) afficherEtat();
}

void telemetrieTask(unsigned long maintenant) {
  if (maintenant - dernierEnvoiTelemetrie >= INTERVALLE_TELEMETRIE) {
    dernierEnvoiTelemetrie = maintenant;
    envoyerTelemetrie(maintenant, true);
  }
}

// ---------- mes leds ----------

void couleurAnneau(int r, int g, int b) {
  for (int i = 0; i < NOMBRE_LED_ANNEAU; i++) led.setColorAt(i, r, g, b);
  led.show();
}

void hsvVersRgb(float teinte, float saturation, float valeur, int &r, int &g, int &b) {
  float c = valeur * saturation;
  float x = c * (1.0 - fabs(fmod(teinte / 60.0, 2.0) - 1.0));
  float m = valeur - c;
  float rT, gT, bT;
  if (teinte < 60) { rT = c; gT = x; bT = 0; }
  else if (teinte < 120) { rT = x; gT = c; bT = 0; }
  else if (teinte < 180) { rT = 0; gT = c; bT = x; }
  else if (teinte < 240) { rT = 0; gT = x; bT = c; }
  else if (teinte < 300) { rT = x; gT = 0; bT = c; }
  else { rT = c; gT = 0; bT = x; }
  r = (rT + m) * 255.0;
  g = (gT + m) * 255.0;
  b = (bT + m) * 255.0;
}

void arcEnCielTask(unsigned long maintenant) {
  static unsigned long derniereMiseAJour = 0;
  static float decalage = 0;
  if (maintenant - derniereMiseAJour < INTERVALLE_ARC_EN_CIEL) return;
  derniereMiseAJour = maintenant;
  decalage += VITESSE_ARC_EN_CIEL;
  if (decalage >= 360.0) decalage = 0.0;
  for (int i = 0; i < NOMBRE_LED_ANNEAU; i++) {
    float teinte = fmod(decalage + (i * ECART_TEINTE_LED), 360.0);
    int r, g, b;
    hsvVersRgb(teinte, 1.0, 1.0, r, g, b);
    led.setColorAt(i, r, g, b);
  }
  led.show();
}

// Devant (LED 1 a 6) = avancer, derriere (LED 7 a 12) = colis
void dessinerAnneau() {
  for (int i = 0; i < NOMBRE_LED_ANNEAU; i++) led.setColorAt(i, 0, 0, 0);
  for (int i = 0; i < nbLedCheckpoint && i < NOMBRE_LED_DEVANT; i++) led.setColorAt(i, 50, 0, 50);
  for (int i = NOMBRE_LED_DEVANT; i < NOMBRE_LED_ANNEAU; i++) {
    if (etatColis == 1) led.setColorAt(i, 255, 100, 0);
    else if (etatColis == 2) led.setColorAt(i, 0, 255, 0);
  }
  if (alerteLedActive) {
    led.setColorAt(1, 255, 0, 0);
    led.setColorAt(8, 255, 0, 0);
  }
  led.show();
}

void anneauTask(unsigned long maintenant) {
  if (animationAnneau) return;
  if (alerteLedActive && maintenant - debutAlerteLed >= DUREE_ALERTE_LED) {
    alerteLedActive = false;
    anneauAChanger = true;
  }
  if (anneauAChanger) {
    anneauAChanger = false;
    dessinerAnneau();
  }
}

// ---------- mon klaxon ----------

void declencherKlaxon(unsigned long maintenant) {
  klaxonActif = true;
  debutKlaxon = maintenant;
}

void klaxonTask(unsigned long maintenant) {
  if (!klaxonActif) return;
  if (maintenant - debutKlaxon >= DUREE_KLAXON) {
    klaxonActif = false;
    brocheKlaxonHaute = false;
    digitalWrite(BROCHE_KLAXON, LOW);
    return;
  }
  unsigned long us = micros();
  if (us - dernierToggleKlaxonUs >= DEMI_PERIODE_KLAXON_US) {
    dernierToggleKlaxonUs = us;
    brocheKlaxonHaute = !brocheKlaxonHaute;
    digitalWrite(BROCHE_KLAXON, brocheKlaxonHaute);
  }
}

// ---------- linetrackers et capteur de distance ----------

float lireDistanceIntervalle(unsigned long maintenant, unsigned long intervalle) {
  static unsigned long derniereMesure = 0;
  static float distance = 400.0f;
  nouvelleMesureUltrason = false;
  if (maintenant - derniereMesure >= intervalle) {
    derniereMesure = maintenant;
    distance = sonar.distanceCm();
    derniereDistanceAvant = distance;
    nouvelleMesureUltrason = true;
  }
  return distance;
}

float lireDistanceAvant(unsigned long maintenant) {
  return lireDistanceIntervalle(maintenant, INTERVALLE_MESURE_ULTRASON);
}

float medianeTrois(float a, float b, float c) {
  if ((a >= b && a <= c) || (a <= b && a >= c)) return a;
  if ((b >= a && b <= c) || (b <= a && b >= c)) return b;
  return c;
}

float distanceParcourueCm() {
  float ticksGauche = fabs(Encoder_1.getPulsePos());
  float ticksDroit = fabs(Encoder_2.getPulsePos());
  float ticksMoyens = (ticksGauche + ticksDroit) / 2.0;
  return (ticksMoyens / TICKS_PAR_TOUR) * CIRCONFERENCE_ROUE;
}

void preparerAvanceDroite(unsigned long maintenant) {
  Encoder_1.setPulsePos(0);
  Encoder_2.setPulsePos(0);
  angleDepartDroit = gyro.getAngleZ();
  erreurPrecedenteDroit = 0;
  sommeErreursDroit = 0;
  derniereCorrectionDroit = maintenant;
}

void avancerDroit(unsigned long maintenant, int vitesse) {
  if (maintenant - derniereCorrectionDroit < INTERVALLE_CORRECTION) return;
  derniereCorrectionDroit = maintenant;
  double erreur = variationAngle(gyro.getAngleZ(), angleDepartDroit);
  sommeErreursDroit += erreur;
  if (sommeErreursDroit > 100.0) sommeErreursDroit = 100.0;
  if (sommeErreursDroit < -100.0) sommeErreursDroit = -100.0;
  double correction = KP_AVANCE * erreur + KI_AVANCE * sommeErreursDroit
                      + KD_AVANCE * (erreur - erreurPrecedenteDroit);
  erreurPrecedenteDroit = erreur;
  correction = -constrain(correction, -CORRECTION_MAXIMALE_AVANCE, CORRECTION_MAXIMALE_AVANCE);
  int pwmGauche = -vitesse + correction;
  int pwmDroit = vitesse + correction;
  appliquerPwm(pwmGauche, pwmDroit);
}

// ---------- CALIBRATION ----------

void releverMinMax() {
  for (int i = 0; i < NOMBRE_CAPTEURS; i++) {
    valeursCapteurs[i] = lyneTracker.analogRead(i);
    if (valeursCapteurs[i] < valeursMin[i]) valeursMin[i] = valeursCapteurs[i];
    if (valeursCapteurs[i] > valeursMax[i]) valeursMax[i] = valeursCapteurs[i];
  }
}

void initialiserCalibration(unsigned long maintenant) {
  arreterRobot();
  estCalibre = false;
  rotationCumuleeCalib = 0;
  anglePrecedentCalib = gyro.getAngleZ();
  derniereLectureCalib = maintenant;
  dernierAffichageCalib = maintenant;
  debutCalibration = maintenant;
  for (int i = 0; i < NOMBRE_CAPTEURS; i++) {
    valeursCapteurs[i] = lyneTracker.analogRead(i);
    valeursMin[i] = valeursCapteurs[i];
    valeursMax[i] = valeursCapteurs[i];
  }
  DBG_PRINTLN("Calibration : debut du pivot de 360 degres");
}

void afficherResultatsCalibration() {
  DBG_PRINTLN("Resultats de calibration :");
  for (int i = 0; i < NOMBRE_CAPTEURS; i++) {
    DBG_PRINT("IR");
    DBG_PRINT(i);
    DBG_PRINT(" | min : ");
    DBG_PRINT(valeursMin[i]);
    DBG_PRINT(" | max : ");
    DBG_PRINT(valeursMax[i]);
    DBG_PRINT(" | ecart : ");
    DBG_PRINTLN(valeursMax[i] - valeursMin[i]);
  }
  DBG_PRINT("Drapeau calibration : ");
  if (estCalibre) DBG_PRINTLN("vrai");
  else DBG_PRINTLN("faux");
}

void calibrationTask(unsigned long maintenant) {
  double angleActuel = gyro.getAngleZ();
  rotationCumuleeCalib += variationAngle(angleActuel, anglePrecedentCalib);
  anglePrecedentCalib = angleActuel;

  if (maintenant - derniereLectureCalib >= INTERVALLE_LECTURE_CALIB) {
    derniereLectureCalib = maintenant;
    releverMinMax();
  }

  if (maintenant - dernierAffichageCalib >= INTERVALLE_AFFICHAGE_CALIB) {
    dernierAffichageCalib = maintenant;
    DBG_PRINT("Calibration : rotation = ");
    DBG_PRINTLN(rotationCumuleeCalib, 1);
  }

  if (fabs(rotationCumuleeCalib) >= ANGLE_CALIBRATION) {
    arreterRobot();
    releverMinMax();
    estCalibre = true;
    for (int i = 0; i < NOMBRE_CAPTEURS; i++) {
      if (valeursMax[i] <= valeursMin[i]) estCalibre = false;
    }
    DBG_PRINTLN("Calibration : pivot termine");
    afficherResultatsCalibration();
    changerEtat(ATTENTE, maintenant);
    return;
  }

  if (maintenant - debutCalibration >= DUREE_MAX_CALIBRATION) {
    arreterRobot();
    DBG_PRINTLN("Calibration : timeout");
    changerEtat(ATTENTE, maintenant);
    return;
  }

  commanderPivot(-VITESSE_CALIBRATION);
}

// ---------- SUIVI DE LIGNE ----------

void reinitialiserPidLigne() {
  erreurPrecedenteLigne = 0;
  integraleLigne = 0;
  correctionLigne = 0;
  premiereCorrectionLigne = true;
}

bool lirePositionLigne() {
  float numerateur = 0;
  float denominateur = 0;
  float noirMaximum = 0;
  for (int i = 0; i < NOMBRE_CAPTEURS; i++) {
    valeursCapteurs[i] = lyneTracker.analogRead(i);
    int plage = valeursMax[i] - valeursMin[i];
    if (plage <= 0) return false;
    float noir = ((float)valeursMax[i] - valeursCapteurs[i]) * VALEUR_NORMALISEE_MAX / plage;
    noir = constrain(noir, 0.0f, VALEUR_NORMALISEE_MAX);
    valeursNoir[i] = noir;
    if (noir > noirMaximum) noirMaximum = noir;
    numerateur += noir * POIDS_CAPTEURS[i];
    denominateur += noir;
  }
  if (noirMaximum < SEUIL_DETECTION_LIGNE || denominateur <= 0.0f) return false;
  positionLigne = numerateur / denominateur;
  return true;
}

void reinitialiserMission() {
  premierVirageFait = false;
  boiteDetectee = false;
  colisRecupere = false;
  compteurBoite = 0;
  etatColis = 0;
  cpFEnvoye = false;
  compteurArrivee = 0;
  compteurT = 0;
  nbLedCheckpoint = 0;
  alerteLedActive = false;
  anneauAChanger = true;
}

void initialiserSuivi(unsigned long maintenant) {
  arreterRobot();
  positionLigne = 0;
  dernierePositionValide = 0;
  reinitialiserPidLigne();
  modeAttentif = false;
  compteurDetectionT = 0;
  finInhibitionT = 0;
  dernierSuivi = maintenant;
  dernierAffichageLigne = maintenant;
  debutPhaseSuivi = maintenant;
  rotationDemiTour = 0;
  anglePrecedentDemiTour = gyro.getAngleZ();
  rotationRecuperation = 0;
  anglePrecedentRecuperation = gyro.getAngleZ();
  if (lirePositionLigne()) {
    phaseSuivi = SUIVI_NORMAL;
    premierVirageFait = true;
    DBG_PRINTLN("Suivi de ligne : demarrage sur la ligne");
  } else {
    phaseSuivi = RECHERCHE_LIGNE;
    preparerAvanceDroite(maintenant);
    DBG_PRINTLN("Aucune ligne : avance droit");
  }
}

bool detecterT() {
  int nombreNoirs = 0;
  for (int i = 0; i < NOMBRE_CAPTEURS; i++) {
    if (valeursNoir[i] >= SEUIL_T_CAPTEUR) nombreNoirs++;
  }
  return nombreNoirs >= NOMBRE_MIN_CAPTEURS_T;
}

float calculerCorrectionLigne() {
  float erreur = positionLigne;
  integraleLigne += erreur;
  integraleLigne = constrain(integraleLigne, -LIMITE_INTEGRALE_LIGNE, LIMITE_INTEGRALE_LIGNE);
  float derivee = 0;
  if (!premiereCorrectionLigne) derivee = erreur - erreurPrecedenteLigne;
  premiereCorrectionLigne = false;
  erreurPrecedenteLigne = erreur;
  float correction = KP_LIGNE * erreur + KI_LIGNE * integraleLigne + KD_LIGNE * derivee;
  correction *= SENS_CORRECTION_LIGNE;
  return constrain(correction, -CORRECTION_MAXIMALE_LIGNE, CORRECTION_MAXIMALE_LIGNE);
}

void afficherDiagnosticLigne() {
  DBG_PRINT("Valeurs normalisees noir : ");
  for (int i = 0; i < NOMBRE_CAPTEURS; i++) {
    DBG_PRINT("IR");
    DBG_PRINT(i);
    DBG_PRINT(" = ");
    DBG_PRINT(valeursNoir[i], 1);
    DBG_PRINT("  ");
  }
  DBG_PRINTLN();
}

void reprendreSuivi(unsigned long maintenant) {
  reinitialiserPidLigne();
  phaseSuivi = SUIVI_NORMAL;
  debutPhaseSuivi = maintenant;
  DBG_PRINTLN("Reprise du suivi de ligne");
  afficherEtat();
}

void commencerDemiTour(unsigned long maintenant) {
  arreterRobot();
  reinitialiserPidLigne();
  rotationDemiTour = 0;
  anglePrecedentDemiTour = gyro.getAngleZ();
  phaseSuivi = DEMI_TOUR_LIGNE;
  debutPhaseSuivi = maintenant;
  dernierAffichageLigne = maintenant;
  afficherEtat();
  DBG_PRINTLN("Demi-tour : recherche de la ligne");
}

void demarrerPivotVerif(double angleCible, unsigned long maintenant) {
  rotationVerif = 0;
  anglePrecedentVerif = gyro.getAngleZ();
  angleCibleVerif = angleCible;
  debutEtapeVerif = maintenant;
}

bool pivotVerifTermine(unsigned long maintenant, bool versDroite) {
  double reste = angleCibleVerif - fabs(rotationVerif);

  bool grandPivot = angleCibleVerif > 120.0;
  unsigned long dureeMax = DUREE_MAX_PIVOT_VERIF;
  int vitesseRapide = VITESSE_PIVOT_VERIF_RAPIDE;
  int vitesseLente = VITESSE_PIVOT_VERIF_LENTE;

  if (grandPivot) {
    dureeMax = DUREE_MAX_PIVOT_180;
    vitesseRapide = VITESSE_PIVOT_180_RAPIDE;
    vitesseLente = VITESSE_PIVOT_180_LENTE;
  }

  bool angleAtteint = reste <= TOLERANCE_PIVOT_VERIF;
  bool tempsEcoule = maintenant - debutEtapeVerif >= dureeMax;

  if (angleAtteint || tempsEcoule) {
    arreterRobot();
    DBG_PRINT("Pivot termine : rotation = ");
    DBG_PRINT(fabs(rotationVerif), 1);
    DBG_PRINT(" / ");
    DBG_PRINT(angleCibleVerif, 0);
    DBG_PRINT(" | duree = ");
    DBG_PRINT(maintenant - debutEtapeVerif);
    if (tempsEcoule && !angleAtteint) DBG_PRINTLN(" | TIMEOUT");
    else DBG_PRINTLN(" | ok");
    return true;
  }

  int vitesse = vitesseLente;
  if (reste > ANGLE_RALENTISSEMENT_VERIF) vitesse = vitesseRapide;

  if (versDroite) commanderPivot(vitesse);
  else commanderPivot(-vitesse);

  return false;
}

// ---------- PREMIER VIRAGE ET RECUPERATION DU  COLIS ----------

void commencerPremierVirage(unsigned long maintenant) {
  arreterRobot();
  reinitialiserPidLigne();
  phaseSuivi = PREMIER_VIRAGE;
  etapeVirage = VIRAGE_AVANCE;
  debutPhaseSuivi = maintenant;
  preparerAvanceDroite(maintenant);
  afficherEtat();
  DBG_PRINTLN("Premier virage : avance avant pivot");
}

void commencerApproche(unsigned long maintenant) {
  arreterRobot();
  reinitialiserPidLigne();
  phaseSuivi = APPROCHE_COLIS;
  debutPhaseSuivi = maintenant;
  compteurBoite = 0;
  preparerAvanceDroite(maintenant);
  afficherEtat();
  DBG_PRINTLN("Approche du colis");
}

void recupererColis(unsigned long maintenant) {
  arreterRobot();
  colisRecupere = true;
  etatColis = 1;
  validerCheckpoint(maintenant, 2);
  phaseSuivi = DEMI_TOUR_COLIS;
  demarrerPivotVerif(ANGLE_DEMI_TOUR_VERIF, maintenant);
  afficherEtat();
  DBG_PRINTLN("Colis recupere : demi-tour");
}

// ---------- EMBRANCHEMENT EN T ----------

void commencerVerification(unsigned long maintenant) {
  arreterRobot();
  reinitialiserPidLigne();
  compteurT++;
  compteurDetectionT = 0;
  validerCheckpoint(maintenant, NUMERO_CHECKPOINT_T + compteurT - 1);
  regardeDroite = REGARDER_DROITE_EN_PREMIER;
  etapeVerif = AVANCE_AVANT_PIVOT;
  debutEtapeVerif = maintenant;
  nombreMesuresCote = 0;
  preparerAvanceDroite(maintenant);
  phaseSuivi = VERIFICATION_T;
  debutPhaseSuivi = maintenant;
  afficherEtat();
  DBG_PRINT("T detecte numero ");
  DBG_PRINTLN(compteurT);
  afficherDiagnosticLigne();
}

void terminerVerification(unsigned long maintenant) {
  arreterRobot();
  finInhibitionT = maintenant + DUREE_INHIBITION_T;
  compteurDetectionT = 0;
  dernierePositionValide = 0;
  DBG_PRINT("Verification : cote libre = ");
  if (regardeDroite) DBG_PRINTLN("droite");
  else DBG_PRINTLN("gauche");
  reprendreSuivi(maintenant);
}

void commencerStationnement(unsigned long maintenant) {
  arreterRobot();
  phaseSuivi = STATIONNEMENT;
  etapeParking = PARKING_PIVOT_RETOUR;
  demarrerPivotVerif(ANGLE_PIVOT_VERIF, maintenant);
  afficherEtat();
  DBG_PRINTLN("Verification : T sans issue");
}

void verificationTask(unsigned long maintenant) {
  switch (etapeVerif) {

    case AVANCE_AVANT_PIVOT:
      if (distanceParcourueCm() >= DISTANCE_AVANCE_T_CM || maintenant - debutEtapeVerif >= DUREE_MAX_AVANCE) {
        arreterRobot();
        DBG_PRINT("Avance au T : ");
        DBG_PRINTLN(distanceParcourueCm(), 1);
        DBG_PRINT("Verification : premier pivot vers la ");
        if (regardeDroite) DBG_PRINTLN("droite");
        else DBG_PRINTLN("gauche");
        demarrerPivotVerif(ANGLE_PIVOT_VERIF, maintenant);
        etapeVerif = PIVOT_PREMIER_COTE;
        break;
      }
      avancerDroit(maintenant, VITESSE_AVANCE_T);
      break;

    case PIVOT_PREMIER_COTE:
      if (pivotVerifTermine(maintenant, regardeDroite)) {
        etapeVerif = MESURE_PREMIER_COTE;
        debutEtapeVerif = maintenant;
        nombreMesuresCote = 0;
      }
      break;

    case PIVOT_AUTRE_COTE:
      if (pivotVerifTermine(maintenant, regardeDroite)) {
        etapeVerif = MESURE_AUTRE_COTE;
        debutEtapeVerif = maintenant;
        nombreMesuresCote = 0;
      }
      break;

    case MESURE_PREMIER_COTE:
    case MESURE_AUTRE_COTE: {
      arreterRobot();
      if (maintenant - debutEtapeVerif < DELAI_STABILISATION_MESURE) return;

      if (nombreMesuresCote < 3) {
        if (maintenant - derniereMesureCote >= INTERVALLE_MESURE_COTE) {
          derniereMesureCote = maintenant;
          float mesure = sonar.distanceCm();
          if (mesure < DISTANCE_MIN_VALIDE) mesure = 400.0f;
          mesuresCote[nombreMesuresCote] = mesure;
          nombreMesuresCote++;
        }
        return;
      }

      float distance = medianeTrois(mesuresCote[0], mesuresCote[1], mesuresCote[2]);
      nombreMesuresCote = 0;
      bool bloque = distance <= DISTANCE_COTE_BLOQUE;

      DBG_PRINT("Verification : mesures = ");
      DBG_PRINT(mesuresCote[0], 1);
      DBG_PRINT(" / ");
      DBG_PRINT(mesuresCote[1], 1);
      DBG_PRINT(" / ");
      DBG_PRINT(mesuresCote[2], 1);
      DBG_PRINT(" | mediane = ");
      DBG_PRINTLN(distance, 1);

      if (!bloque) {
        terminerVerification(maintenant);
        return;
      }

      if (etapeVerif == MESURE_PREMIER_COTE) {
        regardeDroite = !regardeDroite;
        DBG_PRINTLN("Verification : cote bloque, pivot de 180 degres");
        demarrerPivotVerif(ANGLE_DEMI_TOUR_VERIF, maintenant);
        etapeVerif = PIVOT_AUTRE_COTE;
        return;
      }

      commencerStationnement(maintenant);
      break;
    }
  }
}

void stationnementTask(unsigned long maintenant) {
  switch (etapeParking) {

    case PARKING_PIVOT_RETOUR:
      if (pivotVerifTermine(maintenant, !regardeDroite)) {
        etapeParking = PARKING_AVANCE;
        debutPhaseSuivi = maintenant;
        preparerAvanceDroite(maintenant);
      }
      break;

    case PARKING_AVANCE:
      if (distanceParcourueCm() >= DISTANCE_STATIONNEMENT_CM || maintenant - debutPhaseSuivi >= DUREE_MAX_AVANCE) {
        arreterRobot();
        etapeParking = PARKING_DEPOT;
        debutPhaseSuivi = maintenant;
        etatColis = 2;
        validerCheckpoint(maintenant, 5);
        DBG_PRINTLN("Colis depose");
      } else {
        avancerDroit(maintenant, VITESSE_STATIONNEMENT);
      }
      break;

    case PARKING_DEPOT:
      arreterRobot();
      if (maintenant - debutPhaseSuivi >= DELAI_DEPOT) changerEtat(MANUEL, maintenant);
      break;
  }
}

// ---------- TACHE PRINCIPALE DU SUIVI ----------

void suivreLigneTask(unsigned long maintenant) {
  if (maintenant - dernierSuivi < INTERVALLE_SUIVI) return;
  dernierSuivi = maintenant;

  if (!lyneTrackerPret || !estCalibre) {
    arreterRobot();
    DBG_PRINTLN("Suivi impossible : calibration necessaire");
    changerEtat(ATTENTE, maintenant);
    return;
  }

  double angleActuel = gyro.getAngleZ();

  if (phaseSuivi == DEMI_TOUR_LIGNE) {
    rotationDemiTour += variationAngle(angleActuel, anglePrecedentDemiTour);
    anglePrecedentDemiTour = angleActuel;
  } else if (phaseSuivi == RECUPERATION_COURBE) {
    rotationRecuperation += variationAngle(angleActuel, anglePrecedentRecuperation);
    anglePrecedentRecuperation = angleActuel;
  } else if (phaseSuivi == VERIFICATION_T || phaseSuivi == PREMIER_VIRAGE
             || phaseSuivi == DEMI_TOUR_COLIS || phaseSuivi == STATIONNEMENT) {
    rotationVerif += variationAngle(angleActuel, anglePrecedentVerif);
    anglePrecedentVerif = angleActuel;
  }

  bool ligneDetectee = lirePositionLigne();
  bool avantColis = MODE_MISSION && !colisRecupere;

  switch (phaseSuivi) {

    case RECHERCHE_LIGNE:
      if (ligneDetectee) {
        arreterRobot();
        DBG_PRINTLN("Ligne trouvee");
        if (!premierVirageFait) {
          commencerPremierVirage(maintenant);
        } else {
          dernierePositionValide = positionLigne;
          reprendreSuivi(maintenant);
        }
        return;
      }
      avancerDroit(maintenant, vitesseCroisiere);
      break;

    case PREMIER_VIRAGE: {
      if (etapeVirage == VIRAGE_AVANCE) {
        if (distanceParcourueCm() >= DISTANCE_AVANCE_VIRAGE_CM || maintenant - debutPhaseSuivi >= DUREE_MAX_AVANCE) {
          arreterRobot();
          rotationVerif = 0;
          anglePrecedentVerif = angleActuel;
          debutEtapeVerif = maintenant;
          etapeVirage = VIRAGE_PIVOT;
          DBG_PRINTLN("Premier virage : pivot a gauche");
        } else {
          avancerDroit(maintenant, VITESSE_AVANCE_T);
        }
        break;
      }

      double angleTourne = fabs(rotationVerif);
      bool centre = ligneDetectee && fabs(positionLigne) <= SEUIL_CENTRAGE_LIGNE;

      if (angleTourne >= ANGLE_MIN_VIRAGE && centre) {
        arreterRobot();
        premierVirageFait = true;
        dernierePositionValide = positionLigne;
        DBG_PRINT("Premier virage termine, angle = ");
        DBG_PRINTLN(angleTourne, 1);
        reprendreSuivi(maintenant);
        return;
      }

      if (angleTourne >= ANGLE_MAX_VIRAGE || maintenant - debutEtapeVerif >= DUREE_MAX_VIRAGE) {
        arreterRobot();
        DBG_PRINT("Premier virage echoue, angle = ");
        DBG_PRINTLN(angleTourne, 1);
        changerEtat(ATTENTE, maintenant);
        return;
      }

      commanderPivot(-VITESSE_VIRAGE);
      break;
    }

    case SUIVI_NORMAL: {
      float distanceAvant = lireDistanceAvant(maintenant);

      if (avantColis) {
        if (!boiteDetectee) {
          if (nouvelleMesureUltrason) {
            if (distanceAvant > 0 && distanceAvant <= DISTANCE_BOITE_DETECTION) compteurBoite++;
            else compteurBoite = 0;
          }
          if (compteurBoite >= CONFIRMATIONS_BOITE) {
            boiteDetectee = true;
            compteurBoite = 0;
            validerCheckpoint(maintenant, 1);
            alerteLedActive = true;
            debutAlerteLed = maintenant;
            anneauAChanger = true;
            DBG_PRINT("Boite detectee a ");
            DBG_PRINTLN(distanceAvant, 1);
          }
        } else if (distanceAvant > 0 && distanceAvant <= DISTANCE_COLIS + MARGE_APPROCHE_DIRECTE) {
          commencerApproche(maintenant);
          return;
        }
      } else {
        if (!modeAttentif && distanceAvant > 0 && distanceAvant <= DISTANCE_ATTENTIF) {
          modeAttentif = true;
          DBG_PRINTLN("Mode attentif : objet devant");
        } else if (modeAttentif && distanceAvant >= DISTANCE_SORTIE_ATTENTIF) {
          modeAttentif = false;
          DBG_PRINTLN("Fin du mode attentif");
        }
      }

      if (!ligneDetectee) {
        compteurDetectionT = 0;
        reinitialiserPidLigne();
        debutPhaseSuivi = maintenant;
        rotationRecuperation = 0;
        anglePrecedentRecuperation = angleActuel;

        if (avantColis && boiteDetectee) {
          phaseSuivi = CONFIRMATION_PERTE;
          DBG_PRINTLN("Ligne perdue vers la boite");
        } else if (fabs(dernierePositionValide) >= SEUIL_COURBE) {
          phaseSuivi = RECUPERATION_COURBE;
          DBG_PRINT("Ligne perdue dans une courbe, derniere position = ");
          DBG_PRINTLN(dernierePositionValide, 1);
        } else {
          phaseSuivi = CONFIRMATION_PERTE;
          DBG_PRINTLN("Ligne absente : verification avant demi-tour");
        }

        afficherDiagnosticLigne();
        return;
      }

      if (!avantColis && maintenant >= finInhibitionT && detecterT()) {
        compteurDetectionT++;
        if (compteurDetectionT >= CYCLES_CONFIRMATION_T) {
          commencerVerification(maintenant);
          return;
        }
      } else {
        compteurDetectionT = 0;
      }

      dernierePositionValide = positionLigne;
      correctionLigne = calculerCorrectionLigne();

      int vitesseBase = vitesseCroisiere;
      bool limiterVitesse = modeAttentif || (avantColis && boiteDetectee);
      if (limiterVitesse && vitesseBase > VITESSE_ATTENTIVE) vitesseBase = VITESSE_ATTENTIVE;

      float facteur = vitesseBase / (float)VITESSE_REFERENCE;
      float correction = correctionLigne * facteur;
      correction = constrain(correction, -(float)vitesseBase, (float)vitesseBase);

      int magGauche = (int)(vitesseBase - correction);
      int magDroit = (int)(vitesseBase + correction);
      int exces = max(magGauche, magDroit) - 255;
      if (exces > 0) {
        magGauche -= exces;
        magDroit -= exces;
      }

      int pwmGauche = -magGauche;
      int pwmDroit = magDroit;
      appliquerPwm(pwmGauche, pwmDroit);

      if (maintenant - dernierAffichageLigne >= INTERVALLE_AFFICHAGE_LIGNE) {
        dernierAffichageLigne = maintenant;
        DBG_PRINT("Position ligne : ");
        DBG_PRINT(positionLigne, 1);
        DBG_PRINT(" | Correction : ");
        DBG_PRINT(correction, 1);
        DBG_PRINT(" | PWM gauche : ");
        DBG_PRINT(pwmGauche);
        DBG_PRINT(" | PWM droit : ");
        DBG_PRINTLN(pwmDroit);
      }
      break;
    }

    case RECUPERATION_COURBE: {
      if (ligneDetectee) {
        DBG_PRINTLN("Ligne retrouvee apres la courbe");
        reprendreSuivi(maintenant);
        return;
      }
      if (maintenant - debutPhaseSuivi >= DUREE_MAX_RECUPERATION || fabs(rotationRecuperation) >= ANGLE_MAX_RECUPERATION) {
        DBG_PRINT("Recuperation echouee, rotation = ");
        DBG_PRINTLN(rotationRecuperation, 1);
        commencerDemiTour(maintenant);
        rotationDemiTour = rotationRecuperation;
        return;
      }
      int sens = (dernierePositionValide > 0) ? 1 : -1;
      commanderPivot(sens * SENS_CORRECTION_LIGNE * VITESSE_RECUPERATION);
      break;
    }

    case CONFIRMATION_PERTE:
      if (ligneDetectee) {
        reprendreSuivi(maintenant);
        return;
      }
      if (maintenant - debutPhaseSuivi >= DUREE_CONFIRMATION_PERTE) {
        if (avantColis && boiteDetectee) commencerApproche(maintenant);
        else commencerDemiTour(maintenant);
      }
      break;

    case DEMI_TOUR_LIGNE: {
      double angleTourne = fabs(rotationDemiTour);
      bool ligneApresMin = ligneDetectee && angleTourne >= MIN_DEG_DEMI_TOUR;

      if (angleTourne >= MAX_DEG_DEMI_TOUR) {
        arreterRobot();
        DBG_PRINT("Demi-tour : MAX_DEG atteint, angle = ");
        DBG_PRINTLN(angleTourne, 1);
        afficherDiagnosticLigne();
        changerEtat(ATTENTE, maintenant);
        return;
      }

      if (ligneApresMin) {
        arreterRobot();
        DBG_PRINT("Demi-tour : ligne detectee, angle = ");
        DBG_PRINTLN(angleTourne, 1);
        dernierePositionValide = positionLigne;
        reprendreSuivi(maintenant);
        return;
      }

      if (maintenant - debutPhaseSuivi >= DUREE_MAX_DEMI_TOUR) {
        arreterRobot();
        DBG_PRINT("Demi-tour : timeout de securite, angle = ");
        DBG_PRINTLN(angleTourne, 1);
        changerEtat(ATTENTE, maintenant);
        return;
      }

      commanderPivot(-VITESSE_DEMI_TOUR_FIXE);

      if (maintenant - dernierAffichageLigne >= INTERVALLE_AFFICHAGE_LIGNE) {
        dernierAffichageLigne = maintenant;
        DBG_PRINT("Demi-tour : angle = ");
        DBG_PRINT(angleTourne, 1);
        DBG_PRINT(" | IR2 = ");
        DBG_PRINTLN(valeursNoir[INDEX_CAPTEUR_CENTRAL], 1);
      }
      break;
    }

    case APPROCHE_COLIS: {
      float distanceAvant = lireDistanceAvant(maintenant);

      if (nouvelleMesureUltrason) {
        if (distanceAvant > 0 && distanceAvant <= DISTANCE_COLIS) compteurBoite++;
        else compteurBoite = 0;
      }

      if (compteurBoite >= CONFIRMATIONS_APPROCHE) {
        DBG_PRINT("Approche terminee, distance = ");
        DBG_PRINTLN(distanceAvant, 1);
        recupererColis(maintenant);
        return;
      }

      if (maintenant - debutPhaseSuivi >= DUREE_MAX_APPROCHE) {
        arreterRobot();
        DBG_PRINTLN("Approche : timeout de securite");
        changerEtat(ATTENTE, maintenant);
        return;
      }

      int vitesse = VITESSE_APPROCHE;
      if (distanceAvant > 0 && distanceAvant <= DISTANCE_RALENTISSEMENT_APPROCHE) vitesse = VITESSE_APPROCHE_LENTE;
      avancerDroit(maintenant, vitesse);
      break;
    }

    case DEMI_TOUR_COLIS:
      if (pivotVerifTermine(maintenant, false)) {
        phaseSuivi = RECHERCHE_LIGNE;
        preparerAvanceDroite(maintenant);
        afficherEtat();
        DBG_PRINTLN("Demi-tour colis termine : recherche de ligne");
      }
      break;

    case VERIFICATION_T:
      verificationTask(maintenant);
      break;

    case STATIONNEMENT:
      stationnementTask(maintenant);
      break;
  }
}

// ---------- DEMARRAGE, MANUEL, ARRIVEE ET FIN ----------

void initialiserDemarrage(unsigned long maintenant) {
  arreterRobot();
  debutDemarrage = maintenant;
  etapeDemarrage = 0;
  animationAnneau = true;
}

void demarrageTask(unsigned long maintenant) {
  arreterRobot();
  unsigned long ecoule = maintenant - debutDemarrage;
  unsigned long finRouge = DUREE_ARC_EN_CIEL + DUREE_COULEUR_DEMARRAGE;
  unsigned long finJaune = DUREE_ARC_EN_CIEL + 2 * DUREE_COULEUR_DEMARRAGE;
  unsigned long finVert = DUREE_ARC_EN_CIEL + 3 * DUREE_COULEUR_DEMARRAGE;

  if (ecoule < DUREE_ARC_EN_CIEL) {
    arcEnCielTask(maintenant);
    return;
  }
  if (ecoule < finRouge) {
    if (etapeDemarrage < 1) {
      etapeDemarrage = 1;
      couleurAnneau(255, 0, 0);
      repondre("3");
    }
    return;
  }
  if (ecoule < finJaune) {
    if (etapeDemarrage < 2) {
      etapeDemarrage = 2;
      couleurAnneau(255, 255, 0);
      repondre("2");
    }
    return;
  }
  if (ecoule < finVert) {
    if (etapeDemarrage < 3) {
      etapeDemarrage = 3;
      couleurAnneau(0, 255, 0);
      repondre("1");
    }
    return;
  }

  eteindreLed();
  animationAnneau = false;
  anneauAChanger = true;
  repondre("GO! Boy");
  demarrerChrono(maintenant);
  changerEtat(SUIVI_LIGNE, maintenant);
}

void initialiserManuel(unsigned long maintenant) {
  arreterRobot();
  commandeManuelle = 'T';
  compteurArrivee = 0;
}

void manuelTask(unsigned long maintenant) {
  float distance = lireDistanceIntervalle(maintenant, INTERVALLE_MESURE_MANUEL);
  bool mesureFraiche = nouvelleMesureUltrason;
  bool distanceValide = distance >= DISTANCE_MIN_VALIDE;

  if (!cpFEnvoye && mesureFraiche) {
    if (FREINAGE_AUTO_OBJET) {
      if (commandeManuelle == 'W' && distanceValide && distance <= DISTANCE_PRISE_CONTROLE) compteurArrivee++;
      else compteurArrivee = 0;

      if (compteurArrivee >= CONFIRMATIONS_ARRIVEE) {
        changerEtat(ARRIVEE_OBJET, maintenant);
        return;
      }
    } else {
      if (distanceValide && distance <= DISTANCE_ARRIVEE_MANUEL) compteurArrivee++;
      else compteurArrivee = 0;

      if (compteurArrivee >= CONFIRMATIONS_ARRIVEE) {
        cpFEnvoye = true;
        validerCheckpoint(maintenant, 6);
        DBG_PRINTLN("Arrivee a 10 cm de l'objet");
      }
    }
  }

  int vitesseAvance = vitesseCroisiere;
  if (distanceValide && distance <= DISTANCE_RALENTISSEMENT_MANUEL && vitesseAvance > VITESSE_MANUEL_PRUDENTE) {
    vitesseAvance = VITESSE_MANUEL_PRUDENTE;
  }
  int vitessePivot = constrain(vitesseCroisiere, 0, VITESSE_MAX_PIVOT_MANUEL);

  switch (commandeManuelle) {
    case 'W': appliquerPwm(-vitesseAvance, vitesseAvance); break;
    case 'S': appliquerPwm(vitesseCroisiere, -vitesseCroisiere); break;
    case 'A': commanderPivot(-vitessePivot); break;
    case 'D': commanderPivot(vitessePivot); break;
    default: arreterRobot(); break;
  }
}

void initialiserArrivee(unsigned long maintenant) {
  arreterRobot();
  arriveeTerminee = false;
  debutArrivee = maintenant;
  compteurArret = 0;
  preparerAvanceDroite(maintenant);
  DBG_PRINTLN("Arrivee : prise de controle automatique");
}

void arriveeTask(unsigned long maintenant) {
  if (arriveeTerminee) {
    arreterRobot();
    return;
  }

  float distance = lireDistanceIntervalle(maintenant, INTERVALLE_MESURE_ARRIVEE);

  if (nouvelleMesureUltrason) {
    if (distance >= DISTANCE_MIN_VALIDE && distance <= DISTANCE_ARRET_OBJET + MARGE_FREINAGE_OBJET) compteurArret++;
    else compteurArret = 0;
  }

  if (compteurArret >= CONFIRMATIONS_ARRET_OBJET) {
    arreterRobot();
    arriveeTerminee = true;
    if (!cpFEnvoye) {
      cpFEnvoye = true;
      validerCheckpoint(maintenant, 6);
    }
    declencherKlaxon(maintenant);
    DBG_PRINT("Arret devant l'objet a ");
    DBG_PRINTLN(distance, 1);
    return;
  }

  if (maintenant - debutArrivee >= DUREE_MAX_ARRIVEE) {
    arreterRobot();
    arriveeTerminee = true;
    DBG_PRINTLN("Arrivee : timeout de securite");
    return;
  }

  if (compteurArret > 0) arreterRobot();
  else avancerDroit(maintenant, VITESSE_ARRIVEE);
}

void initialiserFin(unsigned long maintenant) {
  arreterRobot();
  debutAnimationFin = maintenant;
  animationAnneau = true;
}

void changerEtat(Etat nouvelEtat, unsigned long maintenant) {
  if (etatActuel == nouvelEtat) return;

  arreterRobot();
  animationAnneau = false;
  anneauAChanger = true;
  phaseSuivi = SUIVI_NORMAL;
  modeAttentif = false;
  compteurDetectionT = 0;
  commandeManuelle = 'T';
  etatActuel = nouvelEtat;

  afficherEtat();

  if (etatActuel == CALIBRATION) initialiserCalibration(maintenant);
  else if (etatActuel == DEMARRAGE) initialiserDemarrage(maintenant);
  else if (etatActuel == SUIVI_LIGNE) initialiserSuivi(maintenant);
  else if (etatActuel == MANUEL) initialiserManuel(maintenant);
  else if (etatActuel == ARRIVEE_OBJET) initialiserArrivee(maintenant);
  else if (etatActuel == TERMINE) initialiserFin(maintenant);
}

// ---------- COMMANDES ----------

bool robotLibre() { return etatActuel == ATTENTE || etatActuel == TERMINE; }

void commandeVide(const String &commande) {
  repondre("j'ai exécuté " + commande);
}

void commandeVitesse(const String &commande) {
  int valeur = commande.substring(2).toInt();
  if (valeur < VITESSE_MIN_COMMANDE || valeur > VITESSE_MAX_COMMANDE) {
    repondre("p : valeur hors plage (50 a 255)");
    return;
  }
  vitesseCroisiere = valeur;
  repondre("j'ai exécuté " + commande);
}

// l,r,g,b : tout l'anneau   |   l,i,r,g,b : la LED i (1 a 12)
void commandeLumiere(const String &commande) {
  int valeurs[5];
  int nombre = 0;
  int debut = commande.indexOf(',') + 1;

  while (debut > 0 && nombre < 5) {
    int fin = commande.indexOf(',', debut);
    String morceau;
    if (fin < 0) morceau = commande.substring(debut);
    else morceau = commande.substring(debut, fin);
    valeurs[nombre] = morceau.toInt();
    nombre++;
    if (fin < 0) break;
    debut = fin + 1;
  }

  if (nombre == 3) {
    couleurAnneau(constrain(valeurs[0], 0, 255), constrain(valeurs[1], 0, 255), constrain(valeurs[2], 0, 255));
  } else if (nombre == 4 && valeurs[0] >= 1 && valeurs[0] <= 12) {
    led.setColorAt(valeurs[0] - 1, constrain(valeurs[1], 0, 255), constrain(valeurs[2], 0, 255), constrain(valeurs[3], 0, 255));
    led.show();
  } else {
    repondre("l : format invalide");
    return;
  }
  repondre("j'ai exécuté " + commande);
}

void traiterCommande(String commande, unsigned long maintenant) {
  commande.trim();
  if (commande.length() == 0) return;

  DBG_PRINT("cmd reçu : ");
  DBG_PRINTLN(commande);

  if (commande.startsWith("l,")) { commandeLumiere(commande); return; }
  if (commande.startsWith("p,")) { commandeVitesse(commande); return; }

  String maj = commande;
  maj.toUpperCase();

  if (maj == "STOP") {
    arreterRobot();
    arreterChrono(maintenant);
    changerEtat(TERMINE, maintenant);
    repondre("j'ai exécuté STOP");
    return;
  }

  if (maj == "C") {
    if (!lyneTrackerPret) { repondre("Calibration impossible : LyneTracker absent"); return; }
    if (!robotLibre()) { repondre("Commande ignoree : envoyer STOP d'abord"); return; }
    repondre("j'ai exécuté C");
    changerEtat(CALIBRATION, maintenant);
    return;
  }

  if (maj == "GO") {
    if (!robotLibre()) { repondre("Commande ignoree : envoyer STOP d'abord"); return; }
    if (!estCalibre || !lyneTrackerPret) { repondre("GO refuse : calibration necessaire (envoyer C)"); return; }
    repondre("j'ai exécuté GO");
    reinitialiserMission();
    if (SEQUENCE_DEMARRAGE) {
      changerEtat(DEMARRAGE, maintenant);
    } else {
      demarrerChrono(maintenant);
      changerEtat(SUIVI_LIGNE, maintenant);
    }
    return;
  }

  if (maj == "MAN") {
    arreterRobot();
    changerEtat(MANUEL, maintenant);
    commandeVide(commande);
    return;
  }

  if (maj == "E") {
    declencherKlaxon(maintenant);
    commandeVide(commande);
    return;
  }

  // F : approche finale automatique a 10 cm de l'objet (mode manuel)
  if (maj == "F") {
    if (etatActuel != MANUEL && etatActuel != ARRIVEE_OBJET) {
      repondre("F : disponible seulement en mode manuel");
      return;
    }

    if (derniereDistanceAvant < DISTANCE_MIN_VALIDE || derniereDistanceAvant > DISTANCE_MAX_COMMANDE_F) {
      repondre("F : objet absent ou trop loin");
      return;
    }

    commandeVide(commande);

    if (etatActuel == ARRIVEE_OBJET) initialiserArrivee(maintenant);
    else changerEtat(ARRIVEE_OBJET, maintenant);
    return;
  }

  if (maj == "W" || maj == "A" || maj == "S" || maj == "D" || maj == "T") {
    if (etatActuel == ARRIVEE_OBJET) changerEtat(MANUEL, maintenant);
    if (etatActuel == MANUEL) commandeManuelle = maj.charAt(0);
    commandeVide(commande);
    return;
  }

  String hex = "";
  for (unsigned int i = 0; i < commande.length(); i++) {
    char morceau[4];
    snprintf(morceau, sizeof(morceau), "%02X ", (unsigned char)commande[i]);
    hex += morceau;
  }
  repondre("commande INCONNUE : " + commande + " [" + hex + "]");
}

// Ne garde que les caracteres ASCII visibles : le bruit est ignore
void lireFlux(HardwareSerial &port, String &tampon, unsigned long maintenant) {
  while (port.available() > 0) {
    char caractere = port.read();

    if (caractere == '\n' || caractere == '\r') {
      if (tampon.length() > 0) {
        String commande = tampon;
        tampon = "";
        traiterCommande(commande, maintenant);
      }
    } else if (caractere >= 32 && caractere <= 126) {
      if (tampon.length() >= 40) tampon = "";
      tampon += caractere;
      if (tampon.equalsIgnoreCase("STOP")) {
        String commande = tampon;
        tampon = "";
        traiterCommande(commande, maintenant);
      }
    }
  }
}

void receptionTask(unsigned long maintenant) {
  lireFlux(Serial, tamponUSB, maintenant);
  if (UTILISER_SERIAL1) lireFlux(Serial1, tamponBLE, maintenant);
}

void etatTask(unsigned long maintenant) {
  switch (etatActuel) {
    case ATTENTE: arreterRobot(); break;
    case CALIBRATION: calibrationTask(maintenant); break;
    case DEMARRAGE: demarrageTask(maintenant); break;
    case SUIVI_LIGNE: suivreLigneTask(maintenant); break;
    case MANUEL: manuelTask(maintenant); break;
    case ARRIVEE_OBJET: arriveeTask(maintenant); break;
    case TERMINE:
      arreterRobot();
      if (animationAnneau) {
        if (maintenant - debutAnimationFin >= DUREE_ARC_EN_CIEL) {
          animationAnneau = false;
          anneauAChanger = true;
        } else {
          arcEnCielTask(maintenant);
        }
      }
      break;
  }
}

void setup() {
  Serial.begin(115200);
  if (UTILISER_SERIAL1) Serial1.begin(115200);

  pinMode(BROCHE_KLAXON, OUTPUT);
  digitalWrite(BROCHE_KLAXON, LOW);

  attachInterrupt(Encoder_1.getIntNum(), isr_process_encoder1, RISING);
  attachInterrupt(Encoder_2.getIntNum(), isr_process_encoder2, RISING);

  configurationEncodeurs();
  arreterRobot();
  gyro.begin();

  lyneTrackerPret = lyneTracker.begin();
  if (lyneTrackerPret) DBG_PRINTLN("Connexion reussie au LyneTracker");
  else DBG_PRINTLN("Erreur de connexion au LyneTracker");

  led.setpin(BROCHE_LED);
  eteindreLed();
  afficherEtat();
}

void loop() {
  unsigned long maintenant = millis();

  Encoder_1.loop();
  Encoder_2.loop();
  gyro.update();

  receptionTask(maintenant);
  etatTask(maintenant);
  verifierChangementEtat();
  telemetrieTask(maintenant);
  anneauTask(maintenant);
  klaxonTask(maintenant);
}