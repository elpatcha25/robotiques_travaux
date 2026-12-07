// Numero DA : 2407822
// NOM : TEMATIO TSAKENG



#include <MeAuriga.h>
#include <Adafruit_seesaw.h>
#include <ArduinoJson.h>



const bool DEBUG_SERIE = false;

#define DBG_PRINT(...) \
  do { if (DEBUG_SERIE) Serial.print(__VA_ARGS__); } while (0)

#define DBG_PRINTLN(...) \
  do { if (DEBUG_SERIE) Serial.println(__VA_ARGS__); } while (0)



MeEncoderOnBoard Encoder_1(SLOT1);
MeEncoderOnBoard Encoder_2(SLOT2);



MeGyro gyro(0, 0x69);
MeUltrasonicSensor sonar(PORT_10);
MeRGBLed led(0, 12);



Adafruit_seesaw lyneTracker;



enum Etat {
  ATTENTE,
  CALIBRATION,
  SUIVI_LIGNE,
  MANUEL,
  TERMINE
};



Etat etatActuel = ATTENTE;



enum PhaseSuivi {
  SUIVI_NORMAL,
  RECUPERATION_COURBE,
  CONFIRMATION_PERTE,
  DEMI_TOUR_LIGNE,
  VERIFICATION_T,
  STATIONNEMENT
};



PhaseSuivi phaseSuivi = SUIVI_NORMAL;



enum EtapeVerif {
  PIVOT_PREMIER_COTE,
  MESURE_PREMIER_COTE,
  PIVOT_AUTRE_COTE,
  MESURE_AUTRE_COTE
};



EtapeVerif etapeVerif = PIVOT_PREMIER_COTE;



const int BROCHE_LED = 44;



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



const int POIDS_CAPTEURS[NOMBRE_CAPTEURS] = {
  -2000, -1000, 0, 1000, 2000
};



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



const float SEUIL_T_CAPTEUR = 700.0f;
const int NOMBRE_MIN_CAPTEURS_T = 4;
const int CYCLES_CONFIRMATION_T = 3;
const unsigned long DUREE_INHIBITION_T = 1500;
const int NUMERO_CHECKPOINT_T = 3;



const bool REGARDER_DROITE_EN_PREMIER = true;
const float DISTANCE_COTE_BLOQUE = 30.0f;



const float DISTANCE_ATTENTIF = 50.0f;
const float DISTANCE_SORTIE_ATTENTIF = 80.0f;
const int VITESSE_ATTENTIVE = 70;



const uint16_t DISTANCE_MAX_MESURE = 100;
const unsigned long INTERVALLE_MESURE_ULTRASON = 100;



const double ANGLE_PIVOT_VERIF = 90.0;
const double ANGLE_DEMI_TOUR_VERIF = 180.0;
const double TOLERANCE_PIVOT_VERIF = 3.0;
const double ANGLE_RALENTISSEMENT_VERIF = 30.0;
const int VITESSE_PIVOT_VERIF_RAPIDE = 85;
const int VITESSE_PIVOT_VERIF_LENTE = 65;
const unsigned long DUREE_MAX_PIVOT_VERIF = 4000;
const unsigned long DELAI_STABILISATION_MESURE = 300;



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



bool modeAttentif = false;
int compteurDetectionT = 0;
int compteurT = 0;
unsigned long finInhibitionT = 0;



int dernierPwmGauche = 0;
int dernierPwmDroit = 0;



bool chronoActif = false;
unsigned long debutChrono = 0;
unsigned long chronoFige = 0;



unsigned long dernierEnvoiTelemetrie = 0;
int dernierEtatEnvoye = -1;



String tamponUSB = "";



void changerEtat(Etat nouvelEtat, unsigned long maintenant);



void isr_process_encoder1(void) {
  if (digitalRead(Encoder_1.getPortB()) == 0) {
    Encoder_1.pulsePosMinus();
  } else {
    Encoder_1.pulsePosPlus();
  }
}



void isr_process_encoder2(void) {
  if (digitalRead(Encoder_2.getPortB()) == 0) {
    Encoder_2.pulsePosMinus();
  } else {
    Encoder_2.pulsePosPlus();
  }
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



void arreterRobot() {
  appliquerPwm(0, 0);
}



void commanderPivot(int pwm) {
  appliquerPwm(pwm, pwm);
}



void eteindreLed() {
  led.setColor(0, 0, 0);
  led.show();
}



double variationAngle(double actuel, double precedent) {
  double variation = actuel - precedent;



  while (variation > 180.0) {
    variation -= 360.0;
  }



  while (variation < -180.0) {
    variation += 360.0;
  }



  return variation;
}



void repondre(const String &message) {
  Serial.println(message);
}



int numeroEtat() {
  switch (etatActuel) {
    case ATTENTE:
      return 0;



    case CALIBRATION:
      return 1;



    case SUIVI_LIGNE:
      switch (phaseSuivi) {
        case DEMI_TOUR_LIGNE:
          return 7;



        case VERIFICATION_T:
          return 9;



        case STATIONNEMENT:
          return 10;



        default:
          if (modeAttentif) {
            return 8;
          }
          return 4;
      }



    case MANUEL:
      return 11;



    case TERMINE:
      return 12;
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



    float noir =
      ((float)valeursMax[i] - brut)
      * VALEUR_NORMALISEE_MAX / plage;



    valeursNoir[i] = constrain(noir, 0.0f, VALEUR_NORMALISEE_MAX);
  }
}



unsigned long chronoMission(unsigned long maintenant) {
  if (chronoActif) {
    return maintenant - debutChrono;
  }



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
    if (
      lyneTrackerPret
      && estCalibre
      && etatActuel != SUIVI_LIGNE
    ) {
      actualiserValeursNoir();
    }



    doc["gz"] = gyro.getGyroZ();



    JsonObject pwm = doc.createNestedObject("pwm");
    pwm["l"] = dernierPwmGauche;
    pwm["r"] = dernierPwmDroit;



    JsonArray capt = doc.createNestedArray("capt");



    for (int i = 0; i < NOMBRE_CAPTEURS; i++) {
      capt.add((int)valeursNoir[i]);
    }



  } else {
    doc["etat"] = numeroEtat();
  }



  serializeJson(doc, Serial);
  Serial.println();
}



void envoyerCheckpoint(unsigned long maintenant, int numero) {
  StaticJsonDocument<256> doc;



  doc["ts"] = maintenant;
  doc["chrono"] = chronoMission(maintenant);
  doc["cp"] = numero;



  serializeJson(doc, Serial);
  Serial.println();
}



void afficherEtat() {
  dernierEtatEnvoye = numeroEtat();
  envoyerTelemetrie(millis(), false);



  DBG_PRINT("etat : ");
  DBG_PRINTLN(dernierEtatEnvoye);
}



void verifierChangementEtat() {
  if (numeroEtat() != dernierEtatEnvoye) {
    afficherEtat();
  }
}



void telemetrieTask(unsigned long maintenant) {
  if (
    maintenant - dernierEnvoiTelemetrie
    >= INTERVALLE_TELEMETRIE
  ) {
    dernierEnvoiTelemetrie = maintenant;
    envoyerTelemetrie(maintenant, true);
  }
}



float lireDistanceAvant(unsigned long maintenant) {
  static unsigned long derniereMesure = 0;
  static float distance = 400.0f;



  if (maintenant - derniereMesure >= INTERVALLE_MESURE_ULTRASON) {
    derniereMesure = maintenant;
    distance = sonar.distanceCm(DISTANCE_MAX_MESURE);
  }



  return distance;
}



float mesurerDistanceCote() {
  float minimum = 400.0f;



  for (int i = 0; i < 3; i++) {
    float distance = sonar.distanceCm(DISTANCE_MAX_MESURE);



    if (distance > 0 && distance < minimum) {
      minimum = distance;
    }



    delay(30);
  }



  return minimum;
}



void releverMinMax() {
  for (int i = 0; i < NOMBRE_CAPTEURS; i++) {
    valeursCapteurs[i] = lyneTracker.analogRead(i);



    if (valeursCapteurs[i] < valeursMin[i]) {
      valeursMin[i] = valeursCapteurs[i];
    }



    if (valeursCapteurs[i] > valeursMax[i]) {
      valeursMax[i] = valeursCapteurs[i];
    }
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



  if (estCalibre) {
    DBG_PRINTLN("vrai");
  } else {
    DBG_PRINTLN("faux");
  }
}



void calibrationTask(unsigned long maintenant) {
  double angleActuel = gyro.getAngleZ();



  rotationCumuleeCalib += variationAngle(
    angleActuel,
    anglePrecedentCalib
  );



  anglePrecedentCalib = angleActuel;



  if (
    maintenant - derniereLectureCalib
    >= INTERVALLE_LECTURE_CALIB
  ) {
    derniereLectureCalib = maintenant;
    releverMinMax();
  }



  if (
    maintenant - dernierAffichageCalib
    >= INTERVALLE_AFFICHAGE_CALIB
  ) {
    dernierAffichageCalib = maintenant;



    DBG_PRINT("Calibration : rotation = ");
    DBG_PRINTLN(rotationCumuleeCalib, 1);
  }



  if (fabs(rotationCumuleeCalib) >= ANGLE_CALIBRATION) {
    arreterRobot();



    releverMinMax();
    estCalibre = true;



    for (int i = 0; i < NOMBRE_CAPTEURS; i++) {
      if (valeursMax[i] <= valeursMin[i]) {
        estCalibre = false;
      }
    }



    DBG_PRINTLN("Calibration : pivot termine");
    afficherResultatsCalibration();



    if (!estCalibre) {
      DBG_PRINTLN(
        "Calibration non valide : verifier le passage noir/blanc"
      );
    }



    changerEtat(ATTENTE, maintenant);
    return;
  }



  if (maintenant - debutCalibration >= DUREE_MAX_CALIBRATION) {
    arreterRobot();



    DBG_PRINT("Calibration : timeout, rotation = ");
    DBG_PRINTLN(rotationCumuleeCalib, 1);



    changerEtat(ATTENTE, maintenant);
    return;
  }



  commanderPivot(-VITESSE_CALIBRATION);
}



void reinitialiserPidLigne() {
  erreurPrecedenteLigne = 0;
  integraleLigne = 0;
  correctionLigne = 0;



  premiereCorrectionLigne = true;
}



void initialiserSuivi(unsigned long maintenant) {
  arreterRobot();



  positionLigne = 0;
  dernierePositionValide = 0;
  reinitialiserPidLigne();



  phaseSuivi = SUIVI_NORMAL;
  modeAttentif = false;
  compteurDetectionT = 0;
  compteurT = 0;
  finInhibitionT = 0;



  dernierSuivi = maintenant;
  dernierAffichageLigne = maintenant;
  debutPhaseSuivi = maintenant;



  rotationDemiTour = 0;
  anglePrecedentDemiTour = gyro.getAngleZ();



  rotationRecuperation = 0;
  anglePrecedentRecuperation = gyro.getAngleZ();



  DBG_PRINTLN("Suivi de ligne : demarrage");
}



bool lirePositionLigne() {
  float numerateur = 0;
  float denominateur = 0;
  float noirMaximum = 0;



  for (int i = 0; i < NOMBRE_CAPTEURS; i++) {
    valeursCapteurs[i] = lyneTracker.analogRead(i);



    int plage = valeursMax[i] - valeursMin[i];



    if (plage <= 0) {
      return false;
    }



    float noir =
      ((float)valeursMax[i] - valeursCapteurs[i])
      * VALEUR_NORMALISEE_MAX / plage;



    noir = constrain(noir, 0.0f, VALEUR_NORMALISEE_MAX);



    valeursNoir[i] = noir;



    if (noir > noirMaximum) {
      noirMaximum = noir;
    }



    numerateur += noir * POIDS_CAPTEURS[i];
    denominateur += noir;
  }



  if (
    noirMaximum < SEUIL_DETECTION_LIGNE
    || denominateur <= 0.0f
  ) {
    return false;
  }



  positionLigne = numerateur / denominateur;



  return true;
}



bool detecterT() {
  int nombreNoirs = 0;



  for (int i = 0; i < NOMBRE_CAPTEURS; i++) {
    if (valeursNoir[i] >= SEUIL_T_CAPTEUR) {
      nombreNoirs++;
    }
  }



  return nombreNoirs >= NOMBRE_MIN_CAPTEURS_T;
}



float calculerCorrectionLigne() {
  float erreur = positionLigne;



  integraleLigne += erreur;



  integraleLigne = constrain(
    integraleLigne,
    -LIMITE_INTEGRALE_LIGNE,
    LIMITE_INTEGRALE_LIGNE
  );



  float derivee = 0;



  if (!premiereCorrectionLigne) {
    derivee = erreur - erreurPrecedenteLigne;
  }



  premiereCorrectionLigne = false;
  erreurPrecedenteLigne = erreur;



  float correction =
    KP_LIGNE * erreur
    + KI_LIGNE * integraleLigne
    + KD_LIGNE * derivee;



  correction *= SENS_CORRECTION_LIGNE;



  return constrain(
    correction,
    -CORRECTION_MAXIMALE_LIGNE,
    CORRECTION_MAXIMALE_LIGNE
  );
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



  DBG_PRINT("Demi-tour : recherche entre ");
  DBG_PRINT(MIN_DEG_DEMI_TOUR, 0);



  DBG_PRINT(" et ");
  DBG_PRINT(MAX_DEG_DEMI_TOUR, 0);



  DBG_PRINTLN(" degres");
}



void demarrerPivotVerif(double angleCible, unsigned long maintenant) {
  rotationVerif = 0;
  anglePrecedentVerif = gyro.getAngleZ();
  angleCibleVerif = angleCible;
  debutEtapeVerif = maintenant;
}



bool pivotVerifTermine(unsigned long maintenant, bool versDroite) {
  double reste = angleCibleVerif - fabs(rotationVerif);



  if (
    reste <= TOLERANCE_PIVOT_VERIF
    || maintenant - debutEtapeVerif >= DUREE_MAX_PIVOT_VERIF
  ) {
    arreterRobot();
    return true;
  }



  int vitesse = VITESSE_PIVOT_VERIF_LENTE;



  if (reste > ANGLE_RALENTISSEMENT_VERIF) {
    vitesse = VITESSE_PIVOT_VERIF_RAPIDE;
  }



  if (versDroite) {
    commanderPivot(vitesse);
  } else {
    commanderPivot(-vitesse);
  }



  return false;
}



void commencerVerification(unsigned long maintenant) {
  arreterRobot();
  reinitialiserPidLigne();



  compteurT++;
  compteurDetectionT = 0;



  envoyerCheckpoint(maintenant, NUMERO_CHECKPOINT_T);



  regardeDroite = REGARDER_DROITE_EN_PREMIER;
  etapeVerif = PIVOT_PREMIER_COTE;



  demarrerPivotVerif(ANGLE_PIVOT_VERIF, maintenant);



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



  if (regardeDroite) {
    DBG_PRINTLN("droite");
  } else {
    DBG_PRINTLN("gauche");
  }



  reprendreSuivi(maintenant);
}



void verificationTask(unsigned long maintenant) {
  switch (etapeVerif) {



    case PIVOT_PREMIER_COTE:
      if (pivotVerifTermine(maintenant, regardeDroite)) {
        etapeVerif = MESURE_PREMIER_COTE;
        debutEtapeVerif = maintenant;
      }



      break;



    case PIVOT_AUTRE_COTE:
      if (pivotVerifTermine(maintenant, regardeDroite)) {
        etapeVerif = MESURE_AUTRE_COTE;
        debutEtapeVerif = maintenant;
      }



      break;



    case MESURE_PREMIER_COTE:
    case MESURE_AUTRE_COTE: {
      arreterRobot();



      if (
        maintenant - debutEtapeVerif
        < DELAI_STABILISATION_MESURE
      ) {
        return;
      }



      float distance = mesurerDistanceCote();
      bool bloque = distance > 0 && distance <= DISTANCE_COTE_BLOQUE;



      DBG_PRINT("Verification : distance = ");
      DBG_PRINTLN(distance, 1);



      if (!bloque) {
        terminerVerification(maintenant);
        return;
      }



      if (etapeVerif == MESURE_PREMIER_COTE) {
        regardeDroite = !regardeDroite;
        demarrerPivotVerif(ANGLE_DEMI_TOUR_VERIF, maintenant);
        etapeVerif = PIVOT_AUTRE_COTE;
        return;
      }



      DBG_PRINTLN("Verification : T sans issue");
      arreterRobot();
      phaseSuivi = STATIONNEMENT;
      afficherEtat();
      break;
    }
  }
}



void suivreLigneTask(unsigned long maintenant) {
  if (maintenant - dernierSuivi < INTERVALLE_SUIVI) {
    return;
  }



  dernierSuivi = maintenant;



  if (!lyneTrackerPret || !estCalibre) {
    arreterRobot();
    DBG_PRINTLN("Suivi impossible : calibration necessaire");
    changerEtat(ATTENTE, maintenant);
    return;
  }



  double angleActuel = gyro.getAngleZ();



  if (phaseSuivi == DEMI_TOUR_LIGNE) {
    rotationDemiTour += variationAngle(
      angleActuel,
      anglePrecedentDemiTour
    );



    anglePrecedentDemiTour = angleActuel;



  } else if (phaseSuivi == RECUPERATION_COURBE) {
    rotationRecuperation += variationAngle(
      angleActuel,
      anglePrecedentRecuperation
    );



    anglePrecedentRecuperation = angleActuel;



  } else if (phaseSuivi == VERIFICATION_T) {
    rotationVerif += variationAngle(
      angleActuel,
      anglePrecedentVerif
    );



    anglePrecedentVerif = angleActuel;
  }



  bool ligneDetectee = lirePositionLigne();



  switch (phaseSuivi) {



    case SUIVI_NORMAL: {
      float distanceAvant = lireDistanceAvant(maintenant);



      if (
        !modeAttentif
        && distanceAvant > 0
        && distanceAvant <= DISTANCE_ATTENTIF
      ) {
        modeAttentif = true;
        DBG_PRINTLN("Mode attentif : objet devant");



      } else if (
        modeAttentif
        && distanceAvant >= DISTANCE_SORTIE_ATTENTIF
      ) {
        modeAttentif = false;
        DBG_PRINTLN("Fin du mode attentif");
      }



      if (!ligneDetectee) {
        compteurDetectionT = 0;
        reinitialiserPidLigne();



        debutPhaseSuivi = maintenant;



        rotationRecuperation = 0;
        anglePrecedentRecuperation = angleActuel;



        if (fabs(dernierePositionValide) >= SEUIL_COURBE) {
          phaseSuivi = RECUPERATION_COURBE;



          DBG_PRINT(
            "Ligne perdue dans une courbe, derniere position = "
          );
          DBG_PRINTLN(dernierePositionValide, 1);



        } else {
          phaseSuivi = CONFIRMATION_PERTE;



          DBG_PRINTLN(
            "Ligne absente : verification avant demi-tour"
          );
        }



        afficherDiagnosticLigne();
        return;
      }



      if (maintenant >= finInhibitionT && detecterT()) {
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



      if (modeAttentif && vitesseBase > VITESSE_ATTENTIVE) {
        vitesseBase = VITESSE_ATTENTIVE;
      }



      float facteur = vitesseBase / (float)VITESSE_REFERENCE;



      float correction = correctionLigne * facteur;



      correction = constrain(
        correction,
        -(float)vitesseBase,
        (float)vitesseBase
      );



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



      if (
        maintenant - dernierAffichageLigne
        >= INTERVALLE_AFFICHAGE_LIGNE
      ) {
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



      if (
        maintenant - debutPhaseSuivi >= DUREE_MAX_RECUPERATION
        || fabs(rotationRecuperation) >= ANGLE_MAX_RECUPERATION
      ) {
        DBG_PRINT("Recuperation echouee, rotation = ");
        DBG_PRINTLN(rotationRecuperation, 1);



        commencerDemiTour(maintenant);
        rotationDemiTour = rotationRecuperation;
        return;
      }



      int sens;



      if (dernierePositionValide > 0) {
        sens = 1;
      } else {
        sens = -1;
      }



      commanderPivot(
        sens * SENS_CORRECTION_LIGNE * VITESSE_RECUPERATION
      );



      break;
    }



    case CONFIRMATION_PERTE:
      if (ligneDetectee) {
        reprendreSuivi(maintenant);
        return;
      }



      if (
        maintenant - debutPhaseSuivi
        >= DUREE_CONFIRMATION_PERTE
      ) {
        commencerDemiTour(maintenant);
      }



      break;



    case DEMI_TOUR_LIGNE: {
      double angleTourne = fabs(rotationDemiTour);



      bool ligneDetecteeApresMin =
        ligneDetectee
        && angleTourne >= MIN_DEG_DEMI_TOUR;



      if (angleTourne >= MAX_DEG_DEMI_TOUR) {
        arreterRobot();



        DBG_PRINT("Demi-tour : MAX_DEG atteint, angle = ");
        DBG_PRINTLN(angleTourne, 1);



        afficherDiagnosticLigne();
        changerEtat(ATTENTE, maintenant);
        return;
      }



      if (ligneDetecteeApresMin) {
        arreterRobot();



        DBG_PRINT("Demi-tour : ligne detectee, angle = ");
        DBG_PRINTLN(angleTourne, 1);



        DBG_PRINT("Position = ");
        DBG_PRINTLN(positionLigne, 1);



        afficherDiagnosticLigne();



        dernierePositionValide = positionLigne;
        reprendreSuivi(maintenant);
        return;
      }



      if (
        maintenant - debutPhaseSuivi
        >= DUREE_MAX_DEMI_TOUR
      ) {
        arreterRobot();



        DBG_PRINT("Demi-tour : timeout de securite, angle = ");
        DBG_PRINTLN(angleTourne, 1);



        changerEtat(ATTENTE, maintenant);
        return;
      }



      commanderPivot(-VITESSE_DEMI_TOUR_FIXE);



      if (
        maintenant - dernierAffichageLigne
        >= INTERVALLE_AFFICHAGE_LIGNE
      ) {
        dernierAffichageLigne = maintenant;



        DBG_PRINT("Demi-tour : angle = ");
        DBG_PRINT(angleTourne, 1);



        DBG_PRINT(" | IR2 = ");
        DBG_PRINTLN(valeursNoir[INDEX_CAPTEUR_CENTRAL], 1);
      }



      break;
    }



    case VERIFICATION_T:
      verificationTask(maintenant);
      break;



    case STATIONNEMENT:
      arreterRobot();
      break;
  }
}



void changerEtat(Etat nouvelEtat, unsigned long maintenant) {
  if (etatActuel == nouvelEtat) {
    return;
  }



  arreterRobot();
  eteindreLed();



  phaseSuivi = SUIVI_NORMAL;
  modeAttentif = false;
  compteurDetectionT = 0;
  etatActuel = nouvelEtat;



  afficherEtat();



  if (etatActuel == CALIBRATION) {
    initialiserCalibration(maintenant);



  } else if (etatActuel == SUIVI_LIGNE) {
    initialiserSuivi(maintenant);
  }
}



bool robotLibre() {
  return etatActuel == ATTENTE || etatActuel == TERMINE;
}



void commandeVide(const String &commande) {
  repondre("j'ai exécuté " + commande);
}



void commandeVitesse(const String &commande) {
  int valeur = commande.substring(2).toInt();



  if (
    valeur < VITESSE_MIN_COMMANDE
    || valeur > VITESSE_MAX_COMMANDE
  ) {
    repondre("p : valeur hors plage (50 a 255)");
    return;
  }



  vitesseCroisiere = valeur;
  repondre("j'ai exécuté " + commande);
}



void traiterCommande(String commande, unsigned long maintenant) {
  commande.trim();



  if (commande.length() == 0) {
    return;
  }



  DBG_PRINT("cmd reçu : ");
  DBG_PRINTLN(commande);



  if (commande.startsWith("l,")) {
    commandeVide(commande);
    return;
  }



  if (commande.startsWith("p,")) {
    commandeVitesse(commande);
    return;
  }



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
    if (!lyneTrackerPret) {
      repondre("Calibration impossible : LyneTracker absent");
      return;
    }



    if (!robotLibre()) {
      repondre("Commande ignoree : envoyer STOP d'abord");
      return;
    }



    repondre("j'ai exécuté C");
    changerEtat(CALIBRATION, maintenant);
    return;
  }



  if (maj == "GO") {
    if (!robotLibre()) {
      repondre("Commande ignoree : envoyer STOP d'abord");
      return;
    }



    if (!estCalibre || !lyneTrackerPret) {
      repondre("GO refuse : calibration necessaire (envoyer C)");
      return;
    }



    repondre("j'ai exécuté GO");
    demarrerChrono(maintenant);
    changerEtat(SUIVI_LIGNE, maintenant);
    return;
  }



  if (
    maj == "W" || maj == "A" || maj == "S"
    || maj == "D" || maj == "T" || maj == "E"
    || maj == "MAN"
  ) {
    commandeVide(commande);
    return;
  }



  repondre("commande INCONNUE : " + commande);
}



void lireFlux(
  HardwareSerial &port,
  String &tampon,
  unsigned long maintenant
) {
  while (port.available() > 0) {
    char caractere = port.read();



    if (caractere == '\n' || caractere == '\r') {
      if (tampon.length() > 0) {
        String commande = tampon;
        tampon = "";
        traiterCommande(commande, maintenant);
      }
    } else {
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
}



void etatTask(unsigned long maintenant) {
  switch (etatActuel) {
    case ATTENTE:
    case TERMINE:
    case MANUEL:
      arreterRobot();
      break;



    case CALIBRATION:
      calibrationTask(maintenant);
      break;



    case SUIVI_LIGNE:
      suivreLigneTask(maintenant);
      break;
  }
}



void setup() {
  Serial.begin(115200);



  attachInterrupt(
    Encoder_1.getIntNum(),
    isr_process_encoder1,
    RISING
  );



  attachInterrupt(
    Encoder_2.getIntNum(),
    isr_process_encoder2,
    RISING
  );



  configurationEncodeurs();
  arreterRobot();



  gyro.begin();



  lyneTrackerPret = lyneTracker.begin();



  if (lyneTrackerPret) {
    DBG_PRINTLN("Connexion reussie au LyneTracker");
  } else {
    DBG_PRINTLN("Erreur de connexion au LyneTracker");
  }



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
}