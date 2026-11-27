// Numero DA : 2407822
// NOM : TEMATIO TSAKENG


#include <MeAuriga.h>
#include <Adafruit_seesaw.h>


MeEncoderOnBoard Encoder_1(SLOT1);
MeEncoderOnBoard Encoder_2(SLOT2);


MeGyro gyro(0, 0x69);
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
  DEMI_TOUR_LIGNE
};


PhaseSuivi phaseSuivi = SUIVI_NORMAL;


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


void arreterRobot() {
  Encoder_1.setMotorPwm(0);
  Encoder_2.setMotorPwm(0);
}


void commanderPivot(int pwm) {
  Encoder_1.setMotorPwm(pwm);
  Encoder_2.setMotorPwm(pwm);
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
      if (phaseSuivi == DEMI_TOUR_LIGNE) {
        return 7;
      }
      return 4;


    case MANUEL:
      return 11;


    case TERMINE:
      return 12;
  }


  return 0;
}


void afficherEtat() {
  Serial.print("etat : ");
  Serial.println(numeroEtat());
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


  Serial.println("Calibration : debut du pivot de 360 degres");
}


void afficherResultatsCalibration() {
  Serial.println("Resultats de calibration :");


  for (int i = 0; i < NOMBRE_CAPTEURS; i++) {
    Serial.print("IR");
    Serial.print(i);


    Serial.print(" | min : ");
    Serial.print(valeursMin[i]);


    Serial.print(" | max : ");
    Serial.print(valeursMax[i]);


    Serial.print(" | ecart : ");
    Serial.println(valeursMax[i] - valeursMin[i]);
  }


  Serial.print("Drapeau calibration : ");


  if (estCalibre) {
    Serial.println("vrai");
  } else {
    Serial.println("faux");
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


    Serial.print("Calibration : rotation = ");
    Serial.println(rotationCumuleeCalib, 1);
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


    Serial.println("Calibration : pivot termine");
    afficherResultatsCalibration();


    if (!estCalibre) {
      Serial.println(
        "Calibration non valide : verifier le passage noir/blanc"
      );
    }


    changerEtat(ATTENTE, maintenant);
    return;
  }


  if (maintenant - debutCalibration >= DUREE_MAX_CALIBRATION) {
    arreterRobot();


    Serial.print("Calibration : timeout, rotation = ");
    Serial.println(rotationCumuleeCalib, 1);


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


  dernierSuivi = maintenant;
  dernierAffichageLigne = maintenant;
  debutPhaseSuivi = maintenant;


  rotationDemiTour = 0;
  anglePrecedentDemiTour = gyro.getAngleZ();


  rotationRecuperation = 0;
  anglePrecedentRecuperation = gyro.getAngleZ();


  Serial.println("Suivi de ligne : demarrage");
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
  Serial.print("Valeurs normalisees noir : ");


  for (int i = 0; i < NOMBRE_CAPTEURS; i++) {
    Serial.print("IR");
    Serial.print(i);


    Serial.print(" = ");
    Serial.print(valeursNoir[i], 1);
    Serial.print("  ");
  }


  Serial.println();
}


void reprendreSuivi(unsigned long maintenant) {
  reinitialiserPidLigne();


  phaseSuivi = SUIVI_NORMAL;
  debutPhaseSuivi = maintenant;


  Serial.println("Reprise du suivi de ligne");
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


  Serial.print("Demi-tour : recherche entre ");
  Serial.print(MIN_DEG_DEMI_TOUR, 0);


  Serial.print(" et ");
  Serial.print(MAX_DEG_DEMI_TOUR, 0);


  Serial.println(" degres");
}


void suivreLigneTask(unsigned long maintenant) {
  if (maintenant - dernierSuivi < INTERVALLE_SUIVI) {
    return;
  }


  dernierSuivi = maintenant;


  if (!lyneTrackerPret || !estCalibre) {
    arreterRobot();
    Serial.println("Suivi impossible : calibration necessaire");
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
  }


  bool ligneDetectee = lirePositionLigne();


  switch (phaseSuivi) {


    case SUIVI_NORMAL: {
      if (!ligneDetectee) {
        reinitialiserPidLigne();


        debutPhaseSuivi = maintenant;


        rotationRecuperation = 0;
        anglePrecedentRecuperation = angleActuel;


        if (fabs(dernierePositionValide) >= SEUIL_COURBE) {
          phaseSuivi = RECUPERATION_COURBE;


          Serial.print(
            "Ligne perdue dans une courbe, derniere position = "
          );
          Serial.println(dernierePositionValide, 1);


        } else {
          phaseSuivi = CONFIRMATION_PERTE;


          Serial.println(
            "Ligne absente : verification avant demi-tour"
          );
        }


        afficherDiagnosticLigne();
        return;
      }


      dernierePositionValide = positionLigne;


      correctionLigne = calculerCorrectionLigne();


      float facteur = vitesseCroisiere / (float)VITESSE_REFERENCE;


      float correction = correctionLigne * facteur;


      correction = constrain(
        correction,
        -(float)vitesseCroisiere,
        (float)vitesseCroisiere
      );


      int magGauche = (int)(vitesseCroisiere - correction);
      int magDroit = (int)(vitesseCroisiere + correction);


      int exces = max(magGauche, magDroit) - 255;


      if (exces > 0) {
        magGauche -= exces;
        magDroit -= exces;
      }


      int pwmGauche = -magGauche;
      int pwmDroit = magDroit;


      Encoder_1.setMotorPwm(pwmGauche);
      Encoder_2.setMotorPwm(pwmDroit);


      if (
        maintenant - dernierAffichageLigne
        >= INTERVALLE_AFFICHAGE_LIGNE
      ) {
        dernierAffichageLigne = maintenant;


        Serial.print("Position ligne : ");
        Serial.print(positionLigne, 1);


        Serial.print(" | Correction : ");
        Serial.print(correction, 1);


        Serial.print(" | PWM gauche : ");
        Serial.print(pwmGauche);


        Serial.print(" | PWM droit : ");
        Serial.println(pwmDroit);
      }


      break;
    }


    case RECUPERATION_COURBE: {
      if (ligneDetectee) {
        Serial.println("Ligne retrouvee apres la courbe");
        reprendreSuivi(maintenant);
        return;
      }


      if (
        maintenant - debutPhaseSuivi >= DUREE_MAX_RECUPERATION
        || fabs(rotationRecuperation) >= ANGLE_MAX_RECUPERATION
      ) {
        Serial.print("Recuperation echouee, rotation = ");
        Serial.println(rotationRecuperation, 1);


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


        Serial.print("Demi-tour : MAX_DEG atteint, angle = ");
        Serial.println(angleTourne, 1);


        afficherDiagnosticLigne();
        changerEtat(ATTENTE, maintenant);
        return;
      }


      if (ligneDetecteeApresMin) {
        arreterRobot();


        Serial.print("Demi-tour : ligne detectee, angle = ");
        Serial.println(angleTourne, 1);


        Serial.print("Position = ");
        Serial.println(positionLigne, 1);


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


        Serial.print("Demi-tour : timeout de securite, angle = ");
        Serial.println(angleTourne, 1);


        changerEtat(ATTENTE, maintenant);
        return;
      }


      commanderPivot(-VITESSE_DEMI_TOUR_FIXE);


      if (
        maintenant - dernierAffichageLigne
        >= INTERVALLE_AFFICHAGE_LIGNE
      ) {
        dernierAffichageLigne = maintenant;


        Serial.print("Demi-tour : angle = ");
        Serial.print(angleTourne, 1);


        Serial.print(" | IR2 = ");
        Serial.println(valeursNoir[INDEX_CAPTEUR_CENTRAL], 1);
      }


      break;
    }
  }
}


void changerEtat(Etat nouvelEtat, unsigned long maintenant) {
  if (etatActuel == nouvelEtat) {
    return;
  }


  arreterRobot();
  eteindreLed();


  phaseSuivi = SUIVI_NORMAL;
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


  Serial.print("cmd reçu : ");
  Serial.println(commande);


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
    Serial.println("Connexion reussie au LyneTracker");
  } else {
    Serial.println("Erreur de connexion au LyneTracker");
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
}