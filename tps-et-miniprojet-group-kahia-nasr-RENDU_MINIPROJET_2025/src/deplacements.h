#ifndef DEPLACEMENTS_H
#define DEPLACEMENTS_H

#define TICKS_PAR_TOUR      1000
#define PERIMETRE_ROUE_CM   12.57f
#define SPEED               300  // Vitesse en ticks/s
#define DIST_ROTATION_90_CM 4.1f
#define IR_THREASHOLD       300
#define CORRECTION_COEF     0.98f
#define IR_2                2

void deplacement(int code);
void retour(int code);
void recherche(void);
void demi_tour(void);

void avancer_cm(float distance_cm);
void reculer_cm(float distance_cm);
void tourner_gauche_90(void);
void tourner_droite_90(void);

#endif /* DEPLACEMENTS_H */