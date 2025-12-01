#include "deplacements.h"
#include "process_image.h"
#include <stdbool.h>
#include <leds.h>
#include <motors.h>
#include "sensors/proximity.h"

void deplacement(int code) {
	recherche();
	switch (code) // on utilise un décodage avec des nombres de 4 à 12 au lieu
				  // de 1 à 9 simplement pour éviter les redondances d'index (1,2) et (2,1) p.ex
	{
		case 4:						// case (1,1)
			avancer_cm(5);
			tourner_droite_90();
			avancer_cm(2.4);
			chThdSleepSeconds(1);
			retour(code);
			avancer_cm(20);
			break;
		case 5:						// case (1,2)
			avancer_cm(15);
			tourner_droite_90();
			avancer_cm(2.4);
			chThdSleepSeconds(1);
			retour(code);
			avancer_cm(20);
			break;
		case 6:						// case (1,3)
			avancer_cm(25);
			tourner_droite_90();
			avancer_cm(2.4);
			chThdSleepSeconds(1);
			retour(code);
			avancer_cm(20);
			break;
		case 7:						// case (2,1)
			tourner_droite_90();
			avancer_cm(17);
			tourner_gauche_90();
			avancer_cm(2.3);
			chThdSleepSeconds(1);
			retour(code);
			avancer_cm(20);
			break;
		case 8:						// case (2,2)
			tourner_droite_90();
			avancer_cm(12);
			tourner_gauche_90();
			avancer_cm(15);
			tourner_droite_90();
			avancer_cm(2.2);
			chThdSleepSeconds(1);
			retour(code);
			avancer_cm(20);
			break;
		case 9:						// case (2,3)
			tourner_droite_90();
			avancer_cm(12);
			tourner_gauche_90();
			avancer_cm(25);
			tourner_droite_90();
			avancer_cm(2.2);
			chThdSleepSeconds(1);
			retour(code);
			avancer_cm(20);
			break;
		case 10:					// case (3,1)
			tourner_droite_90();
			avancer_cm(29);
			tourner_gauche_90();
			avancer_cm(2.3);
			chThdSleepSeconds(1);
			retour(code);
			avancer_cm(20);
			break;
		case 11:					// case (3,2)
			tourner_droite_90();
			avancer_cm(24);
			tourner_gauche_90();
			avancer_cm(15);
			tourner_droite_90();
			avancer_cm(2.2);
			chThdSleepSeconds(1);
			retour(code);
			avancer_cm(20);
			break;
		case 12:					// case (3,3)
			tourner_droite_90();
			avancer_cm(24);
			tourner_gauche_90();
			avancer_cm(25);
			tourner_droite_90();
			avancer_cm(2.2);
			chThdSleepSeconds(1);
			retour(code);
			avancer_cm(20);
			break;
		
		default:
			break;
		}
	}

// fonction pour aller chercher le pion dans la surface des obstacles
void recherche(void) {
	avancer_cm(10);
	tourner_gauche_90();
	demi_tour();
	select_color_detection(RED_COLOR);
	set_enabled_motors(true);
	process_image_start();
	tourner_gauche_90();
	avancer_cm(10);
}

void demi_tour(void) {
    right_motor_set_speed(SPEED);
    left_motor_set_speed(SPEED);

	while(!chThdShouldTerminateX()) {
		uint16_t ir_right = get_prox(IR_2); // get proximity of IR sensor #2 (right)
		if (ir_right > IR_THREASHOLD) {
			palSetPad(GPIOB, GPIOB_LED_BODY);
			chThdSleepMilliseconds(500);
			palClearPad(GPIOB, GPIOB_LED_BODY);
			// Stopper le robot
			right_motor_set_speed(0);
			left_motor_set_speed(0);
			chThdSleepMilliseconds(200); // petit temps d'arrêt avant le demi-tour

			tourner_droite_90();
			tourner_droite_90();
			return;
		} else {
			palClearPad(GPIOB, GPIOB_LED_BODY);
		}
		chThdSleepMilliseconds(100);
	}
}

void avancer_cm(float distance_cm) {
    int ticks_cible = (int)((distance_cm / PERIMETRE_ROUE_CM) * TICKS_PAR_TOUR);

    // Réinitialisation des encodeurs
    left_motor_set_pos(0);
    right_motor_set_pos(0);

    // Démarrage du mouvement
    left_motor_set_speed(SPEED);
    right_motor_set_speed(SPEED);

    // Boucle jusqu'à atteindre la distance
    while (1) {
        int left_ticks = left_motor_get_pos();
        int right_ticks = right_motor_get_pos();

        if (left_ticks >= ticks_cible && right_ticks >= ticks_cible) {
            break;
        }

        chThdSleepMilliseconds(10);
    }

    // Stop
    left_motor_set_speed(0);
    right_motor_set_speed(0);
}

void reculer_cm(float distance_cm) {
    int ticks_cible = (int)((distance_cm / PERIMETRE_ROUE_CM) * TICKS_PAR_TOUR);

    left_motor_set_pos(0);
    right_motor_set_pos(0);

    left_motor_set_speed(-SPEED);
    right_motor_set_speed(-SPEED);

    while (1) {
        int left_ticks = -left_motor_get_pos();
        int right_ticks = -right_motor_get_pos();

        if (left_ticks >= ticks_cible && right_ticks >= ticks_cible) {
            break;
        }

        chThdSleepMilliseconds(10);
    }

    left_motor_set_speed(0);
    right_motor_set_speed(0);
}

void tourner_gauche_90() {
    int ticks = (int)((DIST_ROTATION_90_CM/PERIMETRE_ROUE_CM) *TICKS_PAR_TOUR * CORRECTION_COEF);

    left_motor_set_pos(0);
    right_motor_set_pos(0);

    // Gauche recule, droite avance
    left_motor_set_speed(-SPEED);
    right_motor_set_speed(SPEED);

    while (1) {
        int left_ticks = -left_motor_get_pos();
        int right_ticks = right_motor_get_pos();

        if (left_ticks >= ticks && right_ticks >= ticks) {
            break;
        }
        chThdSleepMilliseconds(10);
    }

    left_motor_set_speed(0);
    right_motor_set_speed(0);
}

void tourner_droite_90() {
    int ticks = (int)((DIST_ROTATION_90_CM/PERIMETRE_ROUE_CM) *TICKS_PAR_TOUR * CORRECTION_COEF);

    left_motor_set_pos(0);
    right_motor_set_pos(0);

    // Gauche avance, droite recule
    left_motor_set_speed(SPEED);
    right_motor_set_speed(-SPEED);

    while (1) {
        int left_ticks = left_motor_get_pos();
        int right_ticks = -right_motor_get_pos();

        if (left_ticks >= ticks && right_ticks >= ticks) {
            break;
        }
        chThdSleepMilliseconds(10);
    }

    left_motor_set_speed(0);
    right_motor_set_speed(0);
}

void retour(int code) {
	switch (code)
	{
	case 4:						// case (1,1)
		reculer_cm(2.4);
		tourner_droite_90();
		avancer_cm(5);
		break;
	case 5:						// case (1,2)
		reculer_cm(2.4);
		tourner_droite_90();
		avancer_cm(15);
		break;
	case 6:						// case (1,3)
		reculer_cm(2.4);
		tourner_droite_90();
		avancer_cm(25);
		break;
	case 7:						// case (2,1)
		reculer_cm(2.3);
		tourner_gauche_90();
		avancer_cm(17);
		tourner_gauche_90();
		break;
	case 8:						// case (2,2)
		reculer_cm(2.2);
		tourner_droite_90();
		avancer_cm(15);
		tourner_droite_90();
		avancer_cm(12);
		tourner_gauche_90();
		break;
	case 9:						// case (2,3)
		reculer_cm(2.2);
		tourner_droite_90();
		avancer_cm(25);
		tourner_droite_90();
		avancer_cm(12);
		tourner_gauche_90();
		break;
	case 10:					// case (3,1)
		reculer_cm(2.3);
		tourner_gauche_90();
		avancer_cm(29);
		tourner_gauche_90();
		break;
	case 11:					// case (3,2)
		reculer_cm(2.2);
		tourner_droite_90();
		avancer_cm(15);
		tourner_droite_90();
		avancer_cm(24);
		tourner_gauche_90();
		break;
	case 12:					// case (3,3)
		reculer_cm(2.2);
		tourner_droite_90();
		avancer_cm(25);
		tourner_droite_90();
		avancer_cm(24);
		tourner_gauche_90();
		break;
	
	default:
		break;
	}
}