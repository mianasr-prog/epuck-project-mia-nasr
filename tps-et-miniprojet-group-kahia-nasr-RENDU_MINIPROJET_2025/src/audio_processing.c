#include <ch.h>
#include <hal.h>
#include <usbcfg.h>
#include <chprintf.h>
#include <motors.h>
#include <audio/microphone.h>
#include <arm_math.h>
#include <leds.h>

#include "audio_processing.h"
#include "main.h"
#include "fft.h"
#include "communications.h"
#include "deplacements.h"

//semaphore
static BSEMAPHORE_DECL(sendToComputer_sem, TRUE);

//2 times FFT_SIZE because these arrays contain complex numbers (real + imaginary)
static float micLeft_cmplx_input[2 * FFT_SIZE];

//Arrays containing the computed magnitude of the complex numbers
static float micLeft_output[FFT_SIZE];


#define MIN_VALUE_THRESHOLD	10000 

#define MIN_FREQ		10	//we don't analyze before this index to not use resources for nothing
#define FREQ_1			16	//250Hz
#define FREQ_2			19	//296Hz
#define FREQ_3			23	//359HZ
#define MAX_FREQ		30	//we don't analyze after this index to not use resources for nothing

#define FREQ_1_L		(FREQ_1-1)
#define FREQ_1_H		(FREQ_1+1)
#define FREQ_2_L		(FREQ_2-1)
#define FREQ_2_H		(FREQ_2+1)
#define FREQ_3_L		(FREQ_3-1)
#define FREQ_3_H		(FREQ_3+1)

/*
*	Simple function used to detect the highest value in a buffer
*	and to return a corresponding number between 1, 2 and 3 depending on it
*/

static int liste[TAILLE_MAX];	// liste des cases de la grille pour les déplacements arrangée alternativement en ligne, colonne...
static int liste_size = 0;		// taille actuelle de la liste
static bool etat = true; 		// état du robot : vrai -> écoute, faux -> déplacement
static int counter = 0;  		// compteur de sons ajoutés (prend des valeurs entre 0 et 2)
static bool first_sound_detected = false;

static int compteur1 = 0; // lisseur 250Hz (pendant la led blanche)
static int compteur2 = 0; // lisseur 296Hz (pendant la led blanche)
static int compteur3 = 0; // lisseur 359Hz (pendant la led blanche)

int sound_remote(float* data){
	float max_norm = MIN_VALUE_THRESHOLD;
	int16_t max_norm_index = -1; 

	//search for the highest peak
	for(uint16_t i = MIN_FREQ ; i <= MAX_FREQ ; i++){
		if(data[i] > max_norm){
			max_norm = data[i];
			max_norm_index = i;
		}
	}

	//retourne 1 - 250 Hz
	if(max_norm_index >= FREQ_1_L && max_norm_index <= FREQ_1_H && compteur1 == MAX_LISSEUR){
		set_rgb_led(LED7, 100, 0, 0); // allume led en rouge
		compteur1 = 0;
		return 1;
	} else if(max_norm_index >= FREQ_1_L && max_norm_index <= FREQ_1_H){
		compteur1+= 1;
		set_rgb_led(LED7, 100, 100, 100); // allume led en blanc
		return 0;
	}
	
	//retourne 2 - 296 Hz
	else if(max_norm_index >= FREQ_2_L && max_norm_index <= FREQ_2_H && compteur2 == MAX_LISSEUR){
		set_rgb_led(LED7, 0, 100, 0); // allume led en vert
		compteur2 = 0;
		return 2;
	} else if(max_norm_index >= FREQ_2_L && max_norm_index <= FREQ_2_H){
		set_rgb_led(LED7, 100, 100, 100); // allume led en blanc
		compteur2 += 1;
		return 0;
	}
	//retourne 3 - 359 Hz
	else if(max_norm_index >= FREQ_3_L && max_norm_index <= FREQ_3_H && compteur3 == MAX_LISSEUR){
		set_rgb_led(LED7, 0, 0, 100); // allume led en bleu
		compteur3 = 0;
		return 3;
	} else if(max_norm_index >= FREQ_3_L && max_norm_index <= FREQ_3_H){
		set_rgb_led(LED7, 100, 100, 100); // allume led en blanc
		compteur3 += 1;
		return 0;
	} else{
		return 0;
	}
}

/*
*	Callback called when the demodulation of the four microphones is done.
*	We get 160 samples per mic every 10ms (16kHz)
*	
*	params :
*	int16_t *data			Buffer containing 4 times 160 samples. the samples are sorted by micro
*							so we have [micRight1, micLeft1, micBack1, micFront1, micRight2, etc...]
*	uint16_t num_samples	Tells how many data we get in total (should always be 640)
*/
void processAudioData(int16_t *data, uint16_t num_samples){

	/*
	*
	*	We get 160 samples per mic every 10ms
	*	So we fill the samples buffers to reach
	*	1024 samples, then we compute the FFTs.
	*
	*/

	static uint16_t nb_samples = 0;
	static uint8_t mustSend = 0;

	//loop to fill the buffers
	for(uint16_t i = 0 ; i < num_samples ; i+=4){

		micLeft_cmplx_input[nb_samples] = (float)data[i + MIC_LEFT];
		nb_samples++;

		micLeft_cmplx_input[nb_samples] = 0;
		nb_samples++;

		//stop when buffer is full
		if(nb_samples >= (2 * FFT_SIZE)){
			break;
		}
	}

	if(nb_samples >= (2 * FFT_SIZE)){
		/*	FFT proccessing
		*
		*	This FFT function stores the results in the input buffer given.
		*	This is an "In Place" function. 
		*/

		doFFT_optimized(FFT_SIZE, micLeft_cmplx_input);

		/*	Magnitude processing
		*
		*	Computes the magnitude of the complex numbers and
		*	stores them in a buffer of FFT_SIZE because it only contains
		*	real numbers.
		*
		*/

		arm_cmplx_mag_f32(micLeft_cmplx_input, micLeft_output, FFT_SIZE);

		//sends only one FFT result over 10 for 1 mic to not flood the computer
		//sends to UART3
		if(mustSend > 8){
			//signals to send the result to the computer
			chBSemSignal(&sendToComputer_sem);
			mustSend = 0;
		}
		nb_samples = 0;
		mustSend++;

		int detection = sound_remote(micLeft_output);

		convert_son_to_nmbr(detection);
	}
}

void convert_son_to_nmbr(int detection) {
	int pos = 0;
	if(!etat) return; // Pas en mode écoute, on sort

	if(!first_sound_detected) {
		// Premier son détecté (ligne)
		if(detection == 1) {
			pos = 1;
			add_to_list(pos);
			chThdSleepSeconds(3);
			first_sound_detected = false;
		} else if(detection == 2) {
			pos = 2;
			add_to_list(pos);
			chThdSleepSeconds(3);
			first_sound_detected = false;
		} else if(detection == 3) {
			pos = 3;
			add_to_list(pos);
			chThdSleepSeconds(3);
			first_sound_detected = false;
		} else {
			pos = 0;
		}
	} else {
		// Deuxième son détecté (colonne)
		if(detection == 1) {
			pos = 1;
			add_to_list(pos);
			chThdSleepSeconds(1);
			first_sound_detected = true;
		} else if(detection == 2) {
			pos = 2;
			add_to_list(pos);
			chThdSleepSeconds(1);
			first_sound_detected = true;
		} else if(detection == 3) {
			pos = 3;
			add_to_list(pos);
			chThdSleepSeconds(1);
			first_sound_detected = true;
		} else {
			pos = 0;
		}
	}
}

float* get_audio_buffer_ptr(BUFFER_NAME_t name){
	if(name == LEFT_CMPLX_INPUT){
		return micLeft_cmplx_input;
	}
	else if (name == LEFT_OUTPUT){
		return micLeft_output;
	}
	else{
		return NULL;
	}
}

void add_to_list(int pos) {
    if(!etat) return; // si on n’est pas en mode écoute, on ignore l’ajout

    if(liste_size < TAILLE_MAX) {
        liste[liste_size++] = pos;
        counter++;
		// Si deux éléments sont ajoutés, on passe à l'état de déplacement
        if(counter >= 2) {
            etat = false;    // on a reçu deux sons => on passe en mode déplacement
            counter = 0;     // on prépare le compteur pour le prochain cycle
			int position = code_last_move();
			deplacement(position);
			etat = true;
			first_sound_detected = false;
        }
    } else {
        reset_liste();
    }
}

void reset_liste(void) {
    for(int i = 0; i < TAILLE_MAX; i++) {
        liste[i] = 0;
    }
    liste_size = 0;
    counter = 0;
    etat = true; // on retourne en écoute après un reset
}

int code_last_move(void) {
	if(etat == false) { // vérifie que on est bien dans l'état déplacement
        // Trouver les deux derniers éléments non nuls dans la liste
    	int ligne = 0, colonne = 0;
    	int i = TAILLE_MAX - 1;
    	while(i >= 0 && liste[i] == 0) {
        	i--;  // Cherche les éléments non nuls depuis la fin de la liste
    	}
		if(i >= 0) {
			colonne = liste[i];
			i--;
		}
		if(i >= 0) {
			ligne = liste[i];
		}
		int code = 3*ligne+colonne; // formule de décodage pour le switch case de deplacement
		return code; 
    } else {
		return 0;
	}
}
