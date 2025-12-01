#include <ch.h>
#include <hal.h>
#include <chprintf.h>
#include <usbcfg.h>
#include <camera/po8030.h>
#include <leds.h>
#include <motors.h>
#include "process_image.h"
#include "main.h"
#include "deplacements.h"

static color_detection_t detect_color = RED_COLOR;
static thread_t *ProcessImagePtr = NULL;
static bool enabled_motors = false;

//semaphore
static BSEMAPHORE_DECL(image_ready_sem, TRUE);
static THD_WORKING_AREA(waCaptureImage, 256);
static THD_FUNCTION(CaptureImage, arg) {

    chRegSetThreadName(__FUNCTION__);
    (void)arg;

	//Takes pixels 0 to IMAGE_BUFFER_SIZE of the lines USED_LINE and USED_LINE + 1 (minimum 2 lines because reasons)
	po8030_advanced_config(FORMAT_RGB565, 0, USED_LINE, IMAGE_BUFFER_SIZE, 2, SUBSAMPLING_X1, SUBSAMPLING_X1);
	dcmi_enable_double_buffering();
	dcmi_set_capture_mode(CAPTURE_ONE_SHOT);
	dcmi_prepare();

    while(1){
        //starts a capture
		dcmi_capture_start();
		//waits for the capture to be done
		wait_image_ready();
		//signals an image has been captured
		chBSemSignal(&image_ready_sem);
    }
	chThdSleepMilliseconds(200);
}

static THD_WORKING_AREA(waProcessImage, 1024);
static THD_FUNCTION(ProcessImage, arg) {

    chRegSetThreadName(__FUNCTION__);
    (void)arg;

	uint8_t *img_buff_ptr;
	static uint8_t image[IMAGE_BUFFER_SIZE] = {0};
	
    while(1){
    	//waits until an image has been captured
        chBSemWait(&image_ready_sem);
		//gets the pointer to the array filled with the last image in RGB565    
		img_buff_ptr = dcmi_get_last_image_ptr();
		chThdSleepMilliseconds(10);

		if (detect_color == RED_COLOR) {
			toggle_rgb_led(USED_RGB_LED, RED_LED, INTENSITY_RGB_LED);
			//Extracts only the red pixels
			for (uint16_t i = 0; i < (2 * IMAGE_BUFFER_SIZE); i += 2) {
				//extracts 5 MSbits of the MSbyte (First byte in big-endian format)
				//takes nothing from the second byte
				image[i/2] = (uint8_t)img_buff_ptr[i] & RGB565_RED_MASK;
			}
		}
	
		bool black_detected = detects_black(image);
		bool red_detected = detects_red(image);
		
		if (red_detected){             
			set_led(LED4,100);
			set_enabled_motors(true);
			left_motor_set_speed(0);
			right_motor_set_speed(0);
			break;
            
		} else if (black_detected && !red_detected) { //detection du noir uniquement 
			set_enabled_motors(true);
			left_motor_set_speed(SPEED);
			right_motor_set_speed(SPEED);
		} 

    }
	chThdSleepMilliseconds(100);
	return;
}

void process_image_start(void){
    if (ProcessImagePtr == NULL || chThdTerminatedX(ProcessImagePtr)) {
        ProcessImagePtr = chThdCreateStatic(waProcessImage, sizeof(waProcessImage), NORMALPRIO, ProcessImage, NULL);
        chThdWait(ProcessImagePtr); // Attend que le thread finisse (quand le rouge est détecté)
    }
}

void start_capture_image(void) {
    chThdCreateStatic(waCaptureImage, sizeof(waCaptureImage), NORMALPRIO, CaptureImage, NULL);
}

void select_color_detection(color_detection_t choice_detect_color){
	// Set off the RGB LED
	set_rgb_led(USED_RGB_LED, 0, 0, 0);
	detect_color = choice_detect_color;
}

bool detects_red(uint8_t* buffer) {
    uint32_t red_pixels = 0;
    for(uint16_t i = 0; i < IMAGE_BUFFER_SIZE; i++) {
        if(buffer[i] > SEUIL_ROUGE) { // seuil expérimental
            red_pixels++;
        }
    }
    return (red_pixels > (IMAGE_BUFFER_SIZE / 20)); // détecte si >5% sont rouges
}

bool detects_black(uint8_t* buffer) {
    uint32_t black_pixels = 0;
    for(uint16_t i = 0; i < IMAGE_BUFFER_SIZE; i++) {
        if(buffer[i] < SEUIL_NOIR) { // seuil expérimental
            black_pixels++;
        }
    }
    return (black_pixels > (IMAGE_BUFFER_SIZE / 20)); // détecte si >5% sont noirs
}

//handle motors
void set_enabled_motors(bool enable) {
	enabled_motors = enable;
}

void toogle_enabled_motors() {
	enabled_motors = !enabled_motors;
}