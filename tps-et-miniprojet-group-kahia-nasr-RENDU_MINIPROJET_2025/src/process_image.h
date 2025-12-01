#ifndef PROCESS_IMAGE_H
#define PROCESS_IMAGE_H
#include <stdbool.h>
#include <stdint.h>

// The line number starts from 0 and ending to PO8030_MAX_HEIGHT - 1. Consult camera/po8030.h
// But as 2 lines will be used, the value of the first line can be higher than PO8030_MAX_HEIGHT - 2
#define USED_LINE 200   // Must be inside [0..478], according to the above explanations
#define SEUIL_ROUGE 150
#define SEUIL_NOIR 100
#define RGB565_RED_MASK 0xF8

//List of detection color
typedef enum {
	RED_COLOR,
} color_detection_t;


bool detects_red(uint8_t* buffer);
bool detects_black(uint8_t* buffer);

float get_distance_cm(void);
uint16_t get_line_position(void);
bool get_line_detected(void);

void process_image_start(void);
void start_capture_image(void);
void select_color_detection(color_detection_t choice_detect_color);

void set_enabled_motors(bool enable);
void toogle_enabled_motors(void);

#endif /* PROCESS_IMAGE_H */