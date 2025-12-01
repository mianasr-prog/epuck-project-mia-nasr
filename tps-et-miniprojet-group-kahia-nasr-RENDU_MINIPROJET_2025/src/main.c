#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <ch.h>
#include <hal.h>
#include <memory_protection.h>
#include <usbcfg.h>
#include <chprintf.h>
#include <motors.h>
#include <audio/microphone.h>
#include <arm_math.h>
#include "sensors/proximity.h"
#include <msgbus/messagebus.h>
#include <spi_comm.h>

void SendUint8ToComputer(uint8_t* data, uint16_t size) 
{
	chSequentialStreamWrite((BaseSequentialStream *)&SD3, (uint8_t*)"START", 5);
	chSequentialStreamWrite((BaseSequentialStream *)&SD3, (uint8_t*)&size, sizeof(uint16_t));
	chSequentialStreamWrite((BaseSequentialStream *)&SD3, (uint8_t*)data, size);
}

//Initializing the message bus
messagebus_t bus;
MUTEX_DECL(bus_lock);
CONDVAR_DECL(bus_condvar); 

#include "main.h"
#include "audio_processing.h"
#include "fft.h"
#include "communications.h"
#include "deplacements.h"
#include "process_image.h"

#define DOUBLE_BUFFERING

static void serial_start(void){
	static SerialConfig ser_cfg = {
	    115200,
	    0,
	    0,
	    0,
	};

	sdStart(&SD3, &ser_cfg); // UART3.
}

int main(void)
  {
    halInit();
    chSysInit();
    messagebus_init(&bus, &bus_lock, &bus_condvar);
    mpu_init();
    spi_comm_start();
    dcmi_start();
	po8030_start();

    serial_start(); //starts the serial communication
    usb_start();    //starts the USB communication
    motors_init();  //inits the motors

    proximity_start(); //inits the IR sensors
    start_capture_image();  // lance le thread CaptureImage

	mic_start(&processAudioData);  // lance le thread des microphones (implicitement)

    while (1) {

        float* bufferCmplxInput = get_audio_buffer_ptr(LEFT_CMPLX_INPUT);
        float* bufferOutput = get_audio_buffer_ptr(LEFT_OUTPUT);

        uint16_t size = ReceiveInt16FromComputer((BaseSequentialStream *) &SD3, bufferCmplxInput, FFT_SIZE);

        if(size == FFT_SIZE){
            //   Optimized FFT
            doFFT_optimized(FFT_SIZE, bufferCmplxInput);
            arm_cmplx_mag_f32(bufferCmplxInput, bufferOutput, FFT_SIZE);
        }
        
        volatile uint8_t ctrl_cmd = chSequentialStreamGet((BaseSequentialStream *) &SD3);
		if (ctrl_cmd == 'R' || ctrl_cmd == 'r') {
            select_color_detection(RED_COLOR);
        }
        
    }
    chThdSleepMilliseconds(100);
}

#define STACK_CHK_GUARD 0xe2dee396
uintptr_t __stack_chk_guard = STACK_CHK_GUARD;

void __stack_chk_fail(void){
    chSysHalt("Stack smashing detected");
}
