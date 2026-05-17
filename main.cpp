/* ===================== NO-FLOAT / NO-DRIFT / STEP-INPUT VERSION ===================== */
#include "mbed.h"

BufferedSerial pc(USBTX, USBRX, 115200);

/* ===================== SENSOR PINS ===================== */
DigitalOut  trigger(D2);   
InterruptIn echo(D3);      

/* ===================== MOTOR PINS ====================== */
PwmOut      leftMotor(D10); 
PwmOut      rightMotor(D11);
DigitalOut dir1(D4);        
DigitalOut dir2(D5);        
DigitalOut dir3(D6);        
DigitalOut dir4(D7);        

/* ===================== SYSTEM OBJECTS ================== */
Timer     echoTimer;      
Ticker    triggerTicker;  

/* ===================== GLOBAL VARIABLES ================ */
volatile int raw_distance_mm = 0; 
volatile bool new_reading    = false;

#define FILTER_SIZE 3
int distance_buffer[FILTER_SIZE] = {0};
int buffer_index  = 0;
bool buffer_filled = false;

/* ===================== TUNING PARAMETERS ================ */
const int TARGET_DIST_MM  = 200;  
const int DEADBAND_MM     = 30;   
const int MAX_RANGE_MM    = 800;  
const int MIN_PWM_PCT     = 35;   
const int MAX_PWM_PCT     = 30;   
const int PWM_PERIOD_US   = 3000; 

int current_pwm_signed_pct = 0;

/* ============================================================
 * ISRs
 * ============================================================ */
void echo_rise() {
    echoTimer.reset();
    echoTimer.start();
}

void echo_fall() {
    echoTimer.stop();
    long duration_us = echoTimer.elapsed_time().count();
    raw_distance_mm = (int)((duration_us * 10) / 58);
    new_reading = true;
}

void send_trigger() {
    trigger = 1;
    wait_us(10);
    trigger = 0;
}

/* ============================================================
 * HELPERS
 * ============================================================ */
int moving_average_filter(int new_value) {
    distance_buffer[buffer_index] = new_value;
    buffer_index++;
    if (buffer_index >= FILTER_SIZE) {
        buffer_index  = 0;
        buffer_filled = true;
    }
    int count = buffer_filled ? FILTER_SIZE : buffer_index;
    long sum  = 0;
    for (int i = 0; i < count; i++) {
        sum += distance_buffer[i];
    }
    return (int)(sum / count);
}

void set_motors(int speed_cmd) { 
    // STEP INPUT LOGIC: Set target directly without ramping
    if (speed_cmd > 0) {
        current_pwm_signed_pct = MIN_PWM_PCT + (MAX_PWM_PCT - MIN_PWM_PCT); 
    } else if (speed_cmd < 0) {
        current_pwm_signed_pct = -(MIN_PWM_PCT + (MAX_PWM_PCT - MIN_PWM_PCT));
    } else {
        current_pwm_signed_pct = 0;
    }

    int final_pwm_pct = (current_pwm_signed_pct < 0) ? -current_pwm_signed_pct : current_pwm_signed_pct;
    int pulse_width = (final_pwm_pct * PWM_PERIOD_US) / 100;

    if (current_pwm_signed_pct > 0) { // Going Forward
        dir1 = 0; dir2 = 1; dir3 = 1; dir4 = 0;
        leftMotor.pulsewidth_us(pulse_width);
        rightMotor.pulsewidth_us(pulse_width);
    } else if (current_pwm_signed_pct < 0) { // Going Backward
        dir1 = 1; dir2 = 0; dir3 = 0; dir4 = 1;
        leftMotor.pulsewidth_us(pulse_width);
        rightMotor.pulsewidth_us(pulse_width);
    } else { // Stop
        dir1 = 1; dir2 = 1; dir3 = 1; dir4 = 1;
        leftMotor.pulsewidth_us(0);
        rightMotor.pulsewidth_us(0);
    }
}

/* ============================================================
 * MAIN
 * ============================================================ */
int main() {
    trigger = 0;
    leftMotor.period_us(PWM_PERIOD_US);
    rightMotor.period_us(PWM_PERIOD_US);
    set_motors(0);

    echo.rise(&echo_rise);
    echo.fall(&echo_fall);
    triggerTicker.attach(&send_trigger, 25ms);

    while (true) {
        if (new_reading) {
            new_reading = false; 

            int filtered_mm = moving_average_filter(raw_distance_mm);

            printf("Dist: %d.%d cm | PWM: %d%%\r\n", filtered_mm / 10, filtered_mm % 10, current_pwm_signed_pct);

            if (filtered_mm >= MAX_RANGE_MM) {
                set_motors(0);
            } 
            else {
                int error_mm = filtered_mm - TARGET_DIST_MM;

                if ((error_mm < 0 ? -error_mm : error_mm) <= DEADBAND_MM) {
                    set_motors(0);      
                } 
                else {
                    int motor_command = (error_mm > 0) ? 1 : -1;
                    set_motors(motor_command);
                }
            }
        }
        ThisThread::sleep_for(2ms);
    }
}