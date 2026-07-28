#include "mode2.h"
#include "hardware.h"

float Kp = 42.0f;
float Ki = 0.0f;
float Kd = 120.0f;
int   Base_Speed = 350;

#define GOC_GAT_SOFT     7
#define MIN_SPEED        250
#define MAX_WHITE_CYCLES 3
#define MAX_BLACK_CYCLES 4

// Liên kết biến log
extern volatile int error, last_error, log_pwm_l, log_pwm_r, telemetry_ready;

volatile float   I_term = 0.0f;
volatile uint8_t was_lost_line = 0;
volatile int     white_count = 0, black_count = 0;
volatile int     line_detected = 0;

void Mode2_Init(void) {
    line_detected = 0;
    I_term = 0.0f;
    error = last_error = 0;
    white_count = black_count = 0;
    Set_Motor_Outputs(0, 0);
}

void Mode2_Update(uint8_t raw_state) {
    int leds_off = 0;
    for (int i = 0; i < 5; i++) {
        if ((raw_state >> i) & 1u) leds_off++;
    }

    if (!line_detected) {
        if (leds_off >= 1 && leds_off <= 3) line_detected = 1;
        else { Set_Motor_Outputs(0, 0); return; }
    }

    uint8_t recovered_line = 0;

    if (leds_off == 5) {
        if (++black_count > MAX_BLACK_CYCLES) {
            Set_Motor_Outputs(0, 0);
            error = last_error = white_count = I_term = line_detected = 0;
            log_pwm_l = log_pwm_r = 0; telemetry_ready = 1;
            return;
        }
    }
    else if (leds_off == 0) {
        black_count = 0;
        if (++white_count > MAX_WHITE_CYCLES) {
            was_lost_line = 1;
            error = (last_error >= 3) ? GOC_GAT_SOFT : (last_error <= -3) ? -GOC_GAT_SOFT : 0;
        }
    }
    else {
        black_count = white_count = 0;
        recovered_line = was_lost_line;
        was_lost_line = 0;

        switch (raw_state) {
            case 0x04: error =  0; break;
            case 0x0C: error =  1; break;   case 0x08: error =  2; break;
            case 0x18: error =  3; break;   case 0x10: error =  4; break;
            case 0x06: error = -1; break;   case 0x02: error = -2; break;
            case 0x03: error = -3; break;   case 0x01: error = -4; break;
            default:   error = last_error;  break;
        }
    }

    float P = Kp * error;
    I_term += Ki * error;
    if (I_term > 200.0f) I_term = 200.0f; else if (I_term < -200.0f) I_term = -200.0f;

    float D = recovered_line ? 0.0f : Kd * (error - last_error);
    last_error = error;

    int PID_val = (int)(P + I_term + D);

    int abs_error = (error > 0) ? error : -error;
    int base_pwm = Base_Speed - (abs_error * 25);
    base_pwm = (base_pwm < MIN_SPEED) ? MIN_SPEED : base_pwm;

    int pwm_l = base_pwm + PID_val;
    int pwm_r = base_pwm - PID_val;

    if (pwm_l > 999) pwm_l = 999; else if (pwm_l < -999) pwm_l = -999;
    if (pwm_r > 999) pwm_r = 999; else if (pwm_r < -999) pwm_r = -999;

    Set_Motor_Outputs(pwm_l, pwm_r);

    log_pwm_l = pwm_l; log_pwm_r = pwm_r; telemetry_ready = 1;
}
