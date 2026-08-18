#include "mode2_obstacle.h"
#include "hardware.h"

/* PID line follower with obstacle avoidance. The 10 ms control update runs in
 * TIM3_IRQHandler; sensor measurements themselves run in the foreground. */

static float Kp = 42.0f;
static float Ki = 0.0f;
static float Kd = 120.0f;

#define AUTO_MIN_BASE_SPEED      350
#define AUTO_MAX_BASE_SPEED      600
#define DEFAULT_BASE_SPEED       350

#define MAX_LOST_CYCLES          15
#define PIVOT_SPEED              300

/* Khoảng cách kích hoạt né vật cản: 16 cm */
#define OBSTACLE_DISTANCE_X10    160

#define AVOID_SAFETY_TIMEOUT     300     /* 3 seconds - dò lại line sau khi né xong */

/* ==================================================================
 * THÔNG SỐ NÉ VẬT CẢN (Tránh hình Tam Giác / Đi thẳng / Quặt về gắt)
 * ================================================================== */
#define AVOID_PIVOT_SPEED         500    /* Tốc độ bẻ lái (PWM mạnh để thắng ma sát) */
#define AVOID_SPEED               350    /* Tốc độ tiến chéo và tiến dò line */

/* Lần 1 lách ra góc mỏng, lần 2 quặt về góc cực gắt */
#define AVOID_PIVOT_OUT_CYCLES    30     /* Lần 1: 300 ms (Góc mỏng lách ra ngoài) */
#define AVOID_PIVOT_BACK_CYCLES   40     /* Lần 2: 400 ms (Góc cực gắt để đâm chéo sâu vào vạch) */

#define AVOID_WAIT_CYCLES         100    /* 1000 ms = 1 giây dừng tĩnh để triệt tiêu ly tâm */
#define AVOID_FORWARD_SIDE_CYCLES 200    /* 2000 ms = 2 giây tiến chéo qua vật cản */
/* ================================================================== */

#define SERVO_CENTER_DEG          90
#define SERVO_LEFT_DEG            170
#define SERVO_RIGHT_DEG           10

#define SCAN_SETTLE_TICKS         100
#define SCAN_HCSR04_WAIT_TICKS    15

#define SCAN_LEFT_TRIGGER_TICK   (SCAN_SETTLE_TICKS)
#define SCAN_LEFT_READ_TICK      (SCAN_LEFT_TRIGGER_TICK + SCAN_HCSR04_WAIT_TICKS)
#define SCAN_RIGHT_TRIGGER_TICK  (SCAN_LEFT_READ_TICK + SCAN_SETTLE_TICKS)
#define SCAN_RIGHT_READ_TICK     (SCAN_RIGHT_TRIGGER_TICK + SCAN_HCSR04_WAIT_TICKS)

/* Bổ sung nhịp chờ 1 giây cho Servo về giữa hút xong dòng điện trước khi motor bẻ lái */
#define SCAN_CENTER_SETTLE_TICK  (SCAN_RIGHT_READ_TICK + SCAN_SETTLE_TICKS)

#define FRONT_PING_DIV            4
#define AUTO_TELE_DIV             5
static volatile int auto_tele_count = 0;

#define AIRBORNE_CONFIRM_TICKS    3
static volatile int airborne_count = 0;

#define CORNER_CONFIRM_TICKS       2
#define CORNER_TURN_TICKS         60
#define CORNER_PIVOT_SPEED        320

/* ==================================================================
 * THỜI GIAN MÙ (COOLDOWN) SIÊU ÂM
 * ================================================================== */
#define AVOID_COOLDOWN_TICKS      150    /* 1.5 giây "mù" siêu âm sau khi về vạch */
static volatile int avoid_cooldown_timer = 0;

typedef enum {
    CORNER_NONE = 0,
    CORNER_TURNING
} CornerState_t;
static volatile CornerState_t corner_state = CORNER_NONE;
static volatile int corner_dir = 0;
static volatile int corner_timer = 0;
static volatile int corner_confirm_count = 0;

extern volatile int error;
extern volatile int last_error;
extern volatile int log_pwm_l;
extern volatile int log_pwm_r;
extern volatile int log_distance_cm_x10;
extern volatile int telemetry_ready;

static volatile float I_term = 0.0f;
static volatile int lost_count = 0;
static volatile int line_detected = 0;
static volatile int last_turn_direction = 0;
static volatile int Base_Speed = DEFAULT_BASE_SPEED;

typedef enum {
    AVOID_NONE = 0,
    AVOID_SCAN,
    AVOID_PIVOT_OUT,
    AVOID_WAIT1,
    AVOID_FORWARD_SIDE,
    AVOID_WAIT2,
    AVOID_PIVOT_BACK,
    AVOID_FORWARD_REACQUIRE
} AvoidState_t;

static volatile AvoidState_t avoid_state = AVOID_NONE;
static volatile int avoid_timer = 0;
static volatile int avoid_turn_dir = 1;
static int ping_counter = 0;
static int16_t last_distance_cm_x10 = -1;
static int16_t scan_distance_left_cm_x10 = -1;
static int16_t scan_distance_right_cm_x10 = -1;

void Mode2_Obstacle_SetSpeedPercent(uint8_t speed_pct)
{
    if (speed_pct > 100U) {
        speed_pct = 100U;
    }

    if (speed_pct == 0U) {
        Base_Speed = 0;
        return;
    }

    Base_Speed = AUTO_MIN_BASE_SPEED +
                 ((int)speed_pct * (AUTO_MAX_BASE_SPEED - AUTO_MIN_BASE_SPEED)) / 100;
}

void Mode2_Obstacle_Init(void)
{
    line_detected = 0;
    I_term = 0.0f;
    error = 0;
    last_error = 0;
    lost_count = 0;
    last_turn_direction = 0;
    avoid_state = AVOID_NONE;
    avoid_timer = 0;
    avoid_turn_dir = 1;
    avoid_cooldown_timer = 0;
    ping_counter = 0;
    auto_tele_count = 0;
    airborne_count = 0;
    corner_state = CORNER_NONE;
    corner_dir = 0;
    corner_timer = 0;
    corner_confirm_count = 0;
    last_distance_cm_x10 = -1;
    scan_distance_left_cm_x10 = -1;
    scan_distance_right_cm_x10 = -1;
    log_distance_cm_x10 = HCSR04_GetDistance_cm_x10();
    Servo_SetAngle(SERVO_CENTER_DEG);
    Set_Motor_Outputs(0, 0);
}

static void PublishMotorLog(int pwm_l, int pwm_r)
{
    log_pwm_l = pwm_l;
    log_pwm_r = pwm_r;
    if (++auto_tele_count >= AUTO_TELE_DIV) {
        auto_tele_count = 0;
        telemetry_ready = 1;
    }
}

static void Run_Line_PID(uint8_t raw_state, uint8_t side_left, uint8_t side_right)
{
    int sensor_high_count = 0;

    if (raw_state == 0U && side_left == 0U && side_right == 0U) {
        if (++airborne_count >= AIRBORNE_CONFIRM_TICKS) {
            Set_Motor_Outputs(0, 0);
            PublishMotorLog(0, 0);
            line_detected = 0;
            error = 0;
            last_error = 0;
            I_term = 0.0f;
            lost_count = 0;
            last_turn_direction = 0;
            return;
        }
    } else {
        airborne_count = 0;
    }

    for (int i = 0; i < 5; i++) {
        if ((raw_state >> i) & 1U) {
            sensor_high_count++;
        }
    }

    if (corner_state == CORNER_TURNING) {
        int pwm_l = (corner_dir > 0) ?  CORNER_PIVOT_SPEED : -CORNER_PIVOT_SPEED;
        int pwm_r = -pwm_l;
        Set_Motor_Outputs(pwm_l, pwm_r);
        PublishMotorLog(pwm_l, pwm_r);

        if (sensor_high_count >= 1 && sensor_high_count <= 3) {
            corner_state = CORNER_NONE;
            corner_timer = 0;
            error = 0;
            last_error = 0;
            I_term = 0.0f;
            lost_count = 0;
        } else if (++corner_timer >= CORNER_TURN_TICKS) {
            corner_state = CORNER_NONE;
            corner_timer = 0;
        }
        return;
    }

    if (corner_state == CORNER_NONE && line_detected &&
        sensor_high_count >= 1 && sensor_high_count <= 3 &&
        (side_left != side_right)) {
        if (++corner_confirm_count >= CORNER_CONFIRM_TICKS) {
            corner_state = CORNER_TURNING;
            corner_dir = side_right ? 1 : -1;
            corner_timer = 0;
            corner_confirm_count = 0;
        }
    } else {
        corner_confirm_count = 0;
    }

    if (!line_detected) {
        if (sensor_high_count >= 1 && sensor_high_count <= 3) {
            line_detected = 1;
        } else {
            Set_Motor_Outputs(0, 0);
            PublishMotorLog(0, 0);
            return;
        }
    }

    if (sensor_high_count == 0 || sensor_high_count == 5) {
        int pwm_l;
        int pwm_r;

        lost_count++;
        if (lost_count > MAX_LOST_CYCLES) {
            Set_Motor_Outputs(0, 0);
            error = 0;
            last_error = 0;
            I_term = 0.0f;
            line_detected = 0;
            lost_count = 0;
            last_turn_direction = 0;
            PublishMotorLog(0, 0);
            return;
        }

        if (sensor_high_count == 0) {
            if (side_right && !side_left) {
                pwm_l = PIVOT_SPEED;
                pwm_r = -PIVOT_SPEED;
            } else if (side_left && !side_right) {
                pwm_l = -PIVOT_SPEED;
                pwm_r = PIVOT_SPEED;
            } else if (last_turn_direction >= 0) {
                pwm_l = PIVOT_SPEED;
                pwm_r = -PIVOT_SPEED;
            } else {
                pwm_l = -PIVOT_SPEED;
                pwm_r = PIVOT_SPEED;
            }
        } else {
            pwm_l = Base_Speed;
            pwm_r = Base_Speed;
        }

        Set_Motor_Outputs(pwm_l, pwm_r);
        PublishMotorLog(pwm_l, pwm_r);
        return;
    }

    lost_count = 0;

    switch (raw_state) {
        case 0x04: error =  0; break;
        case 0x0C: error =  1; break;
        case 0x08: error =  2; break;
        case 0x18: error =  3; break;
        case 0x10: error =  4; break;
        case 0x06: error = -1; break;
        case 0x02: error = -2; break;
        case 0x03: error = -3; break;
        case 0x01: error = -4; break;
        default:   error = last_error; break;
    }

    if (error > 0) {
        last_turn_direction = 1;
    } else if (error < 0) {
        last_turn_direction = -1;
    }

    float p_term = Kp * error;
    I_term += Ki * error;
    if (I_term > 200.0f) {
        I_term = 200.0f;
    } else if (I_term < -200.0f) {
        I_term = -200.0f;
    }
    float d_term = Kd * (error - last_error);
    last_error = error;

    int pid_value = (int)(p_term + I_term + d_term);
    int abs_error = (error >= 0) ? error : -error;
    int base_pwm = Base_Speed - (abs_error * 25);
    if (base_pwm < AUTO_MIN_BASE_SPEED) {
        base_pwm = AUTO_MIN_BASE_SPEED;
    }

    int pwm_l = base_pwm + pid_value;
    int pwm_r = base_pwm - pid_value;
    if (pwm_l > 999) pwm_l = 999;
    if (pwm_l < -999) pwm_l = -999;
    if (pwm_r > 999) pwm_r = 999;
    if (pwm_r < -999) pwm_r = -999;

    Set_Motor_Outputs(pwm_l, pwm_r);
    PublishMotorLog(pwm_l, pwm_r);
}

void Mode2_Obstacle_Update(uint8_t raw_state, uint8_t side_left, uint8_t side_right)
{
    int16_t newest_distance_cm_x10 = HCSR04_GetDistance_cm_x10();
    if (newest_distance_cm_x10 > 0) {
        last_distance_cm_x10 = newest_distance_cm_x10;
    } else if (newest_distance_cm_x10 < 0) {
        last_distance_cm_x10 = -1;
    }
    log_distance_cm_x10 = newest_distance_cm_x10;

    if (Base_Speed <= 0) {
        Set_Motor_Outputs(0, 0);
        PublishMotorLog(0, 0);
        return;
    }

    if (avoid_state == AVOID_NONE) {
        /* Trừ dần thời gian mù (nếu có) */
        if (avoid_cooldown_timer > 0) {
            avoid_cooldown_timer--;
        }

        if (++ping_counter >= FRONT_PING_DIV) {
            ping_counter = 0;
            HCSR04_RequestMeasurement();
        }

        /* CHỈ cho phép né vật cản nếu ĐÃ HẾT thời gian mù */
        if (avoid_cooldown_timer == 0 &&
            last_distance_cm_x10 > 0 &&
            last_distance_cm_x10 < OBSTACLE_DISTANCE_X10) {
            Set_Motor_Outputs(0, 0);
            PublishMotorLog(0, 0);
            avoid_state = AVOID_SCAN;
            avoid_timer = 0;
            return;
        }

        Run_Line_PID(raw_state, side_left, side_right);
        return;
    }

    switch (avoid_state) {
        case AVOID_SCAN:
            if (avoid_timer == 0) {
                Servo_SetAngle(SERVO_LEFT_DEG);
            } else if (avoid_timer == SCAN_LEFT_TRIGGER_TICK) {
                HCSR04_RequestMeasurement();
            } else if (avoid_timer == SCAN_LEFT_READ_TICK) {
                scan_distance_left_cm_x10 = HCSR04_GetDistance_cm_x10();
                Servo_SetAngle(SERVO_RIGHT_DEG);
            } else if (avoid_timer == SCAN_RIGHT_TRIGGER_TICK) {
                HCSR04_RequestMeasurement();
            } else if (avoid_timer == SCAN_RIGHT_READ_TICK) {
                scan_distance_right_cm_x10 = HCSR04_GetDistance_cm_x10();
                Servo_SetAngle(SERVO_CENTER_DEG);
            } else if (avoid_timer == SCAN_CENTER_SETTLE_TICK) {
                if (scan_distance_left_cm_x10 <= 0) {
                    avoid_turn_dir = 1;
                } else if (scan_distance_right_cm_x10 <= 0) {
                    avoid_turn_dir = -1;
                } else {
                    avoid_turn_dir = (scan_distance_right_cm_x10 > scan_distance_left_cm_x10) ? 1 : -1;
                }

                avoid_state = AVOID_PIVOT_OUT;
                avoid_timer = 0;
                break;
            }
            avoid_timer++;
            break;

        case AVOID_PIVOT_OUT: {
            int pwm_l = (avoid_turn_dir > 0) ?  AVOID_PIVOT_SPEED : -AVOID_PIVOT_SPEED;
            int pwm_r = -pwm_l;

            Set_Motor_Outputs(pwm_l, pwm_r);
            PublishMotorLog(pwm_l, pwm_r);

            if (++avoid_timer >= AVOID_PIVOT_OUT_CYCLES) {
                avoid_state = AVOID_WAIT1;
                avoid_timer = 0;
            }
            break;
        }

        case AVOID_WAIT1: {
            Set_Motor_Outputs(0, 0);
            PublishMotorLog(0, 0);

            if (++avoid_timer >= AVOID_WAIT_CYCLES) {
                avoid_state = AVOID_FORWARD_SIDE;
                avoid_timer = 0;
            }
            break;
        }

        case AVOID_FORWARD_SIDE:
            Set_Motor_Outputs(AVOID_SPEED, AVOID_SPEED);
            PublishMotorLog(AVOID_SPEED, AVOID_SPEED);

            if (++avoid_timer >= AVOID_FORWARD_SIDE_CYCLES) {
                avoid_state = AVOID_WAIT2;
                avoid_timer = 0;
            }
            break;

        case AVOID_WAIT2: {
            Set_Motor_Outputs(0, 0);
            PublishMotorLog(0, 0);

            if (++avoid_timer >= AVOID_WAIT_CYCLES) {
                avoid_state = AVOID_PIVOT_BACK;
                avoid_timer = 0;
            }
            break;
        }

        case AVOID_PIVOT_BACK: {
            int pwm_l = (avoid_turn_dir > 0) ? -AVOID_PIVOT_SPEED : AVOID_PIVOT_SPEED;
            int pwm_r = -pwm_l;

            Set_Motor_Outputs(pwm_l, pwm_r);
            PublishMotorLog(pwm_l, pwm_r);

            if (++avoid_timer >= AVOID_PIVOT_BACK_CYCLES) {
                avoid_state = AVOID_FORWARD_REACQUIRE;
                avoid_timer = 0;
            }
            break;
        }

        case AVOID_FORWARD_REACQUIRE: {
            int sensor_high_count = 0;

            Set_Motor_Outputs(AVOID_SPEED, AVOID_SPEED);
            PublishMotorLog(AVOID_SPEED, AVOID_SPEED);

            for (int i = 0; i < 5; i++) {
                if ((raw_state >> i) & 1U) {
                    sensor_high_count++;
                }
            }

            if (sensor_high_count >= 1 && sensor_high_count <= 3) {
                avoid_state = AVOID_NONE;
                avoid_timer = 0;
                line_detected = 1;
                error = 0;
                last_error = 0;
                I_term = 0.0f;

                /* KÍCH HOẠT THỜI GIAN MÙ VÀ XÓA RÁC DỮ LIỆU CŨ */
                avoid_cooldown_timer = AVOID_COOLDOWN_TICKS;
                last_distance_cm_x10 = -1;

            } else if (++avoid_timer >= AVOID_SAFETY_TIMEOUT) {
                avoid_state = AVOID_NONE;
                avoid_timer = 0;
                line_detected = 0;

                /* KÍCH HOẠT THỜI GIAN MÙ NẾU BỊ TIMEOUT */
                avoid_cooldown_timer = AVOID_COOLDOWN_TICKS;
                last_distance_cm_x10 = -1;
            }
            break;
        }

        default:
            avoid_state = AVOID_NONE;
            avoid_timer = 0;
            Set_Motor_Outputs(0, 0);
            PublishMotorLog(0, 0);
            break;
    }
}
