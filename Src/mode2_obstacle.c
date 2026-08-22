/**
 * @file mode2_obstacle.c
 * @brief Chế độ Bám line (PID) kết hợp Né vật cản (State Machine) và Xử lý ngã tư 90 độ.
 *
 * CÁC TÍNH NĂNG VÀ CẢI TIẾN CỐT LÕI:
 * 1. Bù trừ phần cứng (Hardware Compensation): Khắc phục motor lệch pha.
 * 2. PID Tuning: Tối ưu Kp, Kd để chống hiện tượng lắc lư (oscillating).
 * 3. Góc vuông (Cornering): Dùng ngắt EXTI & Leaky Counter chống nhiễu. Có cơ chế
 *    khóa quyền (Lock) để tránh xung đột (Race Condition) với hệ thống mất vạch (Lost-line).
 * 4. Né vật cản (Closed-loop): Cơ chế "Tìm và Bắt dính" (Seek & Snap) dùng cảm biến
 *    đóng vòng lặp điều khiển, triệt tiêu sai số vật lý do trượt bánh, pin yếu.
 */

#include "mode2_obstacle.h"
#include "hardware.h"

/* ==================================================================
 * 1. HỆ SỐ BÙ TRỪ MOTOR (MOTOR MISMATCH COMPENSATION)
 * ĐÃ CHUYỂN sang hardware.h (MOTOR_RIGHT_COMPENSATION_PCT) - dùng CHUNG
 * với Mode 1 (mode1.c) để xe có cùng 1 hành vi lệch-bù nhất quán ở mọi
 * mode, không định nghĩa lại riêng ở đây nữa. Xem chi tiết & lý do ở
 * comment tại chỗ định nghĩa trong hardware.h.
 * ================================================================== */

/* Tần số cập nhật Telemetry (Gửi dữ liệu lên máy tính) */
#define AUTO_TELE_DIV             5
static volatile int auto_tele_count = 0;
extern volatile int log_pwm_l;
extern volatile int log_pwm_r;
extern volatile int telemetry_ready;

/**
 * @brief Hàm bọc (Wrapper) xuất PWM ra động cơ.
 * Mọi lệnh chạy trong file này BẮT BUỘC phải gọi qua đây để tự động scale
 * bánh phải theo tỷ lệ MOTOR_RIGHT_COMPENSATION_PCT và ghi log.
 */
static void Set_Motors_Compensated(int pwm_l, int pwm_r)
{
    int compensated_pwm_r = (pwm_r * MOTOR_RIGHT_COMPENSATION_PCT) / 100;

    Set_Motor_Outputs(pwm_l, compensated_pwm_r);

    log_pwm_l = pwm_l;
    log_pwm_r = compensated_pwm_r;
    if (++auto_tele_count >= AUTO_TELE_DIV) {
        auto_tele_count = 0;
        telemetry_ready = 1;
    }
}

/* ==================================================================
 * 2. THÔNG SỐ PID BÁM LINE
 * ================================================================== */
static float Kp = 40.0f;
static float Ki = 0.0f;
static float Kd = 120.0f;

#define AUTO_MIN_BASE_SPEED      350
#define AUTO_MAX_BASE_SPEED      600
#define DEFAULT_BASE_SPEED       350

#define MAX_LOST_CYCLES          15      /* Ngưỡng timeout 150ms để nhận diện mất line */
#define PIVOT_SPEED              350     /* PWM xoay tại chỗ khi tìm lại line bị mất */

/* ==================================================================
 * 3. THÔNG SỐ NÉ VẬT CẢN (OBSTACLE AVOIDANCE)
 * ================================================================== */
#define OBSTACLE_DISTANCE_X10    180     /* Ngưỡng kích hoạt né: 18cm */
#define AVOID_SAFETY_TIMEOUT     400     /* Lưới an toàn 4s: Ngắt động cơ nếu chạy mãi không thấy vạch */

#define AVOID_PIVOT_SPEED         700    /* PWM xoay tại chỗ khi lách ra/quặt vào */
#define AVOID_ALIGN_SPEED         800    /* MỚI: PWM bơm mạnh hơn để thắng sức ỳ lúc nắn thẳng, chống "đì" */
#define AVOID_SPEED               400    /* PWM tiến thẳng khi né */

#define AVOID_PIVOT_OUT_CYCLES    25     /* Thời gian lách mũi xe ra ngoài (250ms) */
#define AVOID_FORWARD_SIDE_CYCLES 200    /* Thời gian tiến song song với vật cản (2s) */
#define AVOID_PIVOT_BACK_CYCLES   35     /* Thời gian quặt chéo mũi xe hướng về lại line (350ms) */
#define AVOID_REACQUIRE_MIN_TICKS 15     /* 150ms - đi thẳng tối thiểu ngần này TRƯỚC KHI cho phép chuyển sang ALIGN_LINE */
#define AVOID_WAIT_CYCLES         100    /* Thời gian dừng tĩnh (1000ms) dập tắt quán tính giữa các pha */

/* ==================================================================
 * 4. THÔNG SỐ BẮT GÓC VUÔNG 90 ĐỘ (CORNERING)
 * ================================================================== */
/* Bộ lọc nhiễu (Leaky Counter): Yêu cầu tín hiệu mắt biên phải chớp đủ 3 nhịp (~30ms)
 * mới xác nhận là góc vuông, loại bỏ báo động giả do xe xóc nảy. */
#define CORNER_CONFIRM_TICKS       3

/* TIMING CHỜ RẼ (ARMED -> TURNING):
 * Sau khi mắt biên báo động, xe tiến thẳng vào ngã tư.
 * - Chờ tối thiểu 5 ticks (50ms) mới cho phép bẻ góc.
 * - Nếu qua 20 ticks (200ms) mà mắt giữa không chốt đủ 3/5, ÉP BẺ GÓC LUÔN
 *   (xem điều kiện "wide_line || corner_timer >= CORNER_MAX_ADVANCE_TICKS"
 *   bên dưới) - đảm bảo xe LUÔN quay đúng hạn dù mid-array không bao giờ
 *   xác nhận (vd góc vuông thật, không phải giao lộ chữ thập, nên sau khi
 *   qua khỏi vạch ngang thì mid-array chỉ đọc 0 chứ không có gì để "chốt"). */
#define CORNER_MIN_ADVANCE_TICKS   5
#define CORNER_MAX_ADVANCE_TICKS   20

/* LƯU Ý VỀ CORNER_ARM_CANCEL_TICKS: hằng số này VỀ MẶT TOÁN HỌC không thể
 * bao giờ có tác dụng ở cấu hình hiện tại. Điều kiện ép quay ngay phía
 * trên đã return khi corner_timer >= CORNER_MAX_ADVANCE_TICKS (20); nhánh
 * "hủy ARM" bên dưới chỉ chạy được khi corner_timer > CORNER_ARM_CANCEL_TICKS
 * MÀ VẪN CHƯA thoả điều kiện ép quay - với CORNER_ARM_CANCEL_TICKS <=
 * CORNER_MAX_ADVANCE_TICKS như hiện tại (20 <= 20), thời điểm đó không
 * bao giờ tồn tại: code luôn return ở nhánh ép-quay trước khi kịp tới
 * đây. Đây KHÔNG phải lỗi mới, bản gốc trước đó (60 <= vô hạn vì lúc đó
 * MAX_ADVANCE cũng luôn <= CANCEL) đã có cùng vấn đề, chỉ là ẩn hơn.
 * Nếu bạn thực sự muốn có một lưới "hủy báo động giả" tách biệt với "ép
 * quay sau timeout", 2 khái niệm này cần logic riêng (vd phân biệt bằng
 * sensor_high_count: quay nếu mid-array đã về 0 - tức đã đi qua ngã tư
 * thật -, hủy nếu mid-array vẫn đọc y hệt lúc bám line bình thường - tức
 * nghi ARM giả). Hằng số vẫn để lại đây làm tài liệu ý định ban đầu,
 * không xoá để tránh mất ngữ cảnh, nhưng bản thân nó hiện là dead code. */
#define CORNER_ARM_CANCEL_TICKS    20

#define CORNER_TURN_TICKS         60    /* Thời gian tối đa cho 1 cú rẽ 90 độ (~600ms) */
#define CORNER_PIVOT_SPEED        750   /* PWM xoay tại chỗ góc vuông (Đủ mạnh thắng ma sát tĩnh) */

/* ==================================================================
 * 5. THÔNG SỐ MÙ SIÊU ÂM (COOLDOWN)
 * Ngăn lỗi xe vừa lách xong, đuôi xe chĩa vào vật cản cũ khiến siêu âm nhận nhầm
 * và kích hoạt né lần 2 ngay lập tức.
 * ================================================================== */
#define AVOID_COOLDOWN_TICKS      150    /* Điếc siêu âm trong 1.5 giây sau khi bám lại line */
static volatile int avoid_cooldown_timer = 0;

/* Các thông số quét cảm biến Siêu âm + Servo */
#define SERVO_CENTER_DEG          90
#define SERVO_LEFT_DEG            170
#define SERVO_RIGHT_DEG           10

#define SCAN_SETTLE_TICKS         100
#define SCAN_HCSR04_WAIT_TICKS    15
#define SCAN_LEFT_TRIGGER_TICK   (SCAN_SETTLE_TICKS)
#define SCAN_LEFT_READ_TICK      (SCAN_LEFT_TRIGGER_TICK + SCAN_HCSR04_WAIT_TICKS)
#define SCAN_RIGHT_TRIGGER_TICK  (SCAN_LEFT_READ_TICK + SCAN_SETTLE_TICKS)
#define SCAN_RIGHT_READ_TICK     (SCAN_RIGHT_TRIGGER_TICK + SCAN_HCSR04_WAIT_TICKS)
#define SCAN_CENTER_SETTLE_TICK  (SCAN_RIGHT_READ_TICK + SCAN_SETTLE_TICKS)

#define FRONT_PING_DIV            4      /* Chia tần số ping siêu âm */
#define AIRBORNE_CONFIRM_TICKS    3      /* Lọc nhiễu: Mất line hoàn toàn 30ms mới xác nhận xe bị nhấc lên */

/* Trạng thái xử lý ngã tư */
typedef enum {
    CORNER_NONE = 0,
    CORNER_ARMED,        /* Trạng thái CHỜ: Mắt biên đã nhận, xe đang lao thẳng vào tâm ngã tư */
    CORNER_TURNING       /* Trạng thái BẺ: Đang xoay xe 90 độ */
} CornerState_t;

static volatile CornerState_t corner_state = CORNER_NONE;
static volatile int corner_dir = 0;
static volatile int corner_timer = 0;
static volatile int corner_confirm_count = 0;
static volatile int corner_pending_dir = 0;
static volatile int airborne_count = 0;

extern volatile int error;
extern volatile int last_error;
extern volatile int log_distance_cm_x10;

/* Hàm lấy sự kiện ngắt cạnh từ EXTI (Bắt các chớp tín hiệu siêu ngắn của mắt biên) */
extern uint8_t Side_EdgeEvent_TakeAndClear(int8_t *out_dir);

static volatile float I_term = 0.0f;
static volatile int lost_count = 0;
static volatile int line_detected = 0;
static volatile int last_turn_direction = 0;
static volatile int Base_Speed = DEFAULT_BASE_SPEED;

/* Lọc nhiễu khi tái bám line (cần 2 nhịp liên tiếp) */
static volatile int reacquire_confirm_count = 0;

/* State Machine của hệ thống Né vật cản */
typedef enum {
    AVOID_NONE = 0,
    AVOID_SCAN,                /* Quét trái/phải chọn hướng né */
    AVOID_PIVOT_OUT,           /* Xoay mũi xe ra ngoài */
    AVOID_WAIT1,               /* Dừng tĩnh */
    AVOID_FORWARD_SIDE,        /* Tiến chéo qua vật cản */
    AVOID_WAIT2,               /* Dừng tĩnh */
    AVOID_PIVOT_BACK,          /* Quặt chéo mũi xe hướng về line */
    AVOID_WAIT3,               /* Dừng tĩnh - MỚI: tách rõ ranh giới giữa "vừa xoay xong" và "bắt đầu đi về", dễ quan sát bằng mắt khi test cầm tay */
    AVOID_FORWARD_REACQUIRE,   /* Chạy thẳng mù tìm line (Seek) */
    AVOID_ALIGN_LINE,          /* Chạm vạch -> Xoay chỉnh đầu xe thẳng với line (Snap) */
    AVOID_WAIT4                /* Dừng tĩnh - MỚI: tách rõ ranh giới giữa "vừa chỉnh thẳng xong" và "trả về PID bình thường" */
} AvoidState_t;

static volatile AvoidState_t avoid_state = AVOID_NONE;
static volatile int avoid_timer = 0;
static volatile int avoid_turn_dir = 1;
/* Hướng pivot của AVOID_ALIGN_LINE - CHỐT MỘT LẦN ngay lúc chuyển từ
 * AVOID_FORWARD_REACQUIRE sang AVOID_ALIGN_LINE (xem đoạn code ở đó), rồi
 * dùng cố định suốt cú pivot. KHÔNG đọc lại side_left/side_right mỗi tick
 * trong lúc đang pivot - nếu làm vậy, mắt biên chớp tắt giữa lúc xoay có
 * thể làm hướng xoay bị đảo qua đảo lại, xoay giật cục thay vì dứt khoát
 * một chiều tới khi xong (giống cách CORNER_TURNING chốt corner_dir một
 * lần lúc ARM, không tính lại mỗi tick). */
static volatile int align_dir = 0;
static int ping_counter = 0;
static int16_t last_distance_cm_x10 = -1;
static int16_t scan_distance_left_cm_x10 = -1;
static int16_t scan_distance_right_cm_x10 = -1;

void Mode2_Obstacle_SetSpeedPercent(uint8_t speed_pct)
{
    if (speed_pct > 100U) speed_pct = 100U;
    if (speed_pct == 0U) { Base_Speed = 0; return; }
    Base_Speed = AUTO_MIN_BASE_SPEED + ((int)speed_pct * (AUTO_MAX_BASE_SPEED - AUTO_MIN_BASE_SPEED)) / 100;
}

void Mode2_Obstacle_Init(void)
{
    line_detected = 0; I_term = 0.0f; error = 0; last_error = 0; lost_count = 0;
    last_turn_direction = 0; avoid_state = AVOID_NONE; avoid_timer = 0;
    avoid_turn_dir = 1; align_dir = 0; avoid_cooldown_timer = 0; reacquire_confirm_count = 0;
    ping_counter = 0; auto_tele_count = 0; airborne_count = 0;
    corner_state = CORNER_NONE; corner_dir = 0; corner_timer = 0;
    corner_confirm_count = 0; corner_pending_dir = 0;
    last_distance_cm_x10 = -1; scan_distance_left_cm_x10 = -1; scan_distance_right_cm_x10 = -1;
    log_distance_cm_x10 = HCSR04_GetDistance_cm_x10();
    Servo_SetAngle(SERVO_CENTER_DEG);
    Set_Motors_Compensated(0, 0);
    (void)Side_EdgeEvent_TakeAndClear(NULL); /* Dọn rác bộ nhớ ngắt EXTI */
}

static void Run_Line_PID(uint8_t raw_state, uint8_t side_left, uint8_t side_right)
{
    int sensor_high_count = 0;

    /* Xác nhận trạng thái xe bị nhấc lên không (Airborne) */
    if (raw_state == 0U && side_left == 0U && side_right == 0U) {
        if (++airborne_count >= AIRBORNE_CONFIRM_TICKS) {
            Set_Motors_Compensated(0, 0);
            line_detected = 0; error = 0; last_error = 0; I_term = 0.0f;
            lost_count = 0; last_turn_direction = 0;
            return;
        }
    } else {
        airborne_count = 0;
    }

    for (int i = 0; i < 5; i++) {
        if ((raw_state >> i) & 1U) sensor_high_count++;
    }

    /* ---- TẦNG 1: THỰC THI BẺ GÓC VUÔNG ---- */
    if (corner_state == CORNER_TURNING) {
        int pwm_l = (corner_dir > 0) ? CORNER_PIVOT_SPEED : -CORNER_PIVOT_SPEED;
        int pwm_r = -pwm_l;

        Set_Motors_Compensated(pwm_l, pwm_r);

        /* Kết thúc bẻ lái khi cụm mắt giữa lọt vào đường line */
        if (sensor_high_count >= 1 && sensor_high_count <= 3) {
            corner_state = CORNER_NONE; corner_timer = 0; error = 0;
            last_error = 0; I_term = 0.0f; lost_count = 0;
            /* Xả sạch mọi cạnh EXTI đã tích luỹ TRONG LÚC đang quay (rung
             * lắc lúc pivot rất dễ làm mắt biên chớp qua chớp lại) - nếu
             * không xả, lần chạy Tầng 3 kế tiếp có thể đọc phải dữ liệu
             * "cạnh" cũ không còn liên quan, gây ARM giả ngay sau khi vừa
             * quay xong. */
            (void)Side_EdgeEvent_TakeAndClear(NULL);
        } else if (++corner_timer >= CORNER_TURN_TICKS) {
            corner_state = CORNER_NONE; corner_timer = 0;
            (void)Side_EdgeEvent_TakeAndClear(NULL);
        }
        return;
    }

    /* ---- TẦNG 2: GÓC VUÔNG CHỜ RẼ (ARMED) ----
     * Đây là khu vực "Race Condition Fix". Khi đã ARMED, xe phải bị khóa (Lock)
     * vào lệnh đi thẳng. Tuyệt đối không thả quyền điều khiển xuống tầng PID
     * hay Lost-line bên dưới để tránh xe tự phanh lại sai logic. */
    if (corner_state == CORNER_ARMED) {
        corner_timer++;

        /* Nếu >=3 mắt giữa cùng nhận vạch, chắc chắn là vạch ngang ngã tư */
        int wide_line = (sensor_high_count >= 3);

        if (corner_timer >= CORNER_MIN_ADVANCE_TICKS &&
            (wide_line || corner_timer >= CORNER_MAX_ADVANCE_TICKS)) {
            corner_state = CORNER_TURNING;
            corner_timer = 0;
            return;
        }

        if (corner_timer > CORNER_ARM_CANCEL_TICKS) {
            /* LƯU Ý: nhánh này hiện là dead code - xem giải thích chi
             * tiết ở định nghĩa CORNER_ARM_CANCEL_TICKS phía đầu file.
             * Giữ lại để không đổi hành vi ngoài ý muốn; không xoá vội. */
            corner_state = CORNER_NONE;
            corner_timer = 0;
            (void)Side_EdgeEvent_TakeAndClear(NULL);
        } else {
            /* TƯỚC QUYỀN ĐIỀU KHIỂN: Ép chạy thẳng tiến vào ngã tư và return ngay! */
            Set_Motors_Compensated(Base_Speed, Base_Speed);
            return;
        }
    }

    /* ---- TẦNG 3: BẮT TÍN HIỆU GÓC VUÔNG (TỪ EXTI HOẶC GPIO MẮT BIÊN) ---- */
    {
        int8_t edge_dir = 0;
        uint8_t side_edge_happened = Side_EdgeEvent_TakeAndClear(&edge_dir);

        if (corner_state == CORNER_NONE && line_detected &&
            (side_left != side_right || side_edge_happened)) {

            /* Tăng nhanh (+2) bộ đếm leaky counter khi có tín hiệu */
            if (corner_confirm_count < CORNER_CONFIRM_TICKS) corner_confirm_count += 2;

            if (side_edge_happened && edge_dir != 0) corner_pending_dir = edge_dir;
            else if (side_left != side_right) corner_pending_dir = side_right ? 1 : -1;

            if (corner_confirm_count >= CORNER_CONFIRM_TICKS) {
                corner_state = CORNER_ARMED;
                corner_dir = corner_pending_dir;
                corner_timer = 0;
                corner_confirm_count = 0;
            }
        } else if (corner_confirm_count > 0) {
            /* Giảm chậm (-1) nếu tín hiệu bị mất (tự triệt tiêu nhiễu ảo) */
            corner_confirm_count--;
        }
    }

    if (!line_detected) {
        if (sensor_high_count >= 1 && sensor_high_count <= 3) line_detected = 1;
        else { Set_Motors_Compensated(0, 0); return; }
    }

    /* ---- TẦNG 4: XỬ LÝ MẤT VẠCH (LOST LINE) ---- */
    if (sensor_high_count == 0 || sensor_high_count == 5) {
        int pwm_l, pwm_r;
        lost_count++;

        if (lost_count > MAX_LOST_CYCLES) {
            Set_Motors_Compensated(0, 0);
            error = 0; last_error = 0; I_term = 0.0f; line_detected = 0;
            lost_count = 0; last_turn_direction = 0;
            return;
        }

        /* Quét tìm lại line theo hướng rẽ cuối cùng hoặc mắt biên */
        if (sensor_high_count == 0) {
            if (side_right && !side_left) { pwm_l = PIVOT_SPEED; pwm_r = -PIVOT_SPEED; }
            else if (side_left && !side_right) { pwm_l = -PIVOT_SPEED; pwm_r = PIVOT_SPEED; }
            else if (last_turn_direction >= 0) { pwm_l = PIVOT_SPEED; pwm_r = -PIVOT_SPEED; }
            else { pwm_l = -PIVOT_SPEED; pwm_r = PIVOT_SPEED; }
        } else {
            pwm_l = Base_Speed; pwm_r = Base_Speed;
        }

        Set_Motors_Compensated(pwm_l, pwm_r);
        return;
    }

    lost_count = 0;

    /* ---- TẦNG 5: TÍNH TOÁN PID CHẠY THẲNG ---- */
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

    if (error > 0) last_turn_direction = 1;
    else if (error < 0) last_turn_direction = -1;

    float p_term = Kp * error;
    I_term += Ki * error;
    if (I_term > 200.0f) I_term = 200.0f;
    else if (I_term < -200.0f) I_term = -200.0f;

    float d_term = Kd * (error - last_error);
    last_error = error;

    int pid_value = (int)(p_term + I_term + d_term);
    int abs_error = (error >= 0) ? error : -error;

    /* Giảm tốc độ nền (Base Speed) khi gặp cua lệch gắt */
    int base_pwm = Base_Speed - (abs_error * 25);
    if (base_pwm < AUTO_MIN_BASE_SPEED) base_pwm = AUTO_MIN_BASE_SPEED;

    int pwm_l = base_pwm + pid_value;
    int pwm_r = base_pwm - pid_value;

    if (pwm_l > 999)  { pwm_l = 999; }
    if (pwm_l < -999) { pwm_l = -999; }
    if (pwm_r > 999)  { pwm_r = 999; }
    if (pwm_r < -999) { pwm_r = -999; }

    Set_Motors_Compensated(pwm_l, pwm_r);
}

void Mode2_Obstacle_Update(uint8_t raw_state, uint8_t side_left, uint8_t side_right)
{
    /* GHI CHÚ (đã THỬ rồi BỎ): từng có 1 khối kiểm tra "xe bị nhấc lên"
     * ở đây, áp dụng cho toàn bộ chuỗi né - đã BỎ vì sai giả định. Trong
     * lúc AVOID_PIVOT_OUT/FORWARD_SIDE/..., xe CỐ TÌNH rời khỏi vạch để
     * đi vòng qua vật cản, nên cả 7 cảm biến đọc 0 liên tục hàng trăm ms
     * là HOÀN TOÀN BÌNH THƯỜNG - không thể phân biệt với việc bị cầm lên
     * thật sự chỉ bằng dữ liệu cảm biến dò line (2 tình huống cho tín
     * hiệu giống hệt nhau). Áp cùng 1 luật với Run_Line_PID (nơi mất tín
     * hiệu liên tục MỚI thực sự bất thường) khiến chuỗi né bị hủy ngay
     * sau bước xoay đầu tiên - đã xác nhận qua test thực tế. Nếu sau này
     * muốn có bảo vệ "phát hiện bị nhấc lên" trong lúc đang né, cần một
     * nguồn tín hiệu khác (vd cảm biến gia tốc/IMU), không thể dùng mảng
     * IR dò line cho việc này. */
    int16_t newest_distance_cm_x10 = HCSR04_GetDistance_cm_x10();
    if (newest_distance_cm_x10 > 0) last_distance_cm_x10 = newest_distance_cm_x10;
    else if (newest_distance_cm_x10 < 0) last_distance_cm_x10 = -1;

    log_distance_cm_x10 = newest_distance_cm_x10;

    if (Base_Speed <= 0) {
        Set_Motors_Compensated(0, 0);
        return;
    }

    if (avoid_state == AVOID_NONE) {
        /* Xả thời gian điếc (Cooldown) của siêu âm */
        if (avoid_cooldown_timer > 0) avoid_cooldown_timer--;

        if (++ping_counter >= FRONT_PING_DIV) {
            ping_counter = 0;
            HCSR04_RequestMeasurement();
        }

        /* Chốt kích hoạt né: Chỉ né khi đã HẾT thời gian mù và vật cản vào vùng kích hoạt */
        if (avoid_cooldown_timer == 0 &&
            last_distance_cm_x10 > 0 &&
            last_distance_cm_x10 < OBSTACLE_DISTANCE_X10) {
            Set_Motors_Compensated(0, 0);
            avoid_state = AVOID_SCAN;
            avoid_timer = 0;
            return;
        }

        Run_Line_PID(raw_state, side_left, side_right);
        return;
    }

    /* STATE MACHINE NÉ VẬT CẢN (OBSTACLE AVOIDANCE) */
    switch (avoid_state) {
        case AVOID_SCAN:
            /* Quét Servo tìm khoảng trống rộng hơn để định hướng né */
            if (avoid_timer == 0) Servo_SetAngle(SERVO_LEFT_DEG);
            else if (avoid_timer == SCAN_LEFT_TRIGGER_TICK) HCSR04_RequestMeasurement();
            else if (avoid_timer == SCAN_LEFT_READ_TICK) {
                scan_distance_left_cm_x10 = HCSR04_GetDistance_cm_x10();
                Servo_SetAngle(SERVO_RIGHT_DEG);
            } else if (avoid_timer == SCAN_RIGHT_TRIGGER_TICK) HCSR04_RequestMeasurement();
            else if (avoid_timer == SCAN_RIGHT_READ_TICK) {
                scan_distance_right_cm_x10 = HCSR04_GetDistance_cm_x10();
                Servo_SetAngle(SERVO_CENTER_DEG);
            } else if (avoid_timer == SCAN_CENTER_SETTLE_TICK) {
                if (scan_distance_left_cm_x10 <= 0) avoid_turn_dir = 1;
                else if (scan_distance_right_cm_x10 <= 0) avoid_turn_dir = -1;
                else avoid_turn_dir = (scan_distance_right_cm_x10 > scan_distance_left_cm_x10) ? 1 : -1;

                avoid_state = AVOID_PIVOT_OUT;
                avoid_timer = 0;
                break;
            }
            avoid_timer++;
            break;

        case AVOID_PIVOT_OUT: {
            /* Mở mũi xe lách ra ngoài */
            int pwm_l = (avoid_turn_dir > 0) ?  AVOID_PIVOT_SPEED : -AVOID_PIVOT_SPEED;
            Set_Motors_Compensated(pwm_l, -pwm_l);
            if (++avoid_timer >= AVOID_PIVOT_OUT_CYCLES) { avoid_state = AVOID_WAIT1; avoid_timer = 0; }
            break;
        }

        case AVOID_WAIT1:
            Set_Motors_Compensated(0, 0);
            if (++avoid_timer >= AVOID_WAIT_CYCLES) { avoid_state = AVOID_FORWARD_SIDE; avoid_timer = 0; }
            break;

        case AVOID_FORWARD_SIDE:
            /* Lao thẳng tiến song song với vật cản */
            Set_Motors_Compensated(AVOID_SPEED, AVOID_SPEED);
            if (++avoid_timer >= AVOID_FORWARD_SIDE_CYCLES) { avoid_state = AVOID_WAIT2; avoid_timer = 0; }
            break;

        case AVOID_WAIT2:
            Set_Motors_Compensated(0, 0);
            if (++avoid_timer >= AVOID_WAIT_CYCLES) { avoid_state = AVOID_PIVOT_BACK; avoid_timer = 0; }
            break;

        case AVOID_PIVOT_BACK: {
            /* Quặt mũi xe hướng trở lại vạch đen */
            int pwm_l = (avoid_turn_dir > 0) ? -AVOID_PIVOT_SPEED : AVOID_PIVOT_SPEED;
            Set_Motors_Compensated(pwm_l, -pwm_l);
            if (++avoid_timer >= AVOID_PIVOT_BACK_CYCLES) {
                avoid_state = AVOID_WAIT3;   /* MỚI: dừng hẳn trước khi đi về, thay vì nhảy thẳng */
                avoid_timer = 0;
            }
            break;
        }

        case AVOID_WAIT3:
            /* Dừng tĩnh sau khi quặt về, TRƯỚC khi bắt đầu tiến (Seek).
             * Ranh giới rõ ràng để quan sát: nếu xe còn xoay ở đây thay vì
             * đứng yên hẳn, nghĩa là avoid_state chưa thực sự chuyển - hữu
             * ích khi test cầm tay để phân biệt "xoay" và "đi về" là 2 pha
             * tách biệt, không lẫn vào nhau. */
            Set_Motors_Compensated(0, 0);
            if (++avoid_timer >= AVOID_WAIT_CYCLES) {
                avoid_state = AVOID_FORWARD_REACQUIRE;
                avoid_timer = 0;
                reacquire_confirm_count = 0; /* Reset bộ đếm nhiễu */
            }
            break;

        case AVOID_FORWARD_REACQUIRE: {
            /* KỊCH BẢN SEEK (TÌM VẠCH): Chạy thẳng mượt hướng chéo về phía
             * line. Không dùng thời gian cố định, mà chạy tới khi nào
             * mid-array (5 mắt giữa) thực sự chạm vạch.
             *
             * SỬA LẦN 2 (đã bỏ - gây giật cục): từng thêm bẻ lái nhẹ mỗi
             * tick dựa theo side_left/side_right (AVOID_REACQUIRE_STEER_
             * BIAS) để phản ứng sớm hơn. Nhưng mắt biên ở rìa vạch rất dễ
             * chớp tắt qua lại giữa các tick 10ms liên tiếp lúc xe đang di
             * chuyển - PWM vì vậy nhảy qua lại giữa "thẳng" và "lệch" liên
             * tục, nhìn giống giật cục/rung nhẹ chứ không phải một cú bẻ
             * mượt (xác nhận qua test thực tế).
             * SỬA: bỏ hẳn phản ứng vi mô đó. Quay lại đi THẲNG MƯỢT trong
             * suốt pha seek. Chỉ khi mid-array (5 mắt giữa) THỰC SỰ chạm
             * vạch (sensor_high_count>=1) - tín hiệu đáng tin hơn hẳn mắt
             * biên vì đó chính là vạch cần bám, không phải suy đoán - mới
             * chốt chuyển sang pivot dứt khoát tại chỗ (AVOID_ALIGN_LINE),
             * giống hệt tinh thần CORNER_TURNING: quyết định hướng MỘT LẦN
             * lúc bắt đầu pivot (xem align_dir bên dưới), không tính lại
             * mỗi tick giữa chừng - tránh hướng xoay bị đảo qua đảo lại
             * nếu mắt biên chớp tắt trong lúc đang xoay. */
            int sensor_high_count = 0;
            Set_Motors_Compensated(AVOID_SPEED, AVOID_SPEED);

            for (int i = 0; i < 5; i++) {
                if ((raw_state >> i) & 1U) sensor_high_count++;
            }

            /* Chỉ dùng mid-array làm tín hiệu chốt - KHÔNG còn OR với
             * side_left/side_right (mắt biên chỉ còn vai trò quyết định
             * HƯỚNG pivot lúc chốt, xem bên dưới, không còn quyết định
             * THỜI ĐIỂM chốt vì dễ chớp tắt gây chốt sớm/nhiễu). */
            if (sensor_high_count >= 1) {
                if (++reacquire_confirm_count >= 2 &&
                    avoid_timer >= AVOID_REACQUIRE_MIN_TICKS) {
                    /* Chốt hướng pivot NGAY TẠI ĐÂY, một lần duy nhất, dựa
                     * trên mắt biên tại đúng thời điểm này - xem
                     * AVOID_ALIGN_LINE để biết align_dir được dùng thế nào
                     * trong suốt cú pivot (không đọc lại side sensor mỗi
                     * tick nữa). */
                    if (side_right && !side_left) {
                        align_dir = -1;   /* mắt phải chạm trước = chúc quá đà sang phải -> xoay ra xa, về trái */
                    } else if (side_left && !side_right) {
                        align_dir = 1;    /* mắt trái chạm trước -> xoay ra xa, về phải */
                    } else {
                        /* Dự phòng: cả 2 mắt biên không cho tín hiệu rõ lúc
                         * chốt - dùng lại avoid_turn_dir như phương án cũ. */
                        align_dir = (avoid_turn_dir > 0) ? -1 : 1;
                    }

                    avoid_state = AVOID_ALIGN_LINE;
                    avoid_timer = 0;
                    reacquire_confirm_count = 0;
                }
            } else {
                reacquire_confirm_count = 0;
            }

            /* Lưới an toàn nếu xe chạy lố bay ra khỏi bàn */
            if (++avoid_timer >= AVOID_SAFETY_TIMEOUT) {
                avoid_state = AVOID_NONE; avoid_timer = 0; line_detected = 0;
                avoid_cooldown_timer = AVOID_COOLDOWN_TICKS; last_distance_cm_x10 = -1;
            }
            break;
        }

        case AVOID_ALIGN_LINE: {
            int pwm_l = (align_dir > 0) ? AVOID_ALIGN_SPEED : -AVOID_ALIGN_SPEED;
            Set_Motors_Compensated(pwm_l, -pwm_l);

            /* Dừng xoay khi chính xác mắt giữa (0x04) ngậm được vạch đen */
            if ((raw_state & 0x04) || ++avoid_timer >= AVOID_SAFETY_TIMEOUT) {
                avoid_state = AVOID_WAIT4;   /* MỚI: dừng hẳn trước khi trả về PID */
                avoid_timer = 0;
                line_detected = 1;
                error = 0;
                last_error = 0;
                I_term = 0.0f;

                /* ĐẶT THỜI GIAN MÙ SIÊU ÂM ĐỂ BỎ QUA ĐUÔI VẬT CẢN */
                avoid_cooldown_timer = AVOID_COOLDOWN_TICKS;
                last_distance_cm_x10 = -1;
            }
            break;
        }

        case AVOID_WAIT4:
            /* Dừng tĩnh sau khi chỉnh thẳng xong, TRƯỚC khi trả quyền lại
             * cho Run_Line_PID bình thường - cùng lý do với AVOID_WAIT3,
             * giúp phân biệt rõ "vừa xoay chỉnh xong" và "bắt đầu bám line
             * lại" khi quan sát bằng mắt. */
            Set_Motors_Compensated(0, 0);
            if (++avoid_timer >= AVOID_WAIT_CYCLES) {
                avoid_state = AVOID_NONE;
                avoid_timer = 0;
            }
            break;

        default:
            avoid_state = AVOID_NONE; avoid_timer = 0;
            Set_Motors_Compensated(0, 0);
            break;
    }
}
