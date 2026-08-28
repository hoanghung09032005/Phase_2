/**
 * @file mode3_follow.c
 * @brief Mode 3: Bam vat the - LOCK (quet tho toan dai) + TRACK (quet min,
 *        cua so hep, tu re-center)
 *
 * KIEN TRUC
 * ---------
 *  LOCK  : quet TOAN DAI 30->150 do, buoc LOCK_SCAN_STEP_DEG (tho hon
 *          TRACK vi chi can tim so bo huong vat, khong can chinh xac).
 *          Dung khi moi vao mode hoac sau khi mat dau vat qua lau.
 *
 *  TRACK : quet 1 CUA SO HEP quanh track_center_angle, buoc
 *          TRACK_WINDOW_STEP_DEG (min hon, de bam chinh xac). Moi vong
 *          xong RE-CENTER cua so ngay tai goc vua tim duoc, khong giu co
 *          dinh - tranh bi "dinh" khi vat troi tu tu.
 *          Mat vat lien tiep TRACK_LOST_LIMIT vong -> tu quay ve LOCK.
 *
 * DIEU KHIEN DONG CO (Update_Follow_Motor) - 4 UU TIEN THEO THU TU, khong
 * bao gio 2 hanh dong cung luc:
 *   1. Khoang cach trong vung [STOP_NEAR, STOP_FAR] -> DUNG HAN, bat ke
 *      dang lech goc bao nhieu (vat chi can nam tren cung 1 vong tron
 *      ban kinh quanh cam bien).
 *   2. Con lech goc va CHUA dung luot nhich cua vong quet nay -> xoay
 *      tai cho 1 CU (CORRECT_PIVOT -> WAIT), THOI LUONG TY LE THEO SO
 *      BUOC LECH (lech nhieu buoc thi nhich lau hon, co tran MAX).
 *   3. Da dung het luot nhich ma VAN CON lech -> DUNG IM CHO (khong
 *      tien/lui) - tranh xe di CHEO sai huong. Cho vong quet moi mang ve
 *      error tuoi roi moi nhich tiep.
 *   4. Da THANG HUONG that su (eff_error == 0) -> TIEN/LUI THANG.
 * 2 banh LUON nhan PWM cung do lon (chi khac dau khi xoay) - tranh cong
 * don turn+forward ra 1 gia tri qua nho o 1 ben gay "1 banh quay 1 banh
 * khong" lam xe tu xoay ngoai y muon.
 *
 * KHOA QUET LUC DANG XOAY (xem Update_Ultrasonic): switch quet CHI duoc
 * chay khi correct_state == CORRECT_NONE (dang dung im hoac dang di
 * thang). Trong luc CORRECT_PIVOT/CORRECT_WAIT, khong Servo_SetAngle/
 * HCSR04_RequestMeasurement moi nao duoc phat - loai bo nguyen nhan sieu
 * am doc sai do rung than xe/servo tro giua luc chassis dang quay.
 *
 * DANH DOI: moi vong quet chi sinh dung 1 lan nhich (khong bypass lien
 * tuc) -> phan ung voi goc lech lon can vai vong quet de hoi tu, cham
 * hon ly thuyet nhung DOI LAI dam bao KHONG BAO GIO xoay lien tuc khong
 * dung va KHONG BAO GIO doc sieu am trong luc dang xoay. Uu tien dung
 * huong/nhan vat truoc, toc do la thu yeu.
 */

#include "mode3_follow.h"
#include "mode2_internal.h"
#include "hardware.h"


/* ================================================================
 * SERVO
 * ================================================================ */

#define SERVO_TRACK_MIN_DEG       30
#define SERVO_TRACK_MAX_DEG       150
#define SERVO_TRACK_CENTER_DEG    90


/* ================================================================
 * LOCK - quet tho toan dai, chi de TIM so bo huong vat
 *
 * [SUA] Buoc quet rieng cho LOCK, TACH KHOI TRACK_WINDOW_STEP_DEG. Vat
 * be rong ~10cm nen khong can quet day 15 do (9 diem) nhu truoc - 20 do
 * (7 diem: 30,50,70,90,110,130,150) giam ~22% thoi gian LOCK ma van du
 * dac de khong lot vat qua sau nay TRACK se tu re-center chinh xac lai.
 * Neu thuc te van bi bo sot vat hep, giam LOCK_SCAN_STEP_DEG xuong lai
 * 15 truoc khi nghi ngo cho khac. */
#define LOCK_SCAN_STEP_DEG        20
#define SCAN_POINT_COUNT \
    (((SERVO_TRACK_MAX_DEG - SERVO_TRACK_MIN_DEG) / LOCK_SCAN_STEP_DEG) + 1)

#define SERVO_SETTLE_TICKS         25   /* LOCK: servo nhay xa, can settle lau */
#define MEASURE_COUNT              3    /* LOCK: 3 lan do + median */


/* ================================================================
 * TRACK - cua so hep quanh track_center_angle, quet min de bam chinh xac
 * ================================================================ */

#define TRACK_WINDOW_POINTS        3    /* cua so rong 30 do (3 x 15) */
#define TRACK_WINDOW_STEP_DEG      15
#define TRACK_LOST_LIMIT           2    /* so vong lien tiep khong thay vat truoc khi ve LOCK */
#define TRACK_SETTLE_TICKS         6
#define TRACK_MEASURE_COUNT        1


/* ================================================================
 * HC-SR04
 * ================================================================ */

#define FOLLOW_MAX_DIST_CM        40    /* tam phat hien - du de TRACK khong "vut qua" vat o toc do cao */
#define PING_WAIT_TICKS            5    /* dung chung cho ca LOCK va TRACK */


/* ================================================================
 * MOTOR
 * ================================================================ */

#define FOLLOW_BASE_SPEED          300
#define FOLLOW_TURN_SPEED          400
#define FOLLOW_MAX_PWM             700

/* 3 vung khoang cach co dinh (khong dung cong thuc ty le - de bi clamp
 * ve 1 gia tri co dinh trong toan dai thuc te, "ty le" chi la hinh thuc):
 *   dist <  STOP_NEAR  -> LUI  (FOLLOW_RETREAT_SPEED)
 *   STOP_NEAR..STOP_FAR -> DUNG (day la "khoang cach an toan de xe dung
 *                          cach vat", doc lap voi logic xoay o duoi)
 *   dist >  STOP_FAR    -> TIEN (FOLLOW_APPROACH_SPEED) */
#define FOLLOW_STOP_NEAR_CM        7
#define FOLLOW_STOP_FAR_CM         12
#define FOLLOW_APPROACH_SPEED      300
#define FOLLOW_RETREAT_SPEED       320   /* lui hoi manh hon tien - vat co the bi day toi nhanh hon xe tu tien */

/* ================================================================
 * PANIC REVERSE - mat vat dot ngot ngay sau khi vua do rat gan
 * ================================================================ */
#define FOLLOW_PANIC_DIST_CM       8
#define FOLLOW_PANIC_REVERSE_PWM   300
#define FOLLOW_PANIC_TICKS_LIMIT   30

/* Vung chet cho error: goc servo chi co do phan giai
 * TRACK_WINDOW_STEP_DEG nen moi vong re-scan de "hunting" +-1 buoc quet
 * du vat dung yen (sai so luong tu hoa servo/HC-SR04). Dung so sanh
 * >=/<= (bao gom bien) de dung 1 buoc quet cung duoc coi la "dang
 * thang", tranh xoay vo ich vi sai so do. */
#define FOLLOW_ANGLE_DEADZONE_DEG  TRACK_WINDOW_STEP_DEG

/* Moi vong quet chi cho phep DUNG 1 lan nhich xoay (khong bypass lien
 * tuc) de tranh xoay khong dung han va tranh doc sieu am luc dang xoay
 * (xem giai thich day du o dinh file).
 *
 * [SUA] THOI LUONG nhich TY LE THEO SO BUOC LECH thay vi co dinh: lech
 * cang nhieu buoc quet (|error| cang lon), nhich 1 lot cang lau - nho
 * vay vat lech 45-60 do (2-3 buoc) chi can 1 lan nhich la gan ve thang,
 * thay vi phai cho 2-3 vong quet lien tiep (moi vong TRACK ~400-500ms,
 * LOCK ~vai giay) moi xoay du - day chinh la nguyen nhan gay cam giac
 * "giat nhich tai cho lau khong thay di" da quan sat duoc.
 * Cong thuc: ticks = BASE + (so_buoc_lech - 1) * PER_STEP, gioi han tran
 * o MAX de tranh 1 cu xoay qua dai ma khong co phan hoi cam bien nao xen
 * giua (dead-reckoning cang lau cang de xoay qua da neu vat vua dich
 * chuyen trong luc xoay). Van la DUNG 1 CU CO DINH THOI GIAN/vong, khong
 * phai xoay lien tuc - 2 dam bao an toan cu (1 nhich/vong, khoa quet luc
 * xoay) khong doi. */
#define TRACK_CORRECT_PIVOT_TICKS_BASE      6    /* ~60ms cho dung 1 buoc lech (truong hop nho nhat) */
#define TRACK_CORRECT_PIVOT_TICKS_PER_STEP  4    /* +~40ms cho MOI buoc lech vuot qua buoc dau */
#define TRACK_CORRECT_PIVOT_TICKS_MAX       20   /* tran ~200ms - vuot qua muc nay se cho vong quet ke tiep sua tiep thay vi xoay them */
#define TRACK_CORRECT_WAIT_TICKS            3    /* dung han dap quan tinh sau khi nhich, TRUOC KHI cho quet lai */


/* ================================================================
 * AI MODE (du phong cho huong phat trien nhan dien qua camera sau nay)
 * ================================================================ */

#define AI_FOLLOW_DEADZONE_X       10
#define AI_FOLLOW_DEADZONE_Y       10
#define AI_FOLLOW_KP_X             8
#define AI_FOLLOW_KP_Y             4


/* ================================================================
 * STATE MACHINE
 * ================================================================ */

typedef enum
{
    MODE_LOCK = 0,
    MODE_TRACK = 1

} FollowMode;

typedef enum
{
    ROUND_SET_ANGLE,
    ROUND_WAIT_SERVO,
    ROUND_MEASURE_REQUEST,
    ROUND_MEASURE_WAIT,
    ROUND_NEXT_MEASURE,
    ROUND_FINISH

} FollowState;

typedef enum
{
    CORRECT_NONE = 0,
    CORRECT_PIVOT,
    CORRECT_WAIT

} CorrectState_t;


/* ================================================================
 * BIEN
 * ================================================================ */

static volatile uint8_t follow_use_ai = 0;

static volatile int ai_x_err = 0;
static volatile int ai_y_err = 0;

static volatile FollowState follow_state = ROUND_SET_ANGLE;
static volatile FollowMode  follow_mode  = MODE_LOCK;

static volatile int debug_follow_mode = 0;
static volatile int track_center_angle = SERVO_TRACK_CENTER_DEG;
static volatile int track_miss_streak = 0;

static volatile int scan_idx = 0;
static volatile int measure_idx = 0;
static volatile int wait_tick_counter = 0;

static volatile int measure_values[MEASURE_COUNT];
static volatile int scan_dist[SCAN_POINT_COUNT];

static volatile int best_angle = SERVO_TRACK_CENTER_DEG;
static volatile int best_distance = 999;
static volatile int last_valid_distance = 999;

static volatile uint8_t panic_reverse_active = 0;
static volatile int panic_reverse_ticks = 0;

static volatile int prev_out_l = 0;
static volatile int prev_out_r = 0;

static volatile CorrectState_t correct_state = CORRECT_NONE;
static volatile int correct_timer = 0;
static volatile int correct_dir = 0;
/* So tick can xoay cho LAN NHICH HIEN TAI - tinh 1 lan duy nhat ngay luc
 * bat dau CORRECT_PIVOT (ty le theo so buoc lech tai thoi diem do), giu
 * nguyen khong doi cho toi khi lan nhich nay ket thuc. */
static volatile int correct_pivot_target_ticks = 0;

/* Da dung luot nhich (1 cu PIVOT->WAIT) cua VONG QUET HIEN TAI hay chua.
 * Reset ve 0 DUY NHAT trong FinishRound() (moi khi co error tuoi that su
 * tu 1 vong quet MOI). Khi =1, khong duoc kich hoat them nhich nao nua
 * trong cung vong - neu van con lech, roi vao UU TIEN 3 (dung im cho). */
static volatile uint8_t round_pivot_used = 0;


extern volatile int error;
extern volatile int log_pwm_l;
extern volatile int log_pwm_r;
extern volatile int telemetry_ready;

#define FOLLOW_TELE_DIV 5

static volatile int follow_tele_count = 0;


static int Median3(int a, int b, int c)
{
    int temp;

    if (a > b) { temp = a; a = b; b = temp; }
    if (b > c) { temp = b; b = c; c = temp; }
    if (a > b) { temp = a; a = b; b = temp; }

    return b;
}


static int PointCountForMode(void)
{
    return (follow_mode == MODE_LOCK) ? SCAN_POINT_COUNT : TRACK_WINDOW_POINTS;
}

static int SettleTicksForMode(void)
{
    return (follow_mode == MODE_LOCK) ? SERVO_SETTLE_TICKS : TRACK_SETTLE_TICKS;
}

static int MeasureCountForMode(void)
{
    return (follow_mode == MODE_LOCK) ? MEASURE_COUNT : TRACK_MEASURE_COUNT;
}

static int AngleAtIndex(int idx)
{
    int angle;

    if (follow_mode == MODE_LOCK)
    {
        angle = SERVO_TRACK_MIN_DEG + idx * LOCK_SCAN_STEP_DEG;
    }
    else
    {
        int half_span = (TRACK_WINDOW_POINTS / 2) * TRACK_WINDOW_STEP_DEG;

        angle = (track_center_angle - half_span) + idx * TRACK_WINDOW_STEP_DEG;
    }

    if (angle < SERVO_TRACK_MIN_DEG) angle = SERVO_TRACK_MIN_DEG;
    if (angle > SERVO_TRACK_MAX_DEG) angle = SERVO_TRACK_MAX_DEG;

    return angle;
}


void Mode3_Follow_Init(void)
{
    int i;

    follow_use_ai = 0;

    ai_x_err = 0;
    ai_y_err = 0;

    follow_state = ROUND_SET_ANGLE;
    follow_mode = MODE_LOCK;
    debug_follow_mode = 0;

    track_center_angle = SERVO_TRACK_CENTER_DEG;
    track_miss_streak = 0;

    scan_idx = 0;
    measure_idx = 0;
    wait_tick_counter = 0;

    best_angle = SERVO_TRACK_CENTER_DEG;
    best_distance = 999;
    last_valid_distance = 999;

    panic_reverse_active = 0;
    panic_reverse_ticks = 0;

    prev_out_l = 0;
    prev_out_r = 0;

    correct_state = CORRECT_NONE;
    correct_timer = 0;
    correct_dir = 0;
    correct_pivot_target_ticks = 0;
    round_pivot_used = 0;

    error = 0;

    for (i = 0; i < SCAN_POINT_COUNT; i++)
    {
        scan_dist[i] = -1;
    }

    for (i = 0; i < MEASURE_COUNT; i++)
    {
        measure_values[i] = -1;
    }

    Servo_SetAngle(SERVO_TRACK_CENTER_DEG);
    Set_Motors_Compensated(0, 0);
}


void Mode3_Follow_SetError(int x_err, int y_err)
{
    follow_use_ai = 1;

    if (x_err < -100) x_err = -100;
    if (x_err > 100)  x_err = 100;
    if (y_err < -100) y_err = -100;
    if (y_err > 100)  y_err = 100;

    ai_x_err = x_err;
    ai_y_err = y_err;
}


static void FinishRound(void)
{
    if (follow_mode == MODE_LOCK)
    {
        int i;
        int found_distance = 999;
        int found_angle = SERVO_TRACK_CENTER_DEG;

        for (i = 0; i < SCAN_POINT_COUNT; i++)
        {
            if (scan_dist[i] > 0 && scan_dist[i] < found_distance)
            {
                found_distance = scan_dist[i];
                found_angle = SERVO_TRACK_MIN_DEG + i * LOCK_SCAN_STEP_DEG;
            }
        }

        if (found_distance < 999)
        {
            best_angle = found_angle;
            best_distance = found_distance;

            track_center_angle = found_angle;
            track_miss_streak = 0;

            follow_mode = MODE_TRACK;
        }
        else
        {
            best_angle = SERVO_TRACK_CENTER_DEG;
            best_distance = 999;
        }
    }
    else
    {
        int i;
        int found_distance = 999;
        int found_idx = -1;

        for (i = 0; i < TRACK_WINDOW_POINTS; i++)
        {
            if (scan_dist[i] > 0 && scan_dist[i] < found_distance)
            {
                found_distance = scan_dist[i];
                found_idx = i;
            }
        }

        if (found_idx >= 0)
        {
            int found_angle = AngleAtIndex(found_idx);

            track_center_angle = found_angle;
            best_angle = found_angle;
            best_distance = found_distance;
            last_valid_distance = found_distance;

            track_miss_streak = 0;

            panic_reverse_active = 0;
            panic_reverse_ticks = 0;
        }
        else
        {
            if (last_valid_distance < FOLLOW_PANIC_DIST_CM && !panic_reverse_active)
            {
                panic_reverse_active = 1;
                panic_reverse_ticks = 0;
            }
            else if (!panic_reverse_active)
            {
                track_miss_streak++;

                if (track_miss_streak >= TRACK_LOST_LIMIT)
                {
                    follow_mode = MODE_LOCK;
                    track_miss_streak = 0;
                    best_distance = 999;
                    last_valid_distance = 999;
                }
            }
        }
    }

    debug_follow_mode = (int)follow_mode;

    error = SERVO_TRACK_CENTER_DEG - best_angle;

    /* Vong quet MOI vua hoan tat, error vua duoc lam moi that su -> cho
     * phep Update_Follow_Motor() sinh ra DUNG 1 lan nhich moi (neu can)
     * cho vong nay. */
    round_pivot_used = 0;
}


static void Update_Follow_Motor(int *pwm_l, int *pwm_r)
{
    int turn;
    int forward;
    int eff_error;

    /* Panic reverse: PWM co dinh, gianh quyen dieu khien hoan toan. */
    if (panic_reverse_active)
    {
        *pwm_l = -FOLLOW_PANIC_REVERSE_PWM;
        *pwm_r = -FOLLOW_PANIC_REVERSE_PWM;

        prev_out_l = *pwm_l;
        prev_out_r = *pwm_r;

        correct_state = CORRECT_NONE;
        correct_timer = 0;
        round_pivot_used = 0;

        if (++panic_reverse_ticks >= FOLLOW_PANIC_TICKS_LIMIT)
        {
            panic_reverse_active = 0;
            panic_reverse_ticks = 0;
            follow_mode = MODE_LOCK;
            track_miss_streak = 0;
            best_distance = 999;
            last_valid_distance = 999;
        }

        return;
    }

    if (follow_mode != MODE_TRACK || best_distance >= 999)
    {
        *pwm_l = 0;
        *pwm_r = 0;
        prev_out_l = 0;
        prev_out_r = 0;

        correct_state = CORRECT_NONE;
        correct_timer = 0;
        round_pivot_used = 0;
        return;
    }

    /* UU TIEN 1 - vung dung an toan, bat ke goc lech. */
    if (best_distance >= FOLLOW_STOP_NEAR_CM && best_distance <= FOLLOW_STOP_FAR_CM)
    {
        *pwm_l = 0;
        *pwm_r = 0;
        prev_out_l = 0;
        prev_out_r = 0;

        correct_state = CORRECT_NONE;
        correct_timer = 0;
        round_pivot_used = 0;
        return;
    }

    eff_error = error;

    if (eff_error >= -FOLLOW_ANGLE_DEADZONE_DEG && eff_error <= FOLLOW_ANGLE_DEADZONE_DEG)
    {
        eff_error = 0;
    }

    /* UU TIEN 2 - xoay tai cho DUNG 1 cu ngan/vong quet, THOI LUONG TY LE
     * theo so buoc lech (xem giai thich day du o dinh nghia
     * TRACK_CORRECT_PIVOT_TICKS_BASE/PER_STEP/MAX o tren dau file). */
    if (correct_state == CORRECT_NONE && eff_error != 0 && !round_pivot_used)
    {
        int abs_err = (eff_error < 0) ? -eff_error : eff_error;
        int steps = abs_err / FOLLOW_ANGLE_DEADZONE_DEG;

        if (steps < 1) steps = 1;

        correct_pivot_target_ticks = TRACK_CORRECT_PIVOT_TICKS_BASE
                                    + (steps - 1) * TRACK_CORRECT_PIVOT_TICKS_PER_STEP;
        if (correct_pivot_target_ticks > TRACK_CORRECT_PIVOT_TICKS_MAX)
        {
            correct_pivot_target_ticks = TRACK_CORRECT_PIVOT_TICKS_MAX;
        }

        correct_state = CORRECT_PIVOT;
        correct_timer = 0;
        correct_dir = (eff_error > 0) ? 1 : -1;
    }

    if (correct_state == CORRECT_PIVOT)
    {
        turn = correct_dir * FOLLOW_TURN_SPEED;

        *pwm_l = turn;
        *pwm_r = -turn;

        prev_out_l = *pwm_l;
        prev_out_r = *pwm_r;

        if (++correct_timer >= correct_pivot_target_ticks)
        {
            correct_state = CORRECT_WAIT;
            correct_timer = 0;
        }

        return;
    }

    if (correct_state == CORRECT_WAIT)
    {
        *pwm_l = 0;
        *pwm_r = 0;

        prev_out_l = 0;
        prev_out_r = 0;

        if (++correct_timer >= TRACK_CORRECT_WAIT_TICKS)
        {
            /* Xong 1 nhich duy nhat cua vong nay - khong nhich them cho
             * toi khi FinishRound() mang ve error tuoi. Tro ve
             * CORRECT_NONE de Update_Ultrasonic() mo khoa lai qua trinh
             * quet. */
            correct_state = CORRECT_NONE;
            correct_timer = 0;
            round_pivot_used = 1;
        }

        return;
    }

    /* UU TIEN 3 - da dung het luot nhich ma VAN CON lech -> dung im cho,
     * TUYET DOI khong tien/lui (tranh di cheo sai huong). correct_state
     * da la CORRECT_NONE nen quet duoc mo khoa, se som mang ve error moi. */
    if (eff_error != 0)
    {
        *pwm_l = 0;
        *pwm_r = 0;

        prev_out_l = 0;
        prev_out_r = 0;

        return;
    }

    /* UU TIEN 4 - da thang huong that su -> tien/lui thang. */
    forward = (best_distance > FOLLOW_STOP_FAR_CM) ? FOLLOW_APPROACH_SPEED : -FOLLOW_RETREAT_SPEED;

    *pwm_l = forward;
    *pwm_r = forward;

    prev_out_l = forward;
    prev_out_r = forward;
}


static void Update_Ultrasonic(int *pwm_l, int *pwm_r)
{
    /* Goi dong co TRUOC, roi moi xet co cho quet/do tiep tuc khong - dam
     * bao khoa quet NGAY LAP TUC trong chinh tick chuyen sang
     * CORRECT_PIVOT, khong lot 1 tick nao. Quet CHI duoc chay khi
     * correct_state == CORRECT_NONE (dang dung im hoac dang di thang) -
     * xem giai thich day du o dinh file. */
    Update_Follow_Motor(pwm_l, pwm_r);

    if (correct_state != CORRECT_NONE)
    {
        return;
    }

    switch (follow_state)
    {
        case ROUND_SET_ANGLE:
        {
            int angle = AngleAtIndex(scan_idx);

            Servo_SetAngle(angle);

            measure_idx = 0;
            wait_tick_counter = 0;

            follow_state = ROUND_WAIT_SERVO;

            break;
        }

        case ROUND_WAIT_SERVO:
        {
            wait_tick_counter++;

            if (wait_tick_counter >= SettleTicksForMode())
            {
                wait_tick_counter = 0;
                measure_idx = 0;

                follow_state = ROUND_MEASURE_REQUEST;
            }

            break;
        }

        case ROUND_MEASURE_REQUEST:
        {
            HCSR04_RequestMeasurement();

            wait_tick_counter = 0;

            follow_state = ROUND_MEASURE_WAIT;

            break;
        }

        case ROUND_MEASURE_WAIT:
        {
            wait_tick_counter++;

            if (wait_tick_counter >= PING_WAIT_TICKS)
            {
                int dist = HCSR04_GetDistance_cm_x10() / 10;

                if (dist > 0 && dist <= FOLLOW_MAX_DIST_CM)
                {
                    measure_values[measure_idx] = dist;
                }
                else
                {
                    measure_values[measure_idx] = -1;
                }

                follow_state = ROUND_NEXT_MEASURE;
            }

            break;
        }

        case ROUND_NEXT_MEASURE:
        {
            int need = MeasureCountForMode();

            measure_idx++;

            if (measure_idx < need)
            {
                wait_tick_counter = 0;
                follow_state = ROUND_MEASURE_REQUEST;
            }
            else
            {
                int result;

                if (need == 1)
                {
                    result = measure_values[0];
                }
                else
                {
                    int valid_count = 0;

                    int a = measure_values[0];
                    int b = measure_values[1];
                    int c = measure_values[2];

                    if (a > 0) valid_count++;
                    if (b > 0) valid_count++;
                    if (c > 0) valid_count++;

                    if (valid_count >= 2)
                    {
                        if (a <= 0) a = (b > 0) ? b : c;
                        if (b <= 0) b = (a > 0) ? a : c;
                        if (c <= 0) c = (a > 0) ? a : b;

                        result = Median3(a, b, c);
                    }
                    else
                    {
                        result = -1;
                    }
                }

                scan_dist[scan_idx] = result;

                scan_idx++;

                if (scan_idx >= PointCountForMode())
                {
                    scan_idx = 0;
                    follow_state = ROUND_FINISH;
                }
                else
                {
                    follow_state = ROUND_SET_ANGLE;
                }
            }

            break;
        }

        case ROUND_FINISH:
        {
            FinishRound();

            scan_idx = 0;
            measure_idx = 0;

            follow_state = ROUND_SET_ANGLE;

            break;
        }

        default:
        {
            follow_state = ROUND_SET_ANGLE;
            break;
        }
    }
}


static void Update_AI(int *pwm_l, int *pwm_r)
{
    int abs_x = (ai_x_err < 0) ? -ai_x_err : ai_x_err;
    int abs_y = (ai_y_err < 0) ? -ai_y_err : ai_y_err;

    error = ai_x_err;

    if (abs_x > AI_FOLLOW_DEADZONE_X)
    {
        int turn = (ai_x_err * FOLLOW_TURN_SPEED) / 100;

        if (turn > FOLLOW_TURN_SPEED) turn = FOLLOW_TURN_SPEED;
        if (turn < -FOLLOW_TURN_SPEED) turn = -FOLLOW_TURN_SPEED;

        *pwm_l = turn;
        *pwm_r = -turn;
    }
    else
    {
        if (abs_y > AI_FOLLOW_DEADZONE_Y)
        {
            int speed = FOLLOW_BASE_SPEED - (ai_y_err * AI_FOLLOW_KP_Y);

            if (speed > FOLLOW_MAX_PWM) speed = FOLLOW_MAX_PWM;
            if (speed < -FOLLOW_MAX_PWM) speed = -FOLLOW_MAX_PWM;

            if (speed > 0 && speed < 200) speed = 200;
            if (speed < 0 && speed > -200) speed = -200;

            *pwm_l = speed;
            *pwm_r = speed;
        }
        else
        {
            *pwm_l = 0;
            *pwm_r = 0;
        }
    }
}


void Mode3_Follow_Update(void)
{
    int pwm_l = 0;
    int pwm_r = 0;

    if (follow_use_ai)
    {
        Update_AI(&pwm_l, &pwm_r);
    }
    else
    {
        Update_Ultrasonic(&pwm_l, &pwm_r);
    }

    if (pwm_l > FOLLOW_MAX_PWM) pwm_l = FOLLOW_MAX_PWM;
    if (pwm_l < -FOLLOW_MAX_PWM) pwm_l = -FOLLOW_MAX_PWM;
    if (pwm_r > FOLLOW_MAX_PWM) pwm_r = FOLLOW_MAX_PWM;
    if (pwm_r < -FOLLOW_MAX_PWM) pwm_r = -FOLLOW_MAX_PWM;

    Set_Motors_Compensated(pwm_l, pwm_r);

    if (++follow_tele_count >= FOLLOW_TELE_DIV)
    {
        follow_tele_count = 0;

        log_pwm_l = pwm_l;
        log_pwm_r = pwm_r;

        telemetry_ready = 1;
    }
}
