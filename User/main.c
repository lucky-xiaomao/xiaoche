#include "stm32f10x.h"
#include "Board.h"
#include "BoardConfig.h"
#include "Timebase.h"
#include "Delay.h"
#include "OLED.h"
#include "Key.h"
#include "Motor.h"
#include "Buzzer.h"
#include "Encoder.h"
#include "Gray.h"
#include "JY60.h"
#include "VehicleConfig.h"
#include "SpeedControl.h"
#include "StraightControl.h"
#include "LineTracking.h"
#include "ArcControl.h"
#include "Route2Control.h"
#include "TurnControl.h"
#include "CourseGeometry.h"
#include "DiagonalControl.h"
#include <stdio.h>
#include <string.h>

/* Essential diagnostics, validated motions, and the current A->C test. */
#define PAGE_GRAY 0U
#define PAGE_ENCODER 1U
#define PAGE_IMU 2U
#define PAGE_FAST_STRAIGHT 3U
#define PAGE_FAST_ROUTE 4U
#define PAGE_TURN_RIGHT 5U
#define PAGE_TURN_LEFT 6U
#define PAGE_DIAGONAL 7U
#define PAGE_FOUR_LAPS 8U
#define PAGE_OPEN 9U /* 纯开环电机测试：不依赖陀螺仪和编码器，用于定位“电机不转” */
#define PAGE_COUNT 10U
static uint8_t page;
static char screen[4][17], displayed[4][16];
static uint8_t cursor;

static long Rounded(float value)
{
    return (long)(value >= 0.0f ? value + 0.5f : value - 0.5f);
}
static const char *SpeedStatusName(SpeedControl_Status status)
{
    switch (status) {
        case SPEED_IDLE: return "IDLE";
        case SPEED_RUNNING: return "RUN";
        case SPEED_DONE: return "DONE";
        case SPEED_STOPPED: return "STOP";
        case SPEED_STALL_LEFT: return "STALL-L";
        case SPEED_STALL_RIGHT: return "STALL-R";
        case SPEED_DIRECTION_LEFT: return "DIR-L";
        case SPEED_DIRECTION_RIGHT: return "DIR-R";
        case SPEED_MAIN_TIMEOUT: return "MAIN";
        default: return "CFG";
    }
}
static const char *StraightStatusName(const StraightControl_State *straight)
{
    switch (straight->status) {
        case STRAIGHT_IDLE: return "IDLE";
        case STRAIGHT_ARMING: return "WAIT";
        case STRAIGHT_RUNNING: return "RUN";
        case STRAIGHT_DONE: return "DONE";
        case STRAIGHT_STOPPED: return "STOP";
        case STRAIGHT_IMU_OFFLINE: return "IMU";
        case STRAIGHT_HEADING_ERROR: return "ANGLE";
        case STRAIGHT_TIMEOUT: return "TIME";
        case STRAIGHT_SPEED_FAULT: return SpeedStatusName(straight->speed_status);
        default: return "CFG";
    }
}
static const char *TurnStatusName(const TurnControl_State *turn)
{
    switch (turn->status) {
        case TURN_IDLE: return "IDLE";
        case TURN_ARMING: return "WAIT";
        case TURN_RUNNING: return "RUN";
        case TURN_SETTLING: return "SETTLE";
        case TURN_DONE: return "DONE";
        case TURN_STOPPED: return "STOP";
        case TURN_IMU_OFFLINE: return "IMU";
        case TURN_YAW_JUMP: return "JUMP";
        case TURN_WRONG_WAY: return "Y-DIR";
        case TURN_GEOMETRY_ERROR: return "GEO";
        case TURN_TIMEOUT: return "TIME";
        case TURN_SPEED_FAULT: return SpeedStatusName(turn->speed_status);
        default: return "CFG";
    }
}
static const char *ArcStatusName(const ArcControl_State *arc)
{
    switch (arc->status) {
        case ARC_IDLE: return "IDLE";
        case ARC_ARMING: return "WAIT";
        case ARC_RUNNING: return arc->tail_active ? "TAIL" : "RUN";
        case ARC_DONE: return "DONE";
        case ARC_STOPPED: return "STOP";
        case ARC_LINE_LOST: return "LOST";
        case ARC_LINE_AMBIGUOUS: return "AMBIG";
        case ARC_IMU_OFFLINE: return "IMU";
        case ARC_YAW_JUMP: return "JUMP";
        case ARC_WRONG_WAY: return "DIR";
        case ARC_GEOMETRY_ERROR: return "GEO";
        case ARC_TIMEOUT: return "TIME";
        case ARC_SPEED_FAULT: return SpeedStatusName(arc->speed_status);
        default: return "CFG";
    }
}
static const char *Route2StatusName(const Route2Control_State *route)
{
    switch (route->status) {
        case ROUTE2_IDLE: return "IDLE";
        case ROUTE2_RUNNING: return route->arming ? "WAIT" : route->tail_active ? "TAIL" : "RUN";
        case ROUTE2_DONE: return "DONE";
        case ROUTE2_STOPPED: return "STOP";
        case ROUTE2_TIMEOUT: return "TIME";
        case ROUTE2_STRAIGHT_FAULT: {
            StraightControl_State straight;
            memset(&straight, 0, sizeof(straight));
            straight.status = route->straight_status;
            straight.speed_status = route->speed_status;
            return StraightStatusName(&straight);
        }
        case ROUTE2_ARC_FAULT: {
            ArcControl_State arc;
            memset(&arc, 0, sizeof(arc));
            arc.status = route->arc_status;
            arc.speed_status = route->speed_status;
            return ArcStatusName(&arc);
        }
        default: return "CFG";
    }
}
static const char *Route2SegmentName(uint8_t segment)
{
    switch (segment) {
        case 1: return "AB";
        case 2: return "BC";
        case 3: return "CD";
        case 4: return "DA";
        default: return "--";
    }
}

static const char *DiagonalStageName(uint8_t stage, uint8_t via_midpoint)
{
    switch (stage) {
        case DIAGONAL_TURN_OUT: return "OUT";
        case DIAGONAL_DRIVE: return via_midpoint ? "AM" : "AC";
        case DIAGONAL_ALIGN_C: return "FACE";
        case DIAGONAL_APPROACH_C: return "SEEK";
        case DIAGONAL_FOLLOW_CB: return "CB";
        case DIAGONAL_ALIGN_B: return "BFAC";
        case DIAGONAL_ADVANCE_B: return "B230";
        case DIAGONAL_TURN_B: return "BOUT";
        case DIAGONAL_DRIVE_BM: return via_midpoint ? "BM" : "BD";
        case DIAGONAL_ALIGN_D: return "DFAC";
        case DIAGONAL_APPROACH_D: return "DSEK";
        case DIAGONAL_FOLLOW_DA: return "DA";
        default: return "TEST";
    }
}
static const char *DiagonalStatusName(const DiagonalControl_State *diagonal)
{
    switch (diagonal->status) {
        case DIAGONAL_IDLE: return "IDLE";
        case DIAGONAL_DONE: return "DONE";
        case DIAGONAL_STOPPED: return "STOP";
        case DIAGONAL_TIMEOUT: return "TIME";
        case DIAGONAL_LINE_NOT_FOUND: return "NO-LINE";
        case DIAGONAL_RUNNING:
        case DIAGONAL_TURN_FAULT:
        case DIAGONAL_STRAIGHT_FAULT:
        case DIAGONAL_ARC_FAULT:
            if (diagonal->stage == DIAGONAL_DRIVE || diagonal->stage == DIAGONAL_APPROACH_C ||
                diagonal->stage == DIAGONAL_DRIVE_BM || diagonal->stage == DIAGONAL_APPROACH_D ||
                diagonal->stage == DIAGONAL_ADVANCE_B) {
                StraightControl_State straight;
                memset(&straight, 0, sizeof(straight));
                straight.status = diagonal->straight_status;
                straight.speed_status = diagonal->speed_status;
                return StraightStatusName(&straight);
            } else if (diagonal->stage == DIAGONAL_FOLLOW_CB || diagonal->stage == DIAGONAL_FOLLOW_DA) {
                ArcControl_State arc;
                memset(&arc, 0, sizeof(arc));
                arc.status = diagonal->arc_status;
                arc.speed_status = diagonal->speed_status;
                return ArcStatusName(&arc);
            } else {
                TurnControl_State turn;
                memset(&turn, 0, sizeof(turn));
                turn.status = diagonal->turn_status;
                turn.speed_status = diagonal->speed_status;
                return TurnStatusName(&turn);
            }
        default: return "CFG";
    }
}

static void SetLine(uint8_t row, const char *text)
{
    uint8_t i;
    for (i = 0; i < 16; ++i) {
        if (*text) screen[row][i] = *text++;
        else screen[row][i] = ' ';
    }
    screen[row][16] = 0;
}
static void FormatAngle(uint8_t row, char axis, int32_t value)
{
    char text[24]; /* SetLine limits the staged text to the 16-column screen. */
    int32_t magnitude = (value < 0) ? -value : value;
    snprintf(text, sizeof(text), "%c:%c%03ld.%02ld deg", axis,
             (value < 0) ? '-' : '+', (long)(magnitude / 100), (long)(magnitude % 100));
    SetLine(row, text);
}
static void Render(void)
{
    char text[40];
    uint8_t i, raw, black;
    Encoder_Data encoder;
    JY60_Data imu;
    SpeedControl_State speed;
    StraightControl_State straight;
    Route2Control_State route;
    TurnControl_State turn;
    DiagonalControl_State diagonal;
    for (i = 0; i < 4; ++i) SetLine(i, "");
    if (page == PAGE_OPEN) {
        /* 纯开环：不查 JY60、不查编码器反馈，直接给固定 PWM。
           轮子转 = 电机/驱动/接线正常，故障在控制器门控；
           轮子不转 = 电源、TB6612、PWM 或方向脚有问题。 */
        Encoder_GetData(&encoder);
        SetLine(0, "OPEN PWM300 2s");
        snprintf(text, sizeof(text), "Lc:%+7ld", (long)encoder.left_total); SetLine(1, text);
        snprintf(text, sizeof(text), "Rc:%+7ld", (long)encoder.right_total); SetLine(2, text);
        SetLine(3, "K2:RUN 2s");
    } else if (page == PAGE_GRAY) {
        raw = Gray_ReadRaw();
        black = Gray_ToBlack(raw);
        SetLine(0, "GRAY    12345");
        SetLine(1, "RAW     ");
        SetLine(2, "BLACK   ");
        for (i = 0; i < BOARD_GRAY_COUNT; ++i) {
            screen[1][8 + i] = (char)('0' + ((raw >> i) & 1U));
            screen[2][8 + i] = (char)('0' + ((black >> i) & 1U));
        }
        snprintf(text, sizeof(text), "K1:%u K2:%u NEXT", (Key_GetPressed() & KEY_1) != 0,
                 (Key_GetPressed() & KEY_2) != 0);
        SetLine(3, text);
    } else if (page == PAGE_ENCODER) {
        Encoder_GetData(&encoder);
        SetLine(0, "ENC cnt / d10ms");
        snprintf(text, sizeof(text), "L:%+11ld", (long)encoder.left_total); SetLine(1, text);
        snprintf(text, sizeof(text), "R:%+11ld", (long)encoder.right_total); SetLine(2, text);
        snprintf(text, sizeof(text), "d:%+6ld/%+6ld", (long)encoder.left_delta,
                 (long)encoder.right_delta); SetLine(3, text);
    } else if (page == PAGE_IMU) {
        JY60_GetData(&imu);
        if (JY60_AngleOnline()) {
            SetLine(0, "JY60 9600 OK");
            FormatAngle(1, 'R', JY60_AngleCentiDegrees(imu.angle_raw[0]));
            FormatAngle(2, 'P', JY60_AngleCentiDegrees(imu.angle_raw[1]));
            FormatAngle(3, 'Y', JY60_AngleCentiDegrees(imu.angle_raw[2]));
        } else {
            SetLine(0, "JY60 9600 OFF");
            SetLine(1, "R:---");
            SetLine(2, "P:---");
            SetLine(3, "Y:---");
        }
    } else if (page == PAGE_FAST_STRAIGHT) {
        int32_t magnitude;
        float goal = VEHICLE_AB_DISTANCE_MM;
        StraightControl_GetState(&straight);
        /* A different test page must not show the previous segment's result. */
        if (straight.target_distance_mm != goal || !straight.fast_profile) {
            memset(&straight, 0, sizeof(straight));
            straight.status = STRAIGHT_STOPPED;
        }
        snprintf(text, sizeof(text), "ABF%ld %s", Rounded(goal),
                 StraightStatusName(&straight)); SetLine(0, text);
        snprintf(text, sizeof(text), "D:%4ld/%ld mm", Rounded(straight.distance_mm),
                 Rounded(goal)); SetLine(1, text);
        magnitude = straight.heading_error_cdeg < 0 ? -straight.heading_error_cdeg : straight.heading_error_cdeg;
        snprintf(text, sizeof(text), "E:%c%02ld.%02ld deg", straight.heading_error_cdeg < 0 ? '-' : '+',
                 (long)(magnitude / 100), (long)(magnitude % 100)); SetLine(2, text);
        snprintf(text, sizeof(text), "t:%2lu.%lu a:%2lu.%lu",
                 (unsigned long)(straight.elapsed_ms / 1000U), (unsigned long)((straight.elapsed_ms / 100U) % 10U),
                 (unsigned long)(straight.total_elapsed_ms / 1000U), (unsigned long)((straight.total_elapsed_ms / 100U) % 10U));
        SetLine(3, text);
    } else if (page == PAGE_TURN_RIGHT || page == PAGE_TURN_LEFT) {
        int8_t direction = page == PAGE_TURN_RIGHT ? TURN_RIGHT : TURN_LEFT;
        int32_t angle_tenths, goal_tenths, magnitude;
        uint8_t fault_view;
        TurnControl_GetState(&turn);
        SpeedControl_GetState(&speed);
        fault_view = turn.status == TURN_SPEED_FAULT && speed.fault.valid &&
                     speed.fault.status == turn.speed_status;
        if (turn.direction != direction) {
            memset(&turn, 0, sizeof(turn));
            turn.status = TURN_STOPPED;
            turn.commanded_cdeg = direction * CourseGeometry_DiagonalAngleCdeg();
            fault_view = 0;
        }
        snprintf(text, sizeof(text), "TURN-%c %s", direction == TURN_RIGHT ? 'R' : 'L', TurnStatusName(&turn));
        SetLine(0, text);
        angle_tenths = ((turn.turned_cdeg < 0 ? -turn.turned_cdeg : turn.turned_cdeg) + 5) / 10;
        goal_tenths = ((turn.commanded_cdeg < 0 ? -turn.commanded_cdeg : turn.commanded_cdeg) + 5) / 10;
        snprintf(text, sizeof(text), "A:%c%03ld.%ld/%c%03ld.%ld", turn.turned_cdeg < 0 ? '-' : '+',
                 (long)(angle_tenths / 10), (long)(angle_tenths % 10), turn.commanded_cdeg < 0 ? '-' : '+',
                 (long)(goal_tenths / 10), (long)(goal_tenths % 10)); SetLine(1, text);
        magnitude = turn.error_cdeg < 0 ? -turn.error_cdeg : turn.error_cdeg;
        snprintf(text, sizeof(text), "E:%c%02ld.%02ld S:%+4ld", turn.error_cdeg < 0 ? '-' : '+',
                 (long)(magnitude / 100), (long)(magnitude % 100), Rounded(turn.center_drift_mm)); SetLine(2, text);
        if (turn.status == TURN_ARMING)
            snprintf(text, sizeof(text), "START IN %u.%us", (unsigned)(turn.remaining_ms / 1000U),
                     (unsigned)((turn.remaining_ms / 100U) % 10U));
        else snprintf(text, sizeof(text), "t:%lu.%lu T:%+3ld/%+3ld", (unsigned long)(turn.elapsed_ms / 1000U),
                      (unsigned long)((turn.elapsed_ms / 100U) % 10U),
                      Rounded(fault_view ? speed.fault.left_target_mm_s : speed.left_target_mm_s),
                      Rounded(fault_view ? speed.fault.right_target_mm_s : speed.right_target_mm_s));
        SetLine(3, text);
        /* No extra menu page: alternate the lower rows on a latched fault.
           U/V/T are frozen pre-stop evidence; physical outputs stay zero. */
        if (fault_view && ((Timebase_Millis() / 2000U) & 1U)) {
            snprintf(text, sizeof(text), "U:%+4d/%+4d", (int)speed.fault.left_pwm,
                     (int)speed.fault.right_pwm); SetLine(2, text);
            snprintf(text, sizeof(text), "V:%+4ld/%+4ld", Rounded(speed.fault.left_speed_mm_s),
                     Rounded(speed.fault.right_speed_mm_s)); SetLine(3, text);
        }
    } else if ((page == PAGE_DIAGONAL || page == PAGE_FOUR_LAPS)) {
        int32_t magnitude;
        DiagonalControl_GetState(&diagonal);
        if (diagonal.stage == 0) diagonal.black_mask = Gray_ReadBlack();
        if (diagonal.stage == 0)
            snprintf(text, sizeof(text), "%s %s", page == PAGE_FOUR_LAPS ? "R4 FOUR" : "R3 DIRECT", DiagonalStatusName(&diagonal));
        else snprintf(text, sizeof(text), "%s %s %s", diagonal.via_midpoint ? "MID" : page == PAGE_FOUR_LAPS ? "R4" : "R3",
                      DiagonalStageName(diagonal.stage, diagonal.via_midpoint),
                      DiagonalStatusName(&diagonal));
        SetLine(0, text);
        snprintf(text, sizeof(text), (diagonal.stage == DIAGONAL_APPROACH_C || diagonal.stage == DIAGONAL_APPROACH_D ||
                 (!diagonal.via_midpoint && diagonal.complete_lap &&
                  (diagonal.stage == DIAGONAL_DRIVE || diagonal.stage == DIAGONAL_DRIVE_BM))) ?
                 "d:%4ld max%4ld" : "d:%4ld/%4ld mm", Rounded(diagonal.segment_distance_mm),
                 Rounded(diagonal.segment_target_mm > 0.0f ? diagonal.segment_target_mm :
                         VEHICLE_DIRECT_APPROACH_MAX_MM)); SetLine(1, text);
        magnitude = diagonal.heading_error_cdeg < 0 ? -diagonal.heading_error_cdeg : diagonal.heading_error_cdeg;
        snprintf(text, sizeof(text), "E:%c%02ld.%02ld A:%+3ld", diagonal.heading_error_cdeg < 0 ? '-' : '+',
                 (long)(magnitude / 100), (long)(magnitude % 100),
                 Rounded(diagonal.turn_angle_cdeg / 100.0f)); SetLine(2, text);
        if (diagonal.stage == DIAGONAL_FOLLOW_CB || diagonal.stage == DIAGONAL_FOLLOW_DA) {
            snprintf(text, sizeof(text), diagonal.complete_lap ? "A:%3ld END:WHITE" : "A:%3ld/180 deg",
                     Rounded(diagonal.turn_angle_cdeg / 100.0f));
            SetLine(2, text);
        }
        snprintf(text, sizeof(text), "t:%2lu.%lu", (unsigned long)(diagonal.elapsed_ms / 1000U),
                 (unsigned long)((diagonal.elapsed_ms / 100U) % 10U)); SetLine(3, text);
        if (page == PAGE_FOUR_LAPS) {
            snprintf(text, sizeof(text), "t:%lu.%lu L:%u/4", (unsigned long)(diagonal.elapsed_ms / 1000U),
                     (unsigned long)((diagonal.elapsed_ms / 100U) % 10U), (unsigned)diagonal.completed_laps);
            SetLine(3, text);
        } else for (i = 0; i < BOARD_GRAY_COUNT; ++i) screen[3][i + 8] = (char)('0' + ((diagonal.black_mask >> i) & 1U));
        SpeedControl_GetState(&speed);
        if ((diagonal.status == DIAGONAL_TURN_FAULT || diagonal.status == DIAGONAL_STRAIGHT_FAULT ||
             diagonal.status == DIAGONAL_ARC_FAULT) &&
            speed.fault.valid && speed.fault.status == diagonal.speed_status) {
            uint8_t fault_view = (uint8_t)((Timebase_Millis() / 2000U) % 3U);
            /* Keep stage + fault visible. Cycle original data, frozen U/V,
               then targets and raw deltas (DIR) or no-count timers; never restart. */
            if (fault_view == 1U) {
                snprintf(text, sizeof(text), "U:%+4d/%+4d", (int)speed.fault.left_pwm,
                         (int)speed.fault.right_pwm); SetLine(2, text);
                snprintf(text, sizeof(text), "V:%+4ld/%+4ld", Rounded(speed.fault.left_speed_mm_s),
                         Rounded(speed.fault.right_speed_mm_s)); SetLine(3, text);
            } else if (fault_view == 2U) {
                snprintf(text, sizeof(text), "T:%+4ld/%+4ld", Rounded(speed.fault.left_target_mm_s),
                         Rounded(speed.fault.right_target_mm_s)); SetLine(2, text);
                if (diagonal.speed_status == SPEED_DIRECTION_LEFT || diagonal.speed_status == SPEED_DIRECTION_RIGHT)
                    snprintf(text, sizeof(text), "D:%+6ld/%+6ld", (long)speed.fault.left_delta,
                             (long)speed.fault.right_delta);
                else
                    snprintf(text, sizeof(text), "N:%4u/%4u ms", (unsigned)speed.fault.left_no_counts_ms,
                             (unsigned)speed.fault.right_no_counts_ms);
                SetLine(3, text);
            }
        }
    } else if (page == PAGE_FAST_ROUTE) {
        Route2Control_GetState(&route);
        if (route.goal != ROUTE2_FULL_LAP || !route.fast_profile) {
            memset(&route, 0, sizeof(route));
            route.status = ROUTE2_STOPPED;
            route.black_mask = Gray_ReadBlack();
        }
        snprintf(text, sizeof(text), "R2FAST %s %s",
                 Route2SegmentName(route.segment), Route2StatusName(&route)); SetLine(0, text);
        if (strlen(text) > 16U) {
            snprintf(text, sizeof(text), "FAST %s %s", Route2SegmentName(route.segment), Route2StatusName(&route));
            SetLine(0, text); /* Preserve the full STALL-L/R diagnostic. */
        }
        snprintf(text, sizeof(text), "d:%4ld D:%4ld", Rounded(route.segment_distance_mm),
                 Rounded(route.distance_mm)); SetLine(1, text);
        if ((route.segment == 2U || route.segment == 4U) &&
            !(route.status == ROUTE2_ARC_FAULT && route.segment_distance_mm == 0.0f))
            snprintf(text, sizeof(text), "A:%3ld B:00000000", (long)(route.arc_progress_cdeg / 100));
        else {
            /* At an arc-entry failure retain the previous straight's error,
               rather than replacing the evidence with a meaningless A=0. */
            int32_t error = (route.segment == 2U || route.segment == 4U) ?
                            route.last_straight_error_cdeg : route.heading_error_cdeg;
            int32_t magnitude = error < 0 ? -error : error;
            if (magnitude < 10000L)
                snprintf(text, sizeof(text), "E:%c%02ld.%ld ", error < 0 ? '-' : '+',
                         (long)(magnitude / 100), (long)((magnitude % 100) / 10));
            else snprintf(text, sizeof(text), "E:%+4ld  ", (long)(error / 100));
        }
        SetLine(2, text);
        for (i = 0; i < BOARD_GRAY_COUNT; ++i) screen[2][i + 8] = (char)('0' + ((route.black_mask >> i) & 1U));
        snprintf(text, sizeof(text), "t:%2lu.%lu P:%u/%u", (unsigned long)(route.elapsed_ms / 1000U),
                 (unsigned long)((route.elapsed_ms / 100U) % 10U), (unsigned)route.completed_segments,
                 (unsigned)ROUTE2_FULL_LAP); SetLine(3, text);
    }
}
static void DisplayOneCharacter(void)
{
    uint8_t checked, row, col;
    /* At most one character per loop so UART parsing is serviced between writes. */
    for (checked = 0; checked < 64; ++checked) {
        row = cursor / 16;
        col = cursor % 16;
        cursor = (uint8_t)((cursor + 1U) % 64U);
        if (displayed[row][col] != screen[row][col]) {
            OLED_ShowChar(row + 1, col + 1, screen[row][col]);
            displayed[row][col] = screen[row][col];
            break;
        }
    }
}
static DiagonalControl_State previous_sound;
static StraightControl_Status previous_ab_sound;
static uint8_t previous_route_points, ab_sound_active, route_sound_active;
static void ProcessSounds(void)
{
    DiagonalControl_State current;
    if (page == PAGE_FAST_STRAIGHT) {
        StraightControl_State ab;
        if (!ab_sound_active) return;
        StraightControl_GetState(&ab);
        if (ab.status == STRAIGHT_DONE && previous_ab_sound != STRAIGHT_DONE) Buzzer_Play(1, 100, 0);
        previous_ab_sound = ab.status;
        if (ab.status != STRAIGHT_ARMING && ab.status != STRAIGHT_RUNNING) ab_sound_active = 0;
        return;
    }
    if (page == PAGE_FAST_ROUTE) {
        Route2Control_State route;
        if (!route_sound_active) return;
        Route2Control_GetState(&route);
        if (route.completed_segments > previous_route_points) Buzzer_Play(1, 100, 0);
        previous_route_points = route.completed_segments;
        if (route.status != ROUTE2_RUNNING) route_sound_active = 0;
        return;
    }
    if (page != PAGE_DIAGONAL && page != PAGE_FOUR_LAPS) return;
    DiagonalControl_GetState(&current);
    /* Fault/finish take priority over a point reached on the same loop. */
    if (current.status != previous_sound.status &&
        current.status != DIAGONAL_IDLE && current.status != DIAGONAL_RUNNING &&
        current.status != DIAGONAL_DONE && current.status != DIAGONAL_STOPPED)
        Buzzer_Play(3, 150, 120);
    else if (current.status == DIAGONAL_DONE && previous_sound.status != DIAGONAL_DONE)
        Buzzer_Play(2, 120, 100);
    else if (current.status == DIAGONAL_STOPPED && previous_sound.status != DIAGONAL_STOPPED)
        Buzzer_Stop();
    else if (current.status == DIAGONAL_RUNNING) {
        if (previous_sound.status != DIAGONAL_RUNNING) Buzzer_Play(1, 80, 0);
        else if (current.completed_laps > previous_sound.completed_laps ||
                 (!previous_sound.ac_arrival_detected && current.ac_arrival_detected) ||
                 (!previous_sound.bd_arrival_detected && current.bd_arrival_detected) ||
                 (previous_sound.stage == DIAGONAL_FOLLOW_CB && current.stage == DIAGONAL_TURN_B))
            Buzzer_Play(1, 100, 0);
    }
    previous_sound = current;
}
static void StopMotion(void)
{
    Buzzer_Stop();
    memset(&previous_sound, 0, sizeof(previous_sound));
    previous_ab_sound = STRAIGHT_IDLE; previous_route_points = 0;
    ab_sound_active = route_sound_active = 0;
    Route2Control_Stop(); /* Cancels straight/arc, including pending segments. */
    DiagonalControl_Stop(); /* Cancels turn/straight/arc and pending stages. */
}
static void HandleKeys(uint8_t keys)
{
    StraightControl_State straight;
    Route2Control_State route;
    if (keys & KEY_1) {
        StopMotion();
        page = (uint8_t)((page + 1U) % PAGE_COUNT);
        return; /* Simultaneous presses never start a motor on the next page. */
    }
    if (!(keys & KEY_2)) return;
    if (page == PAGE_GRAY) Buzzer_Play(1, 100, 0); /* Stationary sound check. */
    else if (page == PAGE_ENCODER) Encoder_Reset();
    else if (page == PAGE_FAST_STRAIGHT) {
        StraightControl_GetState(&straight);
        if (straight.status == STRAIGHT_ARMING || straight.status == STRAIGHT_RUNNING)
            { StraightControl_Stop(); Buzzer_Stop(); ab_sound_active = 0; }
        else {
            StopMotion();
            /* 第1问判据：走满 1000mm 或 任一路见黑持续 30ms，任一满足即停。
               B 点正是 BC 半圆弧的起点，那里有线，见线停车比纯距离更准；
               1000mm 只是“一直没见到线”时的保险。前提是灰度在白底上不误报。 */
            ab_sound_active = StraightControl_StartFastABUntilLine(VEHICLE_STRAIGHT_ARM_MS);
        }
    } else if (page == PAGE_FAST_ROUTE) {
        Route2Control_GetState(&route);
        if (route.status == ROUTE2_RUNNING) { Route2Control_Stop(); Buzzer_Stop(); route_sound_active = 0; }
        else {
            StopMotion();
            route_sound_active = Route2Control_StartFast();
        }
    } else if (page == PAGE_TURN_RIGHT || page == PAGE_TURN_LEFT) {
        if (TurnControl_IsActive()) TurnControl_Stop();
        else {
            StopMotion();
            TurnControl_StartTest(page == PAGE_TURN_RIGHT ? TURN_RIGHT : TURN_LEFT);
        }
    } else if ((page == PAGE_DIAGONAL || page == PAGE_FOUR_LAPS)) {
        if (DiagonalControl_IsActive()) DiagonalControl_Stop();
        else {
            StopMotion();
            if (page == PAGE_FOUR_LAPS) DiagonalControl_StartFourLapsDirect();
            else DiagonalControl_StartLapDirect();
        }
    } else if (page == PAGE_OPEN) {
        /* 开环 30% 占空比跑 2 秒后自动停；期间不参与任何闭环保护。 */
        StopMotion();
        Motor_RunFor(300, 300, 2000);
    }
}
int main(void)
{
    uint32_t last_render;
    uint8_t keys;
    Board_Init();
    Motor_Init(); /* Establish stopped outputs before display initialization. */
    Buzzer_Init(); /* PA15 HIGH = silent before starting SysTick. */
    Delay_Init();
    Key_Init();
    Gray_Init();
    Encoder_Init();
    SpeedControl_Init();
    StraightControl_Init();
    ArcControl_Init();
    Route2Control_Init();
    TurnControl_Init();
    DiagonalControl_Init();
    Timebase_Init(); /* Starts key scanning, encoder sampling and timed motor stop. */
    OLED_Init();
    Key_GetEvents(); /* Discard initialization-time key presses. */
    JY60_Init();
    memset(displayed, ' ', sizeof(displayed));
    Render();
    last_render = Timebase_Millis();
    while (1) {
        SpeedControl_Heartbeat();
        JY60_Process(); 
        keys = Key_GetEvents();
        if (keys) HandleKeys(keys);
        if (DiagonalControl_IsActive()) DiagonalControl_Process();
        else if (TurnControl_IsActive()) TurnControl_Process();
        else if (Route2Control_IsActive()) Route2Control_Process();
        else { StraightControl_Process(); ArcControl_Process(); }
        ProcessSounds();
        if (keys || (uint32_t)(Timebase_Millis() - last_render) >= 100U) {
            last_render = Timebase_Millis();
            Render();
        }
        DisplayOneCharacter();
    }
}
