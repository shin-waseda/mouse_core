#include "logic/maze/run_path.h"

#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include "logic/control/slalom.h"

#define RUN_PI 3.14159265f
#define RUN_SQRT2 1.41421356f
#define DIAG_MM (SECTION_MM / RUN_SQRT2) // 斜めの1区間(斜めの点から次の斜めの点まで)

// 斜めの旋回の理想的な形: 角までの折れ線の短い方に収まる一番大きな円弧の長さを返し、長い方の残りを
// 前か後ろのオフセットにする(斜めの旋回でなければ全部0)
static float DiagIdealArc(RunType type, float *pre, float *post) {
    float a, b;
    *pre = *post = 0.0f;
    if (!RunType_DiagLegs(type, &a, &b)) return 0.0f;
    float th = fabsf(RunType_TurnDeg(type)) * RUN_PI / 180.0f;
    float tangent = (a < b) ? a : b; // 角から円弧の端まで
    float r = tangent / tanf(0.5f * th);
    if (type == RUN_DV90P_R || type == RUN_DV90P_L) { // 柱を回る V90 は、柱に近づかないよう半区画の半径に抑える
        r = SECTION_MM * 0.5f;
        tangent = r * tanf(0.5f * th);
    }
    *pre = a - tangent;
    *post = b - tangent;
    return r * th;
}

RunProfile RunProfile_Default(void) {
    RunProfile p = { 0 };
    p.accel = RUN_ACCEL_MM_S2;
    p.decel = RUN_ACCEL_MM_S2;
    p.vmax  = RUN_VMAX_MM_S;
    p.start_mm = RUN_START_BACK_MM;
    p.v_turn[RUN_SMALL90_R]  = RUN_V_SMALL90_MM_S;
    p.v_turn[RUN_SMALL90_L]  = RUN_V_SMALL90_MM_S;
    p.v_turn[RUN_LARGE90_R]  = RUN_V_LARGE90_MM_S;
    p.v_turn[RUN_LARGE90_L]  = RUN_V_LARGE90_MM_S;
    p.v_turn[RUN_LARGE180_R] = RUN_V_LARGE180_MM_S;
    p.v_turn[RUN_LARGE180_L] = RUN_V_LARGE180_MM_S;
    p.v_turn[RUN_D45IN_R]   = p.v_turn[RUN_D45IN_L]   = RUN_V_D45_MM_S;
    p.v_turn[RUN_D45OUT_R]  = p.v_turn[RUN_D45OUT_L]  = RUN_V_D45_MM_S;
    p.v_turn[RUN_D135IN_R]  = p.v_turn[RUN_D135IN_L]  = RUN_V_D135_MM_S;
    p.v_turn[RUN_D135OUT_R] = p.v_turn[RUN_D135OUT_L] = RUN_V_D135_MM_S;
    p.v_turn[RUN_DV90_R]    = p.v_turn[RUN_DV90_L]    = RUN_V_DV90_MM_S;
    p.v_turn[RUN_DV90P_R]   = p.v_turn[RUN_DV90P_L]   = RUN_V_DV90P_MM_S;
    for (int t = RUN_SMALL90_R; t < RUN_TYPE_COUNT; t++) {
        p.turn_len[t] = RunType_TurnLength((RunType)t);
        DiagIdealArc((RunType)t, &p.turn_pre[t], &p.turn_post[t]); // 斜めでなければ0
    }
    return p;
}

// 旋回 r(と左右を入れ替えた l)の動きを、速さ v_mm_s の形にして turns へ書く
static void SetTurnBoth(RunTurnSpec turns[RUN_TYPE_COUNT], RunType r, RunType l, float v_mm_s) {
    if (!RunType_TurnSpecAt(r, v_mm_s, &turns[r])) return;
    turns[l] = turns[r];
}

bool RunType_DiagTurnSpec(RunType type, float v_mm_s, RunTurnSpec *out) {
    SlalomParams p;
    switch (type) {
        case RUN_D45IN_R:
        case RUN_D45IN_L:
        case RUN_D45OUT_R:
        case RUN_D45OUT_L:
            p = (SlalomParams){ FAST_D45_V_MM_S, FAST_D45_OMEGA_DPS, FAST_D45_ALPHA_DPS2, 45.0f };
            break;
        case RUN_D135IN_R:
        case RUN_D135IN_L:
        case RUN_D135OUT_R:
        case RUN_D135OUT_L:
            p = (SlalomParams){ FAST_D135_V_MM_S, FAST_D135_OMEGA_DPS, FAST_D135_ALPHA_DPS2, 135.0f };
            break;
        case RUN_DV90_R:
        case RUN_DV90_L:
            p = (SlalomParams){ FAST_DV90_V_MM_S, FAST_DV90_OMEGA_DPS, FAST_DV90_ALPHA_DPS2, 90.0f };
            break;
        case RUN_DV90P_R:
        case RUN_DV90P_L:
            p = (SlalomParams){ FAST_DV90P_V_MM_S, FAST_DV90P_OMEGA_DPS, FAST_DV90P_ALPHA_DPS2, 90.0f };
            break;
        default:
            return false;
    }
    if (v_mm_s > 0.0f) Slalom_ScaleToSpeed(&p, v_mm_s);
    // 角までの折れ線に合わせた前後のオフセット
    float a = 0.0f, b = 0.0f, pre, post;
    RunType_DiagLegs(type, &a, &b);
    SlalomShape sh = Slalom_ComputeShape(&p);
    Slalom_TurnOffsets(&sh, p.angle_deg, a, b, &pre, &post);
    *out = (RunTurnSpec){ p.v_mm_s, p.omega_dps, p.alpha_dps2, p.angle_deg, pre, post };
    return true;
}

bool RunType_TurnSpecAt(RunType type, float v_mm_s, RunTurnSpec *out) {
    if (RunType_DiagTurnSpec(type, v_mm_s, out)) return true; // 斜めの旋回(オフセットは軌跡で決まるので速さによらない)
    SlalomParams p;
    SlalomOffsets o;
    switch (type) {
        case RUN_SMALL90_R:
        case RUN_SMALL90_L:
            // 小回り: 探索と同じ形(SLALOM_*)。前後のオフセットはずれのモデルから
            p = (SlalomParams){ SLALOM_V_MM_S, SLALOM_OMEGA_DPS, SLALOM_ALPHA_DPS2, 90.0f };
            if (v_mm_s > 0.0f) Slalom_ScaleToSpeed(&p, v_mm_s);
            o = Slalom_SmallTurnOffsets(&p);
            break;
        case RUN_LARGE90_R:
        case RUN_LARGE90_L:
            // 大回り: 前後のオフセットはスリップのモデル + *_ADJ(SLIP の LARGE90・LARGE180 と同じ)
            p = (SlalomParams){ FAST_LARGE90_V_MM_S, FAST_LARGE90_OMEGA_DPS, FAST_LARGE90_ALPHA_DPS2, 90.0f };
            if (v_mm_s > 0.0f) Slalom_ScaleToSpeed(&p, v_mm_s);
            o = Slalom_Large90Offsets(&p);
            break;
        case RUN_LARGE180_R:
        case RUN_LARGE180_L:
            p = (SlalomParams){ FAST_LARGE180_V_MM_S, 0.0f, FAST_LARGE180_ALPHA_DPS2, 180.0f };
            Slalom_SolveOmegaForSide(&p, SECTION_MM); // 横にちょうど1区画移る角速度(FAST_LARGE180_V_MM_S のとき)
            if (v_mm_s > 0.0f) Slalom_ScaleToSpeed(&p, v_mm_s);
            o = Slalom_Large180Offsets(&p);
            break;
        default:
            return false; // 直進・STOP・超信地旋回
    }
    *out = (RunTurnSpec){ p.v_mm_s, p.omega_dps, p.alpha_dps2, p.angle_deg, o.pre_mm, o.post_mm };
    return true;
}

RunProfile RunProfile_ForSpeeds(float vmax, float accel, float small_v, RunTurnSpec turns[RUN_TYPE_COUNT]) {
    return RunProfile_ForSpeedsLarge(vmax, accel, small_v, FAST_LARGE90_V_MM_S, FAST_LARGE180_V_MM_S, turns);
}

RunProfile RunProfile_ForSpeedsLarge(float vmax, float accel, float small_v, float large90_v, float large180_v,
                                     RunTurnSpec turns[RUN_TYPE_COUNT]) {
    RunTurnSpec local[RUN_TYPE_COUNT];
    if (turns == NULL) turns = local;
    for (int t = 0; t < RUN_TYPE_COUNT; t++) {
        RunTurnSpec zero = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };
        turns[t] = zero;
    }

    // 小回り・大回り: 探索と同じ形(SLALOM_*)・FAST_LARGE* の形を、曲がる軌跡を変えずに選んだ速さにする
    // (前後のオフセットもその速さで決める。RunType_TurnSpecAt)
    SetTurnBoth(turns, RUN_SMALL90_R, RUN_SMALL90_L, small_v);
    SetTurnBoth(turns, RUN_LARGE90_R, RUN_LARGE90_L, large90_v);
    SetTurnBoth(turns, RUN_LARGE180_R, RUN_LARGE180_L, large180_v);

    // 斜め: 入りと出は同じ形で、折れ線の前後が入れ替わる。
    // 速さは小回りに合わせて比例させる(FAST_DIAG_FOLLOW_SMALL。2026-12-10)。
    // FAST_D* の固定値のままだと、小回りだけ速くしたときに斜めが相対的に遅くなって選ばれなくなる
    // (横加速度 v × ω で比べると、小回りは 500mm/s で 0.40G・750mm/s で 0.90G まで上がるのに、
    //  斜めは 0.26〜0.28G のまま。実測: 小回りを 600 以上にすると 45° の圧縮が割に合わなくなる)。
    // 倍率は小回りの速さの比なので、既定(small_v = SLALOM_V_MM_S)では 1 = FAST_D* のまま。
    float dscale = (FAST_DIAG_FOLLOW_SMALL && small_v > 0.0f) ? (small_v / SLALOM_V_MM_S) : 1.0f;
    for (int t = RUN_D45IN_R; t < RUN_TYPE_COUNT; t++) {
        RunTurnSpec base;
        if (!RunType_DiagTurnSpec((RunType)t, 0.0f, &base)) continue; // 斜めの旋回でなければ書かない
        RunType_DiagTurnSpec((RunType)t, base.v_mm_s * dscale, &turns[t]);
    }

    RunProfile prof = RunProfile_Default();
    prof.accel = accel;
    prof.decel = (accel < FAST_DECEL_MAX_MM_S2) ? accel : FAST_DECEL_MAX_MM_S2; // 減速は滑りやすいので上限まで
    prof.vmax = vmax;
    for (int t = RUN_SMALL90_R; t < RUN_TYPE_COUNT; t++) {
        if (!RunType_IsTurn((RunType)t) || RunType_IsPivot((RunType)t)) continue; // 超信地旋回は既定(速さ0)のまま
        prof.v_turn[t] = turns[t].v_mm_s;
        prof.turn_pre[t] = turns[t].pre_mm;
        prof.turn_post[t] = turns[t].post_mm;
        // 旋回の長さは、機体が実際に曲がる道のり(角速度の上げ下げを含む = 速さ × 曲がる時間)に前後のオフセットを足したもの。
        // 理想の円弧の長さを使うと、曲線の部分の時間が短く出る(2026-10-10 のログ: 小回り 700mm/s で 0.162 秒と見積もり、
        // 実際は 0.183 秒。最短走行の見積もりが実測より 5〜12% 短かった主な原因)
        SlalomParams sp = { turns[t].v_mm_s, turns[t].omega_dps, turns[t].alpha_dps2, turns[t].angle_deg };
        prof.turn_len[t] = turns[t].pre_mm + Slalom_ComputeShape(&sp).length_mm + turns[t].post_mm;
    }
    return prof;
}

static float CurveTimeAt(const RunProfile *prof, RunType type, float v);

float RunProfile_CurveTime(const RunProfile *prof, RunType type) {
    return CurveTimeAt(prof, type, prof->v_turn[type]);
}

bool RunType_IsLarge(RunType type) {
    return (type >= RUN_LARGE90_R) && (type <= RUN_LARGE180_L);
}

bool RunType_IsTurn(RunType type) {
    return ((type >= RUN_SMALL90_R) && (type <= RUN_LARGE180_L)) ||
           ((type >= RUN_D45IN_R) && (type < RUN_TYPE_COUNT));
}

bool RunType_IsPivot(RunType type) {
    return (type == RUN_PIVOT90_R) || (type == RUN_PIVOT90_L);
}

bool RunType_StartsDiag(RunType type) {
    switch (type) {
        case RUN_DIAG:
        case RUN_D45OUT_R:
        case RUN_D45OUT_L:
        case RUN_D135OUT_R:
        case RUN_D135OUT_L:
        case RUN_DV90_R:
        case RUN_DV90_L:
        case RUN_DV90P_R:
        case RUN_DV90P_L: return true;
        default:          return false;
    }
}

bool RunType_EndsDiag(RunType type) {
    switch (type) {
        case RUN_DIAG:
        case RUN_D45IN_R:
        case RUN_D45IN_L:
        case RUN_D135IN_R:
        case RUN_D135IN_L:
        case RUN_DV90_R:
        case RUN_DV90_L:
        case RUN_DV90P_R:
        case RUN_DV90P_L: return true;
        default:          return false;
    }
}

bool RunType_DiagLegs(RunType type, float *leg_in_mm, float *leg_out_mm) {
    switch (type) {
        case RUN_D45IN_R:
        case RUN_D45IN_L:   *leg_in_mm = SECTION_MM;     *leg_out_mm = DIAG_MM;        return true;
        case RUN_D45OUT_R:
        case RUN_D45OUT_L:  *leg_in_mm = DIAG_MM;        *leg_out_mm = SECTION_MM;     return true;
        case RUN_D135IN_R:
        case RUN_D135IN_L:  *leg_in_mm = SECTION_MM;     *leg_out_mm = 2.0f * DIAG_MM; return true;
        case RUN_D135OUT_R:
        case RUN_D135OUT_L: *leg_in_mm = 2.0f * DIAG_MM; *leg_out_mm = SECTION_MM;     return true;
        case RUN_DV90_R:
        case RUN_DV90_L:
        case RUN_DV90P_R:
        case RUN_DV90P_L:   *leg_in_mm = DIAG_MM;        *leg_out_mm = DIAG_MM;        return true;
        default:            return false;
    }
}

float RunType_TurnLength(RunType type) {
    const float half = SECTION_MM * 0.5f;
    switch (type) {
        case RUN_SMALL90_R:
        case RUN_SMALL90_L:  return RUN_PI * 0.5f * half;                  // 半径1/2区画の90°
        case RUN_LARGE90_R:
        case RUN_LARGE90_L:  return RUN_PI * 0.5f * SECTION_MM;            // 半径1区画の90°
        case RUN_LARGE180_R:
        case RUN_LARGE180_L: return SECTION_MM + RUN_PI * half;             // 半区画 + 柱を回る半円 + 半区画
        default: {
            float pre, post;
            float arc = DiagIdealArc(type, &pre, &post); // 斜めの旋回(そうでなければ0)
            return pre + arc + post;
        }
    }
}

int RunType_QuarterTurns(RunType type) {
    switch (type) {
        case RUN_SMALL90_R:
        case RUN_LARGE90_R:
        case RUN_PIVOT90_R:  return 1;
        case RUN_SMALL90_L:
        case RUN_LARGE90_L:
        case RUN_PIVOT90_L:  return -1;
        case RUN_LARGE180_R: return 2;
        case RUN_LARGE180_L: return -2;
        default:             return 0;
    }
}

// 右に曲がる旋回なら +1、左なら −1(旋回でなければ0)
static int TurnSign(RunType type) {
    if (!RunType_IsTurn(type)) return 0;
    if (type >= RUN_D45IN_R && type <= RUN_DV90_L) return (((int)type - (int)RUN_D45IN_R) % 2 == 0) ? 1 : -1;
    if (type == RUN_DV90P_R) return 1;
    if (type == RUN_DV90P_L) return -1;
    return (RunType_QuarterTurns(type) > 0) ? 1 : -1;
}

float RunType_TurnDeg(RunType type) {
    switch (type) {
        case RUN_D45IN_R:
        case RUN_D45IN_L:
        case RUN_D45OUT_R:
        case RUN_D45OUT_L:  return 45.0f * (float)TurnSign(type);
        case RUN_D135IN_R:
        case RUN_D135IN_L:
        case RUN_D135OUT_R:
        case RUN_D135OUT_L: return 135.0f * (float)TurnSign(type);
        case RUN_DV90_R:
        case RUN_DV90_L:
        case RUN_DV90P_R:
        case RUN_DV90P_L:   return 90.0f * (float)TurnSign(type);
        default:            return 90.0f * (float)RunType_QuarterTurns(type);
    }
}

int RunType_DiagNextTurn(RunType type) {
    switch (type) {
        case RUN_D45IN_R:
        case RUN_D45IN_L:
        case RUN_D135IN_R:
        case RUN_D135IN_L: return -TurnSign(type); // 入りと逆の向きから、ジグザグが始まる
        case RUN_DV90_R:
        case RUN_DV90_L:   return TurnSign(type);  // V90 と同じ向きから
        case RUN_DV90P_R:
        case RUN_DV90P_L:  return -TurnSign(type); // 柱を回る V90 は、逆の向きから
        default:           return 0;
    }
}

uint8_t RunType_TurnMoves(RunType type, Direction d_in, Direction *moves) {
    int q = TurnSign(type);
    Direction d1 = Dir_Turn(d_in, q);
    switch (type) {
        case RUN_SMALL90_R:
        case RUN_SMALL90_L:
            moves[0] = d1;
            return 1;
        case RUN_LARGE90_R:
        case RUN_LARGE90_L:
            moves[0] = d_in;
            moves[1] = d1;
            moves[2] = d1;
            return 3;
        case RUN_LARGE180_R:
        case RUN_LARGE180_L: // A → B(前) → C(横) → D(後ろ)
            moves[0] = d_in;
            moves[1] = d1;
            moves[2] = Dir_Opposite(d_in);
            moves[3] = Dir_Opposite(d_in);
            return 4;
        case RUN_D45IN_R:
        case RUN_D45IN_L: // A をまっすぐ抜け、B を横へ抜ける境目(斜めの点)で終わる
            moves[0] = d_in;
            moves[1] = d1;
            return 2;
        case RUN_D135IN_R:
        case RUN_D135IN_L: // A を横へ抜け、B を後ろへ抜ける境目(斜めの点)で終わる
            moves[0] = d1;
            moves[1] = Dir_Opposite(d_in);
            return 2;
        case RUN_D45OUT_R:
        case RUN_D45OUT_L: // 斜めの点で入った区画を横へ抜け、次の区画をまっすぐ抜ける
            moves[0] = d1;
            moves[1] = d1;
            return 2;
        case RUN_D135OUT_R:
        case RUN_D135OUT_L: // 斜めの点で入った区画を横へ抜け、次の区画もさらに同じ向きへ曲がって抜ける
            moves[0] = d1;
            moves[1] = Dir_Turn(d1, q);
            return 2;
        case RUN_DV90_R:
        case RUN_DV90_L: // 斜めの点で入った区画を、入った向きのまま抜ける(角はその区画の、出ない側の境目)
            moves[0] = d_in;
            return 1;
        case RUN_DV90P_R:
        case RUN_DV90P_L: // 斜めの点で入った区画を横へ抜け、次の区画もさらに同じ向きへ曲がって抜ける(間の境目が角)
            moves[0] = d1;
            moves[1] = Dir_Turn(d1, q);
            return 2;
        default:
            return 0;
    }
}

const char *RunType_Name(RunType type) {
    switch (type) {
        case RUN_STOP:       return "STOP";
        case RUN_STRAIGHT:   return "STRAIGHT";
        case RUN_SMALL90_R:  return "SMALL90_R";
        case RUN_SMALL90_L:  return "SMALL90_L";
        case RUN_LARGE90_R:  return "LARGE90_R";
        case RUN_LARGE90_L:  return "LARGE90_L";
        case RUN_LARGE180_R: return "LARGE180_R";
        case RUN_LARGE180_L: return "LARGE180_L";
        case RUN_DIAG:       return "DIAG";
        case RUN_D45IN_R:    return "D45IN_R";
        case RUN_D45IN_L:    return "D45IN_L";
        case RUN_D45OUT_R:   return "D45OUT_R";
        case RUN_D45OUT_L:   return "D45OUT_L";
        case RUN_D135IN_R:   return "D135IN_R";
        case RUN_D135IN_L:   return "D135IN_L";
        case RUN_D135OUT_R:  return "D135OUT_R";
        case RUN_D135OUT_L:  return "D135OUT_L";
        case RUN_DV90_R:     return "DV90_R";
        case RUN_DV90_L:     return "DV90_L";
        case RUN_PIVOT90_R:  return "PIVOT90_R";
        case RUN_PIVOT90_L:  return "PIVOT90_L";
        case RUN_DV90P_R:    return "DV90P_R";
        case RUN_DV90P_L:    return "DV90P_L";
        default:             return "?";
    }
}

void RunList_Clear(RunList *list) {
    list->count = 0;
    list->start_mm = 0.0f;
    list->goal_tail = 0;
}

bool RunList_Push(RunList *list, RunCommand cmd) {
    if ((cmd.type == RUN_STRAIGHT || cmd.type == RUN_DIAG) && list->count > 0) {
        RunCommand *last = &list->items[list->count - 1];
        if (last->type == cmd.type && (uint16_t)last->halves + cmd.halves <= 0xFFu) {
            last->halves = (uint8_t)(last->halves + cmd.halves);
            return true;
        }
    }
    if (list->count >= RUN_LIST_MAX) return false;
    list->items[list->count++] = cmd;
    return true;
}

bool RunProfile_StraightTime(const RunProfile *prof, float dist, float v_in, float v_out,
                             float *time) {
    const float a = prof->accel;
    const float d = prof->decel;
    if (dist <= 0.0f) return false;
    // 速度を変えるのに要る距離が足りなければ無理(上げるなら加速度、下げるなら減速度で)
    if (v_out > v_in && v_out * v_out - v_in * v_in > 2.0f * a * dist) return false;
    if (v_out < v_in && v_in * v_in - v_out * v_out > 2.0f * d * dist) return false;

    // 加速して減速する三角形の頂点の速度(dist = (vp² − v_in²)/2a + (vp² − v_out²)/2d)。vmaxを超えるなら台形にする。
    float v_peak = sqrtf((2.0f * dist + v_in * v_in / a + v_out * v_out / d) / (1.0f / a + 1.0f / d));
    if (v_peak > prof->vmax) v_peak = prof->vmax;
    if (v_peak < v_in)  v_peak = v_in;  // v_in・v_outがvmaxを超えている場合
    if (v_peak < v_out) v_peak = v_out;

    float d_acc    = (v_peak * v_peak - v_in * v_in) / (2.0f * a);
    float d_dec    = (v_peak * v_peak - v_out * v_out) / (2.0f * d);
    float d_cruise = dist - d_acc - d_dec;
    if (d_cruise < 0.0f) d_cruise = 0.0f; // 丸め誤差

    *time = (v_peak - v_in) / a + (v_peak - v_out) / d + d_cruise / v_peak;
    return true;
}

bool RunProfile_StraightTimeTo(const RunProfile *prof, float dist, float v_in, float v_out, float x, float *time) {
    const float a = prof->accel;
    const float d = prof->decel;
    *time = 0.0f;
    if (dist <= 0.0f) return false;
    if (x > dist) x = dist;
    bool ok = !((v_out > v_in && v_out * v_out - v_in * v_in > 2.0f * a * dist) ||
                (v_out < v_in && v_in * v_in - v_out * v_out > 2.0f * d * dist));
    if (x <= 0.0f) return ok;
    if (!ok) {
        // 加速度が足りない: 必要な加速度で一様に変える(RunProfile_LinkedStraightTime と同じ)
        float acc = (v_out * v_out - v_in * v_in) / (2.0f * dist);
        float v2 = v_in * v_in + 2.0f * acc * x;
        *time = (sqrtf((v2 > 0.0f) ? v2 : 0.0f) - v_in) / acc;
        return false;
    }

    // RunProfile_StraightTime と同じ台形(加速 → 一定 → 減速)
    float v_peak = sqrtf((2.0f * dist + v_in * v_in / a + v_out * v_out / d) / (1.0f / a + 1.0f / d));
    if (v_peak > prof->vmax) v_peak = prof->vmax;
    if (v_peak < v_in)  v_peak = v_in;
    if (v_peak < v_out) v_peak = v_out;
    float d_acc    = (v_peak * v_peak - v_in * v_in) / (2.0f * a);
    float d_dec    = (v_peak * v_peak - v_out * v_out) / (2.0f * d);
    float d_cruise = dist - d_acc - d_dec;
    if (d_cruise < 0.0f) d_cruise = 0.0f;

    if (x <= d_acc) {
        *time = (sqrtf(v_in * v_in + 2.0f * a * x) - v_in) / a;
    } else if (x <= d_acc + d_cruise) {
        *time = (v_peak - v_in) / a + (x - d_acc) / v_peak;
    } else {
        // 減速の途中: 終わりから数える(止まる手前で v_peak² − 2d·y が丸めで残り、時間がずれるのを避ける)
        float v_x = sqrtf(v_out * v_out + 2.0f * d * (dist - x));
        if (v_x > v_peak) v_x = v_peak;
        float total = (v_peak - v_in) / a + (v_peak - v_out) / d + d_cruise / v_peak; // RunProfile_StraightTime と同じ
        *time = total - (v_x - v_out) / d;
    }
    return true;
}

// 指令iの前後で、直進の入りと出の速度に使う値(旋回ならその速度、列の端やSTOPなら0)。
// v_turn が NULL でなければ、旋回の速度は種類ごとの prof->v_turn ではなく指令ごとの v_turn[i] を使う
// (同じ種類の旋回でも場所によって速さを変える場合)。
static float BoundarySpeedAt(const RunList *list, const RunProfile *prof, const float *v_turn, int i) {
    if (i < 0 || i >= (int)list->count) return 0.0f;
    RunType t = (RunType)list->items[i].type;
    if (!RunType_IsTurn(t)) return 0.0f;
    return (v_turn != NULL) ? v_turn[i] : prof->v_turn[t];
}

// 旋回の曲線の部分を速さvで走る時間[s](RunProfile_CurveTime の、速さを指定できるもの)
static float CurveTimeAt(const RunProfile *prof, RunType type, float v) {
    if (!RunType_IsTurn(type) || v <= 0.0f) return 0.0f;
    return (prof->turn_len[type] - prof->turn_pre[type] - prof->turn_post[type]) / v;
}

// 指令iが旋回なら、その前オフセット・後オフセット(旋回でなければ0)
static float TurnPre(const RunList *list, const RunProfile *prof, int i) {
    if (i < 0 || i >= (int)list->count) return 0.0f;
    RunType t = (RunType)list->items[i].type;
    return RunType_IsTurn(t) ? prof->turn_pre[t] : 0.0f;
}

static float TurnPost(const RunList *list, const RunProfile *prof, int i) {
    if (i < 0 || i >= (int)list->count) return 0.0f;
    RunType t = (RunType)list->items[i].type;
    return RunType_IsTurn(t) ? prof->turn_post[t] : 0.0f;
}

bool RunProfile_LinkedStraightTime(const RunProfile *prof, float dist,
                                   float v_in, float off_in, float v_out, float off_out,
                                   float *time) {
    // 速度を変えられるか(戻り値)は、オフセットを含めた長い直進で決める
    float ext = dist + off_in + off_out;
    if (ext <= 0.0f) { // 長さ0(オフセットのない旋回どうしが直接つながる): 速度は変えられない
        *time = 0.0f;
        return v_in == v_out;
    }
    float t_ext;
    bool ok = RunProfile_StraightTime(prof, ext, v_in, v_out, &t_ext);
    if (!ok) t_ext = 2.0f * ext / (v_in + v_out); // 加速度が足りない: 必要な加速度で一様に変える

    // 時間は実機の走り方で数える(app/search_run の RunList_Drive): 前の旋回の後オフセットと次の旋回の前オフセットは
    // 旋回の速さのまま走り、加減速は間の直進だけで行う。オフセットの中でも加速するとした数え方だと、旋回の後の直進
    // 1本あたり約 10ms 短く出た(2026-10-10 のログ)。直進がない(旋回どうしが直接つながる)ときは、今までどおり
    // オフセットの中で速度を変える
    if (dist <= 0.0f) {
        *time = t_ext;
        return ok;
    }
    float t;
    if (!RunProfile_StraightTime(prof, dist, v_in, v_out, &t)) t = 2.0f * dist / (v_in + v_out);
    if (off_in > 0.0f && v_in > 0.0f) t += off_in / v_in;
    if (off_out > 0.0f && v_out > 0.0f) t += off_out / v_out;
    *time = t;
    return ok;
}

bool RunList_EstimateTime(const RunList *list, const RunProfile *prof,
                          float *total, float *times, uint16_t *bad_index) {
    return RunList_EstimateTimeEnds(list, prof, 0.0f, 0.0f, total, times, bad_index);
}

bool RunList_EstimateTimeEnds(const RunList *list, const RunProfile *prof, float v_start, float v_end,
                              float *total, float *times, uint16_t *bad_index) {
    return RunList_EstimateTimeSpeeds(list, prof, v_start, v_end, NULL, total, times, bad_index);
}

// 直進の指令 i(STRAIGHT・DIAG)の長さと、入り・出の速度とオフセット(列の端は v_start / v_end)。
// 最初の指令なら list->start_mm を足す(止まった所から走り出す)
typedef struct {
    float dist, v_in, off_in, v_out, off_out;
    float unit; // 1単位(半区画か斜めの1区間)の長さ
} StraightIo;

static StraightIo StraightAt(const RunList *list, const RunProfile *prof, const float *v_turn, float v_start,
                             float v_end, uint16_t i) {
    const RunCommand *c = &list->items[i];
    StraightIo s;
    // 斜めの直進は1区間が 1区画/√2(最高速度・加速度は直進と同じ)
    s.unit = (c->type == RUN_DIAG) ? DIAG_MM : SECTION_MM * 0.5f;
    s.dist = (float)c->halves * s.unit;
    if (i == 0) s.dist += list->start_mm;
    // 列の端(先頭の前・STOP か終わり)は、v_start / v_end
    bool last = (i + 1u >= list->count) || (list->items[i + 1u].type == RUN_STOP);
    s.v_in  = (i == 0) ? v_start : BoundarySpeedAt(list, prof, v_turn, (int)i - 1);
    s.v_out = last ? v_end : BoundarySpeedAt(list, prof, v_turn, (int)i + 1);
    s.off_in  = (i > 0) ? TurnPost(list, prof, (int)i - 1) : 0.0f;
    s.off_out = TurnPre(list, prof, (int)i + 1);
    return s;
}

bool RunList_EstimateTimeSpeeds(const RunList *list, const RunProfile *prof, float v_start, float v_end,
                                const float *v_turn, float *total, float *times, uint16_t *bad_index) {
    bool ok = true;
    float sum = 0.0f;

    for (uint16_t i = 0; i < list->count; i++) {
        const RunCommand *c = &list->items[i];
        RunType t = (RunType)c->type;
        float dt = 0.0f;

        if (t == RUN_STRAIGHT || t == RUN_DIAG) {
            StraightIo s = StraightAt(list, prof, v_turn, v_start, v_end, i);
            if (!RunProfile_LinkedStraightTime(prof, s.dist, s.v_in, s.off_in, s.v_out, s.off_out, &dt)) {
                if (ok && bad_index != NULL) *bad_index = i;
                ok = false;
            }
        } else if (RunType_IsTurn(t)) {
            float v = BoundarySpeedAt(list, prof, v_turn, (int)i);
            dt = CurveTimeAt(prof, t, v);
            // 旋回どうしが直接つながるときは、前の旋回の後オフセット + この旋回の前オフセットを
            // 長さ0の直進として加減速する(速度が違えば、そこで変える)
            if (i > 0 && RunType_IsTurn((RunType)list->items[i - 1].type)) {
                float link;
                if (!RunProfile_LinkedStraightTime(prof, 0.0f, BoundarySpeedAt(list, prof, v_turn, (int)i - 1),
                                                   TurnPost(list, prof, (int)i - 1),
                                                   v, prof->turn_pre[t], &link)) {
                    if (ok && bad_index != NULL) *bad_index = i;
                    ok = false;
                }
                dt += link;
            }
        }

        if (times != NULL) times[i] = dt;
        sum += dt;
    }

    *total = sum;
    return ok;
}

// 指令 i が直進(STRAIGHT・DIAG)ならtrue
static bool IsStraightAt(const RunList *list, int i) {
    if (i < 0 || i >= (int)list->count) return false;
    RunType t = (RunType)list->items[i].type;
    return t == RUN_STRAIGHT || t == RUN_DIAG;
}

bool RunList_EstimateRace(const RunList *list, const RunProfile *prof, const float *v_turn, float *race,
                          float *total, float *times, uint16_t *bad_index) {
    float sum;
    bool ok = RunList_EstimateTimeSpeeds(list, prof, 0.0f, 0.0f, v_turn, &sum, times, bad_index);
    if (total != NULL) *total = sum;

    // 最初の直進(スタートの区画の境目を越える)と最後の直進(ゴールの境目を越える)だけ、越える所までの時間に置き換える
    int first = (list->count > 0 && list->items[0].type == RUN_STRAIGHT) ? 0 : -1;
    int last = -1;
    for (int i = 0; i < (int)list->count; i++) {
        if (list->items[i].type == RUN_STOP) break;
        last = i;
    }
    if (!IsStraightAt(list, last)) last = -1;

    float r = sum;
    for (int pass = 0; pass < 2; pass++) {
        int i = (pass == 0) ? first : last;
        if (i < 0 || (pass == 1 && i == first)) continue; // 同じ直進なら1回で両方
        StraightIo s = StraightAt(list, prof, v_turn, 0.0f, 0.0f, (uint16_t)i);
        float full;
        RunProfile_LinkedStraightTime(prof, s.dist, s.v_in, s.off_in, s.v_out, s.off_out, &full);
        // 直進の中で数える範囲 [x0, x1](直進の始めから)
        float x0 = (i == first) ? list->start_mm + SECTION_MM * 0.5f : 0.0f;
        float x1 = (i == last) ? s.dist - (float)list->goal_tail * s.unit : s.dist;
        if (x1 < 0.0f) x1 = 0.0f;
        if (x0 > x1) x0 = x1;
        float t0, t1;
        RunProfile_StraightTimeTo(prof, s.dist, s.v_in, s.v_out, x0, &t0);
        RunProfile_StraightTimeTo(prof, s.dist, s.v_in, s.v_out, x1, &t1);
        float part = t1 - t0;
        // 前の旋回の後オフセット(境目より前)は始めから数えるときだけ、次の旋回の前オフセットは終わりまで数えるときだけ
        if (i != first && s.off_in > 0.0f && s.v_in > 0.0f) part += s.off_in / s.v_in;
        if (i != last && s.off_out > 0.0f && s.v_out > 0.0f) part += s.off_out / s.v_out;
        r += part - full;
    }
    *race = (r > 0.0f) ? r : 0.0f;
    return ok;
}

// ---- 指令の列の旋回の速さを決める ----

// 作業領域(run_path.c に1つだけ。下の経路の組み立ての作業領域とは別)
static uint16_t s_spd_item[RUN_LIST_MAX];  // 境目の番号(1..m) → 旋回の指令の番号
static float    s_spd_v[RUN_LIST_MAX + 2]; // 境目の速さ(0 と m+1 は列の端)
static float    s_spd_ext[RUN_LIST_MAX + 1]; // 境目と境目の間で速度を変えられる長さ[mm]

// 速さvから長さextを加速度aで変えて届く速さ。extが0なら速度を変えられない。
// ほんのわずか下げるのは、浮動小数の丸めで「ぎりぎり届かない」と判定されるのを避けるため
// (RunProfile_StraightTime の判定は v_out² − v_in² > 2a·dist なので、等号ぎりぎりの値が落ちる)。
static float ReachSpeed(float v, float a, float ext) {
    if (ext <= 0.0f) return v;
    return 0.999999f * sqrtf(v * v + 2.0f * a * ext);
}

bool RunList_OptimizeTurnSpeeds(const RunList *list, const RunProfile *prof, float v_start, float v_end,
                                float *v_turn) {
    for (uint16_t i = 0; i < RUN_LIST_MAX; i++) v_turn[i] = 0.0f;

    // 旋回の指令を拾って、その速さの上限(prof->v_turn)を境目の速さの初期値にする
    uint16_t m = 0;
    for (uint16_t i = 0; i < list->count; i++) {
        RunType t = (RunType)list->items[i].type;
        if (!RunType_IsTurn(t)) continue;
        s_spd_item[m] = i;
        s_spd_v[m + 1] = prof->v_turn[t];
        m++;
    }
    s_spd_v[0] = v_start;
    s_spd_v[m + 1] = v_end;

    // 境目と境目の間で加減速に使える長さ(間の直進 + 前の旋回の後オフセット + 次の旋回の前オフセット)。
    // 旋回どうしが直結している所は直進が無いので、オフセットの中だけで速度を変える(RunProfile_LinkedStraightTime と同じ)
    for (uint16_t j = 0; j <= m; j++) {
        uint16_t from = (j == 0) ? 0u : (uint16_t)(s_spd_item[j - 1] + 1u);
        uint16_t to = (j == m) ? list->count : s_spd_item[j];
        float dist = 0.0f;
        for (uint16_t i = from; i < to; i++) {
            RunType t = (RunType)list->items[i].type;
            if (t == RUN_STRAIGHT) dist += (float)list->items[i].halves * SECTION_MM * 0.5f;
            else if (t == RUN_DIAG) dist += (float)list->items[i].halves * DIAG_MM;
        }
        if (from == 0u && IsStraightAt(list, 0)) dist += list->start_mm; // 止まった所から走り出す分
        float off_in = (j == 0) ? 0.0f : prof->turn_post[list->items[s_spd_item[j - 1]].type];
        float off_out = (j == m) ? 0.0f : prof->turn_pre[list->items[s_spd_item[j]].type];
        s_spd_ext[j] = dist + off_in + off_out;
    }

    // 前向き(加速で届く上限)→ 後ろ向き(減速で落とせる上限)の2回で厳密に求まる。
    //   前向きの後: f[i] = min_{j≤i}(上限_j から加速して i に届く速さ)
    //   後ろ向きの後: u[i] = min_{k≥i}(f[k] から減速して i に落とせる速さ)
    // 「j より前から加速して i を通り過ぎ、また戻る」ような組み合わせは必ず上の値より大きいので、
    // これで「実現可能な範囲での成分ごと最大」になる。時間は各速さについて単調に減るので、それが最短。
    for (uint16_t j = 0; j < m; j++) {
        float lim = ReachSpeed(s_spd_v[j], prof->accel, s_spd_ext[j]);
        if (s_spd_v[j + 1] > lim) s_spd_v[j + 1] = lim;
    }
    for (uint16_t j = m + 1; j > 1; j--) {
        float lim = ReachSpeed(s_spd_v[j], prof->decel, s_spd_ext[j - 1]);
        if (s_spd_v[j - 1] > lim) s_spd_v[j - 1] = lim;
    }

    bool ok = true;
    for (uint16_t j = 1; j <= m; j++) {
        uint16_t i = s_spd_item[j - 1];
        // 超信地旋回は速さ0のまま(上限が0)。それ以外で0まで落ちたら走れない
        if (s_spd_v[j] <= 0.0f && prof->v_turn[list->items[i].type] > 0.0f) ok = false;
        v_turn[i] = s_spd_v[j];
    }
    return ok;
}

// ---- 区画の経路 → 最短走行の指令 ----

// 大回りを使ってよい範囲(区画ごと)。加速度が足りないときに1段ずつ下げる。
enum { LARGE_ALL = 0, LARGE_NO180, LARGE_NONE };

// 作業領域(約1.8KB)。Dijkstraの作業領域と同じく、同時に呼んではいけない。
static int8_t   s_turn[RUN_LIST_MAX];     // 区画kでの曲がり方(0、右+1、左-1)。kは経路の何区画目か
static uint8_t  s_limit[RUN_LIST_MAX];    // 区画kから始まる大回りの制限(LARGE_*)
static uint16_t s_item_cell[RUN_LIST_MAX]; // 指令の番号 → その旋回が始まる区画(大回りでなければ0。斜めの区間の指令は入りの区画)
static bool     s_diag_off[RUN_LIST_MAX]; // 区画kから斜めに入らない(加速度が足りなかった)
// 区画kに斜めの点から入ったとき、斜めのまま進んで出で境目に戻れるか。ジグザグの続きの向き z ごとに
// bit0 が z = +1(右)、bit1 が z = −1(左)。DiagContinuable が後ろから埋める
static uint8_t  s_dcont[RUN_LIST_MAX + 1];
// 今作っている列のゴールでの止まり方と、スタートで置いた所(RunPath_FromRouteGoal。NULL なら中心で止まって走り出し、
// ゴールの区画の中心で止まる)
static const RunGoal *s_goal = NULL;
static float s_start_mm = 0.0f;
// DV90 を外側に壁が無い所だけ使うための地図(RunPath_SetDiagMap。FAST_DIAG_USE_DV90 が 0 のとき)と、区画 k の位置・入る向き
static const WallMap *s_dmap = NULL;
static WallView s_dview = WALL_VIEW_KNOWN;
static MazePos s_dstart;
static Direction s_dheading = DIR_NORTH;
static MazePos s_kpos[RUN_LIST_MAX];
static uint8_t s_kdir[RUN_LIST_MAX];

void RunPath_SetDiagMap(const WallMap *map, WallView view, MazePos start, Direction heading) {
    s_dmap = map;
    s_dview = view;
    s_dstart = start;
    s_dheading = heading;
}

// 区画 k に斜めの点から入り(ジグザグの続きは z)、区画 k をまっすぐ抜けて V90(DV90)にしてよいか。
// 曲がりは −z の向き(z > 0 なら左)で、角は区画 k の z の側(曲がりの外側)の境目
static bool DV90Ok(uint16_t k, int z) {
    if (FAST_DIAG_USE_DV90) return true;
    if (s_dmap == NULL) return false;
    Direction outer = Dir_Turn((Direction)s_kdir[k], z);
    return !WallMap_HasWall(s_dmap, s_kpos[k], outer, s_dview);
}

static uint8_t DiagBit(int z) {
    return (z > 0) ? 1u : 2u;
}

// 区画 k の曲がり方(区画 1〜last の外は、どの向きとも合わない値)
static int TurnAt(uint16_t k, uint16_t last) {
    return (k >= 1u && k <= last) ? (int)s_turn[k] : 100;
}

// s_dcont を区画 last から前へ埋める。区画 k に斜めの点から入り、ジグザグの続きが z のとき:
//   出: 区画 k を z へ抜け、次の区画をまっすぐ(D45OUT)か z へ(D135OUT)抜けて境目に戻る(ゴールの区画には入らない)
//   ジグザグの続き: 区画 k を z へ抜け、次の区画に斜めの点から入る(続きは −z)
//   V90: 区画 k をまっすぐ抜け(V90 は −z)、次の区画は −z へ曲がるジグザグの続き(V90 の連続で直線の通路を斜めに進むことはしない)
//   柱を回る V90: 区画 k と次の区画を z へ抜け(V90 は z)、その次の区画に斜めの点から入る(続きは −z)
// ゴールの区画(last + 1)に斜めの点から入ったときは、s_goal->diag が 1 以上なら斜めのまま進んで止まれる(2026-12-16)。
// ゴールの区画の中の曲がり方は経路にないので、V90 の後の「次の区画は −z へ曲がる」はゴールの区画なら見ない。
static void DiagContinuable(uint16_t last) {
    s_dcont[last + 1u] = 0;
    if (s_goal != NULL) {
        if (s_goal->diag[0] > 0u) s_dcont[last + 1u] |= DiagBit(1);
        if (s_goal->diag[1] > 0u) s_dcont[last + 1u] |= DiagBit(-1);
    }
    for (uint16_t k = last; k >= 1u; k--) {
        uint8_t m = 0;
        for (int z = 1; z >= -1; z -= 2) {
            int a = TurnAt(k, last);
            int b = TurnAt((uint16_t)(k + 1u), last);
            bool next = (s_dcont[k + 1u] & DiagBit(-z)) != 0u;
            bool next2 = (k + 2u <= last + 1u) && (s_dcont[k + 2u] & DiagBit(-z)) != 0u;
            bool ok = (a == z && (b == 0 || b == z)) ||  // 出
                      (a == z && next) ||                // ジグザグの続き
                      (a == 0 && (b == -z || k == last) && next && DV90Ok(k, z)) || // V90(DV90)
                      (a == z && b == z && next2);       // 柱を回る V90
            if (ok) m |= DiagBit(z);
        }
        s_dcont[k] = m;
    }
}

// 区画 k の境目から斜めに入れるなら、入りの指令と、入りの後の区画・ジグザグの続きを返す(入れなければ RUN_STOP)
static RunType DiagEntry(uint16_t k, uint16_t last, uint16_t *k_next, int *z_next) {
    int a = TurnAt(k, last);
    int b = TurnAt((uint16_t)(k + 1u), last);
    if (b != 1 && b != -1) return RUN_STOP; // b が ±1 なら区画 k + 1 は last 以下なので、k + 2 は s_dcont の中
    if ((s_dcont[k + 2u] & DiagBit(-b)) == 0u) return RUN_STOP;
    *k_next = (uint16_t)(k + 2u);
    *z_next = -b;
    if (a == 0) return (b > 0) ? RUN_D45IN_R : RUN_D45IN_L;   // 0 R
    if (a == b) return (b > 0) ? RUN_D135IN_R : RUN_D135IN_L; // R R
    return RUN_STOP;
}

static bool PushCmd(RunList *out, RunType type, uint8_t halves, uint16_t large_cell);

// 区画 k に斜めの点から入った所(ジグザグの続きは z。s_dcont で続けられると分かっていること)から、
// 出で境目に戻るまでを指令にする。戻った境目の区画を *k_end に書く。
// ゴールの区画に斜めの点から入ったら、斜めのまま s_goal->diag の区間だけ進んで止まる(*in_goal を true にする)。
// cell は斜めの区間の入りの区画(加速度が足りないときに、そこからの斜めをやめる)
static bool BuildDiag(uint16_t k, int z, uint16_t last, uint16_t cell, RunList *out, uint16_t *k_end,
                      bool *in_goal) {
    *in_goal = false;
    while (k <= last + 1u) {
        if (k == last + 1u) { // ゴールの区画に斜めの点から入った
            uint8_t tail = (s_goal != NULL) ? s_goal->diag[(z > 0) ? 0 : 1] : 0u;
            if (tail == 0u) return false; // s_dcont と合わない(起きないはず)
            if (!PushCmd(out, RUN_DIAG, tail, cell)) return false;
            out->goal_tail = tail;
            *k_end = k;
            *in_goal = true;
            return true;
        }
        int a = TurnAt(k, last);
        int b = TurnAt((uint16_t)(k + 1u), last);
        bool next = (s_dcont[k + 1u] & DiagBit(-z)) != 0u;
        if (a == z && next) { // ジグザグの続き(その先が V90 の場合も)。斜めのまま進める限り進む
            if (!PushCmd(out, RUN_DIAG, 1, cell)) return false;
        } else if (a == 0 && (b == -z || k == last) && next && DV90Ok(k, z)) { // V90(ジグザグの続きと逆の向きへ)
            if (!PushCmd(out, (z > 0) ? RUN_DV90_L : RUN_DV90_R, 0, cell)) return false;
        } else if (a == z && b == z && (s_dcont[k + 2u] & DiagBit(-z)) != 0u) { // 柱を回る V90(ジグザグの続きの向きへ)
            if (!PushCmd(out, (z > 0) ? RUN_DV90P_R : RUN_DV90P_L, 0, cell)) return false;
            k = (uint16_t)(k + 2u);
            z = -z;
            continue;
        } else if (a == z && (b == 0 || b == z)) { // 出
            RunType t = (b == 0) ? ((z > 0) ? RUN_D45OUT_R : RUN_D45OUT_L)
                                 : ((z > 0) ? RUN_D135OUT_R : RUN_D135OUT_L);
            if (!PushCmd(out, t, 0, cell)) return false;
            *k_end = (uint16_t)(k + 2u);
            return true;
        } else {
            return false; // s_dcont と合わない(起きないはず)
        }
        k++;
        z = -z; // ジグザグの1区間の後も、V90 の後も、続きの向きは入れ替わる
    }
    return false;
}

// 区画k, k+1, ... の曲がり方が pattern(sは右+1か左-1)と同じならtrue
static bool MatchTurns(uint16_t k, uint16_t last, const int8_t *pattern, uint16_t len, int8_t s) {
    if (k + len - 1 > last) return false;
    for (uint16_t i = 0; i < len; i++) {
        if (s_turn[k + i] != pattern[i] * s) return false;
    }
    return true;
}

static bool PushCmd(RunList *out, RunType type, uint8_t halves, uint16_t large_cell) {
    RunCommand c = { (uint8_t)type, halves };
    if (!RunList_Push(out, c)) return false;
    s_item_cell[out->count - 1] = large_cell;
    return true;
}

// 区画1〜last(lastの次がゴールの区画)を、s_limit・s_diag_off に従って指令にする
static bool BuildRun(uint16_t last, bool use_large, bool use_diag, RunList *out) {
    static const int8_t kPat180[4] = { 0, 1, 1, 0 };
    static const int8_t kPat90[3]  = { 0, 1, 0 };

    RunList_Clear(out);
    out->start_mm = s_start_mm;
    if (!PushCmd(out, RUN_STRAIGHT, 1, 0)) return false; // スタートの中心 → 境目

    // at_center: 前の大回りが区画kの中心で終わっていて、そこにいる
    // (区画kの前半分は使い済み。次の大回りはここから直接始められる)
    bool at_center = false;
    uint16_t k = 1;
    while (k <= last) {
        bool done = false;
        // 斜め: 境目にいて、入り(0 R・R R)の後を斜めのまま最後までたどれるとき
        if (use_diag && !at_center && !s_diag_off[k]) {
            uint16_t k_diag;
            int z;
            RunType entry = DiagEntry(k, last, &k_diag, &z);
            if (entry != RUN_STOP) {
                if (!PushCmd(out, entry, 0, k)) return false;
                bool in_goal;
                if (!BuildDiag(k_diag, z, last, k, out, &k, &in_goal)) return false;
                if (in_goal) return PushCmd(out, RUN_STOP, 0, 0); // 斜めのままゴールに入って止まった
                continue; // 出の後は区画 k の境目にいる
            }
        }
        if (use_large && k + 1 <= last) {
            int8_t s = s_turn[k + 1]; // 大回りなら2区画目で曲がる
            if (s != 0) {
                bool right = (s > 0);
                // 大回りは区画kの中心から最後の区画の中心まで。前後の半区画は直進に入れる
                RunType large = RUN_STOP;
                uint16_t used = 0;
                if (s_limit[k] == LARGE_ALL && MatchTurns(k, last, kPat180, 4, s)) {
                    large = right ? RUN_LARGE180_R : RUN_LARGE180_L;
                    used = 4;
                } else if (s_limit[k] <= LARGE_NO180 && MatchTurns(k, last, kPat90, 3, s)) {
                    large = right ? RUN_LARGE90_R : RUN_LARGE90_L;
                    used = 3;
                }
                if (used > 0) {
                    if (!at_center && !PushCmd(out, RUN_STRAIGHT, 1, 0)) return false; // 境目 → 中心
                    if (!PushCmd(out, large, 0, k)) return false;
                    // 最後の区画の中心にいる。その区画から次の大回りを始められるので、kはそこへ
                    k = (uint16_t)(k + used - 1);
                    at_center = true;
                    done = true;
                }
            }
        }
        if (!done && at_center) {
            // 大回りの後の区画の残り半分(中心 → 境目)
            if (!PushCmd(out, RUN_STRAIGHT, 1, 0)) return false;
            k++;
            at_center = false;
            done = true;
        }
        if (!done) {
            bool ok;
            if (s_turn[k] == 0)     ok = PushCmd(out, RUN_STRAIGHT, 2, 0);
            else if (s_turn[k] > 0) ok = PushCmd(out, RUN_SMALL90_R, 0, 0);
            else                    ok = PushCmd(out, RUN_SMALL90_L, 0, 0);
            if (!ok) return false;
            k++;
        }
    }

    // 最後の境目(ゴールの境目) → ゴールの区画の中をまっすぐ進んで、一番遠い区画の中心で止まる
    uint8_t tail = (s_goal != NULL && s_goal->straight > 0u) ? s_goal->straight : 1u;
    if (!PushCmd(out, RUN_STRAIGHT, tail, 0)) return false;
    out->goal_tail = tail;
    return PushCmd(out, RUN_STOP, 0, 0);
}

// 指令iが大回りなら、始まる区画の制限を1段下げる。斜めの区間の指令なら、その入りの区画から斜めに入らない。下げたらtrue。
static bool Demote(const RunList *list, int i) {
    if (i < 0 || i >= (int)list->count) return false;
    RunType t = (RunType)list->items[i].type;
    uint16_t cell = s_item_cell[i];
    if (RunType_StartsDiag(t) || RunType_EndsDiag(t)) {
        s_diag_off[cell] = true;
        return true;
    }
    if (t == RUN_LARGE180_R || t == RUN_LARGE180_L) {
        s_limit[cell] = LARGE_NO180;
        return true;
    }
    if (t == RUN_LARGE90_R || t == RUN_LARGE90_L) {
        s_limit[cell] = LARGE_NONE;
        return true;
    }
    return false;
}

// 列の比べる時間(s_goal があれば規定の時間、なければ止まるまでの時間)を *t へ書き、加速度が足りるかを返す
static bool EstimateObjective(const RunList *list, const RunProfile *prof, const float *v_turn, float *t,
                              uint16_t *bad) {
    if (s_goal != NULL) return RunList_EstimateRace(list, prof, v_turn, t, NULL, NULL, bad);
    return RunList_EstimateTimeSpeeds(list, prof, 0.0f, 0.0f, v_turn, t, NULL, bad);
}

// s_limit・s_diag_off に従って指令の列を作り、加速度が足りない直進があれば、隣の大回り・斜めを下げて作り直す
// (1回で1つの区画の制限が1段下がるので、3 × 区画数 回で必ず終わる)。小回りでも足りなければ、そのまま返す。
// 見積もりの時間を *total に、加速度が足りたかを *feasible に書く。作れなければ false
// v_turn が NULL でなければ、旋回の速さを指令ごとに決め(RunList_OptimizeTurnSpeeds)、その速さで時間と
// 加速度の足りるかを見る。速さを落としても加減速が入りきらない旋回(速さが0まで落ちる)があるときだけ下げる
static bool BuildFeasible(uint16_t last, bool use_large, bool use_diag, const RunProfile *prof, RunList *out,
                          float *total, bool *feasible, float *v_turn) {
    for (uint32_t guard = 0; guard <= 3u * ((uint32_t)last + 1u); guard++) {
        if (!BuildRun(last, use_large, use_diag, out)) return false;
        uint16_t bad;
        if (v_turn != NULL) {
            bool opt = RunList_OptimizeTurnSpeeds(out, prof, 0.0f, 0.0f, v_turn);
            *feasible = EstimateObjective(out, prof, v_turn, total, &bad);
            if (!opt) {
                // 速さが0まで落ちる旋回がある(遅くしても入りきらない)。その旋回を下げる
                *feasible = false;
                for (uint16_t i = 0; i < out->count; i++) {
                    RunType t = (RunType)out->items[i].type;
                    if (RunType_IsTurn(t) && !RunType_IsPivot(t) && v_turn[i] <= 0.0f) {
                        bad = i;
                        break;
                    }
                }
            }
        } else {
            *feasible = EstimateObjective(out, prof, NULL, total, &bad);
        }
        if (*feasible) return true;
        // 直進なら前後の旋回、旋回(速度の違う旋回が直接つながる)ならその旋回と1つ前
        bool demoted = Demote(out, (int)bad - 1);
        if (out->items[bad].type == RUN_STRAIGHT) demoted = Demote(out, (int)bad + 1) || demoted;
        else                                      demoted = Demote(out, (int)bad) || demoted;
        if (!demoted) return true;
    }
    return true;
}

// s_limit・s_diag_off を初めから作り直して指令の列を作り、斜めの区間ごとに「やめた方が速ければやめる」をくり返す。
// 見積もりの時間を *total、加速度が足りたかを *feasible に書く(v_turn は BuildFeasible と同じ意味)。作れなければ false
static bool SearchRun(uint16_t last, uint16_t moves, bool use_large, bool use_diag, const RunProfile *prof,
                      float *v_turn, RunList *out, float *total, bool *feasible) {
    for (uint16_t k = 0; k <= moves; k++) {
        s_limit[k] = LARGE_ALL;
        s_diag_off[k] = false;
    }
    if (use_diag) DiagContinuable(last);
    if (!BuildFeasible(last, use_large, use_diag, prof, out, total, feasible, v_turn)) return false;
    if (!use_diag) return true;

    // 斜めの区間ごとに、やめた(その入りの区画から斜めに入らない)方が速ければやめる。
    // やめると前後の形が変わって別の所から斜めが始まることもあるので、変わらなくなるまでくり返す
    // (やめる区画は増えるだけなので、区画の数の回数で終わる)
    static RunList trial;
    static float trial_v[RUN_LIST_MAX];
    static uint8_t save_limit[RUN_LIST_MAX];
    static bool save_off[RUN_LIST_MAX];
    static uint16_t save_cell[RUN_LIST_MAX];
    bool changed = true;
    while (changed) {
        changed = false;
        for (uint16_t i = 0; i < out->count; i++) {
            RunType t = (RunType)out->items[i].type;
            if (t != RUN_D45IN_R && t != RUN_D45IN_L && t != RUN_D135IN_R && t != RUN_D135IN_L) continue;
            uint16_t cell = s_item_cell[i];
            memcpy(save_limit, s_limit, sizeof(save_limit));
            memcpy(save_off, s_diag_off, sizeof(save_off));
            memcpy(save_cell, s_item_cell, sizeof(save_cell));
            s_diag_off[cell] = true;
            float t_trial;
            bool f_trial;
            if (!BuildFeasible(last, use_large, use_diag, prof, &trial, &t_trial, &f_trial,
                               (v_turn != NULL) ? trial_v : NULL)) {
                return false;
            }
            // 加速度が足りるようになるか、同じなら時間が短くなればやめる(同じ時間なら斜めのまま)
            if ((f_trial && !*feasible) || (f_trial == *feasible && t_trial < *total - 1e-6f)) {
                *out = trial;
                if (v_turn != NULL) memcpy(v_turn, trial_v, sizeof(trial_v));
                *total = t_trial;
                *feasible = f_trial;
                changed = true;
                break; // 指令の列が変わったので、初めから見直す
            }
            memcpy(s_limit, save_limit, sizeof(save_limit));
            memcpy(s_diag_off, save_off, sizeof(save_off));
            memcpy(s_item_cell, save_cell, sizeof(save_cell));
        }
    }
    return true;
}

bool RunPath_FromRoute(const CommandList *route, const RunProfile *prof, bool use_large,
                       RunList *out) {
    return RunPath_FromRouteOpt(route, prof, use_large, false, NULL, out);
}

bool RunPath_FromRouteEx(const CommandList *route, const RunProfile *prof, bool use_large, bool use_diag,
                         RunList *out) {
    return RunPath_FromRouteOpt(route, prof, use_large, use_diag, NULL, out);
}

bool RunPath_FromRouteOpt(const CommandList *route, const RunProfile *prof, bool use_large, bool use_diag,
                          float *v_turn, RunList *out) {
    return RunPath_FromRouteGoal(route, prof, use_large, use_diag, NULL, v_turn, out);
}

bool RunPath_FromRouteGoal(const CommandList *route, const RunProfile *prof, bool use_large, bool use_diag,
                           const RunGoal *goal, float *v_turn, RunList *out) {
    s_goal = goal;
    s_start_mm = (goal != NULL) ? prof->start_mm : 0.0f;
    // 1区画ずつの曲がり方に展開する。moves[0]はスタートから出るときの向き変え。
    uint16_t moves = 0;
    for (uint16_t i = 0; i < route->count; i++) {
        const Action *a = &route->items[i];
        if (a->type == ACTION_STOP) break;
        int q = Action_QuarterTurns((ActionType)a->type);
        if (q == 2) return false; // 180°の向き変えは最短走行では扱わない
        uint16_t n = (a->type == ACTION_FORWARD) ? a->cells : 1;
        for (uint16_t j = 0; j < n; j++) {
            if (moves + 1u >= RUN_LIST_MAX) return false; // s_limit[moves] まで使う
            s_turn[moves++] = (int8_t)((j == 0) ? q : 0);
        }
    }

    RunList_Clear(out);
    if (moves == 0) { // スタートがゴール
        RunCommand stop = { RUN_STOP, 0 };
        return RunList_Push(out, stop);
    }
    if (s_turn[0] != 0) return false; // スタートの中心では曲がれない(その場旋回になる)
    // 区画 k の位置と入る向き(DV90Ok で外側の壁を見る。地図を渡されたときだけ)
    if (s_dmap != NULL) {
        MazePos p = s_dstart;
        Direction d = s_dheading;
        for (uint16_t k = 0; k <= moves && k < RUN_LIST_MAX; k++) {
            s_kpos[k] = p;
            s_kdir[k] = (uint8_t)d;
            if (k < moves) {
                d = Dir_Turn(d, s_turn[k]);
                (void)MazePos_Step(p, d, &p);
            }
        }
    }

    // s_turn[k] (k = 1 .. moves-1) が区画kでの曲がり方。区画movesがゴール。
    uint16_t last = (uint16_t)(moves - 1);
    float total;
    bool feasible;
    if (!SearchRun(last, moves, use_large, use_diag, prof, v_turn, out, &total, &feasible)) return false;
    if (v_turn == NULL || !use_diag) return true;

    // 指令ごとの速さで作ると、速さを落として使える斜めを残すので、「斜めをやめるか」の判断が種類ごとの速さのときと
    // 変わる(やめる所を1つずつ試す探し方なので、残した方から始めると違う所で止まる)。どちらが速いかは迷路によるので、
    // 種類ごとの速さで作った列も作り、指令ごとの速さで数えて速い方を採る
    // (これで「指令ごとに決める方がいつも同じか速い」になる。2026-12-02: 54 迷路の平均で、これを入れないと
    //  入れた場合より 0.4〜1.7% 遅かった)
    static RunList alt;
    static float alt_v[RUN_LIST_MAX];
    float t_alt;
    bool f_alt;
    if (!SearchRun(last, moves, use_large, use_diag, prof, NULL, &alt, &t_alt, &f_alt)) return true;
    bool opt_alt = RunList_OptimizeTurnSpeeds(&alt, prof, 0.0f, 0.0f, alt_v);
    f_alt = EstimateObjective(&alt, prof, alt_v, &t_alt, NULL) && opt_alt;
    if ((f_alt && !feasible) || (f_alt == feasible && t_alt < total - 1e-6f)) {
        *out = alt;
        memcpy(v_turn, alt_v, sizeof(alt_v));
    }
    return true;
}

bool RunPath_FromRoutePivot(const CommandList *route, RunList *out) {
    RunList_Clear(out);
    for (uint16_t i = 0; i < route->count; i++) {
        const Action *a = &route->items[i];
        if (a->type == ACTION_STOP) break;
        int q = Action_QuarterTurns((ActionType)a->type);
        if (q == 2) return false; // 180°の向き変えは最短走行では扱わない
        if (q != 0) {
            if (out->count == 0) return false; // スタートの中心では曲がらない(RunPath_FromRoute と同じ)
            RunCommand turn = { (uint8_t)((q > 0) ? RUN_PIVOT90_R : RUN_PIVOT90_L), 0 };
            if (!RunList_Push(out, turn)) return false;
        }
        uint16_t n = (a->type == ACTION_FORWARD) ? a->cells : 1;
        for (uint16_t j = 0; j < n; j++) {
            RunCommand straight = { RUN_STRAIGHT, 2 }; // 中心から次の区画の中心まで
            if (!RunList_Push(out, straight)) return false;
        }
    }
    out->goal_tail = (out->count > 0u) ? 1u : 0u; // ゴールの区画の中心で止まる(境目は半区画手前)
    RunCommand stop = { RUN_STOP, 0 };
    return RunList_Push(out, stop);
}

bool RunList_ToRoute(const RunList *list, CommandList *out) {
    CommandList_Clear(out);
    bool at_center = true; // スタートの中心から
    bool diag = false;     // 斜めの点にいる(heading はその点で入る区画の向き、z はジグザグの続きの向き)
    int z = 0;
    int pivot_q = 0; // 超信地旋回で変えた向き(次に中心から出るときの指令に入れる)
    Direction heading = DIR_NORTH; // 相対の向きしか使わないので、どの向きから始めてもよい

    for (uint16_t i = 0; i < list->count; i++) {
        const RunCommand *c = &list->items[i];
        RunType t = (RunType)c->type;
        if (t == RUN_STOP) break;

        if (t == RUN_STRAIGHT) {
            if (diag) return false;
            // 中心 → 境目 の半区画で、次の区画へ1つ移る
            for (uint8_t h = 0; h < c->halves; h++) {
                if (at_center && !CommandList_Push(out, Action_Move(pivot_q), true)) return false;
                if (at_center) pivot_q = 0;
                at_center = !at_center;
            }
        } else if (RunType_IsPivot(t)) {
            // 区画の中心で回る(区画は移らない)
            if (diag || !at_center) return false;
            pivot_q += RunType_QuarterTurns(t);
            heading = Dir_Turn(heading, RunType_QuarterTurns(t));
        } else if (t == RUN_DIAG) {
            if (!diag) return false;
            // 1区間ごとに、入った区画を z へ曲がって抜ける(続きの向きは入れ替わる)
            for (uint8_t h = 0; h < c->halves; h++) {
                if (!CommandList_Push(out, Action_Move(z), true)) return false;
                heading = Dir_Turn(heading, z);
                z = -z;
            }
        } else if (RunType_IsTurn(t)) {
            // 小回り・斜めの入りは境目から、大回りは中心から、斜めの出・V90 は斜めの点から
            bool large = RunType_IsLarge(t);
            if (RunType_StartsDiag(t) != diag) return false;
            if (diag) {
                // 出は続きの向きへ、V90 は続きと逆の向きへ曲がる
                int s = (RunType_TurnDeg(t) > 0.0f) ? 1 : -1;
                // (柱を回る V90 は続きの向きへ)
                if ((t == RUN_DV90_R || t == RUN_DV90_L) ? (s != -z) : (s != z)) return false;
            } else if (at_center != large) {
                return false;
            }
            Direction moves[RUN_TURN_MOVES_MAX];
            uint8_t n = RunType_TurnMoves(t, heading, moves);
            if (large) n--; // 最後の区画の中心で終わる(その先の境目へは次の直進で移る)
            for (uint8_t k = 0; k < n; k++) {
                if (!CommandList_Push(out, Action_Move((int)moves[k] - (int)heading), true)) return false;
                heading = moves[k];
            }
            diag = RunType_EndsDiag(t);
            if (diag) z = RunType_DiagNextTurn(t);
            at_center = large;
        }
    }
    // 区画の中心か、斜めの点(斜めのままゴールに入って止まった。最後に入った区画で終わる)で止まる
    if (!diag && !at_center) return false;

    Action stop = { ACTION_STOP, 0 };
    return CommandList_Push(out, stop, false);
}

bool RunList_EndPose(const RunList *list, MazePos start, Direction heading, MazePos *pos, Direction *dir,
                     int *diag_z) {
    MazePos p = start;
    Direction d = heading;
    bool at_center = true; // 区画の中心にいる(でなければ境目か斜めの点)
    bool diag = false;     // 斜めの点にいる(d はその点で入った区画の向き、z はジグザグの続きの向き)
    int z = 0;
    for (uint16_t i = 0; i < list->count; i++) {
        const RunCommand *c = &list->items[i];
        RunType t = (RunType)c->type;
        if (t == RUN_STOP) break;
        if (t == RUN_STRAIGHT) {
            if (diag) return false;
            for (uint8_t h = 0; h < c->halves; h++) {
                if (at_center && !MazePos_Step(p, d, &p)) return false; // 中心 → 次の区画に入る境目
                at_center = !at_center;
            }
        } else if (t == RUN_DIAG) {
            if (!diag) return false;
            for (uint8_t h = 0; h < c->halves; h++) { // 入った区画を z へ抜けて、次の区画に入る
                Direction nd = Dir_Turn(d, z);
                if (!MazePos_Step(p, nd, &p)) return false;
                d = nd;
                z = -z;
            }
        } else if (RunType_IsPivot(t)) {
            if (diag || !at_center) return false;
            d = Dir_Turn(d, RunType_QuarterTurns(t));
        } else if (RunType_IsTurn(t)) {
            if (RunType_StartsDiag(t) != diag) return false;
            bool large = RunType_IsLarge(t);
            if (!diag && at_center != large) return false;
            Direction moves[RUN_TURN_MOVES_MAX];
            uint8_t n = RunType_TurnMoves(t, d, moves);
            if (large) n--; // 最後の区画の中心で終わる
            for (uint8_t k = 0; k < n; k++) {
                if (!MazePos_Step(p, moves[k], &p)) return false;
            }
            d = moves[n - 1u];
            diag = RunType_EndsDiag(t);
            z = diag ? RunType_DiagNextTurn(t) : 0;
            at_center = large;
        }
    }
    if (!diag && !at_center) return false;
    *pos = p;
    *dir = d;
    *diag_z = diag ? z : 0;
    return true;
}

// ---- ゴールでの止まり方 ----

#define RUN_GOAL_TAIL_MAX 63u // 止まるまでの長さの上限(半区画・斜めの区間。直進の halves に足しても溢れない値)

uint8_t RunGoal_StraightTail(const WallMap *map, WallView view, const MazePos *goals, uint8_t goal_count,
                             MazePos g, Direction d) {
    if (!MazePos_InList(g, goals, goal_count)) return 0;
    uint8_t halves = 1; // g の中心まで
    MazePos next;
    while (halves + 2u <= RUN_GOAL_TAIL_MAX && !WallMap_HasWall(map, g, d, view) && MazePos_Step(g, d, &next) &&
           MazePos_InList(next, goals, goal_count)) {
        halves = (uint8_t)(halves + 2u); // 次の区画の中心まで
        g = next;
    }
    return halves;
}

uint8_t RunGoal_DiagTail(const WallMap *map, WallView view, const MazePos *goals, uint8_t goal_count,
                         MazePos g, Direction d, int z) {
    if (!MazePos_InList(g, goals, goal_count)) return 0;
    uint8_t n = 0;
    MazePos next;
    while (n < RUN_GOAL_TAIL_MAX) {
        Direction nd = Dir_Turn(d, z); // 入った区画を z へ抜けて、次の区画との境目の斜めの点へ
        if (WallMap_HasWall(map, g, nd, view) || !MazePos_Step(g, nd, &next) ||
            !MazePos_InList(next, goals, goal_count)) {
            break;
        }
        n++;
        g = next;
        d = nd;
        z = -z;
    }
    return n;
}

bool RunGoal_ForRoute(const CommandList *route, const WallMap *map, WallView view, const MazePos *goals,
                      uint8_t goal_count, MazePos start, Direction heading, RunGoal *out) {
    MazePos p = start;
    Direction d = heading;
    uint16_t moved = 0;
    for (uint16_t i = 0; i < route->count; i++) {
        const Action *a = &route->items[i];
        if (a->type == ACTION_STOP) break;
        d = Dir_Turn(d, Action_QuarterTurns((ActionType)a->type));
        uint16_t n = (a->type == ACTION_FORWARD) ? a->cells : 1;
        for (uint16_t j = 0; j < n; j++) {
            if (!MazePos_Step(p, d, &p)) return false;
            moved++;
        }
    }
    if (moved == 0 || !MazePos_InList(p, goals, goal_count)) return false;
    out->straight = RunGoal_StraightTail(map, view, goals, goal_count, p, d);
    out->diag[0] = RunGoal_DiagTail(map, view, goals, goal_count, p, d, 1);
    out->diag[1] = RunGoal_DiagTail(map, view, goals, goal_count, p, d, -1);
    return true;
}

void RunList_Print(const RunList *list) {
    for (uint16_t i = 0; i < list->count; i++) {
        const RunCommand *c = &list->items[i];
        if (c->type == RUN_STRAIGHT) {
            printf("%3u: %s x%u/2\r\n", (unsigned)i, RunType_Name((RunType)c->type),
                   (unsigned)c->halves);
        } else if (c->type == RUN_DIAG) {
            printf("%3u: %s x%u\r\n", (unsigned)i, RunType_Name((RunType)c->type), (unsigned)c->halves);
        } else {
            printf("%3u: %s\r\n", (unsigned)i, RunType_Name((RunType)c->type));
        }
    }
}

bool RunPath_FromKnownRun(const Direction *moves, uint16_t m, const RunProfile *prof, bool use_large, RunList *out) {
    return RunPath_FromKnownRunEx(moves, m, prof, use_large, false, out);
}

bool RunPath_FromKnownRunEx(const Direction *moves, uint16_t m, const RunProfile *prof, bool use_large, bool use_diag,
                            RunList *out) {
    static CommandList route;
    CommandList_Clear(&route);
    bool ok = CommandList_Push(&route, Action_Move(0), true) && // P → C0
              CommandList_Push(&route, Action_Move(0), true);   // C0 → C1
    for (uint16_t k = 1; k <= m && ok; k++) {
        ok = CommandList_Push(&route, Action_Move((int)moves[k] - (int)moves[k - 1u]), true);
    }
    Action stop = { ACTION_STOP, 0 };
    if (!ok || !CommandList_Push(&route, stop, false)) return false;
    if (!RunPath_FromRouteEx(&route, prof, use_large, use_diag, out)) return false;
    int last = -1;
    for (int i = 0; i < (int)out->count; i++) {
        if (out->items[i].type == RUN_STOP) break;
        last = i;
    }
    if (last < 0 || out->items[last].type != RUN_STRAIGHT || out->items[last].halves < 2u) return false;
    out->items[last].halves--;
    return true;
}
