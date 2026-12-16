#ifndef INC_TIME_DIJKSTRA_H_
#define INC_TIME_DIJKSTRA_H_


#include "global.h"
#include "params.h"
#include "logic/maze/maze_types.h"
#include "logic/maze/wall_map.h"
#include "logic/maze/run_path.h"

// 走行時間が最短になる最短走行の経路を求めるDijkstra(最短走行用)。
// 探索用の dijkstra.h(区画の中心がノード、コストは歩数と旋回の回数)とは別のもの。
//
// ノード: (位置, 旋回の種類, 速さの段)。「これからその種類の旋回を始める位置」を表す(run_path.h の指令の定義と同じ)。
//   直交の位置: 小回り・斜めの入り(D45IN・D135IN)は「区画に向きdで入る境目」、大回りは「区画の中心で向きd」。
//   斜めの点(2026-11-07): 「区画に向きdで入る境目を、ジグザグの続きの向き z へ傾いて通る所」。
//     そこから始まる旋回は 斜めの出(D45OUT・D135OUT)・V90・柱を回る V90。
//   旋回の種類(TIME_CLASS_*)は左右を区別しない(斜めの点では z で左右が決まる)。
//   速さの段(2026-12-01): 同じ種類の旋回を、同じ軌跡のまま少し遅い速さで走る選択肢。
//     段を持つのは「速い旋回のままでは前後の加減速が入りきらず、経路そのものが捨てられてしまう」のを
//     防ぐため(斜めの 45° の入り・出で特に効く。TIME_SPEED_LEVELS の説明を見ること)。
// 辺: 「旋回1つ + その後の直進 h(h ≥ 0)」をまとめて1本にする(run_path.h の指令2つ分)。
//   直交の位置で終わる旋回の後は直進(半区画単位)、斜めの点で終わる旋回の後は斜めの直進(DIAG。1区画/√2 単位)。
//   直進は台形加速で前の旋回の速度 → 次の旋回の速度(隣の旋回のオフセットと一緒に加減速する。
//   RunProfile_LinkedStraightTime)。h = 0 は旋回どうしが直接つながる場合で、
//   前後のオフセットの中で速度を変えられるときだけ使える。直進の後は必ず旋回(かゴール)。
// 時間は規定の時間(スタートの区画を出てから、ゴールの区画に入るまで。run_path.h の「スタートとゴールの扱い」。2026-12-16)。
// スタートは区画の中心から prof->start_mm 手前で静止(中心では止まらない)。時間はスタートの区画の境目を越えてから数える。
// ゴールは、最後の直進(直交か斜め)がゴールの区画に入る所(ゴールの境目)で時間を止め、そのまま同じ向きでゴールの区画の
// 中を進めるだけ進んで止まる(まっすぐなら一番遠い区画の中心、斜めなら斜めのまま一番遠いゴールの区画どうしの境目)。
// 斜めのままゴールに入れる。ゴールの境目より前の直進や旋回がゴールの区画を通ることはしない。
// それより前(2026-12-16 まで)は、区画の中心で静止して出て、最初に入ったゴールの区画の中心で静止するまでの時間だった。
//
// ゴール側から逆向きに広げるので、全てのノードについて「そこからゴールまでの時間」が求まる。
// 作業領域(ヒープ・直進の時間の表)も TimeSolver の中に持つ(TIME_SPEED_LEVELS = 4 で約 0.97MB、
// 1 なら約 185KB。maze_sim だけで使う)。
//
// 経路が決まったら、最後に RunList_OptimizeTurnSpeeds で旋回の速さを段ではなく連続で決め直す
// (段は経路を選ぶための候補で、決まった経路の上では刻みなしで最適にできる)。
// TimeDijkstra_StartTime はその決め直した後の時間を返し、旋回ごとの速さは TimeDijkstra_RunSpeeds で取る。

enum {
    // 直交の位置から始まる旋回
    TIME_CLASS_SMALL90 = 0,
    TIME_CLASS_LARGE90,
    TIME_CLASS_LARGE180,
    TIME_CLASS_D45IN,
    TIME_CLASS_D135IN,
    TIME_CLASS_ORTH_COUNT,
    // 斜めの点から始まる旋回
    TIME_CLASS_D45OUT = TIME_CLASS_ORTH_COUNT,
    TIME_CLASS_D135OUT,
    TIME_CLASS_DV90,
    TIME_CLASS_DV90P,
    TIME_CLASS_COUNT,
};
#define TIME_CLASS_DIAG_COUNT (TIME_CLASS_COUNT - TIME_CLASS_ORTH_COUNT)

// 上の enum と同じ数をマクロでも持つ(#if で使うため。enum の定数はプリプロセッサでは 0 になる)。
// 食い違っていないかは time_dijkstra.c の _Static_assert で確かめる。
#define TIME_CLASS_ORTH_N 5
#define TIME_CLASS_DIAG_N 4

// 旋回の速さの段の数。段 l(0 .. TIME_SPEED_LEVELS−1)は、その種類の旋回を軌跡を変えずに
// 速さ TIME_SPEED_LEVEL_LO + (1 − TIME_SPEED_LEVEL_LO) × l/(段数−1) 倍で走るもの(最後の段が本来の速さ)。
// params.h で決めていればそれを使う。1 にすると段を持たない(2026-12-01 より前と同じ。作業領域も同じ)。
//
// 段を持つ理由: 旋回の速さが種類ごとに1つだけだと、「速い旋回の前後で加減速が入りきらない」つなぎ方が
// すべて「行けない」として捨てられる。全日本・APEC などの 54 迷路で測ると、斜めを使う場合に
// 段1に対して段4で平均 4〜6%、最悪 20〜30% 速くなった(効くのはほぼ D45IN・D45OUT。
// RUN_V_D45_MM_S が隣の斜めの旋回より速く、斜め1区間では減速が入りきらないため)。
// 斜めを使わない場合は段1でも最適で、段を増やしても1区画も変わらない。
#ifndef TIME_SPEED_LEVELS
#define TIME_SPEED_LEVELS 4
#endif
#ifndef TIME_SPEED_LEVEL_LO
#define TIME_SPEED_LEVEL_LO 0.6f // 一番遅い段の倍率(一番速い段は 1.0)
#endif

// 旋回の種類と速さの段をまとめた番号(変種)。直交の種類が先、斜めの種類が後ろ。
#define TIME_ORTH_VAR_COUNT (TIME_CLASS_ORTH_N * TIME_SPEED_LEVELS)
#define TIME_DIAG_VAR_COUNT (TIME_CLASS_DIAG_N * TIME_SPEED_LEVELS)
#define TIME_VAR_COUNT      ((TIME_CLASS_ORTH_N + TIME_CLASS_DIAG_N) * TIME_SPEED_LEVELS)

// ノードの番号: 直交の位置は MazeNode_Index × 直交の変種 + 変種、斜めの点はその後ろに (MazeNode_Index × 2 + 傾き) × 斜めの変種 + 変種
#define TIME_ORTH_NODE_COUNT (MAZE_NODE_COUNT * TIME_ORTH_VAR_COUNT)
#define TIME_NODE_COUNT      (TIME_ORTH_NODE_COUNT + MAZE_NODE_COUNT * 2 * TIME_DIAG_VAR_COUNT)
#define TIME_INF             0xFFFFFFFFu // 行けない

#define TIME_NEXT_STOP 0xFFu // TimeNext.next_var: 直進の後ゴールの中心で止まる

#define TIME_HALVES_MAX  (2 * MAZE_SIZE + 1) // 直進の長さの上限(半区画、斜めは区間の数)
#define TIME_SPEED_COUNT (TIME_VAR_COUNT + 1) // 速度の添字(変種 + 静止)

// ヒープの添字の型(ノード数が 65535 を超えるとき(ハーフ 32×32 で段を増やした場合など)は4バイトにする)
#if TIME_NODE_COUNT < 0xFFFFu
typedef uint16_t TimeNodeIndex;
#define TIME_HEAP_NONE 0xFFFFu
#else
typedef uint32_t TimeNodeIndex;
#define TIME_HEAP_NONE 0xFFFFFFFFu
#endif

// ノードから次に進む辺(旋回 + 直進)。
typedef struct {
    uint8_t type;     // 旋回の RunType。0xFFなら次がない(行けない)
    uint8_t halves;   // 旋回の後の直進の長さ(半区画、斜めの点で終わる旋回なら斜めの区間の数。0なら次の旋回へ直接つながる)
    uint8_t next_var; // 直進の後に始める旋回の変種(種類 × 段数 + 段)。TIME_NEXT_STOP ならゴールで止まる
    uint8_t goal_tail; // next_var が TIME_NEXT_STOP のとき、直進のうちゴールの境目より後ろの長さ(RunList.goal_tail)
} TimeNext;

typedef struct {
    uint32_t time_us[TIME_NODE_COUNT]; // ゴールまでの時間[µs]
    TimeNext next[TIME_NODE_COUNT];

    // スタートから最初の指令(中心から北の境目へ出る直進)の選び方
    MazePos start;
    Direction start_heading;
    uint32_t start_time_us; // スタートからゴールまでの規定の時間[µs](行けなければTIME_INF)
    uint8_t start_halves;   // 最初の直進の長さ(半区画単位)
    uint8_t start_var;      // 最初の直進の後の旋回の変種
    bool start_to_goal;     // 最初の直進でそのままゴールに着く
    uint8_t start_goal_tail; // そのとき、最初の直進のうちゴールの境目より後ろの長さ

    // ---- 結果(TimeDijkstra_Compute* が組み立てる) ----
    RunList run;                    // スタートからゴールまでの指令の列(最後は RUN_STOP)
    float run_v_turn[RUN_LIST_MAX]; // 指令ごとの旋回の速さ[mm/s](旋回でない指令は0)
    bool run_ok;                    // 経路が作れた

    // ---- 計算の作業領域 ----
    bool use_diag;
    uint32_t straight_us[TIME_HALVES_MAX + 1][TIME_SPEED_COUNT][TIME_SPEED_COUNT]; // 直進の時間(行けなければTIME_INF)
    uint32_t diag_us[TIME_HALVES_MAX + 1][TIME_SPEED_COUNT][TIME_SPEED_COUNT];     // 斜めの直進の時間
    uint32_t turn_us[RUN_TYPE_COUNT][TIME_SPEED_LEVELS]; // 旋回の曲線の部分の時間(オフセットは直進の側に数える)
    TimeNodeIndex heap[TIME_NODE_COUNT];     // ノード番号の二分ヒープ(時間の小さい順)
    TimeNodeIndex heap_pos[TIME_NODE_COUNT]; // ノード → ヒープ上の位置
    TimeNodeIndex heap_size;
} TimeSolver;

// 分かっている壁(viewで未知の壁の扱いを選ぶ。最短走行はWALL_VIEW_KNOWN)で、
// startに向きheadingで静止している状態から、goalsのどれかで止まるまでの最短時間を求める(斜めは使わない)。
// profがNULLならRunProfile_Default()。
void TimeDijkstra_Compute(TimeSolver *s, const WallMap *map, WallView view, const RunProfile *prof,
                          const MazePos *goals, uint8_t goal_count,
                          MazePos start, Direction heading);

// TimeDijkstra_Compute の、斜め(D45・D135・V90・柱を回る V90 と斜めの直進)も使えるもの(use_diag が false なら同じ)。
void TimeDijkstra_ComputeEx(TimeSolver *s, const WallMap *map, WallView view, const RunProfile *prof,
                            const MazePos *goals, uint8_t goal_count,
                            MazePos start, Direction heading, bool use_diag);

// スタートからゴールまでの規定の時間[µs](RunList_EstimateRace。行けない・指令の列が長すぎて作れない場合はTIME_INF)。
// 旋回の速さを連続で決め直した後の時間(TimeDijkstra_RunSpeeds の速さで走ったときの時間)。
uint32_t TimeDijkstra_StartTime(const TimeSolver *s);

// 指令ごとの旋回の速さ[mm/s](TimeDijkstra_BuildRun で出す列と同じ並び。旋回でない指令は0)。
// 同じ種類の旋回でも場所によって速さが違うので、時間を数えるときは
// RunList_EstimateTimeSpeeds にこれを渡す(RunList_EstimateTime では合わない)。
const float *TimeDijkstra_RunSpeeds(const TimeSolver *s);

// 境目(区画pに向きdで入るところ)から、ゴールまでの時間[µs]の直交の旋回の種類での最小(表示用)。
uint32_t TimeDijkstra_NodeTime(const TimeSolver *s, MazePos p, Direction d);

// スタートからゴールまでの指令の列をoutへ書く(最後はRUN_STOP)。行けなければfalse。
bool TimeDijkstra_BuildRun(const TimeSolver *s, RunList *out);

#endif
