#ifndef INC_SEARCH_LOOKAHEAD_H_
#define INC_SEARCH_LOOKAHEAD_H_


#include "global.h"
#include "logic/maze/search_planner.h"

// 探索の次の1手の先読み(2026-12-23)。
// 次の区画で読む壁(前・右・左)の組み合わせは 8 通りしかないので、区画を走っている間(壁を読む前)に、
// 組み合わせごとに SearchPlanner_Step を写しの上で済ませておく。壁を読んだら、その組み合わせの結果
// (プランナーと地図の中身)を写し戻すだけにして、壁を読んでから曲がり始めるまでに経路を計算しない。
// 結果は SearchPlanner_Step を呼んだときと同じ(同じ関数を同じ状態から呼んでいるため)。
//
// 使い方(実行する側。実機の app 層・PC のシミュレータ):
//   1. SearchPlanner_Step(または SearchLookahead_Take)が終わったら SearchLookahead_Begin を呼ぶ
//      (プランナーは次に壁を読む区画と向きになっている)。
//   2. 時間に余裕がある間に SearchLookahead_ComputeOne を何回か呼ぶ(1回に Step 1回ぶん。全面探索で最長 十数 ms)。
//   3. 壁を読んだら SearchLookahead_Take を呼ぶ。その組み合わせが求めてあり、プランナーと地図が Begin の時から
//      変わっていなければ、結果を写し戻して true(*act に次の指令)。そうでなければ false を返すので、
//      ふつうに SearchPlanner_Step を呼ぶ。
// 地図でもう分かっている壁と同じ組み合わせ(2^(分かっていない壁の数) 通り)を先に求め、残りの時間で
// 読み違いの組み合わせ(分かっている壁と違う読み)も求める。
// 作業の場所(slots と base。1 つは SearchPlanner と WallMap の写し。16×16 で約 3.2KB、合わせて約 29KB)は
// 呼ぶ側が持つ(置く所を選べるように。yuho は CCM に置く)。
// Dijkstra・歩数マップの作業領域(dijkstra.c・step_map.c の static)を使うので、経路の計算と同時には呼ばないこと
// (割り込みからは呼ばない)。

#define SEARCH_LOOKAHEAD_COMBOS 8u // 前・右・左の壁のあり/なしの組み合わせの数

typedef struct {
    SearchPlanner planner; // Step を済ませた後のプランナー(map はこの slot の map を指す)
    WallMap map;           // Step を済ませた後の地図
    Action action;         // Step が返した指令
} SearchLookaheadSlot;

typedef struct {
    SearchLookaheadSlot *slots; // SEARCH_LOOKAHEAD_COMBOS 個(組み合わせの番号 = bit0 前, bit1 右, bit2 左)
    SearchLookaheadSlot *base;  // Begin の時のプランナーと地図(Take で変わっていないかを比べる。planner.map は元の地図を指す)
    uint8_t order[SEARCH_LOOKAHEAD_COMBOS]; // 求める順(地図と同じ組み合わせが先)
    uint8_t next;          // order の次に求める番号
    uint8_t ready_mask;    // 求め終えた組み合わせ(bit = 組み合わせの番号)
    uint8_t likely_count;  // order のうち、地図と同じ組み合わせの数(2^(分かっていない壁の数))
    bool active;           // Begin した後で、まだ Take していない
} SearchLookahead;

// slots は SEARCH_LOOKAHEAD_COMBOS 個、base は 1 個(どちらも呼ぶ側が持つ)。
void SearchLookahead_Init(SearchLookahead *la, SearchLookaheadSlot *slots, SearchLookaheadSlot *base);

// 今のプランナー(次に壁を読む区画・向き)と地図を覚え、求める順を決める。前の先読みは捨てる。
// 段階が DONE・FAILED のときは何もしない(先読みしない)。
void SearchLookahead_Begin(SearchLookahead *la, const SearchPlanner *sp);

// まだ求めていない組み合わせを 1 つ求める(SearchPlanner_Step 1回ぶん)。求めたら true、もう無ければ false。
bool SearchLookahead_ComputeOne(SearchLookahead *la);

// 全部(SEARCH_LOOKAHEAD_COMBOS 通り)求め終えたか
bool SearchLookahead_AllReady(const SearchLookahead *la);
// 地図と同じ組み合わせ(読み違いでない方)を全部求め終えたか
bool SearchLookahead_LikelyReady(const SearchLookahead *la);

// 読んだ壁 obs の組み合わせが求めてあり、sp と sp->map が Begin の時から変わっていなければ、結果を sp と sp->map に
// 写して true(*act に Step が返した指令)。使えなければ false(sp は変えない。ふつうに SearchPlanner_Step を呼ぶ)。
// どちらの場合も、この先読みは終わる(次は Begin から)。
bool SearchLookahead_Take(SearchLookahead *la, SearchPlanner *sp, WallObservation obs, Action *act);

// 先読みを捨てる(プランナーを Step 以外で動かしたときなど。Take でも変わったかを比べるので、呼ばなくても誤らない)
void SearchLookahead_Cancel(SearchLookahead *la);

#endif
