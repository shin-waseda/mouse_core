#ifndef INC_RUN_PATH_H_
#define INC_RUN_PATH_H_


#include "global.h"
#include "params.h"
#include "logic/command.h"
#include "logic/maze/maze_types.h"
#include "logic/maze/wall_map.h"

// 最短走行の指令(走行パターン)と、その走行時間の見積もり。
// 探索の指令(command.h の Action)は「隣の区画へ移る」単位だが、こちらは実際の動きの単位。
//
// 位置の基準: 指令の切れ目は「区画の境目の真ん中」か「区画の中心」。
//   直進は半区画単位で持つ。中心 → 境目 が 1、境目 → 次の境目が 2。
//   小回りは境目から境目まで、大回りは区画の中心から区画の中心まで(下の表)。
//   斜めを足すときも、境目の真ん中どうしをつなぐ指令として加える予定。
//
// 区画の経路で見ると、各区画で「まっすぐ抜ける(0)」か「右(R)・左(L)へ曲がる」かが決まる。
// 旋回の指令は、その並びのうち次の形の部分を置き換える(右旋回の場合)。
//
// | 指令      | 区画ごとの曲がり方 | 動き                                                       |
// |-----------|--------------------|------------------------------------------------------------|
// | SMALL90   | R                  | 境目 → 同じ区画の右の境目(半径 1/2 区画)                   |
// | LARGE90   | 0 R 0              | 区画Aの中心 → Cの中心(半径1区画の90°)                     |
// | LARGE180  | 0 R R 0            | 区画Aの中心 → 隣の列のDの中心(柱を回るUターン)           |
//
// 大回りは「半区画・曲がる区画・半区画」を1つの指令にしたもの。0 の区画の残りの半区画は
// 前後の直進に入る(例: 1区画直進 → 0 R 0 → 1区画直進 は STRAIGHT 3, LARGE90_R, STRAIGHT 3)。
// 0 R 0 R 0(2列ずれるUターン)は、区画を共有する大回り90°の2連続(LARGE90_R, LARGE90_R)になる。
// 小回りの直後に大回りが来るときは、間に半区画の直進(STRAIGHT 1)が入る。
//
// ---- 斜め(2026-11-07)----
// 斜めの経路は、区画の境目の真ん中だけを通る(区画の中心も柱も通らない)。斜めの位置(斜めの点)は
// 「区画に向き d で入る境目の真ん中を、d から左右どちらかへ 45° 傾いた向きで通る所」。
// 斜めの直進 DIAG は斜めの点から斜めの点までを halves 個(1個 = 1区画/√2 ≈ 127mm。区画を1つ斜めに横切る)。
// 斜めの区間では、区画ごとの曲がり方が R L R L …(ジグザグ)になる。1区画が DIAG の1個。
// 斜めへの入りと出は境目(小回りと同じ側)から始まり・境目で終わる。V90 は斜めの点から斜めの点。
//
// | 指令      | 区画ごとの曲がり方 | 動き(右の場合。前 = 曲がり始めの向き、横 = 曲がる側)           | 角までの折れ線   |
// |-----------|--------------------|----------------------------------------------------------------|------------------|
// | D45IN     | 0 R  (→ L …)      | 境目 → 前 1.5区画・横 0.5区画の斜めの点                       | 1区画 + 1/√2区画 |
// | D135IN    | R R  (→ L …)      | 境目 → 前 0・横 1区画の斜めの点(角は同じ区画の向こうの境目)   | 1区画 + √2区画   |
// | D45OUT    | R 0                | 斜めの点 → 境目(角は R の区画の出口の境目)                    | 1/√2区画 + 1区画 |
// | D135OUT   | R R                | 斜めの点 → 境目                                               | √2区画 + 1区画   |
// | DV90      | (R) 0 (R)          | 斜めの点 → 斜めの点(角は 0 の区画の、出ない側の境目)          | 1/√2 + 1/√2区画  |
// | DV90P     | (L) R R (L)        | 斜めの点 → 斜めの点(角は R R の間の境目。内側に柱が1本入る)    | 1/√2 + 1/√2区画  |
//
// 入りの後と V90 の後は、斜めの点から「次の区画をどちらへ曲がって抜けるか」が決まっている(ジグザグの続き)。
// 出(D45OUT・D135OUT)は、その続きの向きへ曲がる区画から始まる(上の表の R)。V90 は 0 の区画で、前後の区画は
// V90 と同じ向きに曲がる(L R 0 R L のように、ジグザグの続きと逆の向きに 90° 曲がる)。
// 同じ向きが2つ続く所(L R R L)は柱を回る V90(DV90P)。角は R R の間で通り抜ける境目で、内側に柱が1本入るので、
// DV90 より小さく回る(柱との隙間 ≒ 半区画 − 0.41 × 回る半径。2026-11-07 に使うようにした。前は D135OUT で斜めを抜けていた)。
// R R の後が斜めの続き(L …)でなければ、D135OUT で斜めを抜ける。
typedef enum {
    RUN_STOP = 0,     // 止まる(経路の終わり)
    RUN_STRAIGHT,     // halves × 半区画 まっすぐ進む
    RUN_SMALL90_R,
    RUN_SMALL90_L,
    RUN_LARGE90_R,
    RUN_LARGE90_L,
    RUN_LARGE180_R,
    RUN_LARGE180_L,
    // 斜め(番号は上のものを変えないように後ろへ足す。maze_sim の画面は上の番号を使う)
    RUN_DIAG,         // halves × 斜めの1区間(1区画/√2) 斜めにまっすぐ進む
    RUN_D45IN_R,
    RUN_D45IN_L,
    RUN_D45OUT_R,
    RUN_D45OUT_L,
    RUN_D135IN_R,
    RUN_D135IN_L,
    RUN_D135OUT_R,
    RUN_D135OUT_L,
    RUN_DV90_R,
    RUN_DV90_L,
    // 超信地旋回(2026-11-07): 区画の中心で止まって、その場で 90° 回る(中心から中心。区画は移らない)。
    // 速さは 0 で、曲がる時間は数えない(RunProfile の v_turn は 0。maze_sim は超信地旋回の時間を数えない決まり)
    RUN_PIVOT90_R,
    RUN_PIVOT90_L,
    // 柱を回る V90(2026-11-07。上の表の DV90P)
    RUN_DV90P_R,
    RUN_DV90P_L,
    RUN_TYPE_COUNT,
} RunType;

// 2バイト。typeはRunTypeの値。
typedef struct {
    uint8_t type;   // RunType
    uint8_t halves; // 直進の長さ(半区画単位、1以上。DIAG は斜めの区間の数)。旋回とSTOPは0
} RunCommand;

// 1区画ごとに曲がっても入る長さ + スタートとゴールの半区画 + 終端のSTOP
#define RUN_LIST_MAX (MAZE_SIZE * MAZE_SIZE + 3)

// ---- スタートとゴールの扱い(2026-12-16)----
// 走行時間は規定どおり「スタートの区画を出てから、ゴールの区画に入るまで」で数える(規定の時間。RunList_EstimateRace)。
// スタート: 機体はスタートの区画で後ろの壁に付けて置き、中心で止まらずにそのまま走る。置いた所から中心までの長さが
//   start_mm で、最初の直進はその分長い(中心から数えた半区画の数はそのまま)。時間はスタートの区画の境目(中心から
//   半区画)を越えてから数えるので、区画の中での加速は数えない。
// ゴール: 最後の直進(STRAIGHT か DIAG)がゴールの区画に入る所(ゴールの境目)で時間を止める。その後は同じ向きのまま
//   ゴールの区画の中を進んで止まる。止まる所は、まっすぐ入ったときはまっすぐ進めるゴールの区画のうち一番遠い区画の
//   中心、斜めに入ったときは斜めのまま進めるゴールの区画どうしの境目のうち一番遠い所(どちらも壁がなく、ゴールの外に
//   出ない所)。止まるまでの長さが長いほど、ゴールの境目を速く越えられる。
//   最後の直進のうちゴールの境目より後ろの長さが goal_tail(半区画、DIAG なら斜めの区間の数)。
//   今までの作り方(ゴールの区画の中心で止まる)なら goal_tail = 1。
typedef struct {
    RunCommand items[RUN_LIST_MAX];
    uint16_t count;
    float start_mm;    // 最初の指令(直進)の前に、止まった所から走る長さ[mm]。0 なら最初の指令の始め(中心)で止まっている
    uint8_t goal_tail; // 最後の直進のうち、ゴールの境目より後ろの長さ。0 なら止まる所で時間を止める
} RunList;

// スタートの区画で置いた所から区画の中心までの長さ[mm](RunProfile.start_mm の既定値)。params.h で決めていればそれを使う。
// 0 なら中心に置いたのと同じ(2026-12-16 より前の数え方)。
#ifndef RUN_START_BACK_MM
#define RUN_START_BACK_MM 0.0f
#endif

// 速度のパラメータ。RunProfile_Default() は params.h の RUN_* の値。
// 旋回の速度・長さ・オフセットは [RunType] で引く(直進・STOPの欄は使わない)。
//
// 旋回は 前オフセット(直線) → 曲線 → 後オフセット(直線) の形で、指令の始めから終わりまで
// (小回りは境目から境目、大回りは中心から中心)の長さが turn_len。
// 時間の数え方(実機の走り方 = app/search_run の RunList_Drive に合わせる。2026-10-10 に最短走行のログで確かめた):
//   - 旋回の時間は、曲線の部分(turn_len − 前後オフセット)を旋回の速度で走る時間
//     (RunProfile_CurveTime)。
//   - 直進の時間は、隣の旋回のオフセットを旋回の速度のまま走る時間 + 間の直進を台形加速で走る時間
//     (RunProfile_LinkedStraightTime)。オフセットは直進の側に数える。
//   - 旋回どうしが直接つながるときは、前の旋回の後オフセット + 次の旋回の前オフセットを
//     長さ0の直進とみなし、その中で速度を変える(速度が同じなら、旋回の速度のまま走る)。
//   オフセットを旋回の側に数えて直進から引く分け方だと、直結の区間で加速した分が
//   負の時間になり、Dijkstra で扱えない。この分け方なら、どの部分の時間も0以上になる。
// 既定値は円弧だけの理想的な形(長さは RunType_TurnLength()、オフセットは0)。斜めの旋回は、角までの折れ線の短い方に
// 収まる一番大きな円弧にし、長い方の残りを前か後ろのオフセットにする(RunType_TurnLength() はオフセットを含む長さ)。
// RunProfile_ForSpeeds は実機の旋回の形を使う(turn_len = 前オフセット + 曲がる道のり(速さ × 曲がる時間) + 後オフセット)。
// 斜めの直進(DIAG)も、最高速度・加速度・減速度は直進と同じ(2026-11-07 のユーザーの決め)。
typedef struct {
    float accel;                     // [mm/s²] 直進の加速度
    float decel;                     // [mm/s²] 直進の減速度(RunProfile_Default は accel と同じ)
    float vmax;                      // [mm/s] 直進の最高速度
    float v_turn[RUN_TYPE_COUNT];    // [mm/s] 旋回の種類ごとの速度
    float turn_len[RUN_TYPE_COUNT];  // [mm] 旋回の経路の長さ(オフセットを含む)
    float turn_pre[RUN_TYPE_COUNT];  // [mm] 前オフセット
    float turn_post[RUN_TYPE_COUNT]; // [mm] 後オフセット
    float start_mm;                  // [mm] スタートの区画で置いた所から中心までの長さ(RUN_START_BACK_MM)。
                                     // スタートから作る列(TimeDijkstra・RunPath_FromRouteGoal)の start_mm になる
} RunProfile;

RunProfile RunProfile_Default(void);

// 旋回の動き(機体がスラロームとして走る値)。最短走行・探索の既知の区間(app/search_run)と maze_sim で同じものを使う。
typedef struct {
    float v_mm_s;     // 並進の速さ
    float omega_dps;  // 最高角速度
    float alpha_dps2; // 角加速度
    float angle_deg;  // 45・90・135・180
    float pre_mm;     // 前のオフセット
    float post_mm;    // 後ろのオフセット
} RunTurnSpec;

// 斜めの旋回の速さを、小回りの速さ(small_v)に比例させるか(2026-12-10)。
// 1 なら FAST_D* の速さ × (small_v / SLALOM_V_MM_S)。小回りだけ速くしたときに斜めが相対的に遅くなって
// 選ばれなくなるのを防ぐ(横加速度で見ると、小回りは 0.40〜0.90G まで上げられるのに斜めは 0.26G 固定だった)。
// 既定の速さ(small_v = SLALOM_V_MM_S)では倍率 1 で、2026-12-10 より前と同じ。0 にすると FAST_D* の固定値。
#ifndef FAST_DIAG_FOLLOW_SMALL
#define FAST_DIAG_FOLLOW_SMALL 1
#endif

// 斜めの経路で DV90(1 区画をまっすぐ抜ける区画で向きを 90° 変える V90。角はその区画の出ない側の境目で、曲がりの外側に
// 壁の位置が来る)を使うか(2026-12-23。宵桜で足した)。0 にすると、その所では斜めを 45°・135° の出で終えて入り直す。
// 柱を回る V90(DV90P)はこの値によらず使う。既定は 1(今までどおり)。宵桜(ハーフ、機体の長さ 70 mm)は外側に壁があると
// 半径をどう選んでも鼻先が壁に当たる(half_1 の dev_log 2026-12-23 第239回)ので 0 にする。
#ifndef FAST_DIAG_USE_DV90
#define FAST_DIAG_USE_DV90 1
#endif

// FAST_DIAG_USE_DV90 が 0 のとき、DV90 の外側(角のある境目)に壁が無いと分かっている所だけは DV90 を使う(2026-12-23。宵桜)。
// そのための地図を渡す(次の RunPath_FromRouteGoal などから使う)。map が NULL なら DV90 は使わない(今まで 0 のときと同じ)。
// view は経路を作った地図の読み方(最短走行は WALL_VIEW_KNOWN: 分かっていない壁は「ある」とみなすので DV90 にしない)。
// start / heading は経路の始まり(RunPath_FromRouteGoal の route の始まりの区画と向き)。
void RunPath_SetDiagMap(const WallMap *map, WallView view, MazePos start, Direction heading);

// 直進の最高速度 vmax・加速度 accel・小回りの速さ small_v で走るときの、旋回の動き(turns[RunType]、右と左に同じ値)と、
// それを使う RunProfile を作る。小回りは探索と同じ形(SLALOM_*)を small_v にして、前後のオフセットはスラロームのずれの
// モデル(Slalom_SmallTurnOffsets)で計算する。大回り 90°・180° は FAST_LARGE* の速さと形(+ *_ADJ)。
// 2026-11-08: 大回りの前後のオフセットにもスリップのモデルを入れた(Slalom_Large90Offsets / Slalom_Large180Offsets)。
// 斜めの旋回は FAST_D45*・FAST_D135*・FAST_DV90* の速さと形で、前後のオフセットは角までの折れ線から(Slalom_TurnOffsets。
// 入りと出は同じ形で、折れ線の前後が入れ替わる)。斜めの直進の最高速度は直進と同じ vmax。
// turns は NULL でもよい。
RunProfile RunProfile_ForSpeeds(float vmax, float accel, float small_v, RunTurnSpec turns[RUN_TYPE_COUNT]);

// RunProfile_ForSpeeds と同じだが、大回り 90°・180° の速さも選ぶ(形は FAST_LARGE* を曲がる軌跡を変えずにその速さにしたもの)
RunProfile RunProfile_ForSpeedsLarge(float vmax, float accel, float small_v, float large90_v, float large180_v,
                                     RunTurnSpec turns[RUN_TYPE_COUNT]);

// 探索の既知の区間(SearchPlanner_KnownRun の moves[0..m])を、最短走行の指令の列にする。区画 C0 の入口の境界にいて
// C0 をまっすぐ抜ける所から始まるので、1つ手前の区画 P の真ん中から「P → C0 → C1 → moves[1..m]」の経路として作り、
// 最後の直進を半区画短くして、終わりの区画の真ん中ではなく入口の境界で終わるようにする(先頭の半区画 P → C0 は走り済み)。
// 作れなければ false(最後が直進でない、直進が短すぎるなど)。
bool RunPath_FromKnownRun(const Direction *moves, uint16_t m, const RunProfile *prof, bool use_large, RunList *out);
// RunPath_FromKnownRun と同じだが、斜め(use_diag)も使う(2026-12-24。宵桜)。最後は今までどおり 2 半区画以上の直進で終わること
// (でなければ false。呼ぶ側は斜めなしで作り直す)。DV90 を外側の壁で選ぶときは、先に RunPath_SetDiagMap に
// 区間の始まり(C0 の 1 つ手前の区画 P と、C0 に入る向き)を渡しておく
bool RunPath_FromKnownRunEx(const Direction *moves, uint16_t m, const RunProfile *prof, bool use_large, bool use_diag,
                            RunList *out);

// 旋回ならtrue(斜めの旋回を含む。直進・斜めの直進・STOPはfalse)
bool RunType_IsTurn(RunType type);

// 旋回の経路の長さ[mm](理想的な円弧。小回りは境目から境目、大回りは中心から中心、斜めは表の位置どうし)。
// 旋回でなければ0。
float RunType_TurnLength(RunType type);

// 大回り(中心から中心へ曲がる旋回)ならtrue
bool RunType_IsLarge(RunType type);

// 斜めの点から始まる指令(DIAG・D45OUT・D135OUT・DV90・DV90P)ならtrue
bool RunType_StartsDiag(RunType type);
// 斜めの点で終わる指令(DIAG・D45IN・D135IN・DV90・DV90P)ならtrue
bool RunType_EndsDiag(RunType type);

// 旋回の曲線の部分(オフセットを除く)を旋回の速度で走る時間[s]。旋回でなければ0(速さが0の超信地旋回も0)。
float RunProfile_CurveTime(const RunProfile *prof, RunType type);

// 旋回の向きの変化(90°単位、時計回りが正)。直進・STOP・斜めの旋回は0(斜めは RunType_TurnDeg)。
int RunType_QuarterTurns(RunType type);

// 旋回の向きの変化[deg](時計回りが正)。直進・STOPは0。
float RunType_TurnDeg(RunType type);

// 斜めの旋回の、曲がり始めの所から角(折れ線の折れる点)まで・角から曲がり終わりの所までの長さ[mm](表の右の欄)。
// 斜めの旋回でなければ false。
bool RunType_DiagLegs(RunType type, float *leg_in_mm, float *leg_out_mm);

// 旋回 type(右・左どちらでも)の動きを、曲がる軌跡を変えずに速さ v_mm_s にして *out に書く
// (角速度は速さに比例、角加速度は2乗に比例。v_mm_s が 0 以下なら SLALOM_*・FAST_* の速さのまま)。
// RunProfile_ForSpeedsLarge が作る形と同じもので、前後のオフセットもその速さで決める
// (小回り・大回りはスリップを打ち消す分が速さで変わる。斜めは軌跡で決まるので変わらない)。
// 旋回でなければ(超信地旋回も)false。
// RunList_OptimizeTurnSpeeds で決めた速さで旋回を走るのに使う(2026-12-01)。
bool RunType_TurnSpecAt(RunType type, float v_mm_s, RunTurnSpec *out);

// 斜めの旋回 type(右・左どちらでも)の動きを、FAST_D45*・FAST_D135*・FAST_DV90*・FAST_DV90P* の形を曲がる軌跡を変えずに
// 速さ v_mm_s にして *out に書く(角速度は速さに比例、角加速度は2乗に比例。v_mm_s が 0 以下なら FAST_D* の速さのまま)。
// 前後のオフセットは角までの折れ線から(RunProfile_ForSpeeds と同じ。軌跡が変わらないので速さによらない)。
// 斜めの旋回でなければ false。SLIP の CAMERA の DIAG(2026-11-22)で、旋回の速さを変えて走るのに使う
bool RunType_DiagTurnSpec(RunType type, float v_mm_s, RunTurnSpec *out);

// 旋回が通る区画の移り方(経路の計算用)。境目から向きd_inで区画Aに入ったところから、
// 旋回が使う区画を抜けて次の境目に着くまでに区画を移る向き(絶対方位)を順にmovesへ書き、
// その数を返す(最大5。旋回でなければ0)。最後の向きが旋回の後の向き。
// 例: LARGE90_R、d_in=北 → 北, 東, 東(A → 北の区画B → 東の区画C → Cの東の境目)。
// 大回りの指令そのものはCの中心で終わり、最後の1つ(Cの中心 → 境目)は次の直進に入る。
// 斜めの点から始まる旋回(D45OUT・D135OUT・DV90)の d_in は、その斜めの点で入る区画の向き。
// 斜めの点で終わる旋回(D45IN・D135IN・DV90)は、最後の向きが終わりの斜めの点で入る区画の向き。
// 例: D45IN_R、d_in=北 → 北, 東(A → 北の区画B → Bの東の境目。そこを北東へ通る)。
uint8_t RunType_TurnMoves(RunType type, Direction d_in, Direction *moves);
#define RUN_TURN_MOVES_MAX 5

// 斜めの点(区画に向き d_in で入る境目)から、ジグザグの続きで次の区画を抜ける向きの回り方(右 +1、左 −1)。
// 斜めの点で終わる指令 type(D45IN・D135IN・DV90)の後なら、その指令で決まる。斜めの直進 DIAG を n 区間進むと、
// 1区間ごとに符号が入れ替わり、区画を抜ける向きは Dir_Turn(d_in, z) と d_in を交互にくり返す。
int RunType_DiagNextTurn(RunType type);

const char *RunType_Name(RunType type);

void RunList_Clear(RunList *list);

// 末尾に追加する。直進が続くときは1つにまとめる。満杯ならfalse。
bool RunList_Push(RunList *list, RunCommand cmd);

// 距離dist[mm]を、速度v_inで入ってv_outで出る直進の時間[s]を、台形加速で求めてtimeへ書く。
// 加速度が足りずにv_in → v_outへ変えられないならfalse(timeは変えない)。
bool RunProfile_StraightTime(const RunProfile *prof, float dist, float v_in, float v_out,
                             float *time);

// 旋回にはさまれた直進の時間[s]。off_in は前の旋回の後オフセット、off_out は次の旋回の前オフセット
// (隣が旋回でなければ0)。時間は、オフセットを旋回の速度(v_in / v_out)のまま走り、長さ dist の直進で
// 加減速するとして求める(dist が0なら、オフセットの中で速度を変える)。
// 速度を変えられるか(戻り値)は、長さ dist + off_in + off_out の直進で決める。
// 加速度が足りなければfalse(timeは「必要な加速度で一様に変える」とした値)。
bool RunProfile_LinkedStraightTime(const RunProfile *prof, float dist,
                                   float v_in, float off_in, float v_out, float off_out,
                                   float *time);

// 長さ dist の直進を v_in で入って v_out で出る(RunProfile_StraightTime と同じ台形加速)とき、始めから x(0 ≤ x ≤ dist)
// 進むまでの時間[s]を time へ書く。加速度が足りなければ false(time は「必要な加速度で一様に変える」とした値)。
// スタートの区画の境目・ゴールの境目を越える時刻を求めるのに使う。
bool RunProfile_StraightTimeTo(const RunProfile *prof, float dist, float v_in, float v_out, float x, float *time);

// 指令の列の走行時間[s]を見積もる。スタートとゴールは速度0。
// list->start_mm があれば、最初の指令(直進)はその分長い(止まった所から走り出す)。
// 直進の入りと出の速度は、前後の旋回の速度(列の端なら0)。速度は直進の間だけで変える。
// times が NULL でなければ、指令ごとの時間を times[i] に書く(STOPは0)。
// 次のどちらかがあればfalseを返し、最初のものの指令の番号を bad_index に書く(NULL可)。
//   - 加速度が足りない直進(その直進の番号)
//   - 旋回どうしが直接つながり、オフセットの中で速度を変えきれない(後の旋回の番号)
// その場合も「必要な加速度で一様に変える」として時間を求めて total に書く。
bool RunList_EstimateTime(const RunList *list, const RunProfile *prof,
                          float *total, float *times, uint16_t *bad_index);

// RunList_EstimateTime の、列の始めと終わりの速度を v_start / v_end にしたもの(探索の既知の区間のように、
// 走りながら始まって走りながら終わる列。maze_sim が使う)。RunList_EstimateTime は v_start = v_end = 0
bool RunList_EstimateTimeEnds(const RunList *list, const RunProfile *prof, float v_start, float v_end,
                              float *total, float *times, uint16_t *bad_index);

// RunList_EstimateTimeEnds の、旋回の速さを指令ごとに決められるもの。
// v_turn[i] は指令 i が旋回のときのその旋回の速さ[mm/s](RUN_LIST_MAX 個。旋回でない指令の欄は見ない)。
// v_turn が NULL なら種類ごとの prof->v_turn を使う(RunList_EstimateTimeEnds と同じ)。
// RunList_OptimizeTurnSpeeds で決めた速さで走る時間を数えるのに使う。
bool RunList_EstimateTimeSpeeds(const RunList *list, const RunProfile *prof, float v_start, float v_end,
                                const float *v_turn, float *total, float *times, uint16_t *bad_index);

// 規定の走行時間[s](スタートの区画を出てから、ゴールの区画に入るまで。上の「スタートとゴールの扱い」)を *race へ書く。
// 列はスタートの区画(中心から list->start_mm 手前)で止まっている所から始まり、ゴールの中で止まるもの。
// 始まりは最初の直進で中心から半区画進んだ所、終わりは最後の直進の終わりから list->goal_tail 手前。
// 戻り値・total(止まるまでの時間)・times・bad_index は RunList_EstimateTimeSpeeds(v_start = v_end = 0)と同じ
// (total・times・bad_index は NULL 可)。v_turn は NULL なら種類ごとの速さ。
bool RunList_EstimateRace(const RunList *list, const RunProfile *prof, const float *v_turn, float *race,
                          float *total, float *times, uint16_t *bad_index);

// 指令の列の旋回の速さを、走行時間が最短になるように決めて v_turn(RUN_LIST_MAX 個)へ書く。
// 各旋回の速さの上限は prof->v_turn[種類]で、前後の加減速が入りきる範囲で一番速くする。
// (時間はどの旋回の速さについても単調に減るので、実現可能な範囲での成分ごと最大が最短。
//  それは「前向きに加速の上限を伝える → 後ろ向きに減速の上限を伝える」の2回で厳密に求まる。)
// 旋回でない指令の欄には0を書く。超信地旋回は速さ0のまま。
// 加減速が入りきらず速さが0まで落ちる旋回があればfalse(v_turnは書く)。
//
// 同じ種類の旋回でも場所によって速さを変えられるので、「速い旋回のままでは加減速が入りきらない」
// 所を遅くして走れるようにしたり、時間を縮めたりできる(TimeDijkstra がこれで経路の速さを決める)。
bool RunList_OptimizeTurnSpeeds(const RunList *list, const RunProfile *prof, float v_start, float v_end,
                                float *v_turn);

// 区画の経路(Dijkstra_BuildRoute の結果。スタートの中心から、スタートの向きで出発)を
// 最短走行の指令へ置き換えてoutへ書く。最後は必ずRUN_STOP(ゴールの区画の中心で止まる)。
// use_largeがtrueなら、前から順に LARGE180 → LARGE90 の形を探して置き換える。
// 置き換えた大回りの前後で加速度が足りなくなる(スタート直後・ゴール直前、
// 速度の違う旋回と直接つながる所など)ときは、その大回りを小回りに戻す。
// 小回りでも足りなければ、そのまま返す(RunList_EstimateTime で分かる)。
// 最初の指令が直進でない・180°の向き変えがある・長すぎる場合はfalse。
bool RunPath_FromRoute(const CommandList *route, const RunProfile *prof, bool use_large,
                       RunList *out);

// RunPath_FromRoute に斜めを足したもの(use_diag が false なら RunPath_FromRoute と同じ)。
// 境目にいる所ごとに、前から順に 斜め → 大回り → 小回り の形を探して置き換える。斜めは、入り(D45IN・D135IN)の後の
// 区画の曲がり方を斜めのまま最後までたどれて、出(D45OUT・D135OUT)で境目に戻れるときだけ使う(ゴールの区画には斜めで入らない)。
// 斜めの区間の中では、斜めのまま進める限り進む(ジグザグの続き → V90、どちらもだめなら出)。
// 加速度が足りないときは、大回りと同じように、足りない所の斜めの区間を1つずつやめて(その入りの区画では斜めを使わない)作り直す。
// その後、斜めの区間ごとに、やめた場合(大回り・小回りになる)の列も作って見積もりの時間を比べ、速くなるならやめる
// (変わらなくなるまでくり返す。同じ時間なら斜めのまま)。作業領域(約1.6KB)は run_path.c に1つだけ置く。
bool RunPath_FromRouteEx(const CommandList *route, const RunProfile *prof, bool use_large, bool use_diag,
                         RunList *out);

// RunPath_FromRouteEx の、旋回の速さを指令ごとに決めながら作るもの(2026-12-01)。
// 加速度が足りるかと見積もりの時間を、RunList_OptimizeTurnSpeeds で決めた指令ごとの速さで見るので、
// 「種類ごとの速さのままでは前後の加減速が入りきらない」斜め・大回りを、やめる代わりに遅くして使える
// (遅くしても入りきらない所だけ、今までどおりやめる)。
// v_turn が NULL でなければ、作った列の指令ごとの旋回の速さ[mm/s]を書く(RUN_LIST_MAX 個。旋回でない指令は0)。
// この速さで走り(app の RunList_Drive)、この速さで時間を数えること(RunList_EstimateTimeSpeeds)。
// 斜めを残すと「どの斜めをやめるか」の探し方が別の所で止まるので、種類ごとの速さで作った列も作り、指令ごとの速さで
// 数えて速い方を返す(= RunPath_FromRouteEx の列より遅くならない。そのぶん作る時間は2倍かかる)。
// v_turn が NULL なら RunPath_FromRouteEx と同じ(種類ごとの速さだけで作る)。
bool RunPath_FromRouteOpt(const CommandList *route, const RunProfile *prof, bool use_large, bool use_diag,
                          float *v_turn, RunList *out);

// 区画の経路が最後に入るゴールの区画で、止まるまでに使える長さ(RunPath_FromRouteGoal に渡す。RunGoal_ForRoute で作る)。
typedef struct {
    uint8_t straight;   // まっすぐ入ったときの、ゴールの境目から止まる所までの半区画の数(1 なら入った区画の中心で止まる)
    uint8_t diag[2];    // 斜めに入ったとき(斜めの点のジグザグの続きの向き z が [0] は +1、[1] は −1)の、止まる所までの
                        // 斜めの区間の数(0 ならその向きでは斜めのまま入らない)
} RunGoal;

// 区画 g に向き d で入る境目(ゴールの境目)から、まっすぐ進めるゴールの区画のうち一番遠い区画の中心までの半区画の数
// (g から d へ、壁がなくゴールの区画が続く限り進む。g だけなら 1)。g がゴールでなければ 0。
uint8_t RunGoal_StraightTail(const WallMap *map, WallView view, const MazePos *goals, uint8_t goal_count,
                             MazePos g, Direction d);

// 区画 g に向き d で入る境目を、ジグザグの続きの向き z(右 +1、左 −1)へ傾いて通る所(斜めの点)から、斜めのまま
// 進めるゴールの区画どうしの境目のうち一番遠い所までの斜めの区間の数(次の区画がゴールでない・壁があるなら 0)。
uint8_t RunGoal_DiagTail(const WallMap *map, WallView view, const MazePos *goals, uint8_t goal_count,
                         MazePos g, Direction d, int z);

// 区画の経路 route(start から向き heading で出発し、最初に入ったゴールの区画で終わる)の、ゴールでの RunGoal を作る。
// 経路が空・ゴールで終わらないなら false。
bool RunGoal_ForRoute(const CommandList *route, const WallMap *map, WallView view, const MazePos *goals,
                      uint8_t goal_count, MazePos start, Direction heading, RunGoal *out);

// RunPath_FromRouteOpt の、スタートとゴールを規定の時間で扱うもの(2026-12-16。上の「スタートとゴールの扱い」)。
//   - 列の start_mm は prof->start_mm(スタートの区画で置いた所から、止まらずに走り出す)。
//   - 最後の直進は goal->straight まで延ばして、ゴールの区画の中で一番遠い所で止まる。
//   - 斜めのままゴールに入れる(ゴールの区画に入る斜めの点の向きの goal->diag が 1 以上のとき。斜めのまま止まる)。
//   - 大回り・斜めを使うか・やめるかは、止まるまでの時間ではなく規定の時間(RunList_EstimateRace)で比べる
//     (加速度が足りるかは止まるまでの列で見る)。
// goal が NULL なら RunPath_FromRouteOpt と同じ(中心で止まって走り出し、ゴールの区画の中心で止まる。goal_tail = 1)。
bool RunPath_FromRouteGoal(const CommandList *route, const RunProfile *prof, bool use_large, bool use_diag,
                           const RunGoal *goal, float *v_turn, RunList *out);

// 区画の経路を、曲がる区画の中心で止まって超信地旋回する指令の列にする(直進は中心から中心、STRAIGHT と PIVOT90 だけ)。
// 最初の指令が直進でない・180°の向き変えがある・長すぎる場合はfalse。
bool RunPath_FromRoutePivot(const CommandList *route, RunList *out);

// 超信地旋回(PIVOT90)ならtrue
bool RunType_IsPivot(RunType type);

// RunPath_FromRoute の逆。最短走行の指令の列を区画の経路(探索の指令の列)に戻す。
// 最初の指令はスタートの中心から始まるものとする。壁にぶつからないかを確かめるのに使う(斜めの指令も戻せる)。
// 斜めのまま止まる列(ゴールに斜めに入ったもの)は、最後に入った区画で終わる経路になる。
// 戻せない(半区画の数が合わない・長すぎる)ならfalse。
bool RunList_ToRoute(const RunList *list, CommandList *out);

// 列を start から向き heading で走り終えた所。*pos は止まった区画(斜めのまま止まったなら、最後に入った区画)、
// *dir はその区画に入った向き、*diag_z は斜めのまま止まったならその斜めの点のジグザグの続きの向き(右 +1、左 −1。
// 機体の向きは *dir から z の側へ 45°)、区画の中心で止まったなら 0。
// 区画の中心でも斜めの点でもない所(境目)で終わる・迷路の外に出るなら false。
bool RunList_EndPose(const RunList *list, MazePos start, Direction heading, MazePos *pos, Direction *dir,
                     int *diag_z);

// 指令の列を1行1指令でprintfする(デバッグ用)。
void RunList_Print(const RunList *list);

#endif
