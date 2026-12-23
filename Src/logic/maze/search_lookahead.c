#include "logic/maze/search_lookahead.h"

#include <string.h>

// 組み合わせの番号: bit0 前, bit1 右, bit2 左(1 = 壁あり)
static WallObservation ComboToObs(uint8_t c) {
    WallObservation obs = {
        .front = (c & 1u) != 0u,
        .right = (c & 2u) != 0u,
        .left = (c & 4u) != 0u,
    };
    return obs;
}

static uint8_t ObsToCombo(WallObservation obs) {
    return (uint8_t)((obs.front ? 1u : 0u) | (obs.right ? 2u : 0u) | (obs.left ? 4u : 0u));
}

void SearchLookahead_Init(SearchLookahead *la, SearchLookaheadSlot *slots, SearchLookaheadSlot *base) {
    memset(la, 0, sizeof(*la));
    la->slots = slots;
    la->base = base;
    la->active = false;
}

void SearchLookahead_Begin(SearchLookahead *la, const SearchPlanner *sp) {
    la->active = false;
    la->ready_mask = 0u;
    la->next = 0u;
    la->likely_count = 0u;
    if (la->slots == NULL || la->base == NULL) return;
    if (sp->phase == SEARCH_PHASE_DONE || sp->phase == SEARCH_PHASE_FAILED) return;

    // Begin の時の状態を覚える(Take で変わっていないかを比べる)。memcpy で写すので、詰め物のバイトも同じになる
    memcpy(&la->base->planner, sp, sizeof(SearchPlanner));
    memcpy(&la->base->map, sp->map, sizeof(WallMap));

    // 前・右・左の壁のうち地図で分かっているもの(known)と、その値(value)
    static const int8_t kTurn[3] = { 0, 1, -1 }; // 前, 右, 左
    uint8_t known = 0u, value = 0u;
    for (uint8_t i = 0; i < 3u; i++) {
        Direction d = Dir_Turn(sp->heading, kTurn[i]);
        if (WallMap_IsKnown(sp->map, sp->pos, d)) {
            known |= (uint8_t)(1u << i);
            if (WallMap_HasWall(sp->map, sp->pos, d, WALL_VIEW_SEARCH)) value |= (uint8_t)(1u << i);
        }
    }
    // 地図と同じ組み合わせを先に、読み違いの組み合わせを後に並べる
    uint8_t n = 0u;
    for (uint8_t pass = 0; pass < 2u; pass++) {
        for (uint8_t c = 0; c < SEARCH_LOOKAHEAD_COMBOS; c++) {
            bool likely = ((c & known) == value);
            if ((pass == 0u) == likely) la->order[n++] = c;
        }
        if (pass == 0u) la->likely_count = n;
    }
    la->active = true;
}

bool SearchLookahead_ComputeOne(SearchLookahead *la) {
    if (!la->active || la->next >= SEARCH_LOOKAHEAD_COMBOS) return false;
    uint8_t c = la->order[la->next++];
    SearchLookaheadSlot *s = &la->slots[c];
    memcpy(&s->planner, &la->base->planner, sizeof(SearchPlanner));
    memcpy(&s->map, &la->base->map, sizeof(WallMap));
    s->planner.map = &s->map;
    s->action = SearchPlanner_Step(&s->planner, ComboToObs(c));
    la->ready_mask |= (uint8_t)(1u << c);
    return true;
}

bool SearchLookahead_AllReady(const SearchLookahead *la) {
    return la->active && la->next >= SEARCH_LOOKAHEAD_COMBOS;
}

bool SearchLookahead_LikelyReady(const SearchLookahead *la) {
    return la->active && la->next >= la->likely_count;
}

bool SearchLookahead_Take(SearchLookahead *la, SearchPlanner *sp, WallObservation obs, Action *act) {
    if (!la->active) return false;
    la->active = false; // どちらにしてもこの先読みは終わり
    uint8_t c = ObsToCombo(obs);
    if ((la->ready_mask & (uint8_t)(1u << c)) == 0u) return false;
    // Begin の時からプランナーと地図が変わっていないこと(Step 以外で動かされていたら使わない)
    if (memcmp(&la->base->planner, sp, sizeof(SearchPlanner)) != 0) return false;
    if (memcmp(&la->base->map, sp->map, sizeof(WallMap)) != 0) return false;

    SearchLookaheadSlot *s = &la->slots[c];
    WallMap *map = sp->map;
    memcpy(map, &s->map, sizeof(WallMap));
    memcpy(sp, &s->planner, sizeof(SearchPlanner));
    sp->map = map; // 写しは slot の地図を指しているので、元の地図へ戻す
    *act = s->action;
    return true;
}

void SearchLookahead_Cancel(SearchLookahead *la) {
    la->active = false;
}
