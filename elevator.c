/*
 * ============================================================================
 *  SMART ELEVATOR SIMULATOR  -  pure C, single file
 * ============================================================================
 *  Build (terminal):   gcc -O2 -o elevator elevator.c
 *  Run:                ./elevator            (interactive)
 *                      ./elevator --demo     (built-in scenario, no typing)
 *                      ./elevator --demo 7   (demo with random seed 7)
 *                      add --people to also print every passenger's time
 *  Web build:          see build_web.sh  (same file, compiled with -DWEB_API)
 *
 *  Four schedulers are compared on the SAME group of passengers:
 *    1. STANDARD        classic "collective control" (SCAN): sweep up, sweep
 *                       down, stop for anyone going your way.
 *    2. TIME-EFFICIENT  planner minimises total passenger travel time and does
 *                       not care about electricity.
 *    3. MONEY-SAVING    planner minimises electricity and does not care about
 *                       time (it knows about counterweight + startup surge +
 *                       standby power and deliberately plays with them).
 *    4. BALANCED        planner minimises (time/time_std + money/money_std).
 *
 *  The three smart modes use "destination dispatch" (the rider keys in the
 *  destination at the hall panel) and a beam-search planner over the order of
 *  stops and over who boards where.  The planner never returns a plan that is
 *  worse than STANDARD on its own objective (it falls back to STANDARD).
 * ============================================================================
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <ctype.h>

#ifndef WEB_API
  #ifdef _WIN32
    #include <io.h>
    #define ISATTY(f) _isatty(_fileno(f))
  #else
    #include <unistd.h>
    #define ISATTY(f) isatty(fileno(f))
  #endif
#endif

/* ------------------------------------------------------------------ limits */
#define MAX_FLOORS 40
#define MAX_PEOPLE 200
#define MAX_CAP    40
#define MAX_STOPS  1000

/* ----------------------------------------------------- ASSUMPTIONS (edit!) */
#define SEC_PER_FLOOR   10.0   /* travel time for one floor                   */
#define SEC_PER_STOP    30.0   /* door open + boarding + door close           */
#define RS_PER_FLOOR     1.0   /* electricity per floor at a BALANCED load    */

/* 1) Counterweight: balanced at 45% of rated load.
 *    w = direction * (load% - 45%)   (direction: +1 up, -1 down)
 *    w > 0 -> motor works AGAINST the imbalance (empty going down, full going up)
 *    w <= 0 -> imbalance helps; apartment lifts rarely regenerate, so no refund
 *    cost per floor = RS_PER_FLOOR * (1 + CW_SLOPE * max(0, w))                  */
#define CW_BALANCE      0.45
#define CW_SLOPE        0.80

/* 2) Startup surge: extra energy every time the motor starts from rest.       */
#define SURGE_RS        0.50

/* 3) Standby power. Simulation rupees are scaled so that a 6 kW moving motor
 *    costs RS_PER_FLOOR / SEC_PER_FLOOR = Rs 0.10 per second.                 */
#define MOTOR_WATTS     6000.0
#define RS_PER_WATT_SEC (RS_PER_FLOOR / SEC_PER_FLOOR / MOTOR_WATTS)
#define W_LIGHTS   40.0
#define W_FAN      50.0
#define W_DISPLAY  40.0
#define W_CTRL     70.0
#define W_FULL    (W_LIGHTS + W_FAN + W_DISPLAY + W_CTRL)   /* 200 W          */
#define W_SMART   (W_DISPLAY + W_CTRL)                      /* 110 W lights+fan off */
#define W_ECO      40.0                                     /* dim display 10 W + controller sleep 30 W */
#define GRACE_SMART_S 90.0     /* balanced mode: idle this long -> SMART      */
#define GRACE_ECO_S   30.0     /* money mode:    idle this long -> ECO        */
#define DAY_SECONDS 86400.0
#define DAYS_PER_MONTH 30.0

#ifdef USE_RUPEE_SYMBOL
  #define RS "\xE2\x82\xB9"
#else
  #define RS "Rs "
#endif

/* ------------------------------------------------------------------- types */
typedef struct { int floors, cap, n; int org[MAX_PEOPLE], dst[MAX_PEOPLE]; } Scenario;

typedef struct {
    unsigned char st[MAX_PEOPLE];       /* 0 waiting, 1 on board, 2 delivered */
    short floor, load;
    int   ndone;
    double t, sumT, sumWait;            /* clock, sum of delivery times, sum of waits */
    double base, cw, surge;             /* Rs: floors, counterweight effect, startup surges */
    double loadFloors;                  /* sum(load fraction * floors) */
    int floorsMoved, starts, stops, hops1, hard, assist;
    int hist;
} State;

typedef struct { int from, dist; double cost; } MoveInfo;
typedef struct {
    int floor, from, dist, nOut, nIn, loadAfter;
    double arrive, depart, moveRs;
    short out[MAX_CAP], in[MAX_CAP];
} StopRec;
typedef struct {
    StopRec s[MAX_STOPS]; int n;
    double tDone[MAX_PEOPLE], tBoard[MAX_PEOPLE];
} Trace;

typedef struct {
    const char *name, *key, *idleText;
    State fin; Trace tr; int fallback;
    double idleW, graceS;
    double avgT, maxT, avgWait, runT, total, standbyRun;
    double avgLoadPct;
    double dayRun, dayIdle, dayTotal, month, monthStandby, standbyShare;
} Result;

static Result g_res[4];

static int iabs(int x) { return x < 0 ? -x : x; }
static double money(const State *s) {
    return s->base + s->cw + s->surge + s->t * W_FULL * RS_PER_WATT_SEC;
}

/* ------------------------------------------------------------ core physics */
static void state_init(State *s) { memset(s, 0, sizeof *s); s->hist = -1; }

static StopRec *rec_begin(Trace *tr, const State *s, const MoveInfo *mi) {
    if (!tr || tr->n >= MAX_STOPS) return NULL;
    StopRec *r = &tr->s[tr->n];
    memset(r, 0, sizeof *r);
    r->floor = s->floor; r->arrive = s->t;
    r->from = mi->from; r->dist = mi->dist; r->moveRs = mi->cost;
    return r;
}
static void rec_end(Trace *tr, StopRec *r, const State *s) {
    if (!r) return;
    r->loadAfter = s->load; r->depart = s->t; tr->n++;
}

static int unload_here(const Scenario *sc, State *s, Trace *tr, StopRec *r) {
    int c = 0;
    for (int i = 0; i < sc->n; i++)
        if (s->st[i] == 1 && sc->dst[i] == s->floor) {
            s->st[i] = 2; s->load--; s->ndone++; s->sumT += s->t; c++;
            if (tr) tr->tDone[i] = s->t;
            if (r && r->nOut < MAX_CAP) r->out[r->nOut++] = (short)i;
        }
    return c;
}

/* filter: 0 = anyone, +1 = only up-going, -1 = only down-going */
static int board_here(const Scenario *sc, State *s, Trace *tr, StopRec *r,
                      int filter, int shortestFirst) {
    int cand[MAX_PEOPLE], nc = 0, b = 0;
    for (int i = 0; i < sc->n; i++)
        if (s->st[i] == 0 && sc->org[i] == s->floor &&
            (filter == 0 || ((sc->dst[i] > sc->org[i]) ? 1 : -1) == filter))
            cand[nc++] = i;
    if (shortestFirst)                     /* stable insertion sort by trip length */
        for (int a = 1; a < nc; a++) {
            int v = cand[a], lv = iabs(sc->dst[v] - sc->org[v]), k = a - 1;
            while (k >= 0 && iabs(sc->dst[cand[k]] - sc->org[cand[k]]) > lv) { cand[k + 1] = cand[k]; k--; }
            cand[k + 1] = v;
        }
    for (int k = 0; k < nc && s->load < sc->cap; k++) {
        int i = cand[k];
        s->st[i] = 1; s->load++; s->sumWait += s->t; b++;
        if (tr) tr->tBoard[i] = s->t;
        if (r && r->nIn < MAX_CAP) r->in[r->nIn++] = (short)i;
    }
    return b;
}

/* Move to floor T (starts from rest). Returns Rs spent on this move. */
static double move_to(const Scenario *sc, State *s, int T) {
    int n = iabs(T - s->floor), dir = T > s->floor ? 1 : -1;
    double frac = (double)s->load / sc->cap;
    double w = dir * (frac - CW_BALANCE);
    double per = 1.0 + (w > 0 ? CW_SLOPE * w : 0.0);   /* no regeneration: help is free, resistance is not */
    s->base += n * RS_PER_FLOOR;
    s->cw   += n * (per - 1.0) * RS_PER_FLOOR;
    s->surge += SURGE_RS;
    s->t += n * SEC_PER_FLOOR;
    s->floorsMoved += n; s->starts++; if (n == 1) s->hops1++;
    s->loadFloors += frac * n;
    if (w > 0.20) s->hard += n; else if (w < -0.20) s->assist += n;
    s->floor = (short)T;
    return n * per * RS_PER_FLOOR + SURGE_RS;
}

static void finish_stop(State *s) { s->t += SEC_PER_STOP; s->stops++; }

/* ------------------------------------------------------ 1) STANDARD (SCAN) */
static int request_at(const Scenario *sc, const State *s, int f) {
    for (int i = 0; i < sc->n; i++) {
        if (s->st[i] == 1 && sc->dst[i] == f) return 1;
        if (s->st[i] == 0 && sc->org[i] == f && s->load < sc->cap) return 1;
    }
    return 0;
}
static int far_request(const Scenario *sc, const State *s, int dir) { /* furthest request ahead or -1 */
    int far = -1;
    for (int f = s->floor + dir; f >= 0 && f < sc->floors; f += dir)
        if (request_at(sc, s, f)) far = f;
    return far;
}
static int serves_scan_stop(const Scenario *sc, const State *s, int f, int dir) {
    for (int i = 0; i < sc->n; i++) {
        if (s->st[i] == 1 && sc->dst[i] == f) return 1;
        if (s->st[i] == 0 && sc->org[i] == f && s->load < sc->cap &&
            ((sc->dst[i] > sc->org[i]) ? 1 : -1) == dir) return 1;
    }
    return 0;
}

static void run_standard(const Scenario *sc, State *s, Trace *tr) {
    state_init(s); memset(tr, 0, sizeof *tr);
    MoveInfo mi = { -1, 0, 0 };
    int dir = 1;
    for (int guard = 0; guard < 20000 && s->ndone < sc->n; guard++) {
        StopRec *r = rec_begin(tr, s, &mi);
        int ev = unload_here(sc, s, tr, r);
        ev += board_here(sc, s, tr, r, dir, 0);
        if (far_request(sc, s, dir) < 0 && s->ndone < sc->n) {      /* turning point */
            dir = -dir;
            ev += board_here(sc, s, tr, r, dir, 0);
        }
        if (ev) { finish_stop(s); rec_end(tr, r, s); }
        if (s->ndone >= sc->n) break;
        int far = far_request(sc, s, dir);
        if (far < 0) { dir = -dir; far = far_request(sc, s, dir); if (far < 0) break; }
        int target = far;
        for (int f = s->floor + dir; f != far + dir; f += dir)
            if (serves_scan_stop(sc, s, f, dir)) { target = f; break; }
        mi.from = s->floor; mi.dist = iabs(target - s->floor);
        mi.cost = move_to(sc, s, target);
    }
}

/* -------------------------------------------- 2-4) PLANNER (beam search)    */
typedef struct { int parent, policy, target; } Hist;
typedef struct { int parent; short policy, target; double f; uint64_t h; } Cand;
static Hist *H; static int Hn, Hcap;
static double WT, WM;                       /* objective weights */

static double objective(const State *s) { return WT * s->sumT + WM * money(s); }

static int policy_stop(const Scenario *sc, State *s, int p, Trace *tr, StopRec *r) {
    int ev = unload_here(sc, s, tr, r);
    ev += board_here(sc, s, tr, r, p == 0 ? 0 : (p == 1 ? 1 : -1), 1);
    if (ev) finish_stop(s);
    return ev;
}

/* optimistic estimate of the final objective for a partial plan */
static double estimate(const Scenario *sc, const State *s) {
    unsigned char need[MAX_FLOORS]; memset(need, 0, sizeof need);
    double lbPeople = 0; int personFloors = 0;
    for (int i = 0; i < sc->n; i++) {
        if (s->st[i] == 2) continue;
        if (s->st[i] == 1) {
            personFloors += iabs(sc->dst[i] - s->floor);
            need[sc->dst[i]] = 1;
            lbPeople += s->t + SEC_PER_FLOOR * iabs(sc->dst[i] - s->floor);
        } else {
            personFloors += iabs(sc->dst[i] - sc->org[i]);
            need[sc->org[i]] = need[sc->dst[i]] = 1;
            lbPeople += s->t + SEC_PER_FLOOR * (iabs(sc->org[i] - s->floor) + iabs(sc->dst[i] - sc->org[i])) + SEC_PER_STOP;
        }
    }
    int lo = s->floor, hi = s->floor, nstops = 0, others = 0;
    for (int f = 0; f < sc->floors; f++) if (need[f]) {
        if (f < lo) lo = f;
        if (f > hi) hi = f;
        nstops++;
        if (f != s->floor) others++;
    }
    int a = s->floor - lo, b = hi - s->floor, path = (hi - lo) + (a < b ? a : b);
    int capFloors = (personFloors + sc->cap - 1) / sc->cap;      /* car can only carry cap people at once */
    if (capFloors > path) path = capFloors;
    double lbTime = path * SEC_PER_FLOOR + nstops * SEC_PER_STOP;
    double lbMoney = path * RS_PER_FLOOR + others * SURGE_RS
                   + lbTime * W_FULL * RS_PER_WATT_SEC;
    return WT * (s->sumT + lbPeople) + WM * (money(s) + lbMoney);
}

static uint64_t hash_state(const State *s, int n) {
    uint64_t h = 1469598103934665603ULL;
    h ^= (uint64_t)s->floor; h *= 1099511628211ULL;
    for (int i = 0; i < n; i++) { h ^= s->st[i]; h *= 1099511628211ULL; }
    return h;
}
static int cmp_hash(const void *a, const void *b) {
    const Cand *x = a, *y = b;
    if (x->h != y->h) return x->h < y->h ? -1 : 1;
    return (x->f > y->f) - (x->f < y->f);
}
static int cmp_f(const void *a, const void *b) {
    const Cand *x = a, *y = b;
    return (x->f > y->f) - (x->f < y->f);
}
static int hist_push(int parent, int policy, int target) {
    if (Hn == Hcap) { Hcap = Hcap ? Hcap * 2 : 4096; H = realloc(H, sizeof(Hist) * Hcap); }
    H[Hn].parent = parent; H[Hn].policy = policy; H[Hn].target = target;
    return Hn++;
}

static void replay(const Scenario *sc, int bestHist, State *out, Trace *tr) {
    int chain[2 * MAX_PEOPLE + 16], n = 0;
    for (int h = bestHist; h >= 0 && n < (int)(sizeof chain / sizeof *chain); h = H[h].parent) chain[n++] = h;
    State s; state_init(&s); memset(tr, 0, sizeof *tr);
    MoveInfo mi = { -1, 0, 0 };
    for (int k = n - 1; k >= 0; k--) {
        Hist *h = &H[chain[k]];
        StopRec *r = rec_begin(tr, &s, &mi);
        if (policy_stop(sc, &s, h->policy, tr, r)) rec_end(tr, r, &s);
        if (h->target >= 0) { mi.from = s.floor; mi.dist = iabs(h->target - s.floor); mi.cost = move_to(sc, &s, h->target); }
    }
    *out = s;
}

/* returns 1 and fills out/tr if a complete plan was found */
static int plan(const Scenario *sc, double wt, double wm, State *out, Trace *tr) {
    WT = wt; WM = wm; Hn = 0;
    int F = sc->floors, P = sc->n;
    int W = 3000000 / (F * P); if (W > 2000) W = 2000; if (W < 120) W = 120;
    State *cur = malloc(sizeof(State) * W), *nxt = malloc(sizeof(State) * W);
    size_t maxc = (size_t)W * 3 * F + 8;
    Cand *cands = malloc(sizeof(Cand) * maxc);
    int ncur = 1; state_init(&cur[0]);
    double bestJ = 1e300; int bestHist = -1;
    for (int level = 0; level < 2 * P + 4 && ncur > 0; level++) {
        size_t nc = 0;
        for (int a = 0; a < ncur; a++) {
            const State *node = &cur[a];
            State sp[3]; int evp[3], outs[3], no = 0;
            for (int p = 0; p < 3; p++) { sp[p] = *node; evp[p] = policy_stop(sc, &sp[p], p, NULL, NULL); }
            outs[no++] = 0;
            if (evp[0] > 0)
                for (int p = 1; p < 3; p++) {
                    int ok = evp[p] > 0;
                    for (int q = 0; q < no && ok; q++) if (!memcmp(sp[p].st, sp[outs[q]].st, P)) ok = 0;
                    if (ok) outs[no++] = p;
                }
            for (int o = 0; o < no; o++) {
                int p = outs[o]; State *s = &sp[p];
                if (s->ndone == P) {
                    double J = objective(s);
                    if (J < bestJ) { bestJ = J; bestHist = hist_push(node->hist, p, -1); }
                    continue;
                }
                unsigned char act[MAX_FLOORS]; memset(act, 0, sizeof act);
                for (int i = 0; i < P; i++) {
                    if (s->st[i] == 1) act[sc->dst[i]] = 1;
                    else if (s->st[i] == 0 && s->load < sc->cap) act[sc->org[i]] = 1;
                }
                for (int T = 0; T < F; T++) {
                    if (!act[T] || T == s->floor) continue;
                    State c = *s; move_to(sc, &c, T);
                    double f = estimate(sc, &c);
                    if (f >= bestJ) continue;
                    if (nc < maxc) { cands[nc].parent = a; cands[nc].policy = (short)p; cands[nc].target = (short)T;
                                     cands[nc].f = f; cands[nc].h = hash_state(&c, P); nc++; }
                }
            }
        }
        if (!nc) break;
        qsort(cands, nc, sizeof(Cand), cmp_hash);          /* dedupe equal states */
        size_t u = 0;
        for (size_t i = 0; i < nc; i++) if (i == 0 || cands[i].h != cands[u - 1].h) cands[u++] = cands[i];
        qsort(cands, u, sizeof(Cand), cmp_f);
        int keep = (int)(u < (size_t)W ? u : (size_t)W);
        for (int k = 0; k < keep; k++) {
            Cand *c = &cands[k]; State s = cur[c->parent];
            policy_stop(sc, &s, c->policy, NULL, NULL);
            move_to(sc, &s, c->target);
            s.hist = hist_push(cur[c->parent].hist, c->policy, c->target);
            nxt[k] = s;
        }
        State *tmp = cur; cur = nxt; nxt = tmp; ncur = keep;
    }
    int found = bestHist >= 0;
    if (found) replay(sc, bestHist, out, tr);
    free(cur); free(nxt); free(cands);
    return found;
}

/* ------------------------------------------------------------- orchestration */
static void finalize(const Scenario *sc, Result *r, int batches) {
    const State *s = &r->fin;
    r->avgT = s->sumT / sc->n; r->avgWait = s->sumWait / sc->n; r->runT = s->t;
    r->maxT = 0; for (int i = 0; i < sc->n; i++) if (r->tr.tDone[i] > r->maxT) r->maxT = r->tr.tDone[i];
    r->standbyRun = s->t * W_FULL * RS_PER_WATT_SEC;
    r->total = s->base + s->cw + s->surge + r->standbyRun;
    r->avgLoadPct = s->floorsMoved ? 100.0 * s->loadFloors / s->floorsMoved : 0;
    double runSec = batches * s->t; if (runSec > DAY_SECONDS) runSec = DAY_SECONDS;
    double idle = DAY_SECONDS - runSec, full = idle, low = 0;
    if (r->graceS >= 0) { full = batches * r->graceS; if (full > idle) full = idle; low = idle - full; }
    r->dayRun   = batches * r->total;
    r->dayIdle  = (full * W_FULL + low * r->idleW) * RS_PER_WATT_SEC;
    r->dayTotal = r->dayRun + r->dayIdle;
    r->month = r->dayTotal * DAYS_PER_MONTH;
    r->monthStandby = (batches * r->standbyRun + r->dayIdle) * DAYS_PER_MONTH;
    r->standbyShare = r->dayTotal > 0 ? 100.0 * (batches * r->standbyRun + r->dayIdle) / r->dayTotal : 0;
}

static void solve_all(const Scenario *sc, int batches) {
    Result *R = g_res;
    memset(R, 0, sizeof g_res);
    R[0].name = "Standard";       R[0].key = "standard"; R[0].idleW = W_FULL;  R[0].graceS = -1;
    R[0].idleText = "lights, fan, display ON 24x7";
    R[1].name = "Time-efficient"; R[1].key = "time";     R[1].idleW = W_FULL;  R[1].graceS = -1;
    R[1].idleText = "always awake and ready (full standby 24x7)";
    R[2].name = "Money-saving";   R[2].key = "money";    R[2].idleW = W_ECO;   R[2].graceS = GRACE_ECO_S;
    R[2].idleText = "deep eco after 30 s idle: lights+fan OFF, display dim, controller asleep";
    R[3].name = "Balanced";       R[3].key = "balanced"; R[3].idleW = W_SMART; R[3].graceS = GRACE_SMART_S;
    R[3].idleText = "lights+fan OFF after 90 s idle, display+controller stay awake";

    run_standard(sc, &R[0].fin, &R[0].tr);
    double wts[3] = { 1.0, 1e-7, 0.0 }, wms[3] = { 1e-3, 1.0, 1.0 };
    for (int m = 1; m < 4; m++) {
        if (m == 3) {
            /* BALANCED = "knee" between the two extremes: minimise the fraction of the
             * time range plus the fraction of the money range that is given up.       */
            double Tmin = R[1].fin.sumT, Tmax = R[2].fin.sumT, Mmin = money(&R[2].fin), Mmax = money(&R[1].fin);
            double dT = Tmax - Tmin, dM = Mmax - Mmin;
            if (dT > 1e-6 && dM > 1e-6) { wts[2] = 1.0 / dT; wms[2] = 1.0 / dM; }
            else { wts[2] = 1e-7; wms[2] = 1.0; }
        }
        int ok = plan(sc, wts[m - 1], wms[m - 1], &R[m].fin, &R[m].tr);
        double Jstd = wts[m - 1] * R[0].fin.sumT + wms[m - 1] * money(&R[0].fin);
        double Jpl  = ok ? wts[m - 1] * R[m].fin.sumT + wms[m - 1] * money(&R[m].fin) : 1e300;
        if (!ok || Jstd <= Jpl + 1e-9) { R[m].fin = R[0].fin; R[m].tr = R[0].tr; R[m].fallback = 1; }
    }
    for (int m = 0; m < 4; m++) finalize(sc, &R[m], batches);
    free(H); H = NULL; Hn = Hcap = 0;
}

/* ===================================================================== WEB */
#ifdef WEB_API
#if defined(__EMSCRIPTEN__)
  #include <emscripten.h>
  #define EXPORT(n) EMSCRIPTEN_KEEPALIVE
#else
  #define EXPORT(n) __attribute__((export_name(n)))
#endif
static char g_json[3 << 20]; static size_t g_pos;
static void jp(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
#include <stdarg.h>
static void jp(const char *fmt, ...) {
    va_list ap; va_start(ap, fmt);
    if (g_pos < sizeof g_json - 1) { int n = vsnprintf(g_json + g_pos, sizeof g_json - g_pos, fmt, ap); if (n > 0) g_pos += (size_t)n; }
    va_end(ap);
}
static void jlist(const short *a, int n) { jp("["); for (int i = 0; i < n; i++) jp(i ? ",%d" : "%d", a[i]); jp("]"); }

EXPORT("web_alloc") int *web_alloc(int n) { return (int *)malloc(sizeof(int) * (size_t)(n > 0 ? n : 1)); }
EXPORT("web_free")  void web_free(void *p) { free(p); }

EXPORT("web_run")
const char *web_run(int floors, int cap, int batches, int n, const int *org, const int *dst) {
    static Scenario sc; g_pos = 0;
    if (floors < 2 || floors > MAX_FLOORS || cap < 1 || cap > MAX_CAP || n < 1 || n > MAX_PEOPLE || batches < 1 || batches > 500) {
        jp("{\"ok\":0,\"error\":\"Invalid sizes (floors 2-%d, capacity 1-%d, people 1-%d, batches 1-500)\"}", MAX_FLOORS, MAX_CAP, MAX_PEOPLE);
        return g_json;
    }
    sc.floors = floors; sc.cap = cap; sc.n = n;
    for (int i = 0; i < n; i++) {
        sc.org[i] = org[i]; sc.dst[i] = dst[i];
        if (org[i] < 0 || org[i] >= floors || dst[i] < 0 || dst[i] >= floors || org[i] == dst[i]) {
            jp("{\"ok\":0,\"error\":\"Passenger %d has an invalid origin/destination\"}", i + 1);
            return g_json;
        }
    }
    solve_all(&sc, batches);
    jp("{\"ok\":1,\"floors\":%d,\"cap\":%d,\"n\":%d,\"batches\":%d,", floors, cap, n, batches);
    jp("\"k\":{\"secFloor\":%.1f,\"secStop\":%.1f,\"rsFloor\":%.2f,\"cwBal\":%.2f,\"cwSlope\":%.2f,\"surge\":%.2f,"
       "\"wFull\":%.0f,\"wSmart\":%.0f,\"wEco\":%.0f,\"wLights\":%.0f,\"wFan\":%.0f,\"wDisp\":%.0f,\"wCtrl\":%.0f,"
       "\"motorW\":%.0f,\"graceSmart\":%.0f,\"graceEco\":%.0f},",
       SEC_PER_FLOOR, SEC_PER_STOP, RS_PER_FLOOR, CW_BALANCE, CW_SLOPE, SURGE_RS,
       W_FULL, W_SMART, W_ECO, W_LIGHTS, W_FAN, W_DISPLAY, W_CTRL, MOTOR_WATTS, GRACE_SMART_S, GRACE_ECO_S);
    jp("\"modes\":[");
    for (int m = 0; m < 4; m++) {
        Result *r = &g_res[m]; const State *s = &r->fin;
        jp(m ? ",{" : "{");
        jp("\"key\":\"%s\",\"name\":\"%s\",\"fallback\":%d,\"idleText\":\"%s\",", r->key, r->name, r->fallback, r->idleText);
        jp("\"avgT\":%.3f,\"maxT\":%.3f,\"avgWait\":%.3f,\"runT\":%.3f,\"total\":%.4f,", r->avgT, r->maxT, r->avgWait, r->runT, r->total);
        jp("\"base\":%.4f,\"cw\":%.4f,\"surge\":%.4f,\"standby\":%.4f,", s->base, s->cw, s->surge, r->standbyRun);
        jp("\"stops\":%d,\"starts\":%d,\"hops1\":%d,\"floorsMoved\":%d,\"hard\":%d,\"assist\":%d,\"avgLoad\":%.2f,",
           s->stops, s->starts, s->hops1, s->floorsMoved, s->hard, s->assist, r->avgLoadPct);
        jp("\"idleW\":%.0f,\"graceS\":%.0f,\"dayRun\":%.3f,\"dayIdle\":%.3f,\"dayTotal\":%.3f,\"month\":%.2f,\"monthStandby\":%.2f,\"share\":%.2f,",
           r->idleW, r->graceS, r->dayRun, r->dayIdle, r->dayTotal, r->month, r->monthStandby, r->standbyShare);
        jp("\"seq\":[");
        for (int k = 0; k < r->tr.n; k++) {
            const StopRec *q = &r->tr.s[k];
            jp(k ? ",{" : "{");
            jp("\"f\":%d,\"from\":%d,\"dist\":%d,\"mv\":%.3f,\"at\":%.1f,\"dep\":%.1f,\"load\":%d,\"out\":", q->floor, q->from, q->dist, q->moveRs, q->arrive, q->depart, q->loadAfter);
            jlist(q->out, q->nOut); jp(",\"in\":"); jlist(q->in, q->nIn); jp("}");
        }
        jp("],\"ptime\":[");
        for (int i = 0; i < n; i++) jp(i ? ",%.1f" : "%.1f", r->tr.tDone[i]);
        jp("]}");
    }
    jp("]}");
    return g_json;
}
#endif /* WEB_API */

/* ================================================================ TERMINAL */
#ifndef WEB_API
static int use_color = 0;
#define C(code) (use_color ? code : "")
#define C_RST  C("\033[0m")
#define C_BOLD C("\033[1m")
#define C_DIM  C("\033[2m")
#define C_RED  C("\033[31m")
#define C_GRN  C("\033[32m")
#define C_YEL  C("\033[33m")
#define C_BLU  C("\033[34m")
#define C_MAG  C("\033[35m")
#define C_CYN  C("\033[36m")

static const char *FN(int f) { static char b[8][8]; static int k; char *p = b[k++ & 7]; if (!f) strcpy(p, "G"); else snprintf(p, 8, "%d", f); return p; }
static const char *TM(double sec) { static char b[8][16]; static int k; char *p = b[k++ & 7]; int s = (int)(sec + 0.5); snprintf(p, 16, "%d:%02d", s / 60, s % 60); return p; }
static const char *DUR(double sec) {
    static char b[8][24]; static int k; char *p = b[k++ & 7]; int s = (int)(sec + 0.5);
    if (s >= 60) snprintf(p, 24, "%dm %02ds", s / 60, s % 60); else snprintf(p, 24, "%ds", s);
    return p;
}
static void bar(char ch, int n) { for (int i = 0; i < n; i++) putchar(ch); putchar('\n'); }
static void head(const char *t) { printf("\n%s%s%s\n", C_BOLD, t, C_RST); bar('=', 100); }

static void print_assumptions(void) {
    head("SIMULATION ASSUMPTIONS  (all constants are #defines at the top of elevator.c)");
    printf("  Timing        : %.0f s per floor travelled, %.0f s per stop (door open + boarding + door close)\n", SEC_PER_FLOOR, SEC_PER_STOP);
    printf("  Electricity   : " RS "%.2f per floor when the car is balanced against the counterweight\n", RS_PER_FLOOR);
    printf("  Counterweight : balanced at %.0f%% load.  w = direction x (load%% - %.0f%%);  cost/floor = " RS "%.2f x (1 + %.1f x max(0,w))\n",
           CW_BALANCE * 100, CW_BALANCE * 100, RS_PER_FLOOR, CW_SLOPE);
    printf("                  => EMPTY car going DOWN costs " RS "%.2f/floor, FULL car going UP costs " RS "%.2f/floor,\n",
           RS_PER_FLOOR * (1 + CW_SLOPE * CW_BALANCE), RS_PER_FLOOR * (1 + CW_SLOPE * (1 - CW_BALANCE)));
    printf("                     a half-full car (either way) or a heavy car going down / light car going up = " RS "%.2f/floor (no regeneration)\n",
           RS_PER_FLOOR);
    printf("  Startup surge : +" RS "%.2f every time the motor starts from rest (so 1-floor hops are poor value)\n", SURGE_RS);
    printf("  Standby power : lights %.0f W + fan %.0f W + display %.0f W + controller/drive %.0f W = %.0f W (always on in STANDARD)\n",
           W_LIGHTS, W_FAN, W_DISPLAY, W_CTRL, W_FULL);
    printf("                  scaled so the %.0f kW moving motor = " RS "%.2f/s  ->  full standby = " RS "%.4f/s (" RS "%.0f/day)\n",
           MOTOR_WATTS / 1000, RS_PER_FLOOR / SEC_PER_FLOOR, W_FULL * RS_PER_WATT_SEC, W_FULL * RS_PER_WATT_SEC * DAY_SECONDS);
    printf("  Idle policy   : STANDARD & TIME-EFFICIENT keep everything on 24x7 (%.0f W)\n", W_FULL);
    printf("                  MONEY-SAVING  -> after %.0f s idle: lights+fan off, dim display, controller sleep (%.0f W)\n", GRACE_ECO_S, W_ECO);
    printf("                  BALANCED      -> after %.0f s idle: lights+fan off, display+controller awake (%.0f W)\n", GRACE_SMART_S, W_SMART);
    printf("  Scenario      : everyone presses the button at t = 0, car starts at Ground (G), every ride is one \"rush batch\".\n");
    printf("                  A passenger's time = moment the car reaches their floor.  Smart modes use destination dispatch.\n");
    printf("                  (Eco wake-up delay of ~2 s and door-motor energy are ignored.)\n");
}

static void print_ids(const char *label, const short *a, int n) {
    printf("      %s", label);
    if (!n) { printf("%s-%s\n", C_DIM, C_RST); return; }
    for (int i = 0; i < n; i++) printf("P%d%s", a[i] + 1, i + 1 < n ? " " : "");
    printf("\n");
}

static void print_mode(const Scenario *sc, int m) {
    const Result *r = &g_res[m]; const State *s = &r->fin;
    static const char *col[4];
    col[0] = C_YEL; col[1] = C_GRN; col[2] = C_CYN; col[3] = C_MAG;
    static const char *desc[4] = {
        "classic collective control - sweeps up, then down, stops for anyone going your way",
        "minimise total passenger time, electricity ignored (destination dispatch + planner)",
        "minimise electricity, time ignored (counterweight + startup-surge + standby aware)",
        "minimise  time/time_std + money/money_std  (best compromise)" };
    char title[160]; snprintf(title, sizeof title, "MODE %d: %s", m + 1, r->name);
    printf("\n%s%s%s%s  - %s%s\n", col[m], C_BOLD, title, C_RST, C_DIM, desc[m]); printf("%s", C_RST);
    bar('-', 100);
    if (r->fallback && m > 0) printf("  %s(planner found nothing better than the standard route for this objective, so it kept it)%s\n", C_DIM, C_RST);
    printf("  Route: G");
    int last = 0;
    for (int k = 0; k < r->tr.n; k++) { int f = r->tr.s[k].floor; if (f != last) { printf(" > %s", FN(f)); last = f; } }
    printf("\n\n");
    for (int k = 0; k < r->tr.n; k++) {
        const StopRec *q = &r->tr.s[k];
        printf("  #%-3d Floor %-3s arrive %-6s", k + 1, FN(q->floor), TM(q->arrive));
        if (q->from < 0) printf(" (start)");
        else printf(" (%s %d fl from %s, " RS "%.2f)", q->floor > q->from ? "UP" : "DOWN", q->dist, FN(q->from), q->moveRs);
        printf("\n");
        print_ids("out : ", q->out, q->nOut);
        print_ids("in  : ", q->in, q->nIn);
        printf("      load after stop: %d/%d   leaves at %s\n", q->loadAfter, sc->cap, TM(q->depart));
    }
    printf("\n  %sTotals%s  avg time/person %s%s%s | slowest %s | last stop closes at %s | %d stops, %d motor starts\n",
           C_BOLD, C_RST, C_BOLD, DUR(r->avgT), C_RST, DUR(r->maxT), DUR(r->runT), s->stops, s->starts);
    printf("          electricity " RS "%.2f = travel %.2f + counterweight %+.2f + startup surge %.2f + cabin standby %.2f\n",
           r->total, s->base, s->cw, s->surge, r->standbyRun);
}

static const char *money_phrase(double d, double ref) {          /* d = std - mode (+ = saved) */
    static char b[8][80]; static int k; char *p = b[k++ & 7];
    double pc = ref > 0 ? 100.0 * (d < 0 ? -d : d) / ref : 0;
    if (d >= 0) snprintf(p, 80, "SAVES " RS "%.2f per batch (%.1f%% less)", d, pc);
    else        snprintf(p, 80, "uses " RS "%.2f MORE per batch (%.1f%% more)", -d, pc);
    return p;
}
static const char *time_phrase(double d, double ref) {           /* d = std - mode (+ = saved) */
    static char b[8][80]; static int k; char *p = b[k++ & 7];
    double pc = ref > 0 ? 100.0 * (d < 0 ? -d : d) / ref : 0;
    if (d >= 0) snprintf(p, 80, "SAVES %s per person on average (%.1f%% faster)", DUR(d), pc);
    else        snprintf(p, 80, "takes %s EXTRA per person on average (%.1f%% slower)", DUR(-d), pc);
    return p;
}

static void print_summary(const Scenario *sc, int batches, int showPeople) {
    const Result *S = &g_res[0];
    head("COMPARISON  (one rush batch, same passengers in every mode)");
    printf("  %-34s", "");
    for (int m = 0; m < 4; m++) printf("%15s", g_res[m].name);
    printf("\n");
#define ROW_S(lbl, expr) do { printf("  %-34s", lbl); for (int m = 0; m < 4; m++) { const Result *r = &g_res[m]; (void)r; printf("%15s", expr); } printf("\n"); } while (0)
#define ROW_F(lbl, fmt, expr) do { char tmp[32]; printf("  %-34s", lbl); for (int m = 0; m < 4; m++) { const Result *r = &g_res[m]; snprintf(tmp, sizeof tmp, fmt, expr); printf("%15s", tmp); } printf("\n"); } while (0)
    ROW_S("Avg time to reach desired floor", DUR(r->avgT));
    ROW_S("Avg waiting time before boarding", DUR(r->avgWait));
    ROW_S("Slowest passenger", DUR(r->maxT));
    ROW_S("Total run time (doors closed)", DUR(r->runT));
    ROW_F("Stops", "%d", r->fin.stops);
    ROW_F("Electricity: travel", RS "%.2f", r->fin.base);
    ROW_F("Electricity: counterweight effect", RS "%+.2f", r->fin.cw);
    ROW_F("Electricity: startup surges", RS "%.2f", r->fin.surge);
    ROW_F("Electricity: cabin standby (run)", RS "%.2f", r->standbyRun);
    ROW_F("TOTAL electricity per batch", RS "%.2f", r->total);
    printf("\n");

    head("RESULT vs STANDARD");
    const Result *T = &g_res[1], *M = &g_res[2], *B = &g_res[3];
    printf("  %sTIME-EFFICIENT%s : %s\n", C_GRN, C_RST, time_phrase(S->avgT - T->avgT, S->avgT));
    printf("                    %s %s\n", S->total >= T->total ? "and also" : "but", money_phrase(S->total - T->total, S->total));
    printf("  %sMONEY-SAVING%s   : %s\n", C_CYN, C_RST, money_phrase(S->total - M->total, S->total));
    printf("                    %s %s\n", S->avgT >= M->avgT ? "and also" : "but", time_phrase(S->avgT - M->avgT, S->avgT));
    printf("  %sBALANCED%s       : %s\n", C_MAG, C_RST, money_phrase(S->total - B->total, S->total));
    printf("                    %s %s\n", S->avgT >= B->avgT ? "and also" : "but", time_phrase(S->avgT - B->avgT, S->avgT));
    printf("\n  The trade-off itself (smart modes against each other, per batch):\n");
    printf("    MONEY-SAVING vs TIME-EFFICIENT : " RS "%.2f cheaper, but each person waits %s longer on average\n",
           T->total - M->total, DUR(M->avgT - T->avgT));
    printf("    BALANCED     vs TIME-EFFICIENT : " RS "%.2f cheaper, only %s longer per person\n",
           T->total - B->total, DUR(B->avgT - T->avgT));
    printf("    BALANCED     vs MONEY-SAVING   : " RS "%.2f dearer, but %s faster per person\n",
           B->total - M->total, DUR(M->avgT - B->avgT));
    printf("  (STANDARD is a plain sweep that stops at every same-direction caller, so a good planner can beat it on\n");
    printf("   BOTH axes; the real trade-off is between the three smart modes.)\n");

    head("THE THREE POWER EFFECTS  (measured on this batch)");
    printf("  %-34s", "");
    for (int m = 0; m < 4; m++) printf("%15s", g_res[m].name);
    printf("\n");
    printf("  %s1) Counterweight%s\n", C_BOLD, C_RST);
    ROW_F("  avg load while moving", "%.0f%%", r->avgLoadPct);
    ROW_F("  floors fought against imbalance", "%d", r->fin.hard);
    ROW_F("  floors helped by imbalance", "%d", r->fin.assist);
    ROW_F("  net counterweight cost", RS "%+.2f", r->fin.cw);
    printf("  %s2) Startup surge%s\n", C_BOLD, C_RST);
    ROW_F("  motor starts", "%d", r->fin.starts);
    ROW_F("  one-floor hops", "%d", r->fin.hops1);
    ROW_F("  surge cost", RS "%.2f", r->fin.surge);
    printf("  %s3) Standby / idle%s   (%d identical rush batches per day, rest of the 24 h idle)\n", C_BOLD, C_RST, batches);
    ROW_F("  idle draw after grace period", "%.0f W", r->idleW);
    ROW_F("  standby cost per day", RS "%.0f", batches * r->standbyRun + r->dayIdle);
    ROW_F("  total bill per day", RS "%.0f", r->dayTotal);
    ROW_F("  total bill per 30-day month", RS "%.0f", r->month);
    ROW_F("  standby share of the bill", "%.0f%%", r->standbyShare);
    printf("  Monthly saving vs standard: time-efficient %s%+.0f%s, money-saving %s%+.0f%s, balanced %s%+.0f%s (%s)\n",
           C_GRN, S->month - T->month, C_RST, C_CYN, S->month - M->month, C_RST, C_MAG, S->month - B->month, C_RST, "positive = saved");

    head("HOW EACH MODE OPTIMISES THEM");
    printf("  STANDARD        ignores all three effects: fixed up/down sweeps, a stop for every same-direction caller, full standby 24x7.\n");
    printf("  TIME-EFFICIENT  objective = passenger seconds only. It will zig-zag (more floors, more counterweight penalty,\n");
    printf("                  more starts) if that gets people out sooner, and keeps the cabin awake so nobody waits for it.\n");
    printf("  MONEY-SAVING    objective = Rs only. Every candidate route is priced with the counterweight formula, the startup\n");
    printf("                  surge and the standby clock, so it picks the fewest floors/starts and the cheapest loads;\n");
    printf("                  after %.0f s idle it drops to deep-eco standby (%.0f W instead of %.0f W).\n", GRACE_ECO_S, W_ECO, W_FULL);
    printf("  BALANCED        picks the knee between the two: minimises (time given up)/(time range) + (money given up)/(money range)\n");
    printf("                  and uses a gentle idle policy (lights+fan off after %.0f s, panel awake, %.0f W).\n", GRACE_SMART_S, W_SMART);

    if (showPeople) {
        head("PER-PASSENGER TIME TO REACH DESTINATION");
        printf("  %-5s %-12s", "who", "trip");
        for (int m = 0; m < 4; m++) printf("%15s", g_res[m].name);
        printf("\n");
        for (int i = 0; i < sc->n; i++) {
            char trip[24]; snprintf(trip, sizeof trip, "%s -> %s", FN(sc->org[i]), FN(sc->dst[i]));
            printf("  P%-4d %-12s", i + 1, trip);
            for (int m = 0; m < 4; m++) printf("%15s", TM(g_res[m].tr.tDone[i]));
            printf("\n");
        }
    }
    printf("\n");
}

/* ------------------------------------------------------------------ input */
static int read_line(char *b, int n) { if (!fgets(b, n, stdin)) return 0; b[strcspn(b, "\r\n")] = 0; return 1; }
static int ask_int(const char *prompt, int lo, int hi, int def) {
    char b[128];
    for (;;) {
        printf("%s", prompt); if (def >= 0) printf(" [%d]", def); printf(": "); fflush(stdout);
        if (!read_line(b, sizeof b)) { if (def >= 0) return def; fprintf(stderr, "\nInput ended.\n"); exit(1); }
        char *p = b; while (isspace((unsigned char)*p)) p++;
        if (!*p && def >= 0) return def;
        char *e; long v = strtol(p, &e, 10); while (isspace((unsigned char)*e)) e++;
        if (e == p || *e || v < lo || v > hi) { printf("  Please enter a whole number from %d to %d.\n", lo, hi); continue; }
        return (int)v;
    }
}
static uint64_t rng = 42;
static int rnd_range(int lo, int hi) { rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17; return lo + (int)((rng >> 11) % (uint64_t)(hi - lo + 1)); }

static void print_waiting(const Scenario *sc) {
    head("PASSENGERS");
    for (int f = sc->floors - 1; f >= 0; f--) {
        int any = 0;
        for (int i = 0; i < sc->n; i++) if (sc->org[i] == f) { if (!any) printf("  Floor %-3s:", FN(f)); any = 1; printf(" P%d(%s%s)", i + 1, sc->dst[i] > f ? "^" : "v", FN(sc->dst[i])); }
        if (any) printf("\n");
    }
    printf("  (^ = going up, v = going down, number = destination floor)\n");
}

static void build_and_run(Scenario *sc, int batches, int showPeople) {
    print_waiting(sc);
    printf("\n%sPlanning routes for 4 modes...%s\n", C_DIM, C_RST); fflush(stdout);
    solve_all(sc, batches);
    for (int m = 0; m < 4; m++) print_mode(sc, m);
    print_summary(sc, batches, showPeople);
}

int main(int argc, char **argv) {
    use_color = ISATTY(stdout) && !getenv("NO_COLOR");
    int demo = 0, showPeople = 0; uint64_t seed = 42;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--demo")) { demo = 1; if (i + 1 < argc && isdigit((unsigned char)argv[i + 1][0])) seed = (uint64_t)atoll(argv[++i]); }
        else if (!strcmp(argv[i], "--people")) showPeople = 1;
        else if (!strcmp(argv[i], "--help") || !strcmp(argv[i], "-h")) { printf("usage: %s [--demo [seed]] [--people]\n", argv[0]); return 0; }
    }
    static Scenario sc;
    printf("%s", C_BOLD);
    printf("\n  +---------------------------------------------------------------+\n");
    printf("  |            SMART ELEVATOR SIMULATOR  (C, terminal)            |\n");
    printf("  |  Standard  |  Time-efficient  |  Money-saving  |  Balanced    |\n");
    printf("  +---------------------------------------------------------------+\n%s\n", C_RST);

    int up[MAX_FLOORS] = {0}, down[MAX_FLOORS] = {0}, batches = 6;
    if (demo) {
        rng = seed; sc.floors = 10; sc.cap = 8;
        for (int f = 0; f < sc.floors; f++) {
            up[f] = f < sc.floors - 1 ? (f == 0 ? rnd_range(4, 8) : rnd_range(0, 2)) : 0;
            down[f] = f > 0 ? rnd_range(0, 3) : 0;
        }
        printf("  Demo scenario (seed %llu): 10 floors, capacity 8.\n", (unsigned long long)seed);
    } else {
        sc.floors = ask_int("Total floors incl. ground (floor 0 = G, top = N-1)", 2, MAX_FLOORS, -1);
        print_assumptions();
        printf("\n");
        int total = 0;
        for (int f = 0; f < sc.floors; f++) {
            for (;;) {
                char pr[96];
                if (f < sc.floors - 1) { snprintf(pr, sizeof pr, "Floor %-2s - how many people want to go UP", FN(f)); up[f] = ask_int(pr, 0, MAX_PEOPLE, 0); } else up[f] = 0;
                if (f > 0)             { snprintf(pr, sizeof pr, "Floor %-2s - how many people want to go DOWN", FN(f)); down[f] = ask_int(pr, 0, MAX_PEOPLE, 0); } else down[f] = 0;
                if (total + up[f] + down[f] <= MAX_PEOPLE) break;
                printf("  Max %d people in total - please re-enter this floor.\n", MAX_PEOPLE);
            }
            total += up[f] + down[f];
        }
        if (!total) { printf("Nobody is waiting - nothing to simulate.\n"); return 0; }
        sc.cap = ask_int("Max people the lift can carry", 1, MAX_CAP, -1);
    }
    sc.n = 0;
    for (int f = 0; f < sc.floors; f++) {
        for (int k = 0; k < up[f] + down[f]; k++) { sc.org[sc.n] = f; sc.dst[sc.n] = k < up[f] ? 1 : -1; sc.n++; }
    }
    if (!sc.n) { printf("Nobody is waiting.\n"); return 0; }
    int manual = 0;
    if (!demo) {
        printf("\nDestinations: the simulator needs each person's exact floor.\n");
        manual = ask_int("  1 = type each destination, 2 = generate randomly", 1, 2, 2) == 1;
        if (!manual) rng = (uint64_t)ask_int("  Random seed", 1, 1000000, 42);
        batches = ask_int("How many rush batches like this per day (for monthly bill)", 1, 200, 6);
    }
    for (int i = 0; i < sc.n; i++) {
        int f = sc.org[i], goUp = sc.dst[i] > 0;
        int lo = goUp ? f + 1 : 0, hi = goUp ? sc.floors - 1 : f - 1;
        if (manual) {
            char pr[96]; snprintf(pr, sizeof pr, "  P%d on floor %s going %s - destination floor (%d-%d)", i + 1, FN(f), goUp ? "UP" : "DOWN", lo, hi);
            sc.dst[i] = ask_int(pr, lo, hi, -1);
        } else sc.dst[i] = rnd_range(lo, hi);
    }
    if (demo) print_assumptions();
    build_and_run(&sc, batches, showPeople);
    return 0;
}
#endif /* !WEB_API */
