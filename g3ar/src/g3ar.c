/*
 * g3ar: draw AR gates over the live DJI feed on graphics plane 6 (between the video and DJI's UI).
 *
 *   g3ar [seconds] [f_px_per_rad] [delay_ms]     run (g3ar.sh does the DJI service handling)
 *   g3ar cmd drop [metres_ahead]                  drop a gate ahead of the drone (default 15 m)
 *   g3ar cmd clear                                remove every gate
 *
 * Telemetry arrives from g3arhook.so (inside dji_glasses) on the abstract socket "\0g3ar":
 *   04/05 gimbal quaternion, body-to-NED, w x y z floats at payload +24 (10 Hz): the camera's real
 *         pointing (its pitch is the gimbal's, its roll follows the body), yaw with an arbitrary zero
 *   03/43 FC OSD general (10 Hz): lon, lat (double, rad), height (int16, 0.1 m above take-off),
 *         vgx vgy vgz (int16, 0.1 m/s), pitch roll yaw (int16, 0.1 deg, yaw = compass heading)
 * World frame: NED metres from the first GPS fix. Attitude = gimbal quaternion turned by a yaw offset
 * that is pulled slowly (YAW_TAU) towards the FC compass, so motion is smooth and gates stay on north.
 * The compass is unreliable near the ground (it swung 20 deg on the 2026-12-04 flight after landing):
 * before the first time airborne (AIR_M) the offset follows it so there is a reference; after that
 * it only learns while airborne and is held on the ground.
 * Horizontal position: the GPS fixes are blended with the FC velocity (POS_TAU), which takes out the
 * metre-scale jitter. The velocity axes (vgx/vgy = north/east) are checked against the GPS track while
 * moving; if they disagree, raw GPS is used. G3AR_POSFILTER=0 turns it off.
 * Everything is drawn delay_ms in the past, interpolated between the 10 Hz samples.
 * Camera: equidistant fisheye r = f * theta (814 px/rad held through Rob's pinning test).
 *
 * Gates: 4 m squares, saved as lat lon height heading lines in course.txt (G3AR_COURSE), so they
 * survive a restart. Logs give metres only, never coordinates. No gate top above 61 m (200 ft).
 * Indicators top-left: red = no gimbal data for 1 s, orange = no GPS position for 1.5 s.
 * G3AR_BENCH=1 (indoors, no GPS): the drone stands at a made-up origin (real height and attitude), and
 * gates go to bench_course.txt, never to the real course.
 * G3AR_AUTODROP=<m>: drop one gate that far ahead 5 s into the run, so the USB cable can be pulled.
 * FPV Remote 3 start/stop, short press (under 0.8 s): drop a gate right where the drone is (06/05 byte 12, read from
 * what dji_glasses receives; the RC-to-drone path is not touched).
 * Safety: never touches display port 7 and never stops a DJI service.
 */
#include <errno.h>
#include <math.h>
#include <signal.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#include "../../g3view/src/g3hal.h"

#define W 1920
#define H 1080
#define NBUF 3
#define NS 16            /* sample rings */
#define MAXG 32          /* gates */
#define GATE_HALF 2.0f   /* 4 m square */
#define MAX_TOP_M 61.0f  /* 200 ft */
#define YAW_TAU 5.0      /* s, compass pull on the gimbal yaw */
#define AIR_M 2.0f       /* m above take-off: airborne, the compass is trusted */
#define POS_TAU 2.0      /* s, GPS pull on the velocity-integrated position */
#define EARTH_R 6371000.0

static volatile sig_atomic_t g_stop;
static void on_signal(int s) { (void)s; g_stop = 1; }

static double now_s(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec + t.tv_nsec / 1e9;
}
static float wrapf(float a) { /* to -pi..pi */
    while (a > (float)M_PI) a -= 2 * (float)M_PI;
    while (a < -(float)M_PI) a += 2 * (float)M_PI;
    return a;
}

/* ---------------- sockets ---------------- */
static int bind_abstract(const char *name) {
    int s = socket(AF_UNIX, SOCK_DGRAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
    struct sockaddr_un a;
    memset(&a, 0, sizeof(a));
    a.sun_family = AF_UNIX;
    size_t n = strlen(name);
    memcpy(a.sun_path + 1, name, n);
    if (s < 0 || bind(s, (struct sockaddr *)&a, offsetof(struct sockaddr_un, sun_path) + 1 + n)) {
        fprintf(stderr, "bind @%s: %s\n", name, strerror(errno));
        return -1;
    }
    return s;
}

static int send_cmd(int argc, char **argv) {
    char msg[128] = "";
    for (int i = 2; i < argc; i++) {
        strncat(msg, argv[i], sizeof(msg) - strlen(msg) - 2);
        if (i + 1 < argc) strcat(msg, " ");
    }
    int s = socket(AF_UNIX, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    struct sockaddr_un a;
    memset(&a, 0, sizeof(a));
    a.sun_family = AF_UNIX;
    memcpy(a.sun_path, "\0g3arcmd", 8);
    if (sendto(s, msg, strlen(msg), 0, (struct sockaddr *)&a, offsetof(struct sockaddr_un, sun_path) + 8) < 0) {
        printf("g3ar is not running (%s)\n", strerror(errno));
        return 1;
    }
    printf("sent: %s\n", msg);
    return 0;
}

/* ---------------- telemetry ---------------- */
typedef struct { double t; float q[4]; } qsample;
typedef struct { double t, lat, lon; float h, vn, ve, vd, hdg, pitch, n, e; } fsample; /* n e: filtered NE */
static qsample g_qs[NS];
static fsample g_fs[NS];
static int g_qn, g_qhead, g_fn, g_fhead;
static int g_fc_n, g_gim_n;
static int g_have_origin;
static int g_bench; /* G3AR_BENCH=1: no GPS needed, own course file */
static int g_btn_down, g_btn_drop; /* RC start/stop: held now / a short press is waiting */
static double g_btn_t;
static double g_lat0, g_lon0, g_coslat0;
static int g_have_off;
static float g_yaw_off; /* world yaw = gimbal yaw + offset */
static int g_been_air;      /* airborne at least once this run */
static int g_posfilter = 1; /* velocity blend on; off by env or a failed axis check */
static int g_vchk_n;        /* FC velocity vs GPS track: moving samples, sum of cosines */
static float g_vchk_sum;

static void quat_mat(const float q[4], float R[3][3]) {
    float w = q[0], x = q[1], y = q[2], z = q[3];
    R[0][0] = 1 - 2 * (y * y + z * z); R[0][1] = 2 * (x * y - w * z);     R[0][2] = 2 * (x * z + w * y);
    R[1][0] = 2 * (x * y + w * z);     R[1][1] = 1 - 2 * (x * x + z * z); R[1][2] = 2 * (y * z - w * x);
    R[2][0] = 2 * (x * z - w * y);     R[2][1] = 2 * (y * z + w * x);     R[2][2] = 1 - 2 * (x * x + y * y);
}
static float quat_yaw(const float q[4]) {
    return atan2f(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] * q[2] + q[3] * q[3]));
}

static void ned(double lat, double lon, float h, float p[3]) {
    p[0] = (float)((lat - g_lat0) * EARTH_R);
    p[1] = (float)((lon - g_lon0) * EARTH_R * g_coslat0);
    p[2] = -h;
}
static void ned_to_ll(const float p[3], double *lat, double *lon) {
    *lat = g_lat0 + p[0] / EARTH_R;
    *lon = g_lon0 + p[1] / (EARTH_R * g_coslat0);
}

static void tele_poll(int s) {
    uint8_t b[512];
    ssize_t n;
    while ((n = recv(s, b, sizeof(b), MSG_DONTWAIT)) > 0) {
        if (n < 24) continue;
        uint16_t id = b[16] | b[17] << 8, set = b[18] | b[19] << 8;
        uint32_t len;
        memcpy(&len, b + 20, 4);
        const uint8_t *p = b + 24;
        double t = now_s();
        if (set == 4 && id == 5 && len >= 40 && n >= 24 + 40) {
            float q[4];
            memcpy(q, p + 24, 16);
            float m = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
            if (m < 0.9f || m > 1.1f) continue;
            g_qhead = (g_qhead + 1) % NS;
            g_qs[g_qhead].t = t;
            for (int i = 0; i < 4; i++) g_qs[g_qhead].q[i] = q[i] / m;
            if (g_qn < NS) g_qn++;
            g_gim_n++;
        } else if (set == 6 && id == 5 && len >= 13 && n >= 24 + 13) {
            /* FPV Remote 3: byte 12 bit 7 while start/stop is held; a short press drops a gate */
            int down = (p[12] & 0x80) != 0;
            if (down && !g_btn_down) g_btn_t = t;
            if (!down && g_btn_down && t - g_btn_t < 0.8) g_btn_drop = 1;
            g_btn_down = down;
        } else if (set == 3 && id == 0x43 && len >= 30 && n >= 24 + 30) {
            double lon, lat;
            int16_t v[7];
            memcpy(&lon, p, 8);
            memcpy(&lat, p + 8, 8);
            memcpy(v, p + 16, 14);
            g_fc_n++;
            float hdg = v[6] / 10.0f * (float)M_PI / 180, pitch = v[4] / 10.0f;
            /* compass pull on the gimbal yaw (skip near-vertical attitudes, where yaw is meaningless) */
            float hnow = v[0] / 10.0f;
            if (hnow > AIR_M) g_been_air = 1;
            if (g_qn && fabsf(pitch) < 60 && (!g_been_air || hnow > AIR_M)) {
                float meas = wrapf(hdg - quat_yaw(g_qs[g_qhead].q));
                if (!g_have_off) g_yaw_off = meas, g_have_off = 1;
                else g_yaw_off = wrapf(g_yaw_off + (float)(1 - exp(-0.1 / YAW_TAU)) * wrapf(meas - g_yaw_off));
            }
            if (g_bench) lat = lon = 0; /* bench: always stand at a made-up origin, fix or not */
            else if (fabs(lat) < 1e-6 && fabs(lon) < 1e-6) continue; /* no GPS fix */
            if (!g_have_origin) g_lat0 = lat, g_lon0 = lon, g_coslat0 = cos(lat), g_have_origin = 1;
            g_fhead = (g_fhead + 1) % NS;
            fsample *f = &g_fs[g_fhead];
            f->t = t, f->lat = lat, f->lon = lon, f->h = v[0] / 10.0f;
            f->vn = v[1] / 10.0f, f->ve = v[2] / 10.0f, f->vd = v[3] / 10.0f;
            f->hdg = hdg, f->pitch = pitch;
            float gp[3];
            ned(lat, lon, f->h, gp);
            const fsample *pr = &g_fs[(g_fhead - 1 + NS) % NS];
            float dt = g_fn ? (float)(t - pr->t) : 0;
            if (!g_fn || dt <= 0 || dt > 1.0f) {
                f->n = gp[0], f->e = gp[1]; /* first fix or a gap: start on GPS */
            } else {
                /* check the velocity axes against the GPS track over ~1 s while moving */
                const fsample *old = &g_fs[(g_fhead - 10 + NS) % NS];
                if (g_fn >= 11 && t - old->t > 0.8 && t - old->t < 1.3 && g_vchk_n < 30) {
                    float on[3];
                    ned(old->lat, old->lon, old->h, on);
                    float gn = (gp[0] - on[0]) / (float)(t - old->t), ge = (gp[1] - on[1]) / (float)(t - old->t);
                    float gs = sqrtf(gn * gn + ge * ge), fs = sqrtf(f->vn * f->vn + f->ve * f->ve);
                    if (gs > 2 && fs > 2) {
                        g_vchk_sum += (gn * f->vn + ge * f->ve) / (gs * fs);
                        if (++g_vchk_n == 30) {
                            float m = g_vchk_sum / g_vchk_n;
                            printf("velocity check: mean cos %.2f over %d moving samples: %s\n", m, g_vchk_n,
                                   m > 0.7f ? "FC velocity is north/east, blend stays on" : "axes disagree, raw GPS from now");
                            if (m <= 0.7f) g_posfilter = 0;
                        }
                    }
                }
                if (g_posfilter) {
                    float k = (float)(1 - exp(-dt / POS_TAU));
                    float pn = pr->n + 0.5f * (pr->vn + f->vn) * dt, pe = pr->e + 0.5f * (pr->ve + f->ve) * dt;
                    f->n = pn + k * (gp[0] - pn), f->e = pe + k * (gp[1] - pe);
                } else {
                    f->n = gp[0], f->e = gp[1];
                }
            }
            if (g_fn < NS) g_fn++;
        }
    }
}

/* attitude at time t: normalised lerp between the two samples around t (no extrapolation) */
static int attitude_at(double t, float q[4]) {
    if (!g_qn) return 0;
    const qsample *nw = &g_qs[g_qhead];
    if (t >= nw->t || g_qn == 1) { memcpy(q, nw->q, 16); return 1; }
    for (int k = 0; k < g_qn - 1; k++) {
        const qsample *b = &g_qs[(g_qhead - k + NS) % NS], *a = &g_qs[(g_qhead - k - 1 + NS) % NS];
        if (t >= a->t) {
            float u = (float)((t - a->t) / (b->t - a->t + 1e-9));
            float d = a->q[0] * b->q[0] + a->q[1] * b->q[1] + a->q[2] * b->q[2] + a->q[3] * b->q[3];
            float sgn = d < 0 ? -1.f : 1.f, m = 0;
            for (int i = 0; i < 4; i++) { q[i] = a->q[i] * (1 - u) + sgn * b->q[i] * u; m += q[i] * q[i]; }
            m = sqrtf(m);
            for (int i = 0; i < 4; i++) q[i] /= m;
            return 1;
        }
    }
    memcpy(q, g_qs[(g_qhead - g_qn + 1 + NS) % NS].q, 16);
    return 1;
}

/* NED position at time t: lerp between fixes; past the newest, run on its velocity for up to 0.2 s */
static int position_at(double t, float p[3]) {
    if (!g_fn) return 0;
    const fsample *nw = &g_fs[g_fhead];
    if (t >= nw->t || g_fn == 1) {
        float dt = (float)fmin(t - nw->t, 0.2);
        if (dt < 0) dt = 0;
        p[0] = nw->n, p[1] = nw->e, p[2] = -nw->h;
        p[0] += nw->vn * dt, p[1] += nw->ve * dt, p[2] += nw->vd * dt;
        return 1;
    }
    for (int k = 0; k < g_fn - 1; k++) {
        const fsample *b = &g_fs[(g_fhead - k + NS) % NS], *a = &g_fs[(g_fhead - k - 1 + NS) % NS];
        if (t >= a->t) {
            double u = (t - a->t) / (b->t - a->t + 1e-9);
            p[0] = a->n + (b->n - a->n) * (float)u, p[1] = a->e + (b->e - a->e) * (float)u;
            p[2] = -(a->h + (b->h - a->h) * (float)u);
            return 1;
        }
    }
    const fsample *o = &g_fs[(g_fhead - g_fn + 1 + NS) % NS];
    p[0] = o->n, p[1] = o->e, p[2] = -o->h;
    return 1;
}

/* ---------------- course ---------------- */
typedef struct { double lat, lon; float h, hdg; } gate_t;
static gate_t g_gates[MAXG];
static int g_ng;
static const char *g_course;

static void course_load(void) {
    FILE *f = fopen(g_course, "r");
    g_ng = 0;
    if (!f) return;
    char line[160];
    while (g_ng < MAXG && fgets(line, sizeof(line), f)) {
        gate_t g;
        if (line[0] == '#' || sscanf(line, "%lf %lf %f %f", &g.lat, &g.lon, &g.h, &g.hdg) != 4) continue;
        g.hdg *= (float)M_PI / 180;
        g_gates[g_ng++] = g;
    }
    fclose(f);
}

static void course_save(void) {
    FILE *f = fopen(g_course, "w");
    if (!f) { printf("cannot write %s\n", g_course); return; }
    fprintf(f, "# g3ar course: lat lon (rad) height_m (above take-off) heading_deg\n");
    for (int i = 0; i < g_ng; i++)
        fprintf(f, "%.10f %.10f %.1f %.1f\n", g_gates[i].lat, g_gates[i].lon, g_gates[i].h, g_gates[i].hdg * 180 / M_PI);
    fclose(f);
}

static float g_R[3][3]; /* body (camera) to world (NED), current frame */
static float g_pos[3];  /* drone NED, current frame */
static int g_pos_ok;

/* place a gate `ahead` metres in front of the camera, level, facing away; 1 on success */
static int drop_gate(float ahead, const char *who) {
    if (!g_pos_ok || !g_have_origin) { printf("%s drop: no GPS position yet, not dropped\n", who); return 0; }
    if (g_ng >= MAXG) { printf("%s drop: course full (%d)\n", who, MAXG); return 0; }
    float fn = g_R[0][0], fe = g_R[1][0], fl = sqrtf(fn * fn + fe * fe);
    if (fl < 0.2f) { printf("%s drop: camera points straight up or down, not dropped\n", who); return 0; }
    fn /= fl, fe /= fl;
    float h = -g_pos[2];
    if (h < GATE_HALF) h = GATE_HALF; /* never below the take-off level */
    if (h + GATE_HALF > MAX_TOP_M) { printf("%s drop: gate top would be over %.0f m, not dropped\n", who, MAX_TOP_M); return 0; }
    float c[3] = {g_pos[0] + ahead * fn, g_pos[1] + ahead * fe, -h};
    gate_t g;
    ned_to_ll(c, &g.lat, &g.lon);
    g.h = h;
    g.hdg = atan2f(fe, fn);
    g_gates[g_ng++] = g;
    course_save();
    printf("%s drop: gate %d, %.0f m ahead, centre %.1f m up, heading %.0f deg\n", who, g_ng, ahead, h,
           g.hdg * 180 / M_PI);
    return 1;
}

static void cmd_poll(int s) {
    char m[128];
    ssize_t n;
    while ((n = recv(s, m, sizeof(m) - 1, MSG_DONTWAIT)) > 0) {
        m[n] = 0;
        if (!strncmp(m, "clear", 5)) {
            g_ng = 0;
            course_save();
            printf("cmd clear: no gates\n");
        } else if (!strncmp(m, "drop", 4)) {
            drop_gate(m[4] ? (float)atof(m + 5) : 0, "cmd");
        } else {
            printf("cmd ?: %s\n", m);
        }
    }
}

/* ---------------- drawing ---------------- */
static uint32_t *g_px;
static float g_f = 814.f;

static void dot(int x, int y, int th, uint32_t c) {
    for (int j = -th / 2; j <= th / 2; j++) {
        int yy = y + j;
        if (yy < 0 || yy >= H) continue;
        for (int i = -th / 2; i <= th / 2; i++) {
            int xx = x + i;
            if (xx >= 0 && xx < W) g_px[yy * W + xx] = c;
        }
    }
}

static void line(int x0, int y0, int x1, int y1, int th, uint32_t c) {
    int dx = abs(x1 - x0), dy = -abs(y1 - y0), sx = x0 < x1 ? 1 : -1, sy = y0 < y1 ? 1 : -1, e = dx + dy;
    if (dx > 3 * W || -dy > 3 * H) return;
    for (;;) {
        dot(x0, y0, th, c);
        if (x0 == x1 && y0 == y1) break;
        int e2 = 2 * e;
        if (e2 >= dy) { e += dy; x0 += sx; }
        if (e2 <= dx) { e += dx; y0 += sy; }
    }
}

/* world vector (NED, from the camera) -> screen; 0 if outside the lens' 160 deg field */
static int project(const float vw[3], int *u, int *v) {
    float b[3];
    for (int i = 0; i < 3; i++) b[i] = g_R[0][i] * vw[0] + g_R[1][i] * vw[1] + g_R[2][i] * vw[2];
    float rr = sqrtf(b[1] * b[1] + b[2] * b[2]);
    float th = atan2f(rr, b[0]);
    if (th > 1.40f) return 0;
    float k = rr > 1e-6f ? g_f * th / rr : 0;
    *u = (int)lrintf(W / 2 + k * b[1]);
    *v = (int)lrintf(H / 2 + k * b[2]);
    return 1;
}

static void seg3(const float a[3], const float b[3], int th, uint32_t c) {
    int pu = 0, pv = 0, pok = 0;
    for (int i = 0; i <= 16; i++) {
        float t = i / 16.f, p[3] = {a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t};
        int u, v, ok = project(p, &u, &v);
        if (ok && pok) line(pu, pv, u, v, th, c);
        pu = u, pv = v, pok = ok;
    }
}

static float draw_scene(void) {
    int pu = 0, pv = 0, pok = 0;
    for (int d = 0; d <= 360; d += 2) { /* horizon */
        float a = d * (float)M_PI / 180, p[3] = {cosf(a), sinf(a), 0};
        int u, v, ok = project(p, &u, &v);
        if (ok && pok) line(pu, pv, u, v, 3, 0x90FFFFFFu);
        pu = u, pv = v, pok = ok;
    }
    float nearest = -1;
    if (!g_pos_ok) return nearest;
    for (int gi = 0; gi < g_ng; gi++) {
        const gate_t *g = &g_gates[gi];
        float c[3];
        ned(g->lat, g->lon, g->h, c);
        for (int j = 0; j < 3; j++) c[j] -= g_pos[j];
        float dist = sqrtf(c[0] * c[0] + c[1] * c[1] + c[2] * c[2]);
        if (nearest < 0 || dist < nearest) nearest = dist;
        if (dist > 400) continue;
        float r[3] = {-sinf(g->hdg), cosf(g->hdg), 0}, k[4][3];
        int sg[4][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}};
        for (int i = 0; i < 4; i++)
            for (int j = 0; j < 3; j++) k[i][j] = c[j] + sg[i][0] * GATE_HALF * r[j] + (j == 2 ? sg[i][1] * GATE_HALF : 0);
        int th = dist < 10 ? 11 : dist < 40 ? 9 : 6;
        for (int i = 0; i < 4; i++) seg3(k[i], k[(i + 1) % 4], th, 0xFF00FF40u);
    }
    return nearest;
}

static void square(int x0, uint32_t c) {
    for (int y = 40; y < 100; y++) for (int x = x0; x < x0 + 60; x++) g_px[y * W + x] = c;
}

static duss_hal_device_desc_t g_devs[] = {
    {"/dev/dji_display", duss_hal_attach_disp, duss_hal_detach_disp, 0},
    {"/dev/ion", duss_hal_attach_ion_mem, duss_hal_detach_ion_mem, 0},
    {0, 0, 0, 0},
};

int main(int argc, char **argv) {
    setvbuf(stdout, 0, _IONBF, 0);
    if (argc > 1 && !strcmp(argv[1], "cmd")) return send_cmd(argc, argv);
    double secs = argc > 1 && atof(argv[1]) > 0 ? atof(argv[1]) : 120;
    if (argc > 2 && atof(argv[2]) > 0) g_f = (float)atof(argv[2]);
    double delay = (argc > 3 && argv[3][0] ? atof(argv[3]) : 80) / 1000.0;
    g_bench = getenv("G3AR_BENCH") && atoi(getenv("G3AR_BENCH")) > 0;
    if (getenv("G3AR_POSFILTER") && !atoi(getenv("G3AR_POSFILTER"))) g_posfilter = 0;
    g_course = getenv("G3AR_COURSE") ? getenv("G3AR_COURSE")
             : g_bench ? "/data/local/tmp/g3ar/bench_course.txt" : "/data/local/tmp/g3ar/course.txt";
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
    signal(SIGHUP, on_signal);

    int ts = bind_abstract("g3ar"), cs = bind_abstract("g3arcmd");
    if (ts < 0 || cs < 0) return 1;
    course_load();

    duss_hal_obj_handle_t dev = 0;
    duss_disp_instance_handle_t *inst = 0;
    uint64_t unknown = 0;
    int8_t plane = 6;
    duss_result_t r;
    if ((r = duss_hal_initialize(g_devs)) || (r = duss_hal_device_open("/dev/dji_display", &unknown, &dev))) {
        printf("FAIL hal/device %d\n", r);
        return 1;
    }
    if ((r = duss_hal_display_open(dev, &inst, 0))) { printf("FAIL display_open %d\n", r); return 1; }
    if ((r = duss_hal_display_aquire_plane(inst, 6, &plane)) || plane != 6) {
        printf("FAIL plane 6 (%d, got %d): is dji_arhome stopped?\n", r, plane);
        duss_hal_device_close(dev);
        return 2;
    }
    duss_disp_plane_blending_t bl;
    memset(&bl, 0, sizeof(bl));
    bl.is_enable = 1;
    bl.glb_alpha_val = 255;
    bl.order = 1;
    duss_hal_display_plane_blending_set(inst, plane, &bl);
    fb_mem_init();
    void *fb[NBUF];
    uint32_t *px[NBUF];
    for (int i = 0; i < NBUF; i++) {
        fb[i] = calloc(1, G3_FB_STRUCT_SIZE);
        px[i] = fb_mem_alloc_with_info(0, W, H, G3_PIXFMT_BGRA, 0x100, 1, 0, fb[i]);
        if (!px[i]) { printf("FAIL fb alloc\n"); g_stop = 1; break; }
        memset(px[i], 0, W * H * 4);
    }
    printf("g3ar: plane 6, f %.0f px/rad, delay %.0f ms, %d gates in course%s\n", g_f, delay * 1000, g_ng,
           g_bench ? " (BENCH: no GPS, fixed origin)" : "");

    /* G3AR_AUTODROP=<m>: drop one gate that far ahead 5 s in (no laptop needed after start) */
    float autodrop = getenv("G3AR_AUTODROP") ? (float)atof(getenv("G3AR_AUTODROP")) : 0;
    double t0 = now_s(), last = t0;
    int cur = 0, frames = 0;
    float nearest = -1;
    while (!g_stop && now_s() - t0 < secs) {
        tele_poll(ts);
        double t = now_s();
        g_px = px[cur];
        memset(g_px, 0, W * H * 4);
        float q[4], Rg[3][3];
        if (attitude_at(t - delay, q)) {
            quat_mat(q, Rg);
            float c = cosf(g_yaw_off), s = sinf(g_yaw_off);
            for (int j = 0; j < 3; j++) {
                g_R[0][j] = c * Rg[0][j] - s * Rg[1][j];
                g_R[1][j] = s * Rg[0][j] + c * Rg[1][j];
                g_R[2][j] = Rg[2][j];
            }
            g_pos_ok = position_at(t - delay, g_pos);
            cmd_poll(cs);
            if (autodrop > 0 && t - t0 > 5 && g_pos_ok && drop_gate(autodrop, "auto")) autodrop = 0;
            if (g_btn_drop) { g_btn_drop = 0; drop_gate(0, "button"); } /* gate where the drone is now */
            nearest = draw_scene();
        } else {
            cmd_poll(cs);
        }
        if (!g_qn || t - g_qs[g_qhead].t > 1.0) square(40, 0xFFFF2020u);
        if (!g_fn || t - g_fs[g_fhead].t > 1.5) square(110, 0xFFFF9000u);
        duss_hal_mem_sync(G3_FB_MEM_HANDLE(fb[cur]), 0);
        duss_hal_display_push_frame(inst, plane, fb[cur]);
        cur = (cur + 1) % NBUF;
        frames++;
        if (t - last >= 2.0) {
            printf("g3ar: %.0f fps, gim %d fc %d | pos N %.1f E %.1f up %.1f m | yaw off %.1f%s | gates %d, nearest %.1f m%s\n",
                   frames / (t - last), g_gim_n, g_fc_n, g_pos[0], g_pos[1], -g_pos[2],
                   g_yaw_off * 180 / M_PI, g_been_air && -g_pos[2] <= AIR_M ? " (held)" : "", g_ng, nearest,
                   g_posfilter ? "" : " | raw GPS");
            frames = 0, last = t;
        }
        double spare = 0.0099 - (now_s() - t);
        if (spare > 0) usleep((useconds_t)(spare * 1e6));
    }
    memset(px[cur], 0, W * H * 4);
    duss_hal_mem_sync(G3_FB_MEM_HANDLE(fb[cur]), 0);
    duss_hal_display_push_frame(inst, plane, fb[cur]);
    usleep(100000);
    duss_hal_display_release_plane(inst, plane);
    ((duss_result_t(*)(duss_hal_obj_handle_t, duss_disp_instance_handle_t **))duss_hal_display_close)(dev, &inst);
    duss_hal_device_close(dev);
    printf("g3ar: released plane 6, done\n");
    return 0;
}
