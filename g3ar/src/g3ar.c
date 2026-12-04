/*
 * g3ar: draw AR over the live DJI feed on graphics plane 6 (between the video and DJI's UI).
 *
 *   g3ar [seconds] [f_px_per_rad] [delay_ms]
 *
 * Bench version: a 4 m gate 20 m ahead, fixed in the direction the camera pointed at the first gimbal
 * sample, plus the horizon. Telemetry arrives from g3arhook.so (in dji_glasses) on the abstract socket
 * "\0g3ar". Attitude = the gimbal quaternion (04/05): body-to-NED, w x y z floats at payload +24; its yaw
 * has an arbitrary zero (see README), which does not matter while the gate is anchored to it.
 * Camera model: equidistant fisheye, r = f * theta, centred on the screen.
 * The attitude is drawn delay_ms in the past, interpolated between samples (they come at 10 Hz).
 *
 * Safety: never touches display port 7 and never stops a DJI service (g3ar.sh does the service
 * handling). A red square top-left means no gimbal data for over 1 s.
 */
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
#define NS 16 /* gimbal sample ring */

static volatile sig_atomic_t g_stop;
static void on_signal(int s) { (void)s; g_stop = 1; }

static double now_s(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec + t.tv_nsec / 1e9;
}

/* ---------------- telemetry ---------------- */
typedef struct { double t; float q[4]; } qsample;
static qsample g_qs[NS];
static int g_qn, g_qhead; /* count, index of newest */
static int g_fc_n, g_gim_n;
static float g_fc_heading, g_fc_height;

static int tele_open(void) {
    int s = socket(AF_UNIX, SOCK_DGRAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
    struct sockaddr_un a;
    memset(&a, 0, sizeof(a));
    a.sun_family = AF_UNIX;
    memcpy(a.sun_path, "\0g3ar", 5);
    if (s < 0 || bind(s, (struct sockaddr *)&a, offsetof(struct sockaddr_un, sun_path) + 5)) {
        perror("bind @g3ar");
        return -1;
    }
    return s;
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
        if (set == 4 && id == 5 && len >= 40 && n >= 24 + 40) {
            float q[4];
            memcpy(q, p + 24, 16);
            float m = sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
            if (m < 0.9f || m > 1.1f) continue;
            g_qhead = (g_qhead + 1) % NS;
            g_qs[g_qhead].t = now_s();
            for (int i = 0; i < 4; i++) g_qs[g_qhead].q[i] = q[i] / m;
            if (g_qn < NS) g_qn++;
            g_gim_n++;
        } else if (set == 3 && id == 0x43 && len >= 30 && n >= 24 + 30) {
            int16_t v[7];
            memcpy(v, p + 16, 14);
            g_fc_height = v[0] / 10.0f;
            g_fc_heading = v[6] / 10.0f;
            g_fc_n++;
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

/* body-to-world rotation matrix from q = (w, x, y, z) */
static void quat_mat(const float q[4], float R[3][3]) {
    float w = q[0], x = q[1], y = q[2], z = q[3];
    R[0][0] = 1 - 2 * (y * y + z * z); R[0][1] = 2 * (x * y - w * z);     R[0][2] = 2 * (x * z + w * y);
    R[1][0] = 2 * (x * y + w * z);     R[1][1] = 1 - 2 * (x * x + z * z); R[1][2] = 2 * (y * z - w * x);
    R[2][0] = 2 * (x * z - w * y);     R[2][1] = 2 * (y * z + w * x);     R[2][2] = 1 - 2 * (x * x + y * y);
}

/* ---------------- drawing ---------------- */
static uint32_t *g_px;
static float g_f = 814.f; /* px per rad: 155 deg across the 1920x1080 diagonal */
static float g_R[3][3];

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

/* world direction (NED, any length) -> screen; 0 if behind the lens' 160 deg field */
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

/* a world-space segment, subdivided so the fisheye curves it */
static void seg3(const float a[3], const float b[3], int th, uint32_t c) {
    int pu = 0, pv = 0, pok = 0;
    for (int i = 0; i <= 16; i++) {
        float t = i / 16.f, p[3] = {a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t};
        int u, v, ok = project(p, &u, &v);
        if (ok && pok) line(pu, pv, u, v, th, c);
        pu = u, pv = v, pok = ok;
    }
}

static void draw_scene(float gate_az) {
    /* horizon: elevation 0 all round */
    int pu = 0, pv = 0, pok = 0;
    for (int d = 0; d <= 360; d += 2) {
        float a = d * (float)M_PI / 180, p[3] = {cosf(a), sinf(a), 0};
        int u, v, ok = project(p, &u, &v);
        if (ok && pok) line(pu, pv, u, v, 3, 0x90FFFFFFu);
        pu = u, pv = v, pok = ok;
    }
    /* gate: 4 m square, centre 20 m away at eye level, facing back along the anchor direction */
    float fx = cosf(gate_az), fy = sinf(gate_az), D = 20, S = 2;
    float c[3] = {D * fx, D * fy, 0}, r[3] = {-fy, fx, 0};
    float k[4][3];
    int sg[4][2] = {{-1, -1}, {1, -1}, {1, 1}, {-1, 1}};
    for (int i = 0; i < 4; i++)
        for (int j = 0; j < 3; j++) k[i][j] = c[j] + sg[i][0] * S * r[j] + (j == 2 ? sg[i][1] * S : 0);
    for (int i = 0; i < 4; i++) seg3(k[i], k[(i + 1) % 4], 9, 0xFF00FF40u);
}

static duss_hal_device_desc_t g_devs[] = {
    {"/dev/dji_display", duss_hal_attach_disp, duss_hal_detach_disp, 0},
    {"/dev/ion", duss_hal_attach_ion_mem, duss_hal_detach_ion_mem, 0},
    {0, 0, 0, 0},
};

int main(int argc, char **argv) {
    double secs = argc > 1 ? atof(argv[1]) : 120;
    /* empty or 0 arguments keep the defaults (g3ar.sh passes "" when not given) */
    if (argc > 2 && atof(argv[2]) > 0) g_f = (float)atof(argv[2]);
    double delay = (argc > 3 && argv[3][0] ? atof(argv[3]) : 80) / 1000.0;
    setvbuf(stdout, 0, _IONBF, 0);
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
    signal(SIGHUP, on_signal);

    int ts = tele_open();
    if (ts < 0) return 1;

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
    printf("g3ar: plane 6, f %.0f px/rad, delay %.0f ms\n", g_f, delay * 1000);

    double t0 = now_s(), last = t0;
    int cur = 0, frames = 0, anchored = 0;
    float gate_az = 0;
    while (!g_stop && now_s() - t0 < secs) {
        tele_poll(ts);
        double t = now_s();
        g_px = px[cur];
        memset(g_px, 0, W * H * 4);
        float q[4];
        int have = attitude_at(t - delay, q);
        if (have && !anchored) {
            quat_mat(q, g_R);
            gate_az = atan2f(g_R[1][0], g_R[0][0]); /* camera forward, flattened to the horizon */
            anchored = 1;
            printf("anchored gate at gimbal yaw %.1f deg\n", gate_az * 180 / M_PI);
        }
        if (have) {
            quat_mat(q, g_R);
            draw_scene(gate_az);
        }
        if (!g_qn || t - g_qs[g_qhead].t > 1.0)
            for (int y = 40; y < 100; y++) for (int x = 40; x < 100; x++) g_px[y * W + x] = 0xFFFF2020u;
        duss_hal_mem_sync(G3_FB_MEM_HANDLE(fb[cur]), 0);
        duss_hal_display_push_frame(inst, plane, fb[cur]);
        cur = (cur + 1) % NBUF;
        frames++;
        if (t - last >= 2.0) {
            printf("g3ar: %.0f fps, gimbal %d, fc %d msgs (heading %.1f, height %.1f m)\n",
                   frames / (t - last), g_gim_n, g_fc_n, g_fc_heading, g_fc_height);
            frames = 0, last = t;
        }
        /* pace at about the panel's 100 Hz */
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
