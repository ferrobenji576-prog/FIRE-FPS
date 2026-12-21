#include <tamtypes.h>
#include <kernel.h>
#include <sifrpc.h>
#include <loadfile.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <libpad.h>
#include <gsKit.h>
#include <dmaKit.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

/* =========================================================
 * Configuracion general del mapa y buffer de poligonos
 * ========================================================= */
#define GRID        10
#define TILE        1024.0f
#define HALF_MAP    ((GRID * TILE) * 0.5f) /* 5120.0f */
#define PBUF        256
#define MAX_CLIP    12
#define NEAR_Z      8.0f

/* =========================================================
 * Fisica estilo GoldSrc (CS 1.6 surf)
 * ========================================================= */
#define GRAVITY     800.0f
#define AIRACCEL    100.0f
#define AIRCAP      30.0f
#define FRICTION    4.0f
#define GROUNDACCEL 10.0f
#define MAXSPEED    320.0f
#define STOPSPEED   100.0f
#define JUMPSPEED   270.0f
#define PLAYER_R    18.0f
#define EYE_STAND   64.0f
#define EYE_CROUCH  36.0f

#define MAX_RECTS   4
#define MAX_RAMPS   2

/* =========================================================
 * Estructuras base
 * ========================================================= */
typedef struct {
    float x;
    float y;
    float z;
} V3;

typedef struct {
    V3 pos;
    float yaw;
    float pitch;
    float focal;
    float sw;
    float sh;
    float cx;
    float cy;
} Cam;

typedef struct {
    int n;
    float sx[MAX_CLIP];
    float sy[MAX_CLIP];
    float z;
    u64 col;
} Poly;

typedef struct {
    float x0;
    float x1;
    float z0;
    float z1;
    float y;
} FloorRect;

typedef struct {
    float x_base;
    float y_base;
    float x_tip;
    float y_tip;
    float z0;
    float z1;
    float nx;
    float ny;
} SurfRamp;

typedef struct {
    V3 pos;
    V3 vel;
    float yaw;
    float pitch;
    int on_ground;
    int crouching;
    float eye;
    float ads;
    float fire_t;
    float pump_t;
    float flash_t;
    float bob_t;
    int ammo;
} Player;

/* =========================================================
 * Globales
 * ========================================================= */
static Poly pbuf[PBUF];
static int pcount = 0;

static FloorRect rects[MAX_RECTS];
static int num_rects = 0;

static SurfRamp ramps[MAX_RAMPS];
static int num_ramps = 0;

static char pad_buf[256] __attribute__((aligned(64)));
static u16 pad_prev = 0;

/* =========================================================
 * Helpers matematicos V3
 * ========================================================= */
static V3 v3_make(float x, float y, float z)
{
    V3 r;
    r.x = x;
    r.y = y;
    r.z = z;
    return r;
}

static V3 v3_sub(V3 a, V3 b)
{
    V3 r;
    r.x = a.x - b.x;
    r.y = a.y - b.y;
    r.z = a.z - b.z;
    return r;
}

static V3 v3_cross(V3 a, V3 b)
{
    V3 r;
    r.x = a.y * b.z - a.z * b.y;
    r.y = a.z * b.x - a.x * b.z;
    r.z = a.x * b.y - a.y * b.x;
    return r;
}

static float v3_dot(V3 a, V3 b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

/* =========================================================
 * Pipeline 3D por software (camara, recorte, ordenamiento)
 * ========================================================= */
static V3 w2c(V3 p, const Cam *c)
{
    float dx, dy, dz;
    float cy, sy, cp, sp;
    float x1, z1, y2, z2;
    V3 o;

    dx = p.x - c->pos.x;
    dy = p.y - c->pos.y;
    dz = p.z - c->pos.z;

    cy = cosf(c->yaw);
    sy = sinf(c->yaw);
    x1 = dx * cy - dz * sy;
    z1 = dx * sy + dz * cy;

    cp = cosf(c->pitch);
    sp = sinf(c->pitch);
    y2 = dy * cp - z1 * sp;
    z2 = dy * sp + z1 * cp;

    o.x = x1;
    o.y = y2;
    o.z = z2;
    return o;
}

static int clip_plane(const V3 *in, int n_in, V3 *out,
                      float nx, float ny, float nz, float d)
{
    int i, n_out;
    V3 prev, cur, inter;
    float prev_d, cur_d, denom, t;

    if (n_in <= 0) return 0;

    n_out = 0;
    prev = in[n_in - 1];
    prev_d = prev.x * nx + prev.y * ny + prev.z * nz + d;

    for (i = 0; i < n_in; i++) {
        cur = in[i];
        cur_d = cur.x * nx + cur.y * ny + cur.z * nz + d;

        if (cur_d >= 0.0f) {
            if (prev_d < 0.0f && n_out < MAX_CLIP) {
                denom = prev_d - cur_d;
                t = (fabsf(denom) > 1e-6f) ? (prev_d / denom) : 0.0f;
                inter.x = prev.x + (cur.x - prev.x) * t;
                inter.y = prev.y + (cur.y - prev.y) * t;
                inter.z = prev.z + (cur.z - prev.z) * t;
                out[n_out++] = inter;
            }
            if (n_out < MAX_CLIP) {
                out[n_out++] = cur;
            }
        } else if (prev_d >= 0.0f && n_out < MAX_CLIP) {
            denom = prev_d - cur_d;
            t = (fabsf(denom) > 1e-6f) ? (prev_d / denom) : 0.0f;
            inter.x = prev.x + (cur.x - prev.x) * t;
            inter.y = prev.y + (cur.y - prev.y) * t;
            inter.z = prev.z + (cur.z - prev.z) * t;
            out[n_out++] = inter;
        }

        prev = cur;
        prev_d = cur_d;
    }

    return n_out;
}

static void build_poly_cam(const V3 *verts, int nv, const Cam *c, u64 col)
{
    V3 b0[MAX_CLIP];
    V3 b1[MAX_CLIP];
    int n, i;
    float hx, hy, f, zsum, invz;
    Poly *p;

    if (nv < 3 || nv > MAX_CLIP || pcount >= PBUF) return;

    for (i = 0; i < nv; i++) {
        b0[i] = verts[i];
    }

    f = c->focal;
    hx = c->cx;
    hy = c->cy;

    /* 5 planos del frustum: near, left, right, bottom, top */
    n = clip_plane(b0, nv, b1, 0.0f, 0.0f, 1.0f, -NEAR_Z);
    if (n < 3) return;

    n = clip_plane(b1, n, b0, f, 0.0f, hx, 0.0f);
    if (n < 3) return;

    n = clip_plane(b0, n, b1, -f, 0.0f, hx, 0.0f);
    if (n < 3) return;

    n = clip_plane(b1, n, b0, 0.0f, f, hy, 0.0f);
    if (n < 3) return;

    n = clip_plane(b0, n, b1, 0.0f, -f, hy, 0.0f);
    if (n < 3) return;

    p = &pbuf[pcount];
    p->n = n;
    p->col = col;

    zsum = 0.0f;
    for (i = 0; i < n; i++) {
        float vz = b1[i].z;
        if (vz < NEAR_Z) vz = NEAR_Z;
        invz = f / vz;
        p->sx[i] = c->cx + b1[i].x * invz;
        p->sy[i] = c->cy - b1[i].y * invz;
        zsum += vz;
    }
    p->z = zsum / (float)n;
    pcount++;
}

static void build_poly(const V3 *wverts, int nv, const Cam *c, u64 col)
{
    V3 cverts[MAX_CLIP];
    int i;

    if (nv < 3 || nv > MAX_CLIP) return;

    for (i = 0; i < nv; i++) {
        cverts[i] = w2c(wverts[i], c);
    }
    build_poly_cam(cverts, nv, c, col);
}

static void add_quad_world(V3 a, V3 b, V3 c0, V3 d, const Cam *cam, u64 col)
{
    V3 q[4];
    q[0] = a;
    q[1] = b;
    q[2] = c0;
    q[3] = d;
    build_poly(q, 4, cam, col);
}

static void add_tri_world(V3 a, V3 b, V3 c0, const Cam *cam, u64 col)
{
    V3 t[3];
    t[0] = a;
    t[1] = b;
    t[2] = c0;
    build_poly(t, 3, cam, col);
}

static void add_quad_cam_cull(V3 a, V3 b, V3 c0, V3 d, const Cam *cam, u64 col)
{
    V3 n;
    V3 q[4];

    n = v3_cross(v3_sub(b, a), v3_sub(c0, a));
    if (v3_dot(n, a) >= 0.0f) return;

    q[0] = a;
    q[1] = b;
    q[2] = c0;
    q[3] = d;
    build_poly_cam(q, 4, cam, col);
}

static int cmp_far_first(const void *a, const void *b)
{
    const Poly *pa = (const Poly *)a;
    const Poly *pb = (const Poly *)b;
    if (pa->z > pb->z) return -1;
    if (pa->z < pb->z) return 1;
    return 0;
}

static void flush_polys(GSGLOBAL *gs)
{
    int i, j;
    Poly *p;

    if (pcount <= 0) return;

    qsort(pbuf, (size_t)pcount, sizeof(Poly), cmp_far_first);

    for (i = 0; i < pcount; i++) {
        p = &pbuf[i];
        for (j = 1; j < p->n - 1; j++) {
            gsKit_prim_triangle_3d(
                gs,
                p->sx[0], p->sy[0], 1,
                p->sx[j], p->sy[j], 1,
                p->sx[j + 1], p->sy[j + 1], 1,
                p->col
            );
        }
    }

    pcount = 0;
}

/* =========================================================
 * Primitivas procedurales en espacio de camara (arma)
 * ========================================================= */
static void add_box(const Cam *cam,
                    float x0, float y0, float z0,
                    float x1, float y1, float z1,
                    u64 c_front, u64 c_side, u64 c_top)
{
    V3 p000, p100, p010, p110, p001, p101, p011, p111;

    p000 = v3_make(x0, y0, z0);
    p100 = v3_make(x1, y0, z0);
    p010 = v3_make(x0, y1, z0);
    p110 = v3_make(x1, y1, z0);
    p001 = v3_make(x0, y0, z1);
    p101 = v3_make(x1, y0, z1);
    p011 = v3_make(x0, y1, z1);
    p111 = v3_make(x1, y1, z1);

    /* Frente (-Z) */
    add_quad_cam_cull(p000, p010, p110, p100, cam, c_front);
    /* Atras (+Z) */
    add_quad_cam_cull(p101, p111, p011, p001, cam, c_front);
    /* Izquierda (-X) */
    add_quad_cam_cull(p001, p011, p010, p000, cam, c_side);
    /* Derecha (+X) */
    add_quad_cam_cull(p100, p110, p111, p101, cam, c_side);
    /* Arriba (+Y) */
    add_quad_cam_cull(p010, p011, p111, p110, cam, c_top);
    /* Abajo (-Y) */
    add_quad_cam_cull(p001, p000, p100, p101, cam, c_side);
}

static void add_cyl(const Cam *cam,
                    float cx, float cy, float r,
                    float z0, float z1, int segs,
                    u64 c_dark, u64 c_light, u64 c_cap)
{
    int i;
    float a0, a1, x0, y0, x1, y1;
    V3 v0, v1, v2, v3, c0, c1, p_a, p_b;
    u64 col;

    c0 = v3_make(cx, cy, z0);
    c1 = v3_make(cx, cy, z1);

    for (i = 0; i < segs; i++) {
        a0 = (2.0f * M_PI * (float)i) / (float)segs;
        a1 = (2.0f * M_PI * (float)(i + 1)) / (float)segs;

        x0 = cx + r * cosf(a0);
        y0 = cy + r * sinf(a0);
        x1 = cx + r * cosf(a1);
        y1 = cy + r * sinf(a1);

        v0 = v3_make(x0, y0, z0);
        v1 = v3_make(x0, y0, z1);
        v2 = v3_make(x1, y1, z1);
        v3 = v3_make(x1, y1, z0);

        col = (sinf(a0) > 0.0f) ? c_light : c_dark;
        add_quad_cam_cull(v0, v3, v2, v1, cam, col);

        /* Tapa frontal (-Z) */
        p_a = v3_make(x0, y0, z0);
        p_b = v3_make(x1, y1, z0);
        if (v3_dot(v3_cross(v3_sub(p_b, c0), v3_sub(p_a, c0)), c0) < 0.0f) {
            V3 t[3];
            t[0] = c0;
            t[1] = p_b;
            t[2] = p_a;
            build_poly_cam(t, 3, cam, c_cap);
        }

        /* Tapa trasera (+Z) */
        p_a = v3_make(x0, y0, z1);
        p_b = v3_make(x1, y1, z1);
        if (v3_dot(v3_cross(v3_sub(p_a, c1), v3_sub(p_b, c1)), c1) < 0.0f) {
            V3 t[3];
            t[0] = c1;
            t[1] = p_a;
            t[2] = p_b;
            build_poly_cam(t, 3, cam, c_cap);
        }
    }
}

/* =========================================================
 * Geometria y colisiones del mapa
 * ========================================================= */
static void init_map(void)
{
    float dx, dy, len;

    /* Piso principal 10x10 baldosas de 1024.0f: [-5120, 5120] en X y Z */
    rects[0].x0 = -HALF_MAP;
    rects[0].x1 =  HALF_MAP;
    rects[0].z0 = -HALF_MAP;
    rects[0].z1 =  HALF_MAP;
    rects[0].y  =  0.0f;

    /* Plataforma alta */
    rects[1].x0 = -384.0f;
    rects[1].x1 =  384.0f;
    rects[1].z0 =  1200.0f;
    rects[1].z1 =  1968.0f;
    rects[1].y  =  360.0f;

    num_rects = 2;

    /* Rampa de surf izquierda (normal apunta hacia -X, +Y) */
    ramps[0].x_base = -220.0f;
    ramps[0].y_base =  380.0f;
    ramps[0].x_tip  = -540.0f;
    ramps[0].y_tip  =  40.0f;
    ramps[0].z0     =  400.0f;
    ramps[0].z1     =  2400.0f;

    dx = ramps[0].x_tip - ramps[0].x_base;
    dy = ramps[0].y_tip - ramps[0].y_base;
    len = sqrtf(dx * dx + dy * dy);
    ramps[0].nx = dy / len;
    ramps[0].ny = -dx / len;
    if (ramps[0].ny < 0.0f) {
        ramps[0].nx = -ramps[0].nx;
        ramps[0].ny = -ramps[0].ny;
    }

    /* Rampa de surf derecha (normal apunta hacia +X, +Y) */
    ramps[1].x_base = 220.0f;
    ramps[1].y_base = 380.0f;
    ramps[1].x_tip  = 540.0f;
    ramps[1].y_tip  = 40.0f;
    ramps[1].z0     = 400.0f;
    ramps[1].z1     = 2400.0f;

    dx = ramps[1].x_tip - ramps[1].x_base;
    dy = ramps[1].y_tip - ramps[1].y_base;
    len = sqrtf(dx * dx + dy * dy);
    ramps[1].nx = -dy / len;
    ramps[1].ny = dx / len;
    if (ramps[1].ny < 0.0f) {
        ramps[1].nx = -ramps[1].nx;
        ramps[1].ny = -ramps[1].ny;
    }

    num_ramps = 2;
}

static void reset_player(Player *pl)
{
    pl->pos.x = 0.0f;
    pl->pos.y = EYE_STAND + 2.0f;
    pl->pos.z = -300.0f;
    pl->vel.x = 0.0f;
    pl->vel.y = 0.0f;
    pl->vel.z = 0.0f;
    pl->yaw = 0.0f;
    pl->pitch = 0.0f;
    pl->on_ground = 0;
    pl->crouching = 0;
    pl->eye = EYE_STAND;
    pl->ads = 0.0f;
    pl->fire_t = 0.0f;
    pl->pump_t = 0.0f;
    pl->flash_t = 0.0f;
    pl->bob_t = 0.0f;
    pl->ammo = 8;
}

/* =========================================================
 * Fisica GoldSrc
 * ========================================================= */
static void apply_friction(V3 *vel, float dt)
{
    float speed, drop, newspeed, control;

    speed = sqrtf(vel->x * vel->x + vel->z * vel->z);
    if (speed < 0.1f) {
        vel->x = 0.0f;
        vel->z = 0.0f;
        return;
    }

    control = (speed < STOPSPEED) ? STOPSPEED : speed;
    drop = control * FRICTION * dt;
    newspeed = speed - drop;
    if (newspeed < 0.0f) newspeed = 0.0f;
    newspeed /= speed;

    vel->x *= newspeed;
    vel->z *= newspeed;
}

static void accelerate(V3 *vel, float wx, float wz,
                       float wishspeed, float accel, float dt)
{
    float curspeed, addspeed, accelspeed;

    curspeed = vel->x * wx + vel->z * wz;
    addspeed = wishspeed - curspeed;
    if (addspeed <= 0.0f) return;

    accelspeed = accel * wishspeed * dt;
    if (accelspeed > addspeed) accelspeed = addspeed;

    vel->x += accelspeed * wx;
    vel->z += accelspeed * wz;
}

static void air_accelerate(V3 *vel, float wx, float wz,
                           float wishspeed, float accel, float dt)
{
    float wishspd, curspeed, addspeed, accelspeed;

    wishspd = (wishspeed > AIRCAP) ? AIRCAP : wishspeed;
    curspeed = vel->x * wx + vel->z * wz;
    addspeed = wishspd - curspeed;
    if (addspeed <= 0.0f) return;

    accelspeed = accel * wishspeed * dt;
    if (accelspeed > addspeed) accelspeed = addspeed;

    vel->x += accelspeed * wx;
    vel->z += accelspeed * wz;
}

static void clip_velocity(V3 *vel, float nx, float ny, float nz, float overbounce)
{
    float backoff;

    backoff = vel->x * nx + vel->y * ny + vel->z * nz;
    if (backoff < 0.0f) {
        backoff *= overbounce;
    } else {
        backoff /= overbounce;
    }

    vel->x -= nx * backoff;
    vel->y -= ny * backoff;
    vel->z -= nz * backoff;
}

static void update_player(Player *pl, float move_x, float move_z,
                          float look_x, float look_y,
                          int jump_press, int crouch_hold,
                          int ads_hold, int fire_press, float dt)
{
    float sy, cy, wx, wz, wlen, wishspeed;
    float target_eye, prev_feet, feet_y;
    float speed_h, min_x, max_x, t, ry, dist;
    int i;
    FloorRect *r;
    SurfRamp *rm;

    /* Camara */
    pl->yaw += look_x * 2.4f * dt;
    pl->pitch = clampf(pl->pitch + look_y * 2.0f * dt, -1.35f, 1.35f);

    /* Agacharse */
    pl->crouching = crouch_hold;
    target_eye = crouch_hold ? EYE_CROUCH : EYE_STAND;
    pl->eye += (target_eye - pl->eye) * clampf(12.0f * dt, 0.0f, 1.0f);

    /* Apuntar (ADS) */
    if (ads_hold) {
        pl->ads += (1.0f - pl->ads) * clampf(10.0f * dt, 0.0f, 1.0f);
    } else {
        pl->ads += (0.0f - pl->ads) * clampf(10.0f * dt, 0.0f, 1.0f);
    }

    /* Disparo y bombeo */
    if (pl->fire_t > 0.0f) pl->fire_t = clampf(pl->fire_t - dt, 0.0f, 1.0f);
    if (pl->pump_t > 0.0f) pl->pump_t = clampf(pl->pump_t - dt, 0.0f, 1.0f);
    if (pl->flash_t > 0.0f) pl->flash_t = clampf(pl->flash_t - dt, 0.0f, 1.0f);

    if (fire_press && pl->fire_t <= 0.0f) {
        pl->fire_t = 0.72f;
        pl->pump_t = 0.50f;
        pl->flash_t = 0.07f;
        pl->pitch = clampf(pl->pitch + 0.045f, -1.35f, 1.35f);
        pl->ammo--;
        if (pl->ammo <= 0) pl->ammo = 8;
    }

    /* Vector de movimiento en el mundo */
    sy = sinf(pl->yaw);
    cy = cosf(pl->yaw);
    wx = move_z * sy + move_x * cy;
    wz = move_z * cy - move_x * sy;

    wlen = sqrtf(wx * wx + wz * wz);
    if (wlen > 0.001f) {
        if (wlen > 1.0f) {
            wx /= wlen;
            wz /= wlen;
            wlen = 1.0f;
        }
    } else {
        wx = 0.0f;
        wz = 0.0f;
        wlen = 0.0f;
    }

    wishspeed = (pl->crouching ? MAXSPEED * 0.55f : MAXSPEED) * wlen;

    if (pl->on_ground) {
        apply_friction(&pl->vel, dt);
        accelerate(&pl->vel, wx, wz, wishspeed, GROUNDACCEL, dt);
        if (jump_press) {
            pl->vel.y = JUMPSPEED;
            pl->on_ground = 0;
        }
    } else {
        air_accelerate(&pl->vel, wx, wz, wishspeed, AIRACCEL, dt);
    }

    /* Gravedad */
    pl->vel.y -= GRAVITY * dt;

    prev_feet = pl->pos.y - pl->eye;

    /* Integrar posicion */
    pl->pos.x += pl->vel.x * dt;
    pl->pos.y += pl->vel.y * dt;
    pl->pos.z += pl->vel.z * dt;

    feet_y = pl->pos.y - pl->eye;
    pl->on_ground = 0;

    /* Colision contra planos horizontales (FloorRect) */
    for (i = 0; i < num_rects; i++) {
        r = &rects[i];
        if (pl->pos.x + PLAYER_R >= r->x0 && pl->pos.x - PLAYER_R <= r->x1 &&
            pl->pos.z + PLAYER_R >= r->z0 && pl->pos.z - PLAYER_R <= r->z1) {
            if (feet_y <= r->y && prev_feet >= r->y - 40.0f && pl->vel.y <= 0.0f) {
                feet_y = r->y;
                pl->pos.y = feet_y + pl->eye;
                pl->vel.y = 0.0f;
                pl->on_ground = 1;
            }
        }
    }

    /* Colision contra rampas de surf (SurfRamp) */
    for (i = 0; i < num_ramps; i++) {
        rm = &ramps[i];
        if (pl->pos.z + PLAYER_R < rm->z0 || pl->pos.z - PLAYER_R > rm->z1) {
            continue;
        }
        min_x = (rm->x_base < rm->x_tip) ? rm->x_base : rm->x_tip;
        max_x = (rm->x_base > rm->x_tip) ? rm->x_base : rm->x_tip;
        if (pl->pos.x + PLAYER_R < min_x || pl->pos.x - PLAYER_R > max_x) {
            continue;
        }

        t = (pl->pos.x - rm->x_base) / (rm->x_tip - rm->x_base);
        t = clampf(t, 0.0f, 1.0f);
        ry = rm->y_base + (rm->y_tip - rm->y_base) * t;

        if (feet_y >= rm->y_tip - 24.0f && feet_y <= ry + 12.0f) {
            dist = (pl->pos.x - rm->x_base) * rm->nx +
                   (feet_y - rm->y_base) * rm->ny;
            if (dist < PLAYER_R && dist > -64.0f) {
                float push = PLAYER_R - dist;
                pl->pos.x += rm->nx * push;
                pl->pos.y += rm->ny * push;
                if (pl->vel.x * rm->nx + pl->vel.y * rm->ny < 0.0f) {
                    clip_velocity(&pl->vel, rm->nx, rm->ny, 0.0f, 1.0f);
                }
                if (rm->ny >= 0.7f) {
                    pl->on_ground = 1;
                }
            }
        }
    }

    /* Si se cae por debajo del mapa, reiniciar */
    if (pl->pos.y < -1000.0f) {
        reset_player(pl);
    }

    /* Bobbing de caminata */
    speed_h = sqrtf(pl->vel.x * pl->vel.x + pl->vel.z * pl->vel.z);
    if (pl->on_ground && speed_h > 10.0f) {
        pl->bob_t += dt * (4.0f + speed_h * 0.02f);
    }
}

/* =========================================================
 * Dibujo del mundo (piso 10x10, plataforma alta y 2 rampas)
 * ========================================================= */
static void draw_world(const Cam *cam)
{
    int ix, iz, i;
    float x0, z0, x1, z1;
    u64 fa, fb, col;
    u64 c_plat_top, c_plat_side, c_plat_front;
    u64 c_ramp_slope, c_ramp_end;
    FloorRect *r;
    SurfRamp *rm;
    V3 p0, p1, p2, p3, q0, q1, q2, q3;

    fa = GS_SETREG_RGBAQ(58, 128, 62, 0x80, 0);
    fb = GS_SETREG_RGBAQ(78, 158, 82, 0x80, 0);

    /* Piso verde en damero 10x10 baldosas de 1024.0f [-5120, 5120] */
    for (iz = 0; iz < GRID; iz++) {
        z0 = -HALF_MAP + (float)iz * TILE;
        z1 = z0 + TILE;
        for (ix = 0; ix < GRID; ix++) {
            x0 = -HALF_MAP + (float)ix * TILE;
            x1 = x0 + TILE;
            col = ((ix + iz) & 1) ? fb : fa;

            add_quad_world(
                v3_make(x0, 0.0f, z0),
                v3_make(x0, 0.0f, z1),
                v3_make(x1, 0.0f, z1),
                v3_make(x1, 0.0f, z0),
                cam, col
            );
        }
    }

    /* Plataforma alta (rects[1]) */
    c_plat_top   = GS_SETREG_RGBAQ(190, 195, 200, 0x80, 0);
    c_plat_side  = GS_SETREG_RGBAQ(120, 128, 138, 0x80, 0);
    c_plat_front = GS_SETREG_RGBAQ(148, 155, 165, 0x80, 0);

    r = &rects[1];
    p0 = v3_make(r->x0, r->y, r->z0);
    p1 = v3_make(r->x0, r->y, r->z1);
    p2 = v3_make(r->x1, r->y, r->z1);
    p3 = v3_make(r->x1, r->y, r->z0);

    q0 = v3_make(r->x0, r->y - 48.0f, r->z0);
    q1 = v3_make(r->x0, r->y - 48.0f, r->z1);
    q2 = v3_make(r->x1, r->y - 48.0f, r->z1);
    q3 = v3_make(r->x1, r->y - 48.0f, r->z0);

    /* Tapa superior e inferior */
    add_quad_world(p0, p1, p2, p3, cam, c_plat_top);
    add_quad_world(q3, q2, q1, q0, cam, c_plat_side);
    /* Costados */
    add_quad_world(q0, p0, p3, q3, cam, c_plat_front);
    add_quad_world(q2, p2, p1, q1, cam, c_plat_front);
    add_quad_world(q1, p1, p0, q0, cam, c_plat_side);
    add_quad_world(q3, p3, p2, q2, cam, c_plat_side);

    /* Dos rampas de surf */
    c_ramp_slope = GS_SETREG_RGBAQ(62, 120, 185, 0x80, 0);
    c_ramp_end   = GS_SETREG_RGBAQ(42, 82, 130, 0x80, 0);

    for (i = 0; i < num_ramps; i++) {
        rm = &ramps[i];

        /* Arista superior (x_base, y_base) */
        p0 = v3_make(rm->x_base, rm->y_base, rm->z0);
        p1 = v3_make(rm->x_base, rm->y_base, rm->z1);
        /* Arista inferior (x_tip, y_tip) */
        p2 = v3_make(rm->x_tip,  rm->y_tip,  rm->z1);
        p3 = v3_make(rm->x_tip,  rm->y_tip,  rm->z0);
        /* Esquina interior inferior del prisma */
        q0 = v3_make(rm->x_base, rm->y_tip,  rm->z0);
        q1 = v3_make(rm->x_base, rm->y_tip,  rm->z1);

        /* Cara inclinada de surf */
        add_quad_world(p0, p1, p2, p3, cam, c_ramp_slope);
        /* Cara vertical trasera */
        add_quad_world(q0, p0, p1, q1, cam, c_ramp_end);
        /* Tapas triangulares */
        add_tri_world(q0, p3, p0, cam, c_ramp_end);
        add_tri_world(q1, p1, p2, cam, c_ramp_end);
    }
}

/* =========================================================
 * Escopeta procedural en primera persona
 * ========================================================= */
static void draw_shotgun(const Cam *cam, const Player *pl)
{
    float ox, oy, oz, recoil, pump_off;
    float bob_x, bob_y;
    u64 c_steel_d, c_steel_l, c_steel_t;
    u64 c_wood_d, c_wood_l, c_wood_t;
    u64 c_flash, c_cap;

    bob_x = sinf(pl->bob_t) * 0.45f * (1.0f - pl->ads * 0.7f);
    bob_y = fabsf(cosf(pl->bob_t)) * 0.35f * (1.0f - pl->ads * 0.7f);

    recoil = 0.0f;
    if (pl->fire_t > 0.45f) {
        recoil = (pl->fire_t - 0.45f) / 0.27f;
    }

    pump_off = 0.0f;
    if (pl->pump_t > 0.0f && pl->pump_t < 0.40f) {
        pump_off = sinf((pl->pump_t / 0.40f) * M_PI) * 3.8f;
    }

    ox = 5.4f * (1.0f - pl->ads) + bob_x;
    oy = -4.6f + pl->ads * 1.35f - bob_y + recoil * 0.55f;
    oz = 11.5f - recoil * 2.4f;

    c_steel_d = GS_SETREG_RGBAQ(58, 62, 70, 0x80, 0);
    c_steel_l = GS_SETREG_RGBAQ(98, 104, 114, 0x80, 0);
    c_steel_t = GS_SETREG_RGBAQ(128, 134, 145, 0x80, 0);
    c_cap     = GS_SETREG_RGBAQ(28, 30, 34, 0x80, 0);

    c_wood_d  = GS_SETREG_RGBAQ(104, 62, 30, 0x80, 0);
    c_wood_l  = GS_SETREG_RGBAQ(138, 86, 44, 0x80, 0);
    c_wood_t  = GS_SETREG_RGBAQ(156, 100, 54, 0x80, 0);

    /* Receptor metalico */
    add_box(cam, ox - 1.1f, oy - 1.1f, oz, ox + 1.1f, oy + 1.0f, oz + 8.5f,
            c_steel_d, c_steel_l, c_steel_t);

    /* Culata de madera */
    add_box(cam, ox - 0.9f, oy - 2.3f, oz - 5.2f, ox + 0.9f, oy - 0.2f, oz + 0.4f,
            c_wood_d, c_wood_l, c_wood_t);

    /* Canon superior */
    add_cyl(cam, ox, oy + 0.55f, 0.52f, oz + 8.0f, oz + 24.5f, 8,
            c_steel_d, c_steel_l, c_cap);

    /* Tubo cargador inferior */
    add_cyl(cam, ox, oy - 0.45f, 0.44f, oz + 8.0f, oz + 21.0f, 8,
            c_steel_d, c_steel_l, c_cap);

    /* Guardamanos (pump) movil */
    add_cyl(cam, ox, oy - 0.45f, 0.78f,
            oz + 11.2f - pump_off, oz + 17.5f - pump_off, 8,
            c_wood_d, c_wood_l, c_wood_d);

    /* Mira frontal */
    add_box(cam, ox - 0.14f, oy + 1.05f, oz + 23.4f,
            ox + 0.14f, oy + 1.45f, oz + 24.0f,
            c_steel_l, c_steel_l, GS_SETREG_RGBAQ(230, 80, 50, 0x80, 0));

    /* Fogonazo */
    if (pl->flash_t > 0.0f) {
        c_flash = GS_SETREG_RGBAQ(255, 220, 90, 0x80, 0);
        add_box(cam, ox - 2.6f, oy - 1.8f, oz + 24.6f,
                ox + 2.6f, oy + 2.8f, oz + 26.8f,
                c_flash, c_flash, GS_SETREG_RGBAQ(255, 250, 200, 0x80, 0));
    }
}

/* =========================================================
 * HUD 2D con rect2d
 * ========================================================= */
static void rect2d(GSGLOBAL *gs, float x, float y, float w, float h, u64 col)
{
    gsKit_prim_sprite(gs, x, y, x + w, y + h, 1, col);
}

static void draw_hud(GSGLOBAL *gs, const Player *pl)
{
    float cx, cy, spd, bar_w;
    u64 c_cross, c_bg, c_fg, c_ammo;
    int i;

    cx = (float)gs->Width * 0.5f;
    cy = (float)gs->Height * 0.5f;

    /* Mira central */
    c_cross = GS_SETREG_RGBAQ(90, 255, 110, 0x80, 0);
    rect2d(gs, cx - 8.0f, cy - 1.0f, 5.0f, 2.0f, c_cross);
    rect2d(gs, cx + 3.0f, cy - 1.0f, 5.0f, 2.0f, c_cross);
    rect2d(gs, cx - 1.0f, cy - 8.0f, 2.0f, 5.0f, c_cross);
    rect2d(gs, cx - 1.0f, cy + 3.0f, 2.0f, 5.0f, c_cross);

    /* Barra de velocidad horizontal */
    spd = sqrtf(pl->vel.x * pl->vel.x + pl->vel.z * pl->vel.z);
    bar_w = clampf(spd / 600.0f, 0.0f, 1.0f) * 120.0f;
    c_bg = GS_SETREG_RGBAQ(20, 24, 28, 0x80, 0);
    c_fg = GS_SETREG_RGBAQ(80, 210, 255, 0x80, 0);
    rect2d(gs, cx - 60.0f, (float)gs->Height - 34.0f, 120.0f, 8.0f, c_bg);
    rect2d(gs, cx - 60.0f, (float)gs->Height - 34.0f, bar_w, 8.0f, c_fg);

    /* Cartuchos de escopeta */
    c_ammo = GS_SETREG_RGBAQ(230, 175, 55, 0x80, 0);
    for (i = 0; i < 8; i++) {
        u64 col = (i < pl->ammo) ? c_ammo : c_bg;
        rect2d(gs, (float)gs->Width - 132.0f + (float)i * 14.0f,
               (float)gs->Height - 40.0f, 9.0f, 18.0f, col);
    }
}

/* =========================================================
 * Inicializacion de DualShock (libpad)
 * ========================================================= */
static void wait_pad_ready(int port, int slot)
{
    int state, last_state;

    last_state = -1;
    state = padGetState(port, slot);
    while (state != PAD_STATE_STABLE && state != PAD_STATE_FINDCTP1) {
        if (state == PAD_STATE_DISCONN) {
            return;
        }
        if (state != last_state) {
            last_state = state;
        }
        state = padGetState(port, slot);
    }
}

static void init_pad(void)
{
    SifInitRpc(0);
    SifLoadModule("rom0:SIO2MAN", 0, NULL);
    SifLoadModule("rom0:PADMAN", 0, NULL);

    padInit(0);
    padPortOpen(0, 0, pad_buf);
    wait_pad_ready(0, 0);
    padSetMainMode(0, 0, PAD_MMODE_DUALSHOCK, PAD_MMODE_LOCK);
    wait_pad_ready(0, 0);
}

static float stick_axis(u8 raw)
{
    float v;

    v = ((float)raw - 128.0f) / 128.0f;
    if (fabsf(v) < 0.16f) return 0.0f;
    return clampf(v, -1.0f, 1.0f);
}

/* =========================================================
 * Punto de entrada principal
 * ========================================================= */
int main(int argc, char *argv[])
{
    GSGLOBAL *gs;
    Cam cam;
    Player pl;
    struct padButtonStatus buttons;
    u16 paddata, pressed;
    float move_x, move_z, look_x, look_y, dt;
    int jump_press, crouch_hold, ads_hold, fire_press, state;

    (void)argc;
    (void)argv;

    init_pad();

    gs = gsKit_init_global();
    gs->PSM = GS_PSM_CT24;
    gs->PSMZ = GS_PSMZ_16S;
    gs->DoubleBuffering = GS_SETTING_ON;
    gs->ZBuffering = GS_SETTING_OFF;

    dmaKit_init(D_CTRL_RELE_OFF, D_CTRL_MFD_OFF, D_CTRL_STS_UNSPEC,
                D_CTRL_STD_OFF, D_CTRL_RCYC_8, 1 << DMA_CHANNEL_GIF);
    dmaKit_chan_init(DMA_CHANNEL_GIF);

    gsKit_init_screen(gs);
    gsKit_mode_switch(gs, GS_ONESHOT);

    cam.sw = (float)gs->Width;
    cam.sh = (float)gs->Height;
    cam.cx = cam.sw * 0.5f;
    cam.cy = cam.sh * 0.5f;
    cam.focal = cam.cx;

    dt = (gs->Mode == GS_MODE_PAL) ? (1.0f / 50.0f) : (1.0f / 60.0f);

    init_map();
    reset_player(&pl);

    for (;;) {
        move_x = 0.0f;
        move_z = 0.0f;
        look_x = 0.0f;
        look_y = 0.0f;
        jump_press = 0;
        crouch_hold = 0;
        ads_hold = 0;
        fire_press = 0;

        state = padGetState(0, 0);
        if (state == PAD_STATE_STABLE || state == PAD_STATE_FINDCTP1) {
            if (padRead(0, 0, &buttons) != 0) {
                paddata = (u16)(0xFFFFu ^ buttons.btns);
                pressed = (u16)(paddata & (u16)(~pad_prev));
                pad_prev = paddata;

                /* Stick izquierdo / cruceta: movimiento */
                move_x = stick_axis(buttons.ljoy_h);
                move_z = -stick_axis(buttons.ljoy_v);
                if (paddata & PAD_LEFT)  move_x -= 1.0f;
                if (paddata & PAD_RIGHT) move_x += 1.0f;
                if (paddata & PAD_UP)    move_z += 1.0f;
                if (paddata & PAD_DOWN)  move_z -= 1.0f;

                /* Stick derecho: mirar */
                look_x = stick_axis(buttons.rjoy_h);
                look_y = -stick_axis(buttons.rjoy_v);

                /* Botones */
                jump_press  = (pressed & PAD_CROSS) != 0;
                crouch_hold = (paddata & PAD_CIRCLE) != 0;
                ads_hold    = (paddata & PAD_L1) != 0;
                fire_press  = (pressed & PAD_R1) != 0;

                if (pressed & PAD_START) {
                    reset_player(&pl);
                }
            }
        }

        update_player(&pl, move_x, move_z, look_x, look_y,
                      jump_press, crouch_hold, ads_hold, fire_press, dt);

        cam.pos = pl.pos;
        cam.yaw = pl.yaw;
        cam.pitch = pl.pitch;
        cam.focal = cam.cx * (1.0f + pl.ads * 0.35f);

        gsKit_clear(gs, GS_SETREG_RGBAQ(115, 165, 220, 0x80, 0));

        /* Pasada del mundo */
        pcount = 0;
        draw_world(&cam);
        flush_polys(gs);

        /* Pasada del arma (siempre por encima del mundo) */
        pcount = 0;
        draw_shotgun(&cam, &pl);
        flush_polys(gs);

        /* HUD 2D */
        draw_hud(gs, &pl);

        gsKit_queue_exec(gs);
        gsKit_sync_flip(gs);
    }

    return 0;
}
