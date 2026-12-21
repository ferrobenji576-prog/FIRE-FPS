// FIRE-FPS - PS2 SURF
// PS2SDK + gsKit
// Controles:
// Stick izquierdo: movimiento
// X: saltar
// O: agacharse
// R1: disparar
// START: reiniciar

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <kernel.h>
#include <sifrpc.h>
#include <libpad.h>
#include <gsKit.h>
#include <dmaKit.h>

#define PI 3.14159265f
#define GRAVITY 800.0f
#define JUMP_SPEED 268.33f
#define MAX_SPEED 250.0f
#define ACCEL 10.0f
#define AIR_ACCEL 100.0f
#define FRICTION 4.0f
#define DT (1.0f / 60.0f)

#define SCREEN_W 640.0f
#define SCREEN_H 448.0f

static GSGLOBAL *gsGlobal;
static char padBuf[256] __attribute__((aligned(64)));

typedef struct {
    float x, y, z;
} Vec3;

typedef struct {
    Vec3 pos;
    Vec3 vel;
    float yaw;
    float pitch;
    int grounded;
    int duck;
} Player;

static Player player;

static float speed_value;
static float weapon_flash;
static float fire_timer;

static void reset_player(void)
{
    player.pos.x = 0.0f;
    player.pos.y = 900.0f;
    player.pos.z = 0.0f;

    player.vel.x = 0.0f;
    player.vel.y = 0.0f;
    player.vel.z = 0.0f;

    player.yaw = 0.0f;
    player.pitch = 0.0f;
    player.grounded = 0;
    player.duck = 0;

    speed_value = 0.0f;
    weapon_flash = 0.0f;
    fire_timer = 0.0f;
}

static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static void accelerate(float *vx, float *vz,
                       float wishx, float wishz,
                       float wishspeed, float accel)
{
    float currentspeed;
    float addspeed;
    float accelspeed;
    float len;

    len = sqrtf(wishx * wishx + wishz * wishz);

    if (len < 0.001f) return;

    wishx /= len;
    wishz /= len;

    currentspeed = (*vx * wishx) + (*vz * wishz);
    addspeed = wishspeed - currentspeed;

    if (addspeed <= 0.0f) return;

    accelspeed = accel * DT * wishspeed;

    if (accelspeed > addspeed)
        accelspeed = addspeed;

    *vx += accelspeed * wishx;
    *vz += accelspeed * wishz;
}

static void apply_friction(void)
{
    float speed;
    float drop;
    float newspeed;

    speed = sqrtf(player.vel.x * player.vel.x +
                  player.vel.z * player.vel.z);

    if (speed < 0.1f) {
        player.vel.x = 0.0f;
        player.vel.z = 0.0f;
        return;
    }

    drop = speed * FRICTION * DT;
    newspeed = speed - drop;

    if (newspeed < 0.0f)
        newspeed = 0.0f;

    newspeed /= speed;

    player.vel.x *= newspeed;
    player.vel.z *= newspeed;
}

static void update_pad(void)
{
    struct padButtonStatus buttons;
    int state;
    int lx;
    int ly;
    float mx;
    float mz;
    float forward;
    float right;
    float wishx;
    float wishz;

    state = padGetState(0, 0);

    if (state != PAD_STATE_STABLE &&
        state != PAD_STATE_FINDCTP1)
        return;

    if (padRead(0, 0, &buttons) == 0)
        return;

    lx = buttons.ljoy_h - 128;
    ly = buttons.ljoy_v - 128;

    mx = 0.0f;
    mz = 0.0f;

    if (abs(lx) > 18)
        mx = (float)lx / 128.0f;

    if (abs(ly) > 18)
        mz = -(float)ly / 128.0f;

    player.yaw +=
        ((float)buttons.rjoy_h - 128.0f) * 0.0008f;

    player.pitch +=
        ((float)buttons.rjoy_v - 128.0f) * 0.0005f;

    player.pitch = clampf(player.pitch, -1.2f, 1.2f);

    if (!(buttons.btns & PAD_START))
        reset_player();

    player.duck = !(buttons.btns & PAD_CIRCLE);

    forward = cosf(player.yaw);
    right = sinf(player.yaw);

    wishx = mx * right + mz * forward;
    wishz = mz * -right + mx * forward;

    if (player.grounded)
        apply_friction();

    if (player.duck)
        accelerate(&player.vel.x, &player.vel.z,
                   wishx, wishz, MAX_SPEED * 0.45f, ACCEL);
    else
        accelerate(&player.vel.x, &player.vel.z,
                   wishx, wishz, MAX_SPEED,
                   player.grounded ? ACCEL : AIR_ACCEL);

    if (!(buttons.btns & PAD_CROSS) && player.grounded) {
        player.vel.y = JUMP_SPEED;
        player.grounded = 0;
    }

    if (!(buttons.btns & PAD_R1) && fire_timer <= 0.0f) {
        weapon_flash = 0.12f;
        fire_timer = 0.85f;
    }
}

static void update_physics(void)
{
    float nextx;
    float nexty;
    float nextz;
    float ramp_height;

    player.vel.y -= GRAVITY * DT;

    nextx = player.pos.x + player.vel.x * DT;
    nexty = player.pos.y + player.vel.y * DT;
    nextz = player.pos.z + player.vel.z * DT;

    // Plataforma de inicio
    if (nextz > -500.0f &&
        nexty < 900.0f &&
        nexty > 850.0f) {
        nexty = 900.0f;
        player.vel.y = 0.0f;
        player.grounded = 1;
    } else {
        player.grounded = 0;
    }

    // Rampa izquierda
    if (nextz <= -500.0f &&
        nextz >= -5300.0f &&
        nextx < -72.0f &&
        nextx > -472.0f) {

        ramp_height = 900.0f -
            ((-nextz - 500.0f) * 0.15f);

        if (nexty < ramp_height) {
            nexty = ramp_height;
            player.vel.y = 0.0f;
            player.grounded = 1;
        }
    }

    // Rampa derecha
    if (nextz <= -500.0f &&
        nextz >= -5300.0f &&
        nextx > 72.0f &&
        nextx < 472.0f) {

        ramp_height = 900.0f -
            ((-nextz - 500.0f) * 0.15f);

        if (nexty < ramp_height) {
            nexty = ramp_height;
            player.vel.y = 0.0f;
            player.grounded = 1;
        }
    }

    player.pos.x = nextx;
    player.pos.y = nexty;
    player.pos.z = nextz;

    if (player.pos.y < -1500.0f)
        reset_player();

    speed_value = sqrtf(
        player.vel.x * player.vel.x +
        player.vel.z * player.vel.z);

    if (fire_timer > 0.0f)
        fire_timer -= DT;

    if (weapon_flash > 0.0f)
        weapon_flash -= DT;
}

static void draw_rect(float x1, float y1,
                      float x2, float y2,
                      u64 color)
{
    gsKit_prim_sprite(gsGlobal,
        x1, y1, 1,
        x2, y2, 1,
        color);
}

static void draw_world(void)
{
    // Cielo
    draw_rect(0, 0, SCREEN_W, 230,
              GS_SETREG_RGBA(74, 115, 170, 0x80));

    // Suelo
    draw_rect(0, 230, SCREEN_W, SCREEN_H,
              GS_SETREG_RGBA(35, 45, 60, 0x80));

    // Rampas
    draw_rect(0, 260, 190, 448,
              GS_SETREG_RGBA(80, 100, 125, 0x80));

    draw_rect(450, 260, 640, 448,
              GS_SETREG_RGBA(80, 100, 125, 0x80));

    // Plataforma
    draw_rect(210, 210, 430, 250,
              GS_SETREG_RGBA(120, 130, 145, 0x80));
}

static void draw_crosshair(void)
{
    u64 white;

    white = GS_SETREG_RGBA(255, 255, 255, 0x80);

    draw_rect(316, 220, 324, 228, white);
    draw_rect(307, 223, 314, 225, white);
    draw_rect(326, 223, 333, 225, white);
    draw_rect(319, 211, 321, 218, white);
    draw_rect(319, 230, 321, 237, white);
}

static void draw_weapon(void)
{
    u64 dark;
    u64 metal;

    dark = GS_SETREG_RGBA(20, 20, 25, 0x80);
    metal = GS_SETREG_RGBA(100, 105, 115, 0x80);

    draw_rect(430, 330, 570, 420, dark);
    draw_rect(455, 310, 540, 365, metal);
    draw_rect(480, 365, 525, 448, dark);

    if (weapon_flash > 0.0f) {
        draw_rect(520, 245, 590, 315,
                  GS_SETREG_RGBA(255, 190, 50, 0x80));
    }
}

static void draw_hud(void)
{
    char text[64];
    u64 white;
    int bars;
    int i;

    white = GS_SETREG_RGBA(255, 255, 255, 0x80);

    draw_rect(12, 12, 190, 48,
              GS_SETREG_RGBA(0, 0, 0, 0x80));

    draw_rect(20, 20, 26, 40, white);

    bars = (int)(speed_value / 15.0f);

    if (bars > 20)
        bars = 20;

    for (i = 0; i < bars; i++) {
        draw_rect(35 + i * 7, 30,
                  40 + i * 7, 38,
                  GS_SETREG_RGBA(80, 220, 130, 0x80));
    }

    sprintf(text, "FIRE FPS - SURF");
    (void)text;
}

int main(int argc, char *argv[])
{
    (void)argc;
    (void)argv;

    SifInitRpc(0);

    dmaKit_init(D_CTRL_RELE_OFF,
                D_CTRL_MFD_OFF,
                D_CTRL_STS_UNSPEC,
                D_CTRL_STD_UNSPEC,
                D_CTRL_RCYC_8,
                1 << DMA_CHANNEL_GIF);

    dmaKit_chan_init(DMA_CHANNEL_GIF);

    gsGlobal = gsKit_init_global(
        GS_MODE_NTSC,
        GS_PSM_CT24);

    gsKit_init_screen(gsGlobal);
    gsKit_mode_switch(gsGlobal, GS_ON);

    padInit(0);
    padPortOpen(0, 0, padBuf);

    reset_player();

    while (1) {
        update_pad();
        update_physics();

        gsKit_clear(gsGlobal,
            GS_SETREG_RGBA(15, 20, 30, 0x80));

        draw_world();
        draw_crosshair();
        draw_weapon();
        draw_hud();

        gsKit_queue_exec(gsGlobal);
        gsKit_sync_flip(gsGlobal);
    }

    return 0;
}
