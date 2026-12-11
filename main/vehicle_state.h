#pragma once
#include <stdbool.h>
#include <stdint.h>

/* Slowly changing engine values for the second page (standard OBD PIDs). */
enum {
    VS_X_COOLANT,   /* 05, C */
    VS_X_INTAKE,    /* 0F, C */
    VS_X_AMBIENT,   /* 46, C */
    VS_X_CATALYST,  /* 3C, C, ECU estimate */
    VS_X_BATTERY,   /* 42, V */
    VS_X_FUEL,      /* 2F, % */
    VS_X_LOAD,      /* 04, % */
    VS_X_THROTTLE,  /* 11, % */
    VS_X_TIMING,    /* 0E, degrees before TDC */
    VS_X_STFT,      /* 06, % */
    VS_X_LTFT,      /* 07, % */
    VS_X_RAIL,      /* 59, MPa, fuel rail pressure */
    VS_X_PEDAL,     /* 49, %, accelerator pedal D */
    VS_X_AFR,       /* 34, air-fuel ratio (lambda x 14.7) */
    VS_X_AFR_TGT,   /* 44, commanded air-fuel ratio */
    VS_X_OIL,       /* ECM DID E091 byte 123, C */
    VS_X_EGT,       /* ECM DID E091 bytes 141-142 LE x 0.05, C: exhaust temperature (estimate) */
    VS_X_COUNT
};

/* Latest values from the car. Written by the OBD task, read by the UI. */
typedef struct {
    int   rpm;          /* -1 = unknown */
    int   speed_kmh;    /* -1 = unknown */
    int   gear_pos;     /* ECU gear (from speed/rpm): 0 = none, 1..6, -1 = unknown */
    int   in_gear;      /* neutral switch: 0 = neutral, 1 = in gear, -1 = unknown */
    float map_kpa;      /* intake manifold absolute pressure, <0 = unknown */
    float baro_kpa;     /* barometric pressure */
    bool  turn_left;
    bool  turn_right;
    bool  link_ok;      /* ECU answered recently */
    bool  night;        /* dimming: lamps on / sensor dark */
    bool  night_known;  /* false until the lamp or sensor answered */
    int   light_raw;    /* last light sensor value, -1 = unknown */
    int   light_sw;     /* light switch byte (CN7 N 0x7A6 B303 byte 4), -1 = unknown */
    float ext[VS_X_COUNT];
    uint32_t ext_ok;    /* bit per VS_X_* entry: value is valid */
} vehicle_state_t;

void vs_init(void);
void vs_get(vehicle_state_t *out);

void vs_set_rpm(int rpm);
void vs_set_speed(int kmh);
void vs_set_gear(int gear);
void vs_set_in_gear(int in_gear);
void vs_set_map(float kpa);
void vs_set_baro(float kpa);
void vs_set_turn(bool left, bool right);
void vs_set_light_sw(int v);
void vs_set_link(bool ok);
void vs_set_night(bool known, bool night, int light_raw);
void vs_set_ext(int idx, bool ok, float v);
void vs_clear_ext(void);

/* Boost in kPa relative to ambient. Returns false when unknown. */
bool vs_boost_kpa(const vehicle_state_t *s, float *out);
