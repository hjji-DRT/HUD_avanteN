#include "vehicle_state.h"
#include "freertos/FreeRTOS.h"

static vehicle_state_t s_vs;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

#define VS_WRITE(stmt) do { portENTER_CRITICAL(&s_mux); stmt; portEXIT_CRITICAL(&s_mux); } while (0)

void vs_init(void)
{
    VS_WRITE((s_vs = (vehicle_state_t){
        .rpm = -1, .speed_kmh = -1, .map_kpa = -1.0f, .baro_kpa = 101.3f, .light_raw = -1, .light_sw = -1, .gear_pos = -1, .in_gear = -1,
    }));
}

void vs_get(vehicle_state_t *out)
{
    portENTER_CRITICAL(&s_mux);
    *out = s_vs;
    portEXIT_CRITICAL(&s_mux);
}

void vs_set_rpm(int rpm)      { VS_WRITE(s_vs.rpm = rpm); }
void vs_set_speed(int kmh)    { VS_WRITE(s_vs.speed_kmh = kmh); }
void vs_set_gear(int gear)    { VS_WRITE(s_vs.gear_pos = gear); }
void vs_set_in_gear(int g)    { VS_WRITE(s_vs.in_gear = g); }
void vs_set_map(float kpa)    { VS_WRITE(s_vs.map_kpa = kpa); }
void vs_set_baro(float kpa)   { VS_WRITE(s_vs.baro_kpa = kpa); }
void vs_set_link(bool ok)     { VS_WRITE(s_vs.link_ok = ok); }
void vs_set_night(bool known, bool night, int light_raw)
{
    VS_WRITE((s_vs.night_known = known, s_vs.night = night, s_vs.light_raw = light_raw));
}

void vs_set_ext(int idx, bool ok, float v)
{
    if (idx < 0 || idx >= VS_X_COUNT) {
        return;
    }
    VS_WRITE((s_vs.ext[idx] = v,
              s_vs.ext_ok = ok ? (s_vs.ext_ok | (1u << idx)) : (s_vs.ext_ok & ~(1u << idx))));
}

void vs_clear_ext(void) { VS_WRITE(s_vs.ext_ok = 0); }

void vs_set_turn(bool l, bool r)
{
    VS_WRITE((s_vs.turn_left = l, s_vs.turn_right = r));
}

void vs_set_light_sw(int v)
{
    VS_WRITE(s_vs.light_sw = v);
}

bool vs_boost_kpa(const vehicle_state_t *s, float *out)
{
    if (s->map_kpa < 0) {
        return false;
    }
    *out = s->map_kpa - s->baro_kpa;
    return true;
}
