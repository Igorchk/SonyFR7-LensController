#include "tmc2209.h"

#include <math.h>

uint8_t tmc_crc8(const uint8_t *data, uint8_t len)
{
    uint8_t crc = 0;
    for (uint8_t i = 0; i < len; i++) {
        uint8_t b = data[i];
        for (int j = 0; j < 8; j++) {
            if (((crc >> 7) ^ (b & 0x01u)) != 0) {
                crc = (uint8_t)((crc << 1) ^ 0x07u);
            } else {
                crc = (uint8_t)(crc << 1);
            }
            b >>= 1;
        }
    }
    return crc;
}

void tmc_build_write(uint8_t slave, uint8_t reg, uint32_t value, uint8_t out[TMC_WRITE_LEN])
{
    out[0] = TMC_SYNC;
    out[1] = slave;
    out[2] = (uint8_t)(reg | 0x80u);
    out[3] = (uint8_t)(value >> 24);
    out[4] = (uint8_t)(value >> 16);
    out[5] = (uint8_t)(value >> 8);
    out[6] = (uint8_t)value;
    out[7] = tmc_crc8(out, 7);
}

void tmc_build_read(uint8_t slave, uint8_t reg, uint8_t out[TMC_READ_REQ_LEN])
{
    out[0] = TMC_SYNC;
    out[1] = slave;
    out[2] = (uint8_t)(reg & 0x7Fu);
    out[3] = tmc_crc8(out, 3);
}

bool tmc_parse_reply(const uint8_t in[TMC_READ_REPLY_LEN], uint8_t reg, uint32_t *value)
{
    if (in[0] != TMC_SYNC || in[1] != TMC_MASTER_ADDR || in[2] != (reg & 0x7Fu)) {
        return false;
    }
    if (tmc_crc8(in, 7) != in[7]) {
        return false;
    }
    *value = ((uint32_t)in[3] << 24) | ((uint32_t)in[4] << 16) | ((uint32_t)in[5] << 8) | in[6];
    return true;
}

int tmc_mres_from_microsteps(uint16_t microsteps)
{
    for (int mres = 0; mres <= 8; mres++) {
        if ((256u >> mres) == microsteps) {
            return mres;
        }
    }
    return -1;
}

/* I_rms = (CS + 1) / 32 * Vfs / (Rsense + 20 mOhm) / sqrt(2)   (datasheet 9.1) */
static float irms_ma(uint8_t cs, bool vsense, uint16_t rsense_mohm)
{
    const float vfs = vsense ? 0.180f : 0.325f;
    return ((float)cs + 1.0f) / 32.0f * vfs / ((float)(rsense_mohm + 20u) / 1000.0f) / 1.41421356f * 1000.0f;
}

uint8_t tmc_cs_for(uint16_t ma_rms, uint16_t rsense_mohm, bool vsense)
{
    int cs = (int)lroundf((float)ma_rms / irms_ma(31, vsense, rsense_mohm) * 32.0f) - 1;
    if (cs < 0) cs = 0;
    if (cs > 31) cs = 31;
    return (uint8_t)cs;
}

tmc_current_t tmc_current_from_ma(uint16_t ma_rms, uint16_t rsense_mohm)
{
    tmc_current_t r = {0, true, 0};
    for (int vs = 1; vs >= 0; vs--) {
        const bool vsense = vs == 1;
        const float full = irms_ma(31, vsense, rsense_mohm);
        if ((float)ma_rms > full && vsense) {
            continue;                    /* needs the low-sensitivity range */
        }
        int cs = (int)lroundf((float)ma_rms / full * 32.0f) - 1;
        if (cs < 0) cs = 0;
        if (cs > 31) cs = 31;
        r.cs = (uint8_t)cs;
        r.vsense = vsense;
        r.actual_ma = (uint16_t)lroundf(irms_ma(r.cs, vsense, rsense_mohm));
        return r;
    }
    return r;
}

uint32_t tmc_gconf_value(bool shaft_invert)
{
    /* StealthChop (en_SpreadCycle = 0), UART control, MRES from register, step filter. */
    return TMC_GCONF_PDN_DISABLE | TMC_GCONF_MSTEP_REG_SELECT | TMC_GCONF_MULTISTEP_FILT |
           (shaft_invert ? TMC_GCONF_SHAFT : 0u);
}

uint32_t tmc_chopconf_value(uint16_t microsteps, bool vsense)
{
    int mres = tmc_mres_from_microsteps(microsteps);
    if (mres < 0) mres = 2;               /* 64 microsteps */
    uint32_t v = 0x10000053u;             /* reset default: TOFF=3, HSTRT=5, HEND=0, intpol=1 */
    v &= ~(0xFu << 24);
    v |= (uint32_t)mres << 24;
    if (vsense) {
        v |= (1u << 17);
    }
    return v;
}

uint32_t tmc_ihold_irun_value(uint8_t ihold, uint8_t irun, uint8_t iholddelay)
{
    return (uint32_t)(ihold & 0x1Fu) | ((uint32_t)(irun & 0x1Fu) << 8) | ((uint32_t)(iholddelay & 0x0Fu) << 16);
}

tmc_drv_status_t tmc_decode_drv_status(uint32_t v)
{
    tmc_drv_status_t s = {
        .otpw = (v >> 0) & 1u, .ot = (v >> 1) & 1u, .s2ga = (v >> 2) & 1u, .s2gb = (v >> 3) & 1u,
        .s2vsa = (v >> 4) & 1u, .s2vsb = (v >> 5) & 1u, .ola = (v >> 6) & 1u, .olb = (v >> 7) & 1u,
        .stst = (v >> 31) & 1u, .cs_actual = (uint8_t)((v >> 16) & 0x1Fu),
    };
    return s;
}

bool tmc_drv_status_fault(const tmc_drv_status_t *s)
{
    return s->ot || s->s2ga || s->s2gb || s->s2vsa || s->s2vsb;
}
