/* TMC2209 single-wire UART protocol (datasheet rev 1.08, sections 4 and 5).
 * Pure C: datagram building/parsing, CRC8, register values. The platform sends
 * the bytes (the single-wire bus echoes our own request back first). */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define TMC_SYNC          0x05u
#define TMC_MASTER_ADDR   0xFFu
#define TMC_WRITE_LEN     8u
#define TMC_READ_REQ_LEN  4u
#define TMC_READ_REPLY_LEN 8u

/* Registers */
#define TMC_REG_GCONF       0x00u
#define TMC_REG_GSTAT       0x01u
#define TMC_REG_IFCNT       0x02u
#define TMC_REG_IOIN        0x06u
#define TMC_REG_IHOLD_IRUN  0x10u
#define TMC_REG_TPOWERDOWN  0x11u
#define TMC_REG_TSTEP       0x12u
#define TMC_REG_TPWMTHRS    0x13u
#define TMC_REG_TCOOLTHRS   0x14u
#define TMC_REG_VACTUAL     0x22u
#define TMC_REG_SGTHRS      0x40u
#define TMC_REG_SG_RESULT   0x41u
#define TMC_REG_COOLCONF    0x42u
#define TMC_REG_CHOPCONF    0x6Cu
#define TMC_REG_DRV_STATUS  0x6Fu
#define TMC_REG_PWMCONF     0x70u

/* GCONF bits */
#define TMC_GCONF_EN_SPREADCYCLE   (1u << 2)
#define TMC_GCONF_SHAFT            (1u << 3)
#define TMC_GCONF_PDN_DISABLE      (1u << 6)   /* PDN_UART pin used for UART */
#define TMC_GCONF_MSTEP_REG_SELECT (1u << 7)   /* microsteps from MRES, not MS1/MS2 */
#define TMC_GCONF_MULTISTEP_FILT   (1u << 8)

uint8_t tmc_crc8(const uint8_t *data, uint8_t len);

void tmc_build_write(uint8_t slave, uint8_t reg, uint32_t value, uint8_t out[TMC_WRITE_LEN]);
void tmc_build_read(uint8_t slave, uint8_t reg, uint8_t out[TMC_READ_REQ_LEN]);
/* Validate an 8-byte read reply (sync, master address, register, CRC). */
bool tmc_parse_reply(const uint8_t in[TMC_READ_REPLY_LEN], uint8_t reg, uint32_t *value);

/* ---- register value helpers ---- */

/* Microsteps (1..256, power of two) -> MRES field (0 = 256 ... 8 = full step). Returns -1 if invalid. */
int tmc_mres_from_microsteps(uint16_t microsteps);

typedef struct {
    uint8_t cs;        /* current scale 0..31 */
    bool vsense;       /* true: high-sensitivity (0.180 V full scale) */
    uint16_t actual_ma;/* resulting RMS current */
} tmc_current_t;

/* RMS current in mA -> current scale for a sense resistor in milliohms
 * (BTT TMC2209 V1.3: 110 mOhm). Prefers vsense=1 for low currents (better resolution).
 * Clamps to the achievable range. */
tmc_current_t tmc_current_from_ma(uint16_t ma_rms, uint16_t rsense_mohm);
/* Current scale for a fixed vsense range (vsense is global in CHOPCONF). */
uint8_t tmc_cs_for(uint16_t ma_rms, uint16_t rsense_mohm, bool vsense);

uint32_t tmc_gconf_value(bool shaft_invert);
uint32_t tmc_chopconf_value(uint16_t microsteps, bool vsense);
uint32_t tmc_ihold_irun_value(uint8_t ihold, uint8_t irun, uint8_t iholddelay);

typedef struct {
    bool otpw, ot, s2ga, s2gb, s2vsa, s2vsb, ola, olb, stst;
    uint8_t cs_actual;
} tmc_drv_status_t;

tmc_drv_status_t tmc_decode_drv_status(uint32_t v);
/* Overtemperature or a short: stop and report a driver fault. */
bool tmc_drv_status_fault(const tmc_drv_status_t *s);
