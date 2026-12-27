/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Fail-closed PM8550 flash-LED torch state machine for sheng (channel 0 only).
 * Pure C11/C++17 freestanding logic built on BootResetCore.h SPMI primitives so
 * both the kernel driver (ShengTorch.cpp) and host unit tests run the same code.
 * Hardware source: hyperOS fdt.dtb /soc/qcom,spmi@c42d000/qcom,pm8550@1/qcom,flash_led@ee00
 *   compatible = "qcom,pm8350c-flash-led", PPID = 0x1ee, type = 0x18, subtype = 0x07
 *   qcom,torch_0 max = 400 mA (sustained 250 mA), led_switch_0 led-mask = 0x01. */
#ifndef SHENG_TORCH_H
#define SHENG_TORCH_H

#include <stddef.h>
#include <stdint.h>
#include "BootResetCore.h"

#ifdef KERNEL
#include <libkern/libkern.h>
#else
#include <stdio.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

enum {
    ST_SPMI_CORE       = 0x0c400000u,
    ST_SPMI_CORE_BYTES = 0x3000u,
    ST_SPMI_CNFG       = 0x0c42d000u,
    ST_SPMI_CNFG_BYTES = 0x4000u,
    ST_SPMI_OBS        = 0x0c440000u,
    ST_SPMI_CHN        = 0x0c500000u,
    ST_SPMI_EE         = 0u,

    ST_FLASH_SID       = 1u,
    ST_FLASH_BASE      = 0xee00u,
    ST_FLASH_PPID      = 0x01eeu,
    ST_TYPE_FLASH      = 0x18u,
    ST_SUBTYPE_4CH     = 0x07u,
    ST_REV_V0P1        = 0x01u,

    ST_REG_REVISION    = 0x00u,
    ST_REG_TYPE        = 0x04u,
    ST_REG_SUBTYPE     = 0x05u,
    ST_REG_STATUS1     = 0x06u,
    ST_REG_STATUS2     = 0x07u,
    ST_REG_STATUS3     = 0x09u,
    ST_REG_INT_RT_STS  = 0x10u,
    ST_REG_TIMER0      = 0x3eu,
    ST_REG_ITARGET0    = 0x42u,
    ST_REG_MODULE_EN   = 0x46u,
    ST_REG_IRES        = 0x49u,
    ST_REG_STROBE0     = 0x4au,
    ST_REG_CHAN_EN     = 0x4eu,
    ST_REG_THERM_THR2  = 0x78u,
    ST_REG_THERM_THR1  = 0x7au,
    ST_REG_TORCH_CLAMP = 0xedu,

    ST_CHANNEL_MASK    = 0x01u,  /* STRICTLY channel 0 only */
    ST_OTHER_MASK      = 0x0eu,  /* channels 1..3 forbidden */
    ST_MODULE_EN_BIT   = 0x80u,
    ST_ITARGET_MASK    = 0x7fu,
    ST_STROBE_MASK     = 0x7fu,
    ST_CLAMP_MASK      = 0x7fu,
    ST_THRSH_MASK      = 0x07u,
    ST_STROBE_SW_HIGH  = 0x01u,  /* software, level, active-high */

    ST_STS1_CH0_SHORT  = 0x01u,
    ST_STS1_CH0_OPEN   = 0x02u,  /* ignored during live guard */
    ST_STS2_VPH_LOW    = 0x01u,
    ST_STS2_CURRENT    = 0x0eu,  /* bcl_ibat | bob_ilim_s1 | bob_ilim_s2 */
    ST_STS2_OTST2      = 0x10u,
    ST_STS2_OTST1      = 0x20u,
    ST_STS2_BOB_THERM  = 0x40u,
    ST_STS2_THERMAL    = 0x70u,

    ST_STEP_MA          = 5u,
    ST_MIN_MA           = 5u,
    ST_HARD_MAX_MA      = 250u,
    ST_DEFAULT_MA       = 175u,
    ST_OTST2_CEILING_MA = 200u,
    ST_OTST1_MIN_V0P1   = 3u,
    ST_OTST1_MIN        = 0u,
    ST_OTST2_MIN        = 0u,
    ST_MAX_SECONDS      = 86400u
};

enum st_reason {
    ST_REASON_NONE = 0,
    ST_REASON_USER,
    ST_REASON_TIMEOUT,
    ST_REASON_BOOT_FOUND_ON,
    ST_REASON_PMIC_THERMAL,
    ST_REASON_PMIC_CURRENT,
    ST_REASON_PMIC_VOLTAGE,
    ST_REASON_SHORT_CIRCUIT,
    ST_REASON_UNREADABLE,
    ST_REASON_LOST_STATE,
    ST_REASON_WRITE_FAILED,
    ST_REASON_SLEEP,
    ST_REASON_SHUTDOWN
};

static inline const char *st_reason_name(enum st_reason r)
{
    switch (r) {
    case ST_REASON_NONE:          return "none";
    case ST_REASON_USER:          return "asked";
    case ST_REASON_TIMEOUT:       return "timeout";
    case ST_REASON_BOOT_FOUND_ON: return "found on at boot";
    case ST_REASON_PMIC_THERMAL:  return "over-temperature";
    case ST_REASON_PMIC_CURRENT:  return "current-limit";
    case ST_REASON_PMIC_VOLTAGE:  return "low-supply";
    case ST_REASON_SHORT_CIRCUIT: return "short-circuit";
    case ST_REASON_UNREADABLE:    return "status unreadable";
    case ST_REASON_LOST_STATE:    return "lost state";
    case ST_REASON_WRITE_FAILED:  return "write/readback failed";
    case ST_REASON_SLEEP:         return "system sleep";
    case ST_REASON_SHUTDOWN:      return "shutdown";
    }
    return "?";
}

struct st_bus {
    void *ctx;
    int (*read)(void *ctx, uint8_t reg, uint8_t *val);   /* returns 0 on ok */
    int (*write)(void *ctx, uint8_t reg, uint8_t val);  /* returns 0 on ok, NULL at level 1 */
};

struct st_survey {
    int identity;
    int is_flash;
    int four_ch;
    int complete;
    uint8_t revision;
    uint8_t type;
    uint8_t subtype;
    uint8_t reg[256];
    uint8_t valid[256];
    uint32_t reads;
    uint32_t failures;
};

struct st_step {
    int ok;
    uint32_t writes;
    uint32_t readbacks;
    uint32_t refused;
    uint8_t failed_reg;
    uint8_t failed_want;
    uint8_t failed_got;
    const char *why;
};

struct st_live {
    int ok;
    int status_ok;
    int module_ok;
    int chan_ok;
    uint8_t status1;
    uint8_t status2;
    uint8_t status3;
    uint8_t rt;
    uint8_t module_en;
    uint8_t chan_en;
};

struct st_outcome {
    int lit;
    uint32_t ma;
    uint32_t ceiling_ma;
    enum st_reason reason;
    struct st_step steps;
    int cleaned_up;
    struct st_step cleanup;
    int sampled;
    struct st_live live;
};

struct st_state {
    struct st_bus bus;
    int lit;
    int need_off;
    uint32_t ma;
    uint32_t unreadable;
    uint8_t itarget;
    uint8_t revision;
    uint64_t deadline_ms;
    enum st_reason last_reason;
    enum st_reason power_block;
    uint8_t cache[256];
    uint8_t known[256];
};

static inline int st_find_apid(const struct br_arbiter *a, uint16_t ppid, struct br_found *f)
{
    f->version = a->core[0];
    f->apids = a->core[BR_FEATURES / 4] & BR_FEATURES_APIDS_MASK;
    f->apid = -1;
    f->owner = -1;
    if (f->version < BR_VERSION_V7_MIN || f->version >= BR_VERSION_V8_MIN) return 1;
    if (!f->apids || f->apids > 1024u) return 2;
    for (uint32_t i = 0; i < f->apids; ++i) {
        uint32_t map = a->core[(BR_APID_MAP + 4u * i) / 4u];
        if (!map || ((map >> 8) & 0xfffu) != ppid) continue;
        int owner = (int)(a->cnfg[(BR_CNFG_OWNER + 4u * i) / 4u] & 7u);
        if (f->apid < 0 || owner == (int)a->ee) {
            f->apid = (int)i;
            f->owner = owner;
        }
    }
    return f->apid < 0 ? 3 : 0;
}

static inline uint32_t st_clamp_ma(uint32_t ma, uint32_t max_ma)
{
    if (max_ma > ST_HARD_MAX_MA) max_ma = ST_HARD_MAX_MA;
    if (max_ma < ST_MIN_MA) max_ma = ST_MIN_MA;
    if (ma < ST_MIN_MA) return ST_MIN_MA;
    if (ma > max_ma) return max_ma;
    return ma;
}

static inline uint8_t st_itarget_for_ma(uint32_t ma)
{
    uint32_t clamped = st_clamp_ma(ma, ST_HARD_MAX_MA);
    uint32_t steps = clamped / ST_STEP_MA;
    return steps > 0u ? (uint8_t)(steps - 1u) : 0u;
}

static inline uint32_t st_ma_for_itarget(uint8_t itarget)
{
    return (uint32_t)(itarget & ST_ITARGET_MASK) * ST_STEP_MA + ST_STEP_MA;
}

static inline int st_writable(uint8_t reg, uint8_t mask)
{
    if (!mask) return 0;
    static const struct { uint8_t reg, mask; } kAllow[] = {
        { ST_REG_TIMER0,      0xffu },
        { ST_REG_ITARGET0,    ST_ITARGET_MASK },
        { ST_REG_MODULE_EN,   ST_MODULE_EN_BIT },
        { ST_REG_IRES,        ST_CHANNEL_MASK },   /* bit 0 ONLY */
        { ST_REG_STROBE0,     ST_STROBE_MASK },
        { ST_REG_CHAN_EN,     ST_CHANNEL_MASK },   /* bit 0 ONLY */
        { ST_REG_TORCH_CLAMP, ST_CLAMP_MASK },
        { ST_REG_THERM_THR1,  ST_THRSH_MASK },
        { ST_REG_THERM_THR2,  ST_THRSH_MASK },
    };
    for (size_t i = 0; i < sizeof(kAllow) / sizeof(kAllow[0]); ++i) {
        if (kAllow[i].reg == reg) return (mask & (uint8_t)~kAllow[i].mask) == 0u;
    }
    return 0;
}

static inline void st_step_fail(struct st_step *r, uint8_t reg, uint8_t want, uint8_t got, const char *why)
{
    if (r->ok) {
        r->ok = 0;
        r->failed_reg = reg;
        r->failed_want = want;
        r->failed_got = got;
        r->why = why;
    }
}

static inline void st_remember(struct st_state *st, uint8_t reg, uint8_t val)
{
    st->cache[reg] = val;
    st->known[reg] = 1u;
}

static inline int st_put(struct st_state *st, struct st_step *r,
                         uint8_t reg, uint8_t mask, uint8_t val, int emergency_off)
{
    if (!st_writable(reg, mask) || (val & (uint8_t)~mask) || !st->bus.write || !st->bus.read) {
        r->refused++;
        st_step_fail(r, reg, val, 0u, "allowlist refused");
        return 0;
    }
    uint8_t old = 0u;
    if (mask != 0xffu) {
        if (st->bus.read(st->bus.ctx, reg, &old) == 0) {
            st_remember(st, reg, old);
        } else if (emergency_off && st->known[reg]) {
            old = st->cache[reg];
        } else {
            st_step_fail(r, reg, val, 0u, "rmw read failed");
            return 0;
        }
    }
    uint8_t next = (uint8_t)((old & (uint8_t)~mask) | val);
    if (st->bus.write(st->bus.ctx, reg, next) != 0) {
        st_step_fail(r, reg, val, 0u, "spmi write failed");
        return 0;
    }
    r->writes++;
    st_remember(st, reg, next);
    uint8_t back = 0u;
    if (st->bus.read(st->bus.ctx, reg, &back) != 0) {
        st_step_fail(r, reg, val, 0u, "readback failed");
        return 0;
    }
    r->readbacks++;
    st_remember(st, reg, back);
    if ((back & mask) != val) {
        st_step_fail(r, reg, val, (uint8_t)(back & mask), "readback mismatch");
        return 0;
    }
    return 1;
}

static inline void st_run_survey(const struct st_bus *bus, struct st_survey *s)
{
    for (size_t i = 0; i < sizeof(*s); ++i) ((uint8_t *)s)[i] = 0u;
    if (!bus || !bus->read) return;
    static const uint8_t kIds[] = { ST_REG_REVISION, ST_REG_TYPE, ST_REG_SUBTYPE };
    for (size_t i = 0; i < sizeof(kIds); ++i) {
        uint8_t v = 0u;
        s->reads++;
        if (bus->read(bus->ctx, kIds[i], &v) != 0) {
            s->failures++;
            return;
        }
        s->reg[kIds[i]] = v;
        s->valid[kIds[i]] = 1u;
    }
    s->identity = 1;
    s->revision = s->reg[ST_REG_REVISION];
    s->type = s->reg[ST_REG_TYPE];
    s->subtype = s->reg[ST_REG_SUBTYPE];
    s->is_flash = (s->type == ST_TYPE_FLASH);
    s->four_ch = (s->is_flash && s->subtype == ST_SUBTYPE_4CH);
    if (!s->four_ch) return;

    static const uint8_t kRegs[] = {
        ST_REG_STATUS1, ST_REG_STATUS2, ST_REG_STATUS3, ST_REG_INT_RT_STS,
        ST_REG_TIMER0, ST_REG_ITARGET0, ST_REG_MODULE_EN, ST_REG_IRES,
        ST_REG_STROBE0, ST_REG_CHAN_EN, ST_REG_THERM_THR2, ST_REG_THERM_THR1,
        ST_REG_TORCH_CLAMP
    };
    s->complete = 1;
    for (size_t i = 0; i < sizeof(kRegs); ++i) {
        uint8_t v = 0u;
        s->reads++;
        if (bus->read(bus->ctx, kRegs[i], &v) != 0) {
            s->failures++;
            s->complete = 0;
            continue;
        }
        s->reg[kRegs[i]] = v;
        s->valid[kRegs[i]] = 1u;
    }
}

static inline const char *st_write_refusal(const struct st_survey *s, int apid, int owner_ee)
{
    if (apid < 0) return "PPID 0x1ee absent from SPMI APID map";
    if (owner_ee != (int)ST_SPMI_EE) return "flash APID owned by another EE";
    if (!s->identity) return "flash identity read failed";
    if (!s->is_flash) return "TYPE is not 0x18 (not flash LED)";
    if (!s->four_ch) return "SUBTYPE is not 0x07 (not 4-ch PM8350C/PM8550)";
    if (!s->complete) return "survey read incomplete";
    if (s->reg[ST_REG_CHAN_EN] & ST_OTHER_MASK) return "channels 1..3 already enabled";
    return NULL;
}

static inline void st_init(struct st_state *st, const struct st_bus *bus)
{
    for (size_t i = 0; i < sizeof(*st); ++i) ((uint8_t *)st)[i] = 0u;
    if (bus) st->bus = *bus;
}

static inline void st_seed(struct st_state *st, const struct st_survey *s)
{
    st->revision = s->revision;
    for (unsigned i = 0; i < 256u; ++i) {
        if (s->valid[i]) st_remember(st, (uint8_t)i, s->reg[i]);
    }
}

static inline void st_zero(void *dst, size_t n)
{
    uint8_t *p = (uint8_t *)dst;
    while (n--) *p++ = 0u;
}

static inline struct st_live st_read_live(const struct st_bus *bus)
{
    struct st_live l;
    st_zero(&l, sizeof(l));
    if (!bus || !bus->read) return l;
    int s1 = bus->read(bus->ctx, ST_REG_STATUS1, &l.status1) == 0;
    int s2 = bus->read(bus->ctx, ST_REG_STATUS2, &l.status2) == 0;
    int s3 = bus->read(bus->ctx, ST_REG_STATUS3, &l.status3) == 0;
    int rt = bus->read(bus->ctx, ST_REG_INT_RT_STS, &l.rt) == 0;
    l.status_ok = s1 && s2 && s3;
    l.module_ok = bus->read(bus->ctx, ST_REG_MODULE_EN, &l.module_en) == 0;
    l.chan_ok = bus->read(bus->ctx, ST_REG_CHAN_EN, &l.chan_en) == 0;
    l.ok = l.status_ok && rt && l.module_ok && l.chan_ok;
    return l;
}

/* Open-circuit bit (ST_STS1_CH0_OPEN) is intentionally ignored to avoid false trips. */
static inline enum st_reason st_judge(const struct st_live *l, uint32_t *unreadable)
{
    if (l->status_ok) {
        if (l->status2 & ST_STS2_THERMAL) return ST_REASON_PMIC_THERMAL;
        if (l->status2 & ST_STS2_CURRENT) return ST_REASON_PMIC_CURRENT;
        if (l->status2 & ST_STS2_VPH_LOW) return ST_REASON_PMIC_VOLTAGE;
        if (l->status1 & ST_STS1_CH0_SHORT) return ST_REASON_SHORT_CIRCUIT;
    }
    if ((l->module_ok && !(l->module_en & ST_MODULE_EN_BIT)) ||
        (l->chan_ok && (l->chan_en & 0x0fu) != ST_CHANNEL_MASK)) {
        return ST_REASON_LOST_STATE;
    }
    if (!l->ok) {
        (*unreadable)++;
        return *unreadable >= 2u ? ST_REASON_UNREADABLE : ST_REASON_NONE;
    }
    *unreadable = 0u;
    return ST_REASON_NONE;
}

static inline struct st_step st_hw_off(struct st_state *st)
{
    struct st_step r = {1, 0u, 0u, 0u, 0u, 0u, 0u, NULL};
    (void)st_put(st, &r, ST_REG_CHAN_EN, ST_CHANNEL_MASK, 0u, 1);
    (void)st_put(st, &r, ST_REG_MODULE_EN, ST_MODULE_EN_BIT, 0u, 1);
    (void)st_put(st, &r, ST_REG_ITARGET0, ST_ITARGET_MASK, 0u, 1);
    return r;
}

static inline int st_thermal_ceiling(struct st_state *st, uint32_t *ceiling_ma, struct st_step *r)
{
    uint8_t thr1 = 0u, thr2 = 0u, status2 = 0u;
    if (!st->bus.read ||
        st->bus.read(st->bus.ctx, ST_REG_THERM_THR1, &thr1) != 0 ||
        st->bus.read(st->bus.ctx, ST_REG_THERM_THR2, &thr2) != 0) {
        st_step_fail(r, ST_REG_THERM_THR1, 0u, 0u, "thermal threshold read failed");
        return 0;
    }
    uint8_t min1 = (st->revision == ST_REV_V0P1) ? ST_OTST1_MIN_V0P1 : ST_OTST1_MIN;
    int lowered = st_put(st, r, ST_REG_THERM_THR1, ST_THRSH_MASK, min1, 0) &&
                  st_put(st, r, ST_REG_THERM_THR2, ST_THRSH_MASK, ST_OTST2_MIN, 0);
    int read_ok = lowered && (st->bus.read(st->bus.ctx, ST_REG_STATUS2, &status2) == 0);
    int rest1 = st_put(st, r, ST_REG_THERM_THR1, ST_THRSH_MASK, (uint8_t)(thr1 & ST_THRSH_MASK), 1);
    int rest2 = st_put(st, r, ST_REG_THERM_THR2, ST_THRSH_MASK, (uint8_t)(thr2 & ST_THRSH_MASK), 1);
    if (!read_ok) {
        st_step_fail(r, ST_REG_STATUS2, 0u, 0u, "status2 thermal read failed");
        return 0;
    }
    if ((status2 & ST_STS2_OTST2) && *ceiling_ma > ST_OTST2_CEILING_MA) {
        *ceiling_ma = ST_OTST2_CEILING_MA;
    }
    return rest1 && rest2;
}

static inline struct st_outcome st_turn_off(struct st_state *st, enum st_reason why)
{
    struct st_outcome o;
    st_zero(&o, sizeof(o));
    o.steps = st_hw_off(st);
    if (!o.steps.ok) {
        struct st_step retry = st_hw_off(st);
        retry.writes += o.steps.writes;
        retry.readbacks += o.steps.readbacks;
        retry.refused += o.steps.refused;
        o.steps = retry;
    }
    if (o.steps.ok) st->need_off = 0;
    st->lit = 0;
    st->ma = 0u;
    st->last_reason = (why == ST_REASON_USER && !o.steps.ok) ? ST_REASON_WRITE_FAILED : why;
    o.reason = st->last_reason;
    return o;
}

static inline struct st_outcome st_check_boot_state(struct st_state *st, const struct st_survey *s)
{
    struct st_outcome o;
    st_zero(&o, sizeof(o));
    st_seed(st, s);
    int ch0_on = (s->reg[ST_REG_CHAN_EN] & ST_CHANNEL_MASK) != 0u;
    int mod_on = (s->reg[ST_REG_MODULE_EN] & ST_MODULE_EN_BIT) != 0u;
    if (!ch0_on && !mod_on) return o;
    if (st->power_block == ST_REASON_NONE) return st_turn_off(st, ST_REASON_BOOT_FOUND_ON);
    st->need_off = 1;
    st->last_reason = ST_REASON_BOOT_FOUND_ON;
    return o;
}

static inline struct st_outcome st_poll(struct st_state *st, uint64_t now_ms)
{
    struct st_outcome o;
    st_zero(&o, sizeof(o));
    if (st->power_block != ST_REASON_NONE || (!st->lit && !st->need_off)) return o;
    if (!st->lit) return st_turn_off(st, st->last_reason);
    if (now_ms >= st->deadline_ms) {
        o = st_turn_off(st, ST_REASON_TIMEOUT);
        return o;
    }
    o.live = st_read_live(&st->bus);
    o.sampled = 1;
    enum st_reason bad = st_judge(&o.live, &st->unreadable);
    if (bad != ST_REASON_NONE) {
        o.steps = st_turn_off(st, bad).steps;
        o.reason = bad;
        return o;
    }
    o.lit = 1;
    o.ma = st->ma;
    return o;
}

static inline struct st_outcome st_request(struct st_state *st, uint64_t now_ms,
                                           uint32_t ma, uint32_t seconds)
{
    if (ma == 0u) return st_turn_off(st, ST_REASON_USER);
    struct st_outcome o;
    st_zero(&o, sizeof(o));
    o.ceiling_ma = ST_HARD_MAX_MA;
    if (st->power_block != ST_REASON_NONE) {
        o.reason = st->power_block;
        o.lit = st->lit;
        o.ma = st->ma;
        return o;
    }
    if (st->need_off && !st->lit) {
        o = st_poll(st, now_ms);
        o.reason = ST_REASON_WRITE_FAILED;
        return o;
    }
    struct st_step derate = {1, 0u, 0u, 0u, 0u, 0u, 0u, NULL};
    if (!st_thermal_ceiling(st, &o.ceiling_ma, &derate)) {
        o.steps = derate;
        o.reason = ST_REASON_WRITE_FAILED;
        return o;
    }
    uint32_t clamped_ma = st_clamp_ma(ma, o.ceiling_ma);
    uint8_t itarget = st_itarget_for_ma(clamped_ma);
    uint8_t clamp = st_itarget_for_ma(ST_HARD_MAX_MA);
    if (itarget > clamp) itarget = clamp;

    uint8_t other_en = 0u;
    struct st_step r = {1, 0u, 0u, 0u, 0u, 0u, 0u, NULL};
    if (st->bus.read(st->bus.ctx, ST_REG_CHAN_EN, &other_en) != 0) {
        st_step_fail(&r, ST_REG_CHAN_EN, 0u, 0u, "chan_en pre-read failed");
    } else if (other_en & ST_OTHER_MASK) {
        r.refused++;
        st_step_fail(&r, ST_REG_CHAN_EN, 0u, (uint8_t)(other_en & ST_OTHER_MASK), "channels 1..3 active");
    } else {
        st->need_off = 1;
        int ok = st_put(st, &r, ST_REG_CHAN_EN, ST_CHANNEL_MASK, 0u, 0) &&
                 st_put(st, &r, ST_REG_MODULE_EN, ST_MODULE_EN_BIT, 0u, 0) &&
                 st_put(st, &r, ST_REG_STROBE0, ST_STROBE_MASK, ST_STROBE_SW_HIGH, 0) &&
                 st_put(st, &r, ST_REG_TORCH_CLAMP, ST_CLAMP_MASK, clamp, 0) &&
                 st_put(st, &r, ST_REG_ITARGET0, ST_ITARGET_MASK, itarget, 0) &&
                 st_put(st, &r, ST_REG_IRES, ST_CHANNEL_MASK, ST_CHANNEL_MASK, 0) &&
                 st_put(st, &r, ST_REG_TIMER0, 0xffu, 0u, 0) &&
                 st_put(st, &r, ST_REG_MODULE_EN, ST_MODULE_EN_BIT, ST_MODULE_EN_BIT, 0) &&
                 st_put(st, &r, ST_REG_CHAN_EN, ST_CHANNEL_MASK, ST_CHANNEL_MASK, 0);
        (void)ok;
    }
    r.writes += derate.writes;
    r.readbacks += derate.readbacks;
    r.refused += derate.refused;
    o.steps = r;

    enum st_reason bad = ST_REASON_WRITE_FAILED;
    if (o.steps.ok) {
        uint32_t unread = 0u;
        o.live = st_read_live(&st->bus);
        o.sampled = 1;
        bad = st_judge(&o.live, &unread);
        if (bad == ST_REASON_NONE && !o.live.ok) bad = ST_REASON_UNREADABLE;
    }
    if (bad != ST_REASON_NONE) {
        o.cleanup = st_turn_off(st, bad).steps;
        o.cleaned_up = 1;
        o.reason = bad;
        return o;
    }
    st->lit = 1;
    st->need_off = 0;
    st->ma = st_ma_for_itarget(itarget);
    st->itarget = itarget;
    st->unreadable = 0u;
    if (seconds > ST_MAX_SECONDS) seconds = ST_MAX_SECONDS;
    st->deadline_ms = seconds ? (now_ms + (uint64_t)seconds * 1000ull) : UINT64_MAX;
    o.lit = 1;
    o.ma = st->ma;
    return o;
}

static inline struct st_outcome st_quiesce(struct st_state *st, enum st_reason why)
{
    struct st_outcome o;
    st_zero(&o, sizeof(o));
    if (st->power_block != ST_REASON_SHUTDOWN) st->power_block = why;
    if (st->lit || st->need_off) return st_turn_off(st, st->power_block);
    return o;
}

static inline void st_resume(struct st_state *st)
{
    if (st->power_block == ST_REASON_SLEEP) st->power_block = ST_REASON_NONE;
}

static inline void st_describe(const struct st_state *st, uint64_t now_ms, char *out, size_t size)
{
    if (!out || size < 2u) return;
    if (st->lit && st->deadline_ms != UINT64_MAX) {
        uint64_t left = st->deadline_ms > now_ms ? (st->deadline_ms - now_ms + 999ull) / 1000ull : 0ull;
        snprintf(out, size, "on %u mA (ch0, itarget %u), off in %llu s",
                 st->ma, st->itarget, (unsigned long long)left);
    } else if (st->lit) {
        snprintf(out, size, "on %u mA (ch0, itarget %u)", st->ma, st->itarget);
    } else if (st->need_off) {
        snprintf(out, size, "off unconfirmed (%s)", st_reason_name(st->last_reason));
    } else if (st->last_reason == ST_REASON_NONE) {
        snprintf(out, size, "off");
    } else {
        snprintf(out, size, "off (%s)", st_reason_name(st->last_reason));
    }
}

#ifdef __cplusplus
}
#endif

#endif /* SHENG_TORCH_H */
