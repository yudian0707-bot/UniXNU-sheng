/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Host unit test for ShengTorch.h (channel 0 only, allowlist, RMW read-back,
 * OTST2 derate, open-circuit ignored, short/thermal/lost-state/timeout/sleep guards). */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../ShengTorch.h"

static unsigned gChecks = 0;
#define CHECK(cond) do { \
    if (!(cond)) { \
        fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        exit(1); \
    } \
    gChecks++; \
} while (0)

struct FakeFlash {
    uint8_t reg[256];
    int fail_read_reg;
    int fail_write_reg;
    int corrupt_readback_reg;
    int simulate_otst2_when_lowered;
    unsigned writes;
    unsigned reads;
};

static int fake_read(void *ctx, uint8_t reg, uint8_t *val)
{
    struct FakeFlash *f = (struct FakeFlash *)ctx;
    f->reads++;
    if (f->fail_read_reg == (int)reg) return -1;
    if (reg == ST_REG_STATUS2 && f->simulate_otst2_when_lowered &&
        f->reg[ST_REG_THERM_THR2] == ST_OTST2_MIN) {
        *val = (uint8_t)(f->reg[reg] | ST_STS2_OTST2);
        return 0;
    }
    *val = f->reg[reg];
    return 0;
}

static int fake_write(void *ctx, uint8_t reg, uint8_t val)
{
    struct FakeFlash *f = (struct FakeFlash *)ctx;
    f->writes++;
    if (f->fail_write_reg == (int)reg) return -1;
    f->reg[reg] = (f->corrupt_readback_reg == (int)reg) ? (uint8_t)(val ^ 0x01u) : val;
    return 0;
}

static void init_flash(struct FakeFlash *f)
{
    memset(f, 0, sizeof(*f));
    f->fail_read_reg = -1;
    f->fail_write_reg = -1;
    f->corrupt_readback_reg = -1;
    f->reg[ST_REG_REVISION]   = 0x02u;
    f->reg[ST_REG_TYPE]       = ST_TYPE_FLASH;
    f->reg[ST_REG_SUBTYPE]    = ST_SUBTYPE_4CH;
    f->reg[ST_REG_THERM_THR1] = 0x04u;
    f->reg[ST_REG_THERM_THR2] = 0x05u;
    f->reg[ST_REG_IRES]       = 0x0eu; /* preserve other channels' bits */
    f->reg[ST_REG_CHAN_EN]    = 0x00u;
}

static void test_arbiter_lookup(void)
{
    uint32_t core[0x3000 / 4] = {0};
    uint32_t cnfg[0x4000 / 4] = {0};
    core[0] = BR_VERSION_V7_MIN;
    core[BR_FEATURES / 4] = 64u;
    core[(BR_APID_MAP + 4u * 7u) / 4u] = ((uint32_t)ST_FLASH_PPID << 8);
    cnfg[(BR_CNFG_OWNER + 4u * 7u) / 4u] = 2u; /* other EE */
    core[(BR_APID_MAP + 4u * 12u) / 4u] = ((uint32_t)ST_FLASH_PPID << 8);
    cnfg[(BR_CNFG_OWNER + 4u * 12u) / 4u] = 0u; /* EE 0 */
    struct br_arbiter a = { core, cnfg, 0u };
    struct br_found f = {0u, 0u, 0, 0};
    CHECK(st_find_apid(&a, ST_FLASH_PPID, &f) == 0);
    CHECK(f.apid == 12 && f.owner == 0);
    core[0] = BR_VERSION_V8_MIN;
    CHECK(st_find_apid(&a, ST_FLASH_PPID, &f) == 1);
}

static void test_allowlist_and_math(void)
{
    CHECK(st_itarget_for_ma(5u) == 0u);
    CHECK(st_itarget_for_ma(50u) == 9u);
    CHECK(st_itarget_for_ma(175u) == 34u);
    CHECK(st_itarget_for_ma(250u) == 49u);
    CHECK(st_itarget_for_ma(999u) == 49u);
    CHECK(st_ma_for_itarget(49u) == 250u);

    CHECK(st_writable(ST_REG_CHAN_EN, 0x01u) == 1);
    CHECK(st_writable(ST_REG_CHAN_EN, 0x02u) == 0);
    CHECK(st_writable(ST_REG_CHAN_EN, 0x0fu) == 0);
    CHECK(st_writable(ST_REG_IRES, 0x01u) == 1);
    CHECK(st_writable(ST_REG_IRES, 0x03u) == 0);
    CHECK(st_writable(ST_REG_ITARGET0 + 1u, 0x7fu) == 0);
    CHECK(st_writable(ST_REG_STROBE0 + 1u, 0x7fu) == 0);
    CHECK(st_writable(ST_REG_TIMER0 + 1u, 0xffu) == 0);
    CHECK(st_writable(ST_REG_STATUS1, 0xffu) == 0);
}

static void test_lifecycle_and_guards(void)
{
    struct FakeFlash f;
    init_flash(&f);
    struct st_bus bus = { &f, fake_read, fake_write };
    struct st_survey s;
    st_run_survey(&bus, &s);
    CHECK(s.identity && s.is_flash && s.four_ch && s.complete);
    CHECK(st_write_refusal(&s, 12, 0) == NULL);
    CHECK(st_write_refusal(&s, 12, 1) != NULL);

    /* Refuse if channel 1 is already active. */
    f.reg[ST_REG_CHAN_EN] = 0x02u;
    st_run_survey(&bus, &s);
    CHECK(st_write_refusal(&s, 12, 0) != NULL);
    f.reg[ST_REG_CHAN_EN] = 0x00u;
    st_run_survey(&bus, &s);

    struct st_state st;
    st_init(&st, &bus);
    st_check_boot_state(&st, &s);

    /* On 150 mA for 3 s, verify ch0 bits only and IRES preserves bits 1..3. */
    struct st_outcome o = st_request(&st, 1000u, 150u, 3u);
    CHECK(o.lit == 1 && o.ma == 150u && o.steps.ok);
    CHECK((f.reg[ST_REG_CHAN_EN] & 0x0fu) == 0x01u);
    CHECK((f.reg[ST_REG_IRES] & 0x0fu) == 0x0fu);
    CHECK((f.reg[ST_REG_MODULE_EN] & ST_MODULE_EN_BIT) != 0u);
    CHECK(f.reg[ST_REG_ITARGET0] == st_itarget_for_ma(150u));
    CHECK(f.reg[ST_REG_THERM_THR1] == 0x04u && f.reg[ST_REG_THERM_THR2] == 0x05u);

    /* Open-circuit bit MUST NOT trip the guard. */
    f.reg[ST_REG_STATUS1] = ST_STS1_CH0_OPEN;
    o = st_poll(&st, 2000u);
    CHECK(o.lit == 1 && o.reason == ST_REASON_NONE);

    /* Timeout turns off cleanly. */
    o = st_poll(&st, 4000u);
    CHECK(o.lit == 0 && o.reason == ST_REASON_TIMEOUT && o.steps.ok);
    CHECK((f.reg[ST_REG_CHAN_EN] & 0x01u) == 0u);
    CHECK((f.reg[ST_REG_MODULE_EN] & ST_MODULE_EN_BIT) == 0u);

    /* OTST2 reported only when thresholds are lowered derates hard max to 200 mA. */
    f.reg[ST_REG_STATUS1] = 0u;
    f.reg[ST_REG_STATUS2] = 0u;
    f.simulate_otst2_when_lowered = 1;
    o = st_request(&st, 5000u, 250u, 5u);
    CHECK(o.lit == 1 && o.ceiling_ma == 200u && o.ma == 200u);
    f.simulate_otst2_when_lowered = 0;

    /* OTST2 still asserted at normal thresholds forces immediate fail-closed cleanup. */
    f.reg[ST_REG_STATUS2] = ST_STS2_OTST2;
    o = st_request(&st, 5500u, 100u, 5u);
    CHECK(o.lit == 0 && o.cleaned_up == 1 && o.reason == ST_REASON_PMIC_THERMAL);

    /* Changing level while already lit must succeed without an intervening off. */
    f.reg[ST_REG_STATUS2] = 0u;
    o = st_request(&st, 5600u, 175u, 5u);
    CHECK(o.lit == 1 && o.ma == 175u && !st.need_off);
    /* Short circuit trips guard immediately. */
    o = st_request(&st, 5700u, 100u, 5u);
    CHECK(o.lit == 1 && o.ma == 100u);
    f.reg[ST_REG_STATUS1] = ST_STS1_CH0_SHORT;
    o = st_poll(&st, 6000u);
    CHECK(o.lit == 0 && o.reason == ST_REASON_SHORT_CIRCUIT);

    /* Sleep quiesce turns off and blocks new requests until resume. */
    f.reg[ST_REG_STATUS1] = 0u;
    o = st_request(&st, 7000u, 50u, 0u);
    CHECK(o.lit == 1);
    o = st_quiesce(&st, ST_REASON_SLEEP);
    CHECK(o.lit == 0 && o.reason == ST_REASON_SLEEP);
    o = st_request(&st, 8000u, 50u, 0u);
    CHECK(o.lit == 0 && o.reason == ST_REASON_SLEEP);
    st_resume(&st);
    o = st_request(&st, 9000u, 50u, 0u);
    CHECK(o.lit == 1 && o.ma == 50u);

    /* Lost state trips guard. */
    f.reg[ST_REG_MODULE_EN] = 0u;
    o = st_poll(&st, 9500u);
    CHECK(o.lit == 0 && o.reason == ST_REASON_LOST_STATE);

    /* Readback mismatch cleans up and refuses to stay lit. */
    f.corrupt_readback_reg = ST_REG_CHAN_EN;
    o = st_request(&st, 10000u, 50u, 0u);
    CHECK(o.lit == 0 && o.cleaned_up == 1 && o.reason == ST_REASON_WRITE_FAILED);
    f.corrupt_readback_reg = -1;
}

int main(void)
{
    test_arbiter_lookup();
    test_allowlist_and_math();
    test_lifecycle_and_guards();
    printf("PASS sheng_torch_host: %u checks\n", gChecks);
    return 0;
}
