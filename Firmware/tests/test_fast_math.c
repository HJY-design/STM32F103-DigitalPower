/* Exact arithmetic oracle: native / versus the high-power divider and decode. */
#include "fast_div.h"
#include "measurement.h"
#include <stdio.h>
#include <string.h>

static unsigned checks, failures;
static uint64_t random_state = 0x80245137a59d32c7ULL;
static uint64_t next_random(void)
{
    random_state ^= random_state << 13;
    random_state ^= random_state >> 7;
    random_state ^= random_state << 17;
    return random_state;
}
#define CHECK(x) do { ++checks; if (!(x)) { ++failures; if(failures<5) printf("FAIL line %u\n",(unsigned)__LINE__); } } while (0)
static int32_t gain(int32_t value, uint32_t q15)
{
    return (int32_t)((int64_t)value * q15 / PSU_GAIN_ONE_Q15);
}
static void decode_reference(const uint16_t *raw, const psu_calibration_t *c,
                             uint32_t now, psu_measurement_t *m)
{
    uint32_t vdda; int32_t uv; unsigned n;
    memset(m,0,sizeof(*m)); memcpy(m->raw,raw,sizeof(m->raw)); m->sample_ms=now;
    if(raw[5]<900U || raw[5]>2400U) return;
    vdda=(uint32_t)((uint64_t)c->vrefint_uv*4095U/raw[5]);
    m->vdda_mv=(int32_t)((vdda+500U)/1000U);
    for(n=0;n<5U;++n) if(raw[n]>=4050U) return;
    m->vout_mv=gain((int32_t)((uint64_t)raw[0]*vdda*
        (PSU_VOUT_DIVIDER_TOP_OHM+PSU_VOUT_DIVIDER_LOW_OHM)/
        ((uint64_t)4095U*1000U*PSU_VOUT_DIVIDER_LOW_OHM)),c->vout_gain_q15);
    m->vin_mv=gain((int32_t)((uint64_t)raw[2]*vdda*
        (PSU_VIN_DIVIDER_TOP_OHM+PSU_VIN_DIVIDER_LOW_OHM)/
        ((uint64_t)4095U*1000U*PSU_VIN_DIVIDER_LOW_OHM)),c->vin_gain_q15);
    m->iout_ma=gain((int32_t)((int64_t)((int32_t)raw[1]-(int32_t)c->zero_iout)*vdda/
        (4095*(int64_t)PSU_IOUT_UV_PER_MA)),c->iout_gain_q15);
    m->iin_ma=gain((int32_t)((int64_t)((int32_t)raw[3]-(int32_t)c->zero_iin)*vdda/
        (4095*(int64_t)PSU_IIN_UV_PER_MA)),c->iin_gain_q15);
    uv=(int32_t)((uint64_t)raw[4]*vdda/4095U);
    m->temperature_centic=tmp236_temperature_centic(uv);
    m->valid=m->vdda_mv>=3100 && m->vdda_mv<=3600 && uv>=100000 && uv<=3000000 &&
        m->temperature_centic>=-2000 && m->temperature_centic<=13500;
}
int main(void)
{
    uint64_t n,d; unsigned k,j; psu_calibration_t c;
    CHECK(psu_div_u64(UINT64_MAX,1)==UINT64_MAX);
    CHECK(psu_div_u64(0,1)==0);
    CHECK(psu_div_u64(1,0)==UINT64_MAX);
    CHECK(psu_div_s64(INT64_MIN,1)==INT64_MIN);
    CHECK(psu_div_s64(INT64_MIN,INT64_MAX)==-1);
    CHECK(psu_div_s64(-1,2)==0);
    for(k=0;k<64U;++k) {
        d=1ULL<<k;
        CHECK(psu_div_u64(UINT64_MAX,d)==UINT64_MAX/d);
        CHECK(psu_div_u64(d,d)==1);
        CHECK(psu_div_u64(d-1,d)==0);
        if(d>1) CHECK(psu_div_u64(UINT64_MAX,d-1)==UINT64_MAX/(d-1));
    }
    for(k=0;k<100000U;++k) {
        n=next_random(); d=(next_random()>>(k%64U))|1U;
        CHECK(psu_div_u64(n,d)==n/d);
        {
            int64_t signed_n=(int64_t)(n>>1), signed_d=(int64_t)((d>>1)|1U);
            if(k&1U) signed_n=-signed_n;
            CHECK(psu_div_s64(signed_n,(uint64_t)signed_d)==signed_n/signed_d);
        }
    }
    measurement_defaults(&c);
    for(k=0;k<20000U;++k) {
        uint16_t raw[PSU_ADC_CHANNELS]; psu_measurement_t actual,reference;
        for(j=0;j<6U;++j) raw[j]=(uint16_t)(next_random()%4096U);
        if(k&1U) raw[5]=(uint16_t)(1400U+next_random()%180U);
        c.vrefint_uv=1100000U+(uint32_t)(next_random()%200001U);
        c.vin_gain_q15=24576U+(uint32_t)(next_random()%16385U);
        c.vout_gain_q15=24576U+(uint32_t)(next_random()%16385U);
        c.iin_gain_q15=24576U+(uint32_t)(next_random()%16385U);
        c.iout_gain_q15=24576U+(uint32_t)(next_random()%16385U);
        c.zero_iout=2000U+(uint32_t)(next_random()%101U);
        c.zero_iin=2000U+(uint32_t)(next_random()%101U);
        decode_reference(raw,&c,k,&reference);
        CHECK(measurement_decode(raw,&c,k,&actual)==reference.valid);
        CHECK(memcmp(&actual,&reference,sizeof(actual))==0);
    }
    printf("CHECKS=%u FAILURES=%u\n",checks,failures);
    return failures?1:0;
}
