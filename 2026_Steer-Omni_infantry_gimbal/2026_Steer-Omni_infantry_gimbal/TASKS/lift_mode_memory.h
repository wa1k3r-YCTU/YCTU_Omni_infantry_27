#ifndef LIFT_MODE_MEMORY_H
#define LIFT_MODE_MEMORY_H
#include <stdint.h>

/* Append-only sector 11 journal, outside firmware and IMU calibration sector9.
   No erase operation is performed, including when full. A switch is rejected
   if it cannot be committed. A torn record cannot replace the previous mode. */
#define LIFT_MEMORY_BASE 0x080E0000U
#define LIFT_MEMORY_END  0x08100000U
#define LIFT_MEMORY_WORDS 8U
#define LIFT_MEMORY_MAGIC 0x4C4D0024U
#define LIFT_MEMORY_COMMIT 0xA1357C24U
#ifndef LIFT_MEMORY_READ
#define LIFT_MEMORY_READ(address) (*(const volatile uint32_t *)(address))
#define LIFT_MEMORY_UNLOCK() HAL_FLASH_Unlock()
#define LIFT_MEMORY_LOCK() HAL_FLASH_Lock()
#define LIFT_MEMORY_PROGRAM(address,value) (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD,address,value)==HAL_OK)
#endif

typedef struct {uint32_t sequence,next;uint8_t mode,valid,error;} LiftModeMemory;
static inline uint32_t LiftMemoryCRC(const uint32_t *words)
{
    uint32_t crc=0xFFFFFFFFU;
    for(unsigned i=0;i<5U;++i)for(unsigned b=0;b<4U;++b) {
        crc^=(words[i]>>(8U*b))&255U;
        for(unsigned bit=0;bit<8U;++bit)crc=(crc>>1)^((crc&1U)?0xEDB88320U:0U);
    }
    return ~crc;
}
static inline uint8_t LiftMemoryRecordValid(const uint32_t *w)
{
    return w[0]==LIFT_MEMORY_MAGIC && (w[2]==0U || w[2]==2U) &&
           w[3]==~w[2] && w[4]==~w[1] && w[5]==LiftMemoryCRC(w) &&
           w[6]==0U && w[7]==LIFT_MEMORY_COMMIT;
}
static inline void LiftMemoryLoad(LiftModeMemory *s)
{
    *s=(LiftModeMemory){0};s->next=LIFT_MEMORY_END;
    for(uint32_t a=LIFT_MEMORY_BASE;a<LIFT_MEMORY_END;a+=32U) {
        uint32_t w[8];uint8_t erased=1U;
        for(unsigned i=0;i<8U;++i){w[i]=LIFT_MEMORY_READ(a+4U*i);if(w[i]!=0xFFFFFFFFU)erased=0U;}
        if(erased && s->next==LIFT_MEMORY_END)s->next=a;
        if(LiftMemoryRecordValid(w) && (!s->valid || (int32_t)(w[1]-s->sequence)>0)) {
            s->valid=1U;s->mode=(uint8_t)w[2];s->sequence=w[1];
        }
    }
}
static inline uint8_t LiftMemorySave(LiftModeMemory *s,uint8_t mode)
{
    if(mode!=0U && mode!=2U)return 0U;
    if(s->valid && s->mode==mode)return 1U;
    if(s->next>=LIFT_MEMORY_END){s->error=1U;return 0U;}
    uint32_t a=s->next,seq=s->sequence+1U;
    uint32_t w[8]={LIFT_MEMORY_MAGIC,seq,mode,~(uint32_t)mode,~seq,0,0,LIFT_MEMORY_COMMIT};
    w[5]=LiftMemoryCRC(w);s->next+=32U;
    LIFT_MEMORY_UNLOCK();
    uint8_t ok=1U;
    /* Commit is always last; read back before accepting a new selected mode. */
    for(unsigned i=0;i<8U;++i) {
        if(!LIFT_MEMORY_PROGRAM(a+4U*i,w[i]) || LIFT_MEMORY_READ(a+4U*i)!=w[i]){ok=0U;break;}
    }
    LIFT_MEMORY_LOCK();
    /* Skip occupied/torn rows instead of rewriting programmed flash. */
    while(s->next<LIFT_MEMORY_END) {
        uint8_t blank=1U;
        for(unsigned i=0;i<8U;++i)if(LIFT_MEMORY_READ(s->next+4U*i)!=0xFFFFFFFFU)blank=0U;
        if(blank)break;
        s->next+=32U;
    }
    if(ok){s->mode=mode;s->sequence=seq;s->valid=1U;s->error=0U;}else s->error=2U;
    return ok;
}
#endif
