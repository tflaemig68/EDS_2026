/* STM32F401RE, 3.3 V. Sektor 7 ist im FLASH-Linkerskript reserviert.
 * Nur anhaengen, nie im Betrieb loeschen. Ein Stromausfall vor dem
 * letzten Wort macht nur den angefangenen Datensatz ungueltig. */
extern uint32_t __learn_start[] __attribute__((weak));
extern uint32_t __learn_end[] __attribute__((weak));
enum { RECORD_WORDS = 8, RECORD_ID = 0x4C440001 }; // Formatversion 1
_Static_assert(sizeof(LearnParams) == 6 * sizeof(uint32_t), "Update flash format");
static volatile uint32_t *learnSlot;

static uint32_t LearnCRC(const uint32_t *words)
{
    uint32_t crc = 0xffffffffu;
    for (unsigned i = 0; i < 6; ++i)
    {
        crc ^= words[i];
        for (unsigned bit = 0; bit < 32; ++bit)
            crc = (crc >> 1) ^ ((crc & 1) ? 0xedb88320u : 0u);
    }
    return ~crc;
}

static void LearnLoad(Balancer_t *b)
{
    // Mit anderem Linkerskript keine unreservierten Flash-Adressen anfassen.
    if ((uintptr_t)__learn_start != 0x08060000u ||
        (uintptr_t)__learn_end != 0x08080000u) return;

    learnSlot = __learn_start;
    for (unsigned offset = 128u * 1024 / 4; offset; )
    {
        offset -= RECORD_WORDS;
        volatile uint32_t *slot = __learn_start + offset;
        uint32_t words[RECORD_WORDS];
        bool blank = true;
        for (unsigned i = 0; i < RECORD_WORDS; ++i)
        {
            words[i] = slot[i];
            if (words[i] != UINT32_MAX) blank = false;
        }
        if (blank) continue;
        if (learnSlot == __learn_start) learnSlot = slot + RECORD_WORDS;
        if (words[7] != RECORD_ID || words[6] != LearnCRC(words)) continue;
        LearnParams saved;
        memcpy(&saved, words, sizeof saved);
        if (!LearnValid(&saved)) continue;
        LearnApply(b, &saved);
        break;
    }
}

// V3.8: Schreibpfad fuer die Dauer der Diagnose nicht mitbauen.
#if 0
static bool LearnSave(const LearnParams *p)
{
    if (!learnSlot || (uintptr_t)learnSlot >= (uintptr_t)__learn_end ||
        !LearnValid(p) || (FLASH->SR & FLASH_SR_BSY)) return false;
    volatile uint32_t *slot = learnSlot;
    for (unsigned i = 0; i < RECORD_WORDS; ++i)
        if (slot[i] != UINT32_MAX) return false;

    uint32_t words[RECORD_WORDS];
    memcpy(words, p, sizeof *p);
    words[6] = LearnCRC(words);
    words[7] = RECORD_ID; // Erst nach geprueften Daten und CRC freigeben.
    if (FLASH->CR & FLASH_CR_LOCK)
    {
        FLASH->KEYR = 0x45670123u;
        FLASH->KEYR = 0xcdef89abu;
        if (FLASH->CR & FLASH_CR_LOCK) return false;
    }
    learnSlot += RECORD_WORDS;
    const uint32_t errors = FLASH_SR_SOP | FLASH_SR_WRPERR | FLASH_SR_PGAERR |
                            FLASH_SR_PGPERR | FLASH_SR_PGSERR | FLASH_SR_RDERR;
    // Der Startscan kann leere Worte im Flash-Datencache hinterlassen.
    uint32_t acr = FLASH->ACR;
    FLASH->ACR = acr & ~FLASH_ACR_DCEN;
    FLASH->ACR |= FLASH_ACR_DCRST;
    FLASH->ACR &= ~FLASH_ACR_DCRST;
    FLASH->SR = errors | FLASH_SR_EOP;
    FLASH->CR = FLASH_CR_PSIZE_1 | FLASH_CR_PG;
    bool ok = true;
    for (unsigned i = 0; i < RECORD_WORDS; ++i)
    {
        slot[i] = words[i];
        __DSB();
        while (FLASH->SR & FLASH_SR_BSY) { }
        if ((FLASH->SR & errors) || slot[i] != words[i])
        {
            ok = false;
            break;
        }
    }
    FLASH->CR = FLASH_CR_LOCK;
    FLASH->ACR = acr;
    return ok;
}
#endif
