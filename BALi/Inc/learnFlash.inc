/* STM32F401RE, 3.3 V. Sektor 7 ist im FLASH-Linkerskript reserviert.
 * Nur anhaengen, nie im Betrieb loeschen. Ein Stromausfall vor dem
 * letzten Wort macht nur den angefangenen Datensatz ungueltig. */
extern uint32_t __learn_start[] __attribute__((weak));
extern uint32_t __learn_end[] __attribute__((weak));
enum { RECORD_WORDS = 8, RECORD_ID = 0x4C440001, PITCH_ID = 0x4C440002 }; // Formatversion 1
_Static_assert(sizeof(LearnParams) == 6 * sizeof(uint32_t), "Update flash format");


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

    // V3.21: KP-Datensaetze unangetastet lassen, nur DistCtrl laden.
    bool gotDistance = false;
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
        if (words[6] != LearnCRC(words)) continue;
        if (gotDistance || words[7] != RECORD_ID) continue;
        LearnParams saved;
        memcpy(&saved, words, sizeof saved);
        if (!LearnValid(&saved)) continue;
        LearnApply(b, &saved);
        gotDistance = true;
    }
}
