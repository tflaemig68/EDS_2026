/* V3.8: RAM-Protokoll eines Diagnoselaufs. Keine serielle Ausgabe
 * waehrend der Fahrt. Ein Datensatz umfasst beide Raeder. */
#include <mcalRCC.h>
#include <stdarg.h>
enum { LOG_ROWS = DIAG_COUNT };
// V3.12: Festkomma wie im USB-Protokoll. So passen Vorpruefung und
// Fahrt gleichzeitig ins RAM und B1 kann beide vollstaendig wiederholen.
typedef struct {
    uint16_t ms; // Fahrt endet nach spaetestens 8 Sekunden
    int16_t pitch, targetPitch, position, target, tiltSpeed, request;
    int16_t wheelDt;
    int16_t ax, ay, az, gyroPitch; // FSCALE_250, 0.01 Grad/s
    int16_t pid, integrated, p, d;
    int16_t deltaL, deltaR, errorL, errorR;
    int8_t driveSpeed;
    uint8_t range, cmdL, cmdR;
} LearnRow;
static float logPitchZero;
_Static_assert(sizeof(LearnRow) == 44, "Check V3.12 RAM budget");

// Rohwinkel ohne Montageoffset wie in LearnGyroCheck. Der integrierte
// Winkel ist relativ zur letzten Ruhelage. Keine UART-Ausgabe im Test.
enum { MPU_CAPACITY = 4000 };
typedef struct __attribute__((packed)) {
    uint16_t dt;
    int16_t angle, rate;
    int32_t integral;
} MpuRow;
static MpuRow mpuRows[MPU_CAPACITY];
static unsigned mpuCount, stageStart[3];
static float stageBias[3], stageOrigin[3];
static uint32_t mpuMaxDt;
static const char *const stages[] = { "Ruhe", "Neigen", "Rueckkehr" };

static void MpuRecord(uint32_t dt, float angle, float rate)
{
    if (dt > mpuMaxDt) mpuMaxDt = dt;
    mpuRows[mpuCount++] = (MpuRow){
        .dt = dt, .angle = lroundf(angle * 100), .rate = lroundf(rate * 100),
        .integral = lroundf(learn.gyroAngle * 100)
    };
}

static LearnRow logRows[LOG_ROWS];
static unsigned logCount, logTrials;
static bool logOverflow;
static char logResult[32];

static void LearnRecord(Balancer_t *b, uint32_t now, bool outer)
{
    if (!logTrials || logCount >= LOG_ROWS)
    {
        logOverflow = true;
        return;
    }
    const float angle = 5729.578f;
    const WheelDiag_t *w = b->diagL.commands ? &b->diagL : &b->diagR;
    uint32_t ms = now - learn.started;
    logPitchZero = b->pIMU->pitchZero;
    logRows[logCount++] = (LearnRow){
        .ms = ms, .wheelDt = outer ? (int16_t)b->wheelDtMs : -1,
        .range = !outer || b->pTOF->TOF_measuringage ? 0 : b->pTOF->distanceFromTOF,
        .ax = b->pIMU->accel_raw[0], .ay = b->pIMU->accel_raw[1],
        .az = b->pIMU->accel_raw[2], .gyroPitch = lroundf(100*b->pIMU->gyro[2]),
        .pitch = lroundf(b->pIMU->pitch * angle),
        .targetPitch = lroundf(b->drivePitch * angle),
        .driveSpeed = lroundf(b->driveSpeed),
        .tiltSpeed = outer ? lroundf(b->tiltSpeed) : 0,
        .request = lroundf(b->driveRequest * angle),
        // V3.14: Pro Pitch-Takt nur das aktive Rad. Der Istwert stammt
        // vom Lesen VOR dem Schreiben, target vom bestaetigten Befehl.
        // Keine weitere I2C-Abfrage und weiterhin 44 Byte pro Datensatz.
        .position = b->diagL.commands ? b->curMotL : b->diagR.commands ? b->curMotR : 0,
        .target = w->commands ? w->target : 0,
        .cmdL = b->diagL.commands, .cmdR = b->diagR.commands,
        .pid = lroundf(100*w->pid), .integrated = lroundf(100*w->integrated),
        .p = lroundf(100*w->p), .d = lroundf(100*w->d),
        .deltaL = outer ? b->diagL.delta : 0, .deltaR = outer ? b->diagR.delta : 0,
        .errorL = outer ? b->diagL.error : 0, .errorR = outer ? b->diagR.error : 0
    };
    // unsent und Positionshistorie bleiben bis zum naechsten Radbefehl erhalten.
    b->diagL.pid = b->diagR.pid = 0;
    b->diagL.p = b->diagL.d = b->diagR.p = b->diagR.d = 0;
    b->diagL.integrated = b->diagR.integrated = 0;
    b->diagL.commands = b->diagR.commands = 0;
}

// ST-LINK VCP am NUCLEO-F401RE. Nur PA2/TX belegen, PA3 bleibt frei.
// Bei 16-fachem Oversampling ist BRR der gerundete APB1-Teiler.
static void LearnSerialInit(void)
{
    gpioSelectPort(GPIOA);
    gpioSelectAltFunc(GPIOA, PIN2, AF7);
    gpioSelectPinMode(GPIOA, PIN2, ALTFUNC);
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
    (void)RCC->APB1ENR;
    USART2->CR1 = 0;
    USART2->CR2 = 0;
    USART2->CR3 = 0;
    USART2->BRR = (rccGetPclk1Freq() + 57600u) / 115200u;
    USART2->CR1 = USART_CR1_TE | USART_CR1_UE;
}

static bool logFailed;
// Bei gestoerter Peripherie nicht dauerhaft im Versand haengen.
static void LearnLine(const char *format, ...)
{
    if (logFailed) return;
    char line[512];
    va_list ap;
    va_start(ap, format);
    int n = vsnprintf(line, sizeof line - 2, format, ap);
    va_end(ap);
    if (n < 0 || n >= (int)sizeof line - 2) { logFailed = true; return; }
    line[n++] = '\r';
    line[n++] = '\n';
    uint32_t start = measurementMs;
    for (int i = 0; i < n; ++i)
    {
        while (!(USART2->SR & USART_SR_TXE))
            if (measurementMs - start > 100u) { logFailed = true; return; }
        USART2->DR = (uint8_t)line[i];
    }
}

static const char *LearnMotor(uint8_t type)
{
    return type == STEPPER_IC_TMC222 ? "TMC222" :
           type == STEPPER_IC_AMIS30624 ? "AMIS30624" : "?";
}

// Diagnose pro Sollrichtung fuer die Zwischenablage. Alle Summen in
// Mikroschritten, der maximale Restfehler ist ein momentaner Zaehlerwert.
static void LearnDirection(int sign)
{
    float pidL = 0, pidR = 0, velL = 0, velR = 0;
    int dl = 0, dr = 0;
    unsigned n = 0;
    float maxL = 0, maxR = 0;
    for (unsigned i = 0; i < logCount; ++i)
    {
        const LearnRow *r = &logRows[i];
        if (sign * r->request <= 0) continue;
        ++n;
        if (r->cmdL) { pidL += r->pid; velL += r->integrated; }
        if (r->cmdR) { pidR += r->pid; velR += r->integrated; }
        dl += r->deltaL; dr += r->deltaR;
        maxL = fmaxf(maxL, fabsf(r->errorL));
        maxR = fmaxf(maxR, fabsf(r->errorR));
    }
    if (n)
        LearnLine("%c0.5 Grad (%u): PID %+ld/%+ld Int %+ld/%+ld Ist %+d/%+d maxRest %ld/%ld",
                  sign < 0 ? '-' : '+', n, lroundf(pidL/100), lroundf(pidR/100),
                  lroundf(velL/100), lroundf(velR/100), dl, dr, lroundf(maxL), lroundf(maxR));
}

// Ergebnis bleibt bis zur Bestaetigung im RAM. B1 kann die Uebertragung
// wiederholen, auch wenn der PC erst nach der Fahrt angeschlossen wurde.
static void LearnExport(const Balancer_t *b)
{
    LearnSerialInit();
    logFailed = false;
    LearnLine("BEGIN BALi 8");
    LearnLine("%s LearnDistCtrl | Motor L/R %s/%s", SW_Version,
              LearnMotor(b->pStepL->icType.value), LearnMotor(b->pStepR->icType.value));
    LearnLine("Ergebnis: %s", logResult);
    if (learn.faultLeft || learn.faultRight)
        LearnLine("Fehler L/R: %s / %s", learn.faultLeft ? learn.faultLeft : "-",
                  learn.faultRight ? learn.faultRight : "-");
    LearnLine("Versuche: %u | Messwerte: %u | Takt: %lu ms%s", logTrials, logCount,
              (unsigned long)bala.StepTaskTick, logOverflow ? " | Puffer voll" : "");
    LearnLine("Diagnose +/-0.5 Grad | P 0.75, I aus, D +0.003 s Gyro Z | Int nur Messwert | Optimierung pausiert");
    LearnLine("Gyro-Vorzeichen: %s | Einzelrad 14 ms | Radpaar 49 ms", learn.gyroStage == 3 ? "OK" : "nicht bestaetigt");
    LearnLine("MPU-Test: %u Werte | Phase %s | max. dt %lu ms", mpuCount,
              learn.gyroStage == 3 ? "fertig" : stages[learn.gyroStage], (unsigned long)mpuMaxDt);
    if (mpuCount)
    {
        unsigned lastStage = learn.gyroStage == 3 ? 2 : learn.gyroStage;
        const MpuRow *lastMpu = &mpuRows[mpuCount-1];
        LearnLine("Letzte Probe [0.01 Grad]: Acc %d Gyro %ld | Bias [0.001 Grad/s] %ld",
                  lastMpu->angle, (long)lastMpu->integral, lroundf(stageBias[lastStage]*1000));
        if (learn.compared)
            LearnLine("Vergleich [0.01 Grad]: dAcc %+ld dGyro %+ld",
                      lroundf(learn.change*100), lroundf(learn.gyroAngle*100));
    }
    unsigned missing = 0, last = 0, maxDt = 0;
    for (unsigned i = 0; i < logCount; ++i)
    {
        if (logRows[i].wheelDt >= 0 && !logRows[i].range) ++missing;
        if (logRows[i].range) last = i;
        unsigned dt = i ? logRows[i].ms - logRows[i-1].ms : 0;
        if (dt > maxDt) maxDt = dt;
    }
    LearnLine("TOF-Luecken: %u | max. Pitchintervall: %u ms | Bias fest 0", missing, maxDt);
    if (logCount && logRows[last].range)
        LearnLine("Letzter TOF: %u mm bei %lu ms", logRows[last].range,
                  (unsigned long)logRows[last].ms);
    if (logCount)
    {
        LearnLine("Radpaar 49 ms L/R: %+ld/%+ld mm | ABS L/R: %ld/%ld mm",
                  lroundf(learn.travelLeft), lroundf(learn.travelRight),
                  lroundf(learn.pathLeft), lroundf(learn.pathRight));
        LearnLine("Mikroschritte L/R je Richtung (Ist und Rest alle 49 ms), Rest = Ziel minus Treiberzaehler");
        LearnDirection(-1);
        LearnDirection(1);
    }
    LearnLine("TFT: %u Aufrufe | Summe %lu ms | Maximum %lu ms", tftCount,
              (unsigned long)tftTotal, (unsigned long)tftMax);
    LearnLine("PARAMETERS");
    // Profil aus den tatsaechlichen Phasenlaengen im Lernmodus ausgeben.
    if (logTrials) LearnLine("Versuch 1: 0/-0.5/0/+0.5/0 Grad, %u/%u/%u/%u/%u Takte",
                             DIAG_ZERO, DIAG_HOLD, DIAG_ZERO, DIAG_HOLD, DIAG_ZERO);
    // Separater Block auch bei abgebrochener Vorpruefung. Der Empfaenger
    // prueft beide Zeilenzaehler und schreibt nur vollstaendige Bloecke.
    // B1 sendet die unveraenderten Zeiten der urspruenglichen Messung.
    LearnLine("TFT %u", tftCount);
    for (unsigned i = 0; i < tftCount; ++i)
        LearnLine("%u;%s;%lu", i+1, tftTimes[i].name, (unsigned long)tftTimes[i].ms);
    LearnLine("END TFT %u", tftCount);
    LearnLine("MPU %u", mpuCount);
    LearnLine("ms;dt_ms;Phase;Acc_cdeg;Gyro_cdeg_s;Bias_mdeg_s;GyroInt_cdeg;Start_cdeg");
    unsigned stage = 0;
    uint32_t time = 0;
    for (unsigned i = 0; i < mpuCount && !logFailed; ++i)
    {
        if (stage < 2 && i == stageStart[stage+1]) ++stage;
        const MpuRow *m = &mpuRows[i];
        time += m->dt;
        LearnLine("%lu;%u;%s;%d;%d;%ld;%ld;%ld", (unsigned long)time, m->dt,
                  stages[stage], m->angle, m->rate, lroundf(stageBias[stage]*1000),
                  (long)m->integral, lroundf(stageOrigin[stage]*100));
    }
    LearnLine("END MPU %u", mpuCount);
    LearnLine("CSV %u", logCount);
    LearnLine("ms;Versuch;TOF_mm;Soll_0.1mm;Pitch_0.01Grad;PitchSoll_0.01Grad;VL_mm_s;VR_mm_s;VSoll_mm_s;Bias_0.01Grad;dt_ms;driveSpeed_mm_s;tiltSpeed_mm_s;driveRequest_0.01Grad;"
              "PID_L_0.01;PID_R_0.01;Int_L_0.01;Int_R_0.01;IstDelta_L;IstDelta_R;Rest_L;Rest_R;Befehle_L;Befehle_R;"
              "AX_raw;AY_raw;AZ_raw;GyroPitch_0.01Grad_s;PitchAcc_0.01Grad;"
              "P_L_0.01;P_R_0.01;I_L_0.01;I_R_0.01;D_L_0.01;D_R_0.01;Rad_dt_ms;Pos;Ziel");
    for (unsigned i = 0; i < logCount && !logFailed; ++i)
    {
        const LearnRow *r = &logRows[i];
        // Ungefilterter Winkel vor dem Software-Tiefpass, gleicher Nullpunkt
        // wie Pitch_Grad. atan2 erst nach Motorstopp aus den Rohwerten bilden.
        float accAngle = atan2f((float)r->ay, -(float)r->ax) - logPitchZero;
        // Sollabstand und Sollgeschwindigkeit bleiben im Diagnoseprofil leer
        // (Platzhalter 0 auf der Leitung). Stellanteile mit zwei Dezimalen.
        // Bestehende Spaltenfolge beibehalten. I-Anteil ist abgeschaltet.
        // V3.14: Die bisherigen Geschwindigkeiten erst nach dem Stopp
        // aus den Radpaar-Differenzen berechnen. So bleibt RAM fuer Pos/Ziel.
        float dt = r->wheelDt > 0 ? r->wheelDt * 0.001f : 1.0f;
        int left = lroundf(r->deltaL * STEP_MM / dt);
        int right = lroundf(r->deltaR * STEP_MM / dt);
        long pid = r->pid, integral = r->integrated;
        long p = r->p, d = r->d;
        LearnLine("%lu;1;%u;0;%d;%d;%d;%d;0;0;%u;%d;%d;%d;%ld;%ld;%ld;%ld;%d;%d;%d;%d;%u;%u"
                  ";%d;%d;%d;%ld;%ld;%ld;%ld;0;0;%ld;%ld;%d;%d;%d",
                  (unsigned long)r->ms, r->range, r->pitch, r->targetPitch,
                  left, right, i ? r->ms - logRows[i-1].ms : 0, r->driveSpeed, r->tiltSpeed, r->request,
                  r->cmdL ? pid : 0L, r->cmdR ? pid : 0L,
                  r->cmdL ? integral : 0L, r->cmdR ? integral : 0L,
                  r->deltaL, r->deltaR, r->errorL, r->errorR, r->cmdL, r->cmdR,
                  r->ax, r->ay, r->az, (long)r->gyroPitch, lroundf(accAngle*5729.578f),
                  r->cmdL ? p : 0L, r->cmdR ? p : 0L, r->cmdL ? d : 0L, r->cmdR ? d : 0L,
                  r->wheelDt, r->position, r->target);
    }
    LearnLine("END BALi %u", logCount);
    if (logFailed) setLED(RED);
}
