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
    // V3.21: 715 statt 1050 Takte schaffen Platz fuer die Kinematik.
    int16_t axle10, center10, speedError10;
    int8_t driveSpeed, speedTarget;
    uint8_t range, cmdL, cmdR;
} LearnRow;
static float logPitchZero;
// V3.20: Abstaende aus den Zeitstempeln der erfolgreichen MPU-Zugriffe.
// Der erste Fahrwert hat noch einen Vorgaenger in der Startphase.
static uint32_t firstMpuMs, firstMpuDt;
_Static_assert(sizeof(LearnRow) <= 52, "V3.21 RAM budget");

// Rohwinkel ohne Montageoffset wie in LearnGyroCheck. Der integrierte
// Winkel ist relativ zur letzten Ruhelage. Keine UART-Ausgabe im Test.
enum { MPU_CAPACITY = 4000 };
typedef struct __attribute__((packed)) {
    // V3.19: Bei dt > 60 ms endet die MPU-Pruefung sofort. Der letzte
    // Ausreisser bleibt in mpuMaxDt erhalten. Spart 4000 Byte fuer Startdaten.
    uint8_t dt;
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
        .dt = dt > 255 ? 255 : dt, .angle = lroundf(angle * 100), .rate = lroundf(rate * 100),
        .integral = lroundf(learn.gyroAngle * 100)
    };
}

static LearnRow logRows[LOG_ROWS];
static unsigned logCount, logTrials;
static bool logOverflow;
static char logResult[32];

static void LearnRecord(Balancer_t *b, bool outer)
{
    if (!logTrials || logCount >= LOG_ROWS)
    {
        logOverflow = true;
        return;
    }
    const float angle = 5729.578f;
    const WheelDiag_t *w = b->diagL.commands ? &b->diagL : &b->diagR;
    if (!logCount)
    {
        firstMpuMs = b->pIMU->sampleMs;
        firstMpuDt = b->pIMU->sampleDtMs;
    }
    uint32_t ms = b->pIMU->sampleMs - firstMpuMs;
    logPitchZero = b->pIMU->pitchZero;
    logRows[logCount++] = (LearnRow){
        .ms = ms, .wheelDt = outer ? (int16_t)b->wheelDtMs : -1,
        .range = !outer || b->pTOF->TOF_measuringage ? 0 : b->pTOF->distanceFromTOF,
        .ax = b->pIMU->accel_raw[0], .ay = b->pIMU->accel_raw[1],
        .az = b->pIMU->accel_raw[2], .gyroPitch = lroundf(100*b->pIMU->gyro[2]),
        .pitch = lroundf(b->pIMU->pitch * angle),
        .targetPitch = lroundf(b->drivePitch * angle),
        .driveSpeed = lroundf(b->driveSpeed), .speedTarget = lroundf(b->tarVelo),
        .speedError10 = lroundf((b->tarVelo - b->feedbackSpeed) * 10),
        .axle10 = outer ? lroundf(b->axleSpeed * 10) : 0,
        .center10 = outer ? lroundf(b->centerSpeed * 10) : 0,
        .tiltSpeed = outer ? lroundf(b->tiltSpeed) : 0,
        .request = lroundf(b->driveRequest * angle),
        // V3.14: Pro Pitch-Takt nur das aktive Rad. Der Istwert stammt
        // vom Lesen VOR dem Schreiben, target vom bestaetigten Befehl.
        // Keine weiteren I2C-Abfragen im inneren Regelkreis.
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
        if (sign * r->speedTarget <= 0) continue;
        ++n;
        if (r->cmdL) { pidL += r->pid; velL += r->integrated; }
        if (r->cmdR) { pidR += r->pid; velR += r->integrated; }
        dl += r->deltaL; dr += r->deltaR;
        maxL = fmaxf(maxL, fabsf(r->errorL));
        maxR = fmaxf(maxR, fabsf(r->errorR));
    }
    if (n)
        LearnLine("%c10 mm/s (%u): PID %+ld/%+ld Int %+ld/%+ld Ist %+d/%+d maxRest %ld/%ld",
                  sign < 0 ? '-' : '+', n, lroundf(pidL/100), lroundf(pidR/100),
                  lroundf(velL/100), lroundf(velR/100), dl, dr, lroundf(maxL), lroundf(maxR));
}

// V3.19: Gemeinsame Projektion vor dem Start und nach dem Motorstopp.
// V3.16: Schraegstrecke und horizontale Entfernung auseinanderhalten.
// Objekt-X bezieht sich auf das Lot des Sensors wie die gruene Masslinie.
// Fuer den Achsbezug auch die Bewegung des Sensors beim Kippen addieren.
typedef struct {
    long floorMm, objectX, axleX;
    float horizontal;
} LearnTofGeometry;

// V3.19: Volle 16 Bit auch ausserhalb des Fahrfensters erhalten.
// Vergleich vor dem Runden, gleiche Projektion in Vorschau und Export.
static LearnTofGeometry LearnTof(int16_t pitchCdeg, uint16_t range)
{
    LearnTofGeometry g = {-1, -1, -1, -1};
    float pitch = pitchCdeg * 0.0001745329252f;
    float beam = pitch - TOF_MOUNT_DEG * 0.01745329252f;
    float down = sinf(beam);
    float c = cosf(pitch), s = sinf(pitch);
    float h = WHEEL_RADIUS_MM + TOF_ARM_MM * c - TOF_X_MM * s;
    if (down <= 0.0001f || h <= 0) return g;
    float floor = h / down;
    g.floorMm = lroundf(floor);
    // Vor der Rundung vergleichen. Ohne frische Messung oder bei einem
    // Bodentreffer keine scheinbare Objektentfernung ausgeben.
    if (range && range < TOF_VL53L0X_OUT_OF_RANGE && range < floor)
    {
        float x = range * cosf(beam);
        g.horizontal = x;
        g.objectX = lroundf(x);
        g.axleX = lroundf(TOF_X_MM * c + TOF_ARM_MM * s + x);
    }
    return g;
}

// Startprotokoll unabhaengig vom Fahrpuffer. Zeit seit Gruen, keine
// UART-Ausgabe vor dem Stopp. 30 s / 49 ms plus abschliessende Probe.
enum { START_MS = 30000, SAMPLE_MS = 49, DISPLAY_MS = 490,
       START_CAPACITY = START_MS / SAMPLE_MS + 3 };
enum StartStatus { START_OK, START_PITCH, START_GYRO, START_MISSING,
                   START_INVALID, START_FLOOR, START_NEAR, START_FAR,
                   START_LIMIT, START_PREVIEW, START_RELEASE, START_I2C };
static const char *const startText[] = {
    "Stabilisieren", "Pitch gross", "Gyro unruhig", "TOF fehlt",
    "Ungueltig", "Boden", "Zu nah", "Zu weit", "Rohgrenze",
    "Vorschau", "Freigabe", "TOF I2C"
};
typedef struct {
    uint16_t ms, raw, mpuDt;
    int16_t pitch, gyro;
    uint8_t status, stable;
} StartRow;
static StartRow startRows[START_CAPACITY];
static unsigned startCount;

static void LearnRotation(unsigned i, long *alpha, long *tangent, long *angle)
{
    // Zentrierte Differenz in rad/s^2. Randwerte ohne beide Nachbarn
    // werden vom Empfaenger als leer dargestellt.
    if (!i || i + 1 >= logCount) return;
    const LearnRow *r = &logRows[i];
    int dt = r[1].ms - r[-1].ms;
    if (dt <= 0) return;
    float a = (r[1].gyroPitch - r[-1].gyroPitch) * 0.1745329252f / dt;
    // MPU bei X=0: positive Winkelbeschleunigung erzeugt negatives AY.
    // Nur diesen Anteil abziehen. Achsbewegung und Gravitation bleiben.
    float ayG = -a * MPU_ARM_MM / 9806.65f;
    float corrected = atan2f(r->ay - ayG * 16384.0f, -(float)r->ax) - logPitchZero;
    *alpha = lroundf(a * 100);
    *tangent = lroundf(ayG * 10000);
    *angle = lroundf(corrected * 5729.578f);
}

// Ergebnis bleibt bis zur Bestaetigung im RAM. B1 kann die Uebertragung
// wiederholen, auch wenn der PC erst nach der Fahrt angeschlossen wurde.
static void LearnExport(const Balancer_t *b)
{
    LearnSerialInit();
    logFailed = false;
    LearnLine("BEGIN BALi 14");
    LearnLine("%s LearnDistCtrl | Motor L/R %s/%s", SW_Version,
              LearnMotor(b->pStepL->icType.value), LearnMotor(b->pStepR->icType.value));
    LearnLine("Ergebnis: %s", logResult);
    if (learn.faultLeft || learn.faultRight)
        LearnLine("Fehler L/R: %s / %s", learn.faultLeft ? learn.faultLeft : "-",
                  learn.faultRight ? learn.faultRight : "-");
    LearnLine("Versuche: %u | Messwerte: %u | Takt: %lu ms%s", logTrials, logCount,
              (unsigned long)bala.StepTaskTick, logOverflow ? " | Puffer voll" : "");
    LearnLine("Fahrtest KP 0.45 | I aus, D 0.003 s Gyro Z | Weg 0%% | Sollpitch max 0.35 Grad");
    // Nullpunkt ist ab Neigen bis einschliesslich Fahrt fest. Originalrate
    // im Protokoll behalten, damit die Korrektur nachvollziehbar bleibt.
    LearnLine("Gyro Z Offset [0.001 Grad/s]: %ld | Sigma %ld | %s",
              lroundf((learn.gyroStage ? learn.gyroBias : stageBias[0])*1000),
              lroundf(learn.gyroSigma*1000), learn.gyroStage ? "kalibriert" : "kein neuer Abgleich");
    if (startCount)
    {
        const StartRow *last = &startRows[startCount - 1];
        LearnLine("Startphase: %u Proben | letzte bei %u ms | %s", startCount,
                  last->ms, startText[last->status]);
    }
    if (learn.preview) LearnLine("Startvorschau: Objekt horizontal %u mm ab Sensor", learn.previewRange);
    // V3.22: Unbestaetigte Kandidaten bleiben bei Abbruch sichtbar.
    LearnLine("Null mGrad: Ref %ld | Sigma %ld | Trim %ld | %s",
              lroundf(zero.mean*1000), lroundf(zero.sigma*1000),
              lroundf(zero.bias*1000), zero.done ? "OK" : zero.valid ? "offen" : "keine Referenz");
    LearnLine("Ruhe: %u Proben | Gyro Mittel/Sigma [0.001 Grad/s] %ld/%ld",
              zero.n,lroundf(zero.rate*1000),lroundf(zero.gyroSigma*1000));
    LearnLine("Nulltest: %u Proben | Plus/Minus [0.1 mm/s] %ld/%ld | nur RAM",
              zero.count,lroundf(zero.plus*10),lroundf(zero.minus*10));
    LearnLine("Richtung TOF [0.1 mm]: Plus %ld | Minus %ld",
              lroundf(zero.tofPlus*10),lroundf(zero.tofMinus*10));
    LearnLine("Profil: %u Takte/Phase | Weganteil %u Prozent | Schwerpunkt %u mm",
              PHASE_TICKS, (unsigned)lroundf(100 * LEARN_FEED), (unsigned)CENTER_ABOVE_AXLE_MM);
    // Aus derselben Geometrie auch die Umrechnung fuer PowerShell liefern.
    LearnLine("Geometrie: Rad_um %ld | Schritte %ld | MPU/TOF ab Achse %ld/%ld mm",
              lroundf(WHEEL_CIRC_MM * 1000), lroundf(STEPS_PER_REV),
              lroundf(MPU_ARM_MM), lroundf(TOF_ARM_MM));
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
            LearnLine("Spitze [0.01 Grad]: dAcc %+ld dGyro %+ld | Korrelation [0.001] %ld",
                      lroundf(learn.peakA*100), lroundf(learn.peakG*100),
                      lroundf(learn.correlation*1000));
    }
    unsigned missing = 0, last = 0, maxDt = 0;
    for (unsigned i = 0; i < logCount; ++i)
    {
        if (logRows[i].wheelDt >= 0 && !logRows[i].range) ++missing;
        if (logRows[i].range) last = i;
        unsigned dt = i ? logRows[i].ms - logRows[i-1].ms : 0;
        if (dt > maxDt) maxDt = dt;
    }
    LearnLine("Fahrt TOF-Luecken: %u | max. Pitchintervall: %u ms | Trimmwert fest", missing, maxDt);
    if (logCount && logRows[last].range)
    {
        LearnTofGeometry g = LearnTof(logRows[last].pitch, logRows[last].range);
        LearnLine("TOF Strahl: %u mm bei %lu ms | Boden entlang Strahl: %ld mm",
                  logRows[last].range, (unsigned long)logRows[last].ms, g.floorMm);
        if (g.objectX >= 0)
            LearnLine("Objekt horizontal ab Sensor: %ld mm | ab Radachse: %ld mm",
                      g.objectX, g.axleX);
        else LearnLine("Kein Objekt vor dem Boden ermittelt");
    }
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
    if (logTrials) LearnLine("Versuch 1: 0/+10/0/-10/0 mm/s, je %u Takte, keine KP-Adaption", PHASE_TICKS);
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
        if (stage < 2 && stageStart[stage+1] && i == stageStart[stage+1]) ++stage;
        const MpuRow *m = &mpuRows[i];
        unsigned dt = i + 1 == mpuCount && mpuMaxDt > 255 ? mpuMaxDt : m->dt;
        time += dt;
        LearnLine("%lu;%u;%s;%d;%d;%ld;%ld;%ld", (unsigned long)time, dt,
                  stages[stage], m->angle, m->rate, lroundf(stageBias[stage]*1000),
                  (long)m->integral, lroundf(stageOrigin[stage]*100));
    }
    LearnLine("END MPU %u", mpuCount);
    // V3.19: Auch bei fehlender Freigabe den kompletten Startblock senden.
    LearnLine("START %u", startCount);
    LearnLine("ms;TOF_mm;ObjektX_mm;Pitch_cdeg;Gyro_cdeg_s;Stabil;Status;MPU_dt_ms");
    for (unsigned i = 0; i < startCount && !logFailed; ++i)
    {
        const StartRow *r = &startRows[i];
        LearnTofGeometry g = LearnTof(r->pitch, r->raw);
        LearnLine("%u;%u;%ld;%d;%d;%u;%s;%u", r->ms, r->raw, g.objectX,
                  r->pitch, r->gyro, r->stable, startText[r->status], r->mpuDt);
    }
    LearnLine("END START %u", startCount);
    // Kompaktes 49-ms-Protokoll getrennt vom 7-ms-Fahrpuffer.
    LearnLine("ZERO %u",zero.count);
    LearnLine("ms;Phase;Pitch_mdeg;Zero_mdeg;Delta_1e5;Sigma_mdeg;Drift_cmm_s;Achse_dmm_s;Weg_cmm;TOF_mm;Soll_mdeg;Status");
    for (unsigned i=0; i<zero.count && !logFailed; ++i)
    {
        const ZeroRow *z=&zero.rows[i];
        LearnLine("%u;%s;%d;%d;%d;%u;%d;%d;%d;%d;%d;%s",z->ms,zeroPhase[z->phase],
                  z->pitch,z->zero,z->delta,z->sigma,z->drift,z->axle,z->path,z->tof,
                  z->target,zeroState[z->state]);
    }
    LearnLine("END ZERO %u",zero.count);
    LearnLine("CSV %u", logCount);
    LearnLine("ms;Versuch;TOF_mm;Soll_0.1mm;Pitch_0.01Grad;PitchSoll_0.01Grad;VL_mm_s;VR_mm_s;VSoll_mm_s;Bias_0.01Grad;dt_ms;driveSpeed_mm_s;tiltSpeed_mm_s;driveRequest_0.01Grad;"
              "PID_L_0.01;PID_R_0.01;Int_L_0.01;Int_R_0.01;IstDelta_L;IstDelta_R;Rest_L;Rest_R;Befehle_L;Befehle_R;"
              "AX_raw;AY_raw;AZ_raw;GyroPitch_0.01Grad_s;PitchAcc_0.01Grad;"
              "P_L_0.01;P_R_0.01;I_L_0.01;I_R_0.01;D_L_0.01;D_R_0.01;Rad_dt_ms;Pos;Ziel"
              ";Alpha_cRad_s2;AYtan_1e4g;PitchK_cdeg;Boden_mm;ObjektX_mm;AchseX_mm;MPU_dt_ms;vA10;vS10;eV10");
    for (unsigned i = 0; i < logCount && !logFailed; ++i)
    {
        const LearnRow *r = &logRows[i];
        // Ungefilterter Winkel vor dem Software-Tiefpass, gleicher Nullpunkt
        // wie Pitch_Grad. atan2 erst nach Motorstopp aus den Rohwerten bilden.
        float accAngle = atan2f((float)r->ay, -(float)r->ax) - logPitchZero;
        // Nur der Abstandssollwert bleibt im Fahrprofil leer
        // (Platzhalter 0 auf der Leitung). Stellanteile mit zwei Dezimalen.
        // Bestehende Spaltenfolge beibehalten. I-Anteil ist abgeschaltet.
        // V3.14: Die bisherigen Geschwindigkeiten erst nach dem Stopp
        // aus den Radpaar-Differenzen berechnen. So bleibt RAM fuer Pos/Ziel.
        float dt = r->wheelDt > 0 ? r->wheelDt * 0.001f : 1.0f;
        int left = lroundf(r->deltaL * STEP_MM / dt);
        int right = lroundf(r->deltaR * STEP_MM / dt);
        long alpha = 0, tangent = 0, corrected = 0;
        LearnRotation(i, &alpha, &tangent, &corrected);
        LearnTofGeometry tof = LearnTof(r->pitch, r->range);
        long pid = r->pid, integral = r->integrated;
        long p = r->p, d = r->d;
        LearnLine("%lu;1;%u;0;%d;%d;%d;%d;%d;%ld;%u;%d;%d;%d;%ld;%ld;%ld;%ld;%d;%d;%d;%d;%u;%u"
                  ";%d;%d;%d;%ld;%ld;%ld;%ld;0;0;%ld;%ld;%d;%d;%d;%ld;%ld;%ld;%ld;%ld;%ld;%lu;%d;%d;%d",
                  (unsigned long)r->ms, r->range, r->pitch, r->targetPitch,
                  left, right, r->speedTarget, lroundf(zero.bias*100), i ? r->ms - logRows[i-1].ms : 0, r->driveSpeed, r->tiltSpeed, r->request,
                  r->cmdL ? pid : 0L, r->cmdR ? pid : 0L,
                  r->cmdL ? integral : 0L, r->cmdR ? integral : 0L,
                  r->deltaL, r->deltaR, r->errorL, r->errorR, r->cmdL, r->cmdR,
                  r->ax, r->ay, r->az, (long)r->gyroPitch, lroundf(accAngle*5729.578f),
                  r->cmdL ? p : 0L, r->cmdR ? p : 0L, r->cmdL ? d : 0L, r->cmdR ? d : 0L,
                  r->wheelDt, r->position, r->target, alpha, tangent, corrected, tof.floorMm, tof.objectX, tof.axleX,
                  (unsigned long)(i ? r->ms - logRows[i-1].ms : firstMpuDt),
                  r->axle10, r->center10, r->speedError10);
    }
    LearnLine("END BALi %u", logCount);
    if (logFailed) setLED(RED);
}
