<#
.SYNOPSIS
Empfaengt eine BALi-Lernfahrt vom ST-LINK und kopiert die Kurzdiagnose.
.EXAMPLE
.\LearnDist.ps1 -Port COM11
.EXAMPLE
.\LearnDist.ps1 -InputFile .\Mitschnitt.txt -NoClipboard
#>
[CmdletBinding(DefaultParameterSetName='Serial')]
param(
    [Parameter(ParameterSetName='Serial')]
    [ValidatePattern('^COM[0-9]+$')][string]$Port,
    [Parameter(Mandatory, ParameterSetName='File')][string]$InputFile,
    [string]$OutputDirectory,
    [switch]$NoClipboard
)
$ErrorActionPreference = 'Stop'
# Windows PowerShell kann beim Binden der Parameter noch einen leeren
# PSScriptRoot liefern. Den Standardordner erst im Skript bestimmen.
if ([string]::IsNullOrWhiteSpace($OutputDirectory)) {
    $scriptDir = $PSScriptRoot
    if (!$scriptDir -and $MyInvocation.MyCommand.Path) {
        $scriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
    }
    if (!$scriptDir) { throw 'Bitte LearnDist.cmd starten oder -OutputDirectory angeben.' }
    $OutputDirectory = Join-Path $scriptDir 'Messdaten'
}
$serial = $null
$reader = $null

function Find-BaliPort {
    # Nur aktuell angemeldete ST-LINK-Ports zulassen. Bei mehreren Boards
    # muss der Benutzer den Port explizit auswaehlen.
    $live = [System.IO.Ports.SerialPort]::GetPortNames()
    $ports = @(Get-ItemProperty 'HKLM:\SYSTEM\CurrentControlSet\Enum\USB\*\*' -ErrorAction SilentlyContinue |
        ForEach-Object {
            if ($_.FriendlyName -match 'ST-?Link.*\((COM\d+)\)' -and $Matches[1] -in $live) {
                $Matches[1]
            }
        } | Sort-Object -Unique)
    if ($ports.Count -ne 1) {
        throw "ST-LINK nicht eindeutig erkannt. Port explizit angeben, z.B. LearnDist.cmd -Port COM11. Vorhandene Ports: $($live -join ', ')"
    }
    return $ports[0]
}

function Receive-BaliBlock($Connection) {
    # V3.20: Erst den kompletten ASCII-Block puffern. Die aufwendige
    # CSV-Auswertung darf den COM-Empfang nicht ausbremsen.
    $buffer = [byte[]]::new(8192)
    $block = [Text.StringBuilder]::new()
    $pending = ''
    $timer = [Diagnostics.Stopwatch]::new()
    $lines = 0
    while ($true) {
        try {
            $n = $Connection.Read($buffer, 0, $buffer.Length)
        } catch [System.TimeoutException] {
            # Vor BEGIN unbegrenzt warten. Nach einer Unterbrechung
            # keine Daten zweier B1-Uebertragungen zusammenfuegen.
            if ($lines -and $timer.ElapsedMilliseconds -ge 10000) {
                Write-Warning "$($Connection.PortName) - 10 s ohne Daten. Abschnitt $section, $lines Zeilen, $($block.Length) Zeichen. Am Ergebnisbildschirm B1 erneut druecken. Warte auf neuen Beginn."
                $lines = 0
                $pending = ''
                [void]$block.Clear()
            }
            continue
        }
        $timer.Restart()
        $pending += [Text.Encoding]::ASCII.GetString($buffer, 0, $n)
        $pos = 0
        while (($end = $pending.IndexOf([char]10, $pos)) -ge 0) {
            $row = $pending.Substring($pos, $end - $pos).TrimEnd([char]13)
            $pos = $end + 1
            # B1 darf auch direkt nach einer abgebrochenen Teilzeile kommen.
            if ($row -cmatch 'BEGIN BALi (?:[1-9]|1[0-4])$') {
                $row = $Matches[0]
                [void]$block.Clear()
                $lines = 0
                $section = 'Diagnose'
                Write-Host "Empfange $row ..."
            } elseif (!$lines) { continue }
            if ($row -cmatch '^(PARAMETERS|TFT|MPU|START|ZERO|CSV)( \d+)?$') {
                $section = $row
                Write-Host "Empfang $section"
            }
            [void]$block.AppendLine($row)
            $lines++
            if ($row -cmatch '^END BALi \d+$') {
                return $block.ToString()
            }
            if ($block.Length -gt 4194304) { throw 'Datenblock ohne Abschluss zu gross.' }
        }
        $pending = $pending.Substring($pos)
        if ($pending.Length -gt 8192) { throw 'Keine Zeilentrennung. Bitte Port und Baudrate pruefen.' }
    }
}

function Read-BaliLine {
    $line = $reader.ReadLine()
    if ($null -eq $line) { throw 'Datei endet vor dem vollstaendigen Datenblock.' }
    return $line
}

try {
    if ($InputFile) {
        $reader = [IO.File]::OpenText((Resolve-Path -LiteralPath $InputFile).ProviderPath)
    } else {
        if (!$Port) { $Port = Find-BaliPort }
        $serial = [IO.Ports.SerialPort]::new($Port, 115200, 'None', 8, 'One')
        $serial.ReadTimeout = 1000
        $serial.ReadBufferSize = 65536
        $serial.Open()
        Write-Host "Warte auf $Port. Lernfahrt starten oder am Ergebnisbildschirm B1 druecken. Abbruch mit Strg+C."
        $reader = [IO.StringReader]::new((Receive-BaliBlock $serial))
        $serial.Dispose()
        $serial = $null
    }

    do { $line = Read-BaliLine } until ($line -cmatch '^BEGIN BALi (?:[1-9]|1[0-4])$')
    # Protokoll 1 (V3.6) bleibt fuer alte Geraete und Mitschnitte lesbar.
    $zeroTest = $line -ceq 'BEGIN BALi 14'
    $driveTest = $zeroTest -or $line -ceq 'BEGIN BALi 13'
    $timedGyro = $driveTest -or $line -ceq 'BEGIN BALi 12'
    $hasStart = $timedGyro -or $line -ceq 'BEGIN BALi 11'
    $objectRange = $hasStart -or $line -ceq 'BEGIN BALi 10'
    $geometry = $objectRange -or $line -ceq 'BEGIN BALi 9'
    $wheel14 = $geometry -or $line -ceq 'BEGIN BALi 8'
    $hasTft = $wheel14 -or $line -ceq 'BEGIN BALi 7'
    $hasMpu = $hasTft -or $line -ceq 'BEGIN BALi 6'
    $fast = $hasMpu -or $line -ceq 'BEGIN BALi 5'
    $pitchTest = $fast -or $line -ceq 'BEGIN BALi 4'
    $diagnostic = $pitchTest -or $line -ceq 'BEGIN BALi 3'
    $extended = $diagnostic -or $line -ceq 'BEGIN BALi 2'
    Write-Host 'Pruefe Lernprotokoll ...'
    $summary = [Collections.Generic.List[string]]::new()
    $parameters = [Collections.Generic.List[string]]::new()
    $csv = [Collections.Generic.List[string]]::new()
    while (($line = Read-BaliLine) -cne 'PARAMETERS') {
        if ($summary.Count -ge 32 -or !$line) { throw 'Ungueltige Zusammenfassung.' }
        $summary.Add($line)
    }
    if ($summary.Count -lt 3 -or $summary[0] -notlike 'Bala-* LearnDistCtrl*' -or
        $summary[1] -notlike 'Ergebnis: *') { throw 'Fehlende Lern-Diagnose.' }
    $counts = $summary | Where-Object { $_ -match '^Versuche: ' }
    if ($counts -notmatch '^Versuche: (\d+) \| Messwerte: (\d+) \|') { throw 'Fehlende Zaehler.' }
    $trials = [int]$Matches[1]
    $expected = [int]$Matches[2]
    if ($trials -gt 16 -or $expected -gt 3552) { throw 'Ungueltige Anzahl Messungen.' }
    for ($i = 1; $i -le $trials; $i++) {
        $line = Read-BaliLine
        if ($line -notlike "Versuch ${i}: *") { throw "Parametersatz $i fehlt." }
        $parameters.Add($line)
    }
    # V3.13: Die TFT-Aufrufe haben keinen festen Abtasttakt. Deshalb
    # separat von MPU- und Fahrdaten einlesen und auf Vollstaendigkeit pruefen.
    if ($hasTft) {
        if ((Read-BaliLine) -cnotmatch '^TFT (\d+)$') { throw 'TFT-Block fehlt.' }
        $countTft = [int]$Matches[1]
        if ($countTft -lt 1 -or $countTft -gt $(if ($hasStart) { 80 } else { 16 })) { throw 'Ungueltige TFT-Anzahl.' }
        $tft = [Collections.Generic.List[string]]::new()
        $tft.Add('Nr;Ausgabe;Dauer_ms')
        $totalTft = $maxTft = 0
        for ($i = 1; $i -le $countTft; $i++) {
            $line = Read-BaliLine
            if ($line -cnotmatch '^(\d+);([A-Za-z0-9_]+);(\d+)$' -or [int]$Matches[1] -ne $i) {
                throw "Fehler in TFT-Zeile $i."
            }
            $duration = [long]$Matches[3]
            $totalTft += $duration
            if ($duration -gt $maxTft) { $maxTft = $duration }
            $tft.Add($line)
        }
        if ((Read-BaliLine) -cne "END TFT $countTft" -or
            $summary -cnotcontains "TFT: $countTft Aufrufe | Summe $totalTft ms | Maximum $maxTft ms") {
            throw 'TFT-Zeiten stimmen nicht mit der Zusammenfassung ueberein.'
        }
    }
    # V3.20: Der kalibrierte Nullpunkt bleibt nach der Ruhephase fest.
    # Rohwerte beibehalten, korrigierte Rate in einer eigenen Spalte.
    if ($timedGyro) {
        $offsetLine = $summary | Where-Object { $_ -like 'Gyro Z Offset*' }
        if (!$offsetLine -or $offsetLine -notmatch '^Gyro Z Offset \[0\.001 Grad/s\]: (-?\d+) \| Sigma (\d+) \| (kalibriert|kein neuer Abgleich)$') {
            throw 'Gyro-Nullpunkt fehlt.'
        }
        $biasDps = [int]$Matches[1] / 1000
        $biasText = $biasDps.ToString('F3',$culture)
        $sigmaText = ([int]$Matches[2] / 1000).ToString('F3',$culture)
        $summary.Add("Gyro Z [Grad/s] Offset $biasText | Streuung $sigmaText | $($Matches[3])")
    }
    # Ab V3.12 hat die Vorpruefung einen eigenen Datenblock. Seine
    # Zeitbasis startet mit der ersten MPU-Probe, vor dem Motorstart.
    $culture = [Globalization.CultureInfo]::GetCultureInfo('de-DE')
    if ($hasMpu) {
        $mpu = [Collections.Generic.List[string]]::new()
        $mpuHeader = 'ms;dt_ms;Phase;Acc_Grad;GyroZ_Grad_s;Bias_Grad_s;GyroInt_Grad;Start_Grad;AccDelta_Grad;GyroAbsolut_Grad'
        if ($timedGyro) { $mpuHeader += ';GyroZ_korr_Grad_s' }
        $mpu.Add($mpuHeader)
        if ((Read-BaliLine) -cnotmatch '^MPU (\d+)$') { throw 'MPU-Block fehlt.' }
        $countMpu = [int]$Matches[1]
        if ($countMpu -gt 4000 -or (Read-BaliLine) -cne 'ms;dt_ms;Phase;Acc_cdeg;Gyro_cdeg_s;Bias_mdeg_s;GyroInt_cdeg;Start_cdeg') {
            throw 'MPU-Kopf ungueltig.'
        }
        $timeMpu = 0
        for ($i = 0; $i -lt $countMpu; $i++) {
            $line = Read-BaliLine
            if ($line -cnotmatch '^\d+;\d+;(Ruhe|Neigen|Rueckkehr)(;-?\d+){5}$') {
                throw "Fehler in MPU-Zeile $($i+1)."
            }
            $f = $line.Split(';')
            $timeMpu += [int]$f[1]
            if ($timeMpu -ne [int]$f[0]) { throw "Zeitfehler in MPU-Zeile $($i+1)." }
            # Beide Winkel lassen sich relativ zur letzten Ruhelage oder
            # absolut vergleichen. In Ruhe ist der Nullpunkt noch unbekannt.
            $delta = $absolute = $corrected = ''
            if ($timedGyro -and $f[2] -ne 'Ruhe') {
                $corrected = ';' + (([int]$f[4] / 100) - ([int]$f[5] / 1000)).ToString('F3',$culture)
            } elseif ($timedGyro) { $corrected = ';' }
            if ($f[2] -ne 'Ruhe') {
                $delta = (([int]$f[3] - [int]$f[7]) / 100).ToString('F2', $culture)
                $absolute = (([int]$f[7] + [int]$f[6]) / 100).ToString('F2', $culture)
            }
            foreach ($k in 3,4,6,7) { $f[$k] = ([int]$f[$k] / 100).ToString('F2', $culture) }
            $f[5] = ([int]$f[5] / 1000).ToString('F3', $culture)
            if ($f[2] -eq 'Ruhe') { $f[5] = $f[6] = $f[7] = '' }
            $mpu.Add(($f -join ';') + ";$delta;$absolute$corrected")
        }
        if ((Read-BaliLine) -cne "END MPU $countMpu") { throw 'MPU-Abschluss fehlt.' }
    }
    # V3.19: Die Startphase hat eine eigene Zeitbasis ab Gruen und
    # bleibt auch bei einem Timeout ohne einzige Fahrprobe auswertbar.
    if ($hasStart) {
        if ((Read-BaliLine) -cnotmatch '^START (\d+)$') { throw 'Startblock fehlt.' }
        $countStart = [int]$Matches[1]
        $startWire = 'ms;TOF_mm;ObjektX_mm;Pitch_cdeg;Gyro_cdeg_s;Stabil;Status'
        $startHeader = 'ms;TOF_mm;TOF_ObjektX_mm;Pitch_Grad;GyroZ_Grad_s;Stabil;Status'
        $startPattern = '^\d+;\d+;(-1|\d+);-?\d+;-?\d+;[0-3];[A-Za-z0-9 ]+'
        if ($timedGyro) {
            $startWire += ';MPU_dt_ms'
            $startHeader += ';MPU_dt_ms;GyroOffset_Grad_s;GyroZ_korr_Grad_s'
            $startPattern += ';\d+'
        }
        $startPattern += '$'
        if ($countStart -gt 615 -or (Read-BaliLine) -cne $startWire) {
            throw 'Ungueltiger Startkopf.'
        }
        $startRows = [Collections.Generic.List[string]]::new()
        $startRows.Add($startHeader)
        $previousMs = -1
        $statusCounts = @{}
        for ($i = 0; $i -lt $countStart; $i++) {
            $line = Read-BaliLine
            if ($line -cnotmatch $startPattern) {
                throw "Fehler in Startzeile $($i+1)."
            }
            $f = $line.Split(';')
            if ([int]$f[0] -le $previousMs -or [int]$f[0] -ge 30000) { throw 'Zeitfehler in Startphase.' }
            $previousMs = [int]$f[0]
            if ($f[1] -eq '0' -or [int]$f[1] -ge 8190) { $f[1] = '' }
            if ($f[2] -eq '-1') { $f[2] = '' }
            if ($timedGyro) {
                $f += @($biasText, (([int]$f[4] / 100) - $biasDps).ToString('F3',$culture))
            }
            foreach ($k in 3,4) { $f[$k] = ([int]$f[$k] / 100).ToString('F2',$culture) }
            $statusCounts[$f[6]]++
            $startRows.Add(($f -join ';'))
        }
        if ((Read-BaliLine) -cne "END START $countStart") { throw 'Startblock unvollstaendig.' }
        if ($countStart) {
            if ($summary -cnotcontains "Startphase: $countStart Proben | letzte bei $previousMs ms | $($f[6])") {
                throw 'Startblock und Zusammenfassung widersprechen sich.'
            }
            $groups = $statusCounts.GetEnumerator() | Sort-Object Value -Descending |
                ForEach-Object { "$($_.Key) $($_.Value)" }
            $summary.Add('Startstatus (Proben): ' + ($groups -join ', '))
        }
    }
    # V3.22: Unabhaengige Zeitachse ab Motorfreigabe. Bei einem Abbruch
    # bleibt die letzte Kandidatenlage sichtbar, ohne sie als Erfolg zu melden.
    if ($zeroTest) {
        $zeroInfo = $summary | Where-Object { $_ -like 'Null mGrad:*' }
        if ($zeroInfo -notmatch '^Null mGrad: Ref (-?\d+) \| Sigma (\d+) \| Trim (-?\d+) \| (OK|offen|keine Referenz)$') {
            throw 'Angaben zur Nulllage fehlen.'
        }
        $refDeg = ([int]$Matches[1]/1000).ToString('F3',$culture)
        $trim = [int]$Matches[3]/1000
        $result = $Matches[4]
        if ($result -eq 'keine Referenz') { $refDeg = '' }
        if (($expected -and $result -ne 'OK') -or [math]::Abs($trim) -gt 0.5) { throw 'Unplausible Freigabe.' }
        if ((Read-BaliLine) -cnotmatch '^ZERO (\d+)$') { throw 'Nullblock fehlt.' }
        $nz = [int]$Matches[1]
        if ($nz -gt 166 -or (Read-BaliLine) -cne 'ms;Phase;Pitch_mdeg;Zero_mdeg;Delta_1e5;Sigma_mdeg;Drift_cmm_s;Achse_dmm_s;Weg_cmm;TOF_mm;Soll_mdeg;Status') { throw 'Nullkopf fehlerhaft.' }
        $zeros = [Collections.Generic.List[string]]::new()
        $zeros.Add('ms;Phase;Pitch_Grad;PitchStart_Grad;PitchBalanceZero_Grad;PitchControl_Grad;PitchSigma_Grad;VDrift_mm_s;DeltaBias_Grad;AdaptAktiv;AdaptStatus;VAchse_mm_s;WegAchse_mm;TOF_AchseX_mm;PitchSoll_Grad')
        $lastMs = -1
        $updates = 0
        $status = 'kein Motorstart'
        $sigma = $drift = ''
        for ($i=0; $i -lt $nz; $i++) {
            $line = Read-BaliLine
            if ($line -cnotmatch '^\d+;(Beruhigen|Plus|Minus|Adaption|Pruefen)(;-?\d+){9};[A-Za-z]+$') { throw "Ungueltige Nullprobe $i." }
            $f = $line.Split(';')
            $dt = [int]$f[0] - $lastMs
            $lastMs = [int]$f[0]
            $status = $f[11]
            $on = [int]($status -eq 'Aktiv')
            if ($dt -le 0 -or $lastMs -ge 8000 -or [Math]::Abs([int]$f[3]) -gt 500 -or
                (![bool]$on -and [int]$f[4] -ne 0) -or [math]::Abs([int]$f[4]) -gt ($dt*20+1)) {
                throw "Zeit oder Trimmschritt ungueltig bei $i."
            }
            $updates += $on
            $pitch = [int]$f[2]/1000
            $before = [int]$f[3]/1000
            $sigma = if ($f[5] -eq '65535') { '' } else { ([int]$f[5]/1000).ToString('F3',$culture) }
            $drift = if ($f[6] -eq '-32768') { '' } else { ([int]$f[6]/100).ToString('F2',$culture) }
            if ($f[9] -eq '-1') { $f[9] = '' }
            $zeros.Add((@($f[0],$f[1],$pitch.ToString('F3',$culture),$refDeg,$before.ToString('F3',$culture),
                ($pitch-$before).ToString('F3',$culture),$sigma,$drift,([int]$f[4]/100000).ToString('F5',$culture),
                $on,$status,([int]$f[7]/10).ToString('F1',$culture),([int]$f[8]/100).ToString('F2',$culture),
                $f[9],([int]$f[10]/1000).ToString('F3',$culture)) -join ';'))
        }
        if ((Read-BaliLine) -cne "END ZERO $nz" -or ($result -eq 'OK' -and $status -ne 'Bestaetigt')) { throw 'Nullblock unvollstaendig.' }
        $summary.Add("Nullabgleich $result | Schritte $updates | letzter Status $status | Trim $($trim.ToString('F3',$culture)) Grad")
        if ($drift) { $summary.Add("Letztes Fenster: Drift $drift mm/s | Pitch-Sigma $sigma Grad") }
    }
    $wireHeader = 'ms;Versuch;TOF_mm;Soll_0.1mm;Pitch_0.01Grad;PitchSoll_0.01Grad;VL_mm_s;VR_mm_s;VSoll_mm_s;Bias_0.01Grad'
    $csvHeader = 'ms;Versuch;TOF_mm;Soll_mm;Pitch_Grad;PitchSoll_Grad;VL_mm_s;VR_mm_s;VSoll_mm_s;Bias_Grad'
    $pattern = '^\d+;\d+;\d+;\d+(;-?\d+){6}$'
    if ($extended) {
        $wireHeader += ';dt_ms;driveSpeed_mm_s;tiltSpeed_mm_s;driveRequest_0.01Grad'
        $csvHeader += ';dt_ms;driveSpeed_mm_s;tiltSpeed_mm_s;driveRequest_Grad'
        $pattern = '^\d+;\d+;\d+;\d+(;-?\d+){6};\d+(;-?\d+){3}$'
    }
    if ($diagnostic) {
        # V3.8: zehn zusaetzliche Felder. Rest und IstDelta sind ganze
        # Mikroschritte, die Stellanteile werden in Hundertsteln gesendet.
        $wireHeader += ';PID_L_0.01;PID_R_0.01;Int_L_0.01;Int_R_0.01;IstDelta_L;IstDelta_R;Rest_L;Rest_R;Befehle_L;Befehle_R'
        $csvHeader += ';PID_L;PID_R;Int_L;Int_R;IstDelta_L;IstDelta_R;Rest_L;Rest_R;Befehle_L;Befehle_R'
        $pattern = '^\d+;\d+;\d+;0(;-?\d+){6};\d+(;-?\d+){11}(;\d+){2}$'
    }
    if ($pitchTest) {
        # V3.10 erweitert die 24 bisherigen Spalten um einen MPU-Datensatz
        # und die drei Stellanteile je Rad. Alte Mitschnitte bleiben lesbar.
        $wireHeader += ';AX_raw;AY_raw;AZ_raw;GyroPitch_0.01Grad_s;PitchAcc_0.01Grad;P_L_0.01;P_R_0.01;I_L_0.01;I_R_0.01;D_L_0.01;D_R_0.01'
        $csvHeader += ';AX_raw;AY_raw;AZ_raw;GyroPitch_Grad_s;PitchAcc_Grad;P_L;P_R;I_L;I_R;D_L;D_R'
        $pattern = $pattern.TrimEnd('$') + '(;-?\d+){11}$'
    }
    if ($fast) {
        # V3.11 trennt das 7-ms-Pitchintervall vom 49-ms-Radintervall.
        $wireHeader += ';Rad_dt_ms'
        $csvHeader += ';Rad_dt_ms'
        $pattern = $pattern.TrimEnd('$') + ';(-1|\d+)$'
    }
    if ($wheel14) {
        # V3.14: Je 7-ms-Zeile nur ein Rad. Beide Zeitreihen getrennt
        # fortschreiben, damit die 49-ms-Radpaare unveraendert bleiben.
        $wireHeader += ';Pos;Ziel'
        $csvHeader += ';Pos_L;Pos_R;Ziel_L;Ziel_R;dt_L_ms;dt_R_ms;Delta14_L;Delta14_R;V14_L_mm_s;V14_R_mm_s;Rest14_L;Rest14_R'
        $pattern = $pattern.TrimEnd('$') + '(;-?\d+){2}$'
        $previous = @($null,$null)
        $samples = @(0,0)
        $maxInterval = @(0,0)
        $pathSteps = @(0,0)
        $maxRest = @(0,0)
        $mmPerStep = 375.0 / 3200 # Historische Umrechnung fuer V3.14
    }
    if ($geometry) {
        # V3.15: Geometrie aus der Firmware, damit auch spaetere Aenderungen
        # fuer 14-ms- und 49-ms-Geschwindigkeiten gleich umgesetzt werden.
        $geoLine = $summary | Where-Object { $_ -like 'Geometrie: *' }
        if (!$geoLine -or $geoLine -notmatch '^Geometrie: Rad_um ([1-9]\d*) \| Schritte ([1-9]\d*) \|') {
            throw 'Radgeometrie fehlt oder ist ungueltig.'
        }
        $mmPerStep = [double]$Matches[1] / 1000 / [double]$Matches[2]
        $wireHeader += ';Alpha_cRad_s2;AYtan_1e4g;PitchK_cdeg;Boden_mm'
        $csvHeader += ';Alpha_rad_s2;AYtan_g;PitchK_Grad;TOF_Boden_mm'
        $pattern = $pattern.TrimEnd('$') + '(;-?\d+){4}$'
        $gyro = [double[]]::new($expected)
        $uniform = $true
        $sumX = $sumY = $sumXX = $sumYY = $sumXY = 0.0
    }
    if ($objectRange) {
        # V3.16: TOF_mm bleibt die Schraegstrecke wie in alten Mitschnitten.
        # Die Firmware prueft den Bodenabstand vor der Rundung auf ganze mm.
        $wireHeader += ';ObjektX_mm;AchseX_mm'
        $csvHeader += ';TOF_ObjektX_mm;TOF_AchseX_mm'
        $pattern = $pattern.TrimEnd('$') + '(;-?\d+){2}$'
    }
    # V3.18: Blockgrenzen und KP aus der Firmware, auch bei Abbruch.
    $blockSize = 0
    $kpLine = $summary | Where-Object { $_ -like 'KP je Block*' }
    if ($kpLine) {
        if ($kpLine -notmatch '^KP je Block \[0\.01\]: (\d+)/(\d+)/(\d+) \| je ([1-9]\d*) Takte \|') {
            throw 'Fehlerhafte KP-Blockangabe.'
        }
        $blockSize = [int]$Matches[4]
        if ($expected -gt 3*$blockSize) { throw 'Zu viele Takte fuer drei KP-Bloecke.' }
        $kpValues = foreach ($k in 1,2,3) { ([int]$Matches[$k] / 100).ToString('F2',$culture) }
        $csvHeader += ';Lernblock;Pitch_KP'
    }
    if ($timedGyro) {
        $wireHeader += ';MPU_dt_ms'
        $pattern = $pattern.TrimEnd('$') + ';\d+$'
        $csvHeader += ';MPU_dt_ms;GyroOffset_Grad_s;GyroZ_korr_Grad_s'
        $intervals = [Collections.Generic.List[int]]::new()
    }
    if ($driveTest) {
        # V3.21: Vorzeichen positiv zum festen Ziel. Die Projektion ab
        # Radachse entfernt die Bewegung der Sensorhalterung beim Kippen.
        $profile = $summary | Where-Object { $_ -like 'Profil: *' }
        $feed = if ($zeroTest) { 0.0 } else { 0.25 }
        $speed = if ($zeroTest) { 10 } else { 15 }
        $percent = [int]($feed*100)
        if ($profile -ne "Profil: 143 Takte/Phase | Weganteil $percent Prozent | Schwerpunkt 80 mm" -or
            $expected -gt 715) { throw 'Fahrprofil ungueltig.' }
        $wireHeader += ';vA10;vS10;eV10'
        $pattern = $pattern.TrimEnd('$') + '(;-?\d+){3}$'
        $csvHeader += ';Fahrphase;Pitch_KP;VAchse_mm_s;VSchwerpunkt_mm_s;VFehler_mm_s;WegAchse_mm;WegTOF_mm;WegModell_mm;WegAuf_mm;Auf_L;Auf_R'
        if ($zeroTest) {
            $csvHeader += ';PitchStart_Grad;PitchBalanceZero_Grad;PitchControl_Grad;PitchSigma_Grad;VDrift_mm_s;DeltaBias_Grad;AdaptAktiv;AdaptStatus'
        }
        $phases = @('Halten','Vor','Bremsen','Zurueck','Ausregeln')
        $axlePath = $modelPath = 0.0
        $reference = $null
        $phaseData = foreach ($phase in $phases) {
            @{Count=0; SumSq=0.0; Axle=0.0; Model=0.0; ToF=@()}
        }
    }
    if ((Read-BaliLine) -cne "CSV $expected" -or (Read-BaliLine) -cne $wireHeader) {
        throw 'CSV-Kopf unvollstaendig oder falsches Format.'
    }
    # Ganzzahlen vom STM32 in mm und Grad fuer deutsches Excel umrechnen.
    $csv.Add($csvHeader)
    for ($i = 0; $i -lt $expected; $i++) {
        $line = Read-BaliLine
        if ($line -notmatch $pattern) { throw "Fehler in Messzeile $($i+1)." }
        $fields = $line.Split(';')
        if ($driveTest) {
            $idx = [int][Math]::Floor($i / 143)
            if ([int]$fields[8] -ne @(0,$speed,0,(-$speed),0)[$idx]) { throw "Falsches Fahrprofil bei Probe $i." }
            $part = $phaseData[$idx]
            $part.Count++
            $err = [double]$fields[47] / 10
            $part.SumSq += $err*$err
            $va = $vs = $sa = $st = ''
            if ([int]$fields[35] -gt 0) {
                $va = ([double]$fields[45]/10).ToString('F1',$culture)
                $vs = ([double]$fields[46]/10).ToString('F1',$culture)
                $deltaAxle = [double]$fields[45]*[double]$fields[35]/10000
                $axlePath += $deltaAxle
                $part.Axle += $deltaAxle
                $sa = $axlePath.ToString('F2',$culture)
            }
            if ([int]$fields[43] -ge 0) {
                if ($null -eq $reference) { $reference = [int]$fields[43] }
                $travel = $reference - [int]$fields[43]
                $part.ToF += $travel
                $st = $travel
            }
            # Mittel beider Raeder, Mikroschritte in Hundertsteln.
            # Auf_L/R sind Anteile vor gemeinsamer Rundung mit dem PD.
            $inc = ([double]$fields[16]+[double]$fields[17])*$mmPerStep/200
            $modelPath += $inc
            $part.Model += $inc
            # Bei 0 % auch negative Modellwege exakt als Null exportieren.
            $applied = if ($zeroTest) { '0,00' } else { ($modelPath*$feed).ToString('F2',$culture) }
            $leftFeed = if ($zeroTest) { '0,0000' } else { ([double]$fields[16]*$feed/100).ToString('F4',$culture) }
            $rightFeed = if ($zeroTest) { '0,0000' } else { ([double]$fields[17]*$feed/100).ToString('F4',$culture) }
            $motion = @($phases[$idx],'0,45',$va,$vs,$err.ToString('F1',$culture),$sa,$st,
                $modelPath.ToString('F2',$culture),$applied,$leftFeed,$rightFeed)
        }
        # In der Fahrt ist der Trimmwert eingefroren. Drift und Sigma
        # werden nur im eigenen 49-ms-Nullblock ermittelt.
        if ($zeroTest) {
            $motion += @($refDeg,$trim.ToString('F3',$culture),([int]$fields[4]/100-$trim).ToString('F3',$culture),'','','0,00000',0,'Fest')
        }
        if ($geometry) {
            $gyro[$i] = [double]$fields[27] / 100
            if ($timedGyro) {
                $mpuInterval = [int]$fields[44]
                if ($i -gt 0) {
                    if ($mpuInterval -ne [int]$fields[10]) { throw 'MPU-Zeitabweichung im Fahrblock.' }
                    $intervals.Add($mpuInterval)
                }
                $gyro[$i] -= $biasDps
            }
            # Das erste Startintervall darf kuerzer sein. Das Spektrum
            # beginnt bei der zweiten Probe und braucht danach feste 7 ms.
            if ($i -gt 1 -and $fields[10] -ne '7') { $uniform = $false }
            $model = $fields[38..41]
            if ($objectRange) {
                foreach ($k in 42,43) {
                    if ($fields[$k] -eq '-1') { $fields[$k] = '' }
                    $model += $fields[$k]
                }
            }
            if ($i -eq 0 -or $i -eq $expected-1) {
                $model[0] = $model[1] = $model[2] = ''
            } else {
                # Pearson mit zeitgleichen AY- und Alpha-Werten ohne Randpunkte.
                $x = [double]$fields[38] / 100
                $y = [double]$fields[25] / 16384
                $sumX += $x
                $sumY += $y
                $sumXX += $x*$x
                $sumYY += $y*$y
                $sumXY += $x*$y
                $model[0] = $x.ToString('F2',$culture)
                $model[1] = ([int]$fields[39] / 10000).ToString('F4',$culture)
                $model[2] = ([int]$fields[40] / 100).ToString('F2',$culture)
            }
            if ($model[3] -eq '-1') { $model[3] = '' }
        }
        if ([int]$fields[1] -lt 1 -or [int]$fields[1] -gt $trials) { throw 'Unbekannter Versuch.' }
        $fields[3] = ([int]$fields[3] / 10).ToString('F1', $culture)
        foreach ($index in 4,5,9) {
            $fields[$index] = ([int]$fields[$index] / 100).ToString('F2', $culture)
        }
        if ($extended) {
            # Ohne frischen Abstand bleiben die Radmessungen vollstaendig.
            # Ein leeres Feld verhindert eine falsche Distanz von 0 mm.
            if ($fields[2] -eq '0') { $fields[2] = '' }
            $fields[13] = ([int]$fields[13] / 100).ToString('F2', $culture)
        }
        if ($diagnostic) {
            # Im Winkeltest gibt es weder Distanz- noch Geschwindigkeitssollwert.
            $fields[3] = ''
            if (!$driveTest) { $fields[8] = '' }
            foreach ($index in 14..17) {
                $fields[$index] = ([int]$fields[$index] / 100).ToString('F2', $culture)
            }
            # Vor dem ersten Befehl existiert noch kein Positionsziel.
            if ($fields[10] -eq '0') {
                $fields[18] = $fields[19] = ''
                if ($fields[22] -eq '0') { $fields[20] = '' }
                if ($fields[23] -eq '0') { $fields[21] = '' }
            }
        }
        if ($pitchTest) {
            # AX/AY/AZ bleiben vorzeichenbehaftete Registerwerte.
            foreach ($index in 27..34) {
                $fields[$index] = ([int]$fields[$index] / 100).ToString('F2', $culture)
            }
            if ($fields[24] -eq '0' -and $fields[25] -eq '0') { $fields[28] = '' }
        }
        if ($fast) {
            # -1 = kein Radpaar gelesen, 0 = erster Wert ohne Differenz.
            if ([int]$fields[35] -le 0) {
                foreach ($index in 6,7,12,18,19) { $fields[$index] = '' }
            }
            if ($fields[35] -eq '-1') {
                $fields[20] = $fields[21] = $fields[35] = ''
            }
        }
        if ($wheel14) {
            $extra = [string[]]::new(12)
            $flags = $fields[22] + $fields[23]
            if ($flags -notin '00','10','01') { throw "Ungueltige Radzuordnung in Zeile $($i+1)." }
            if ($flags -ne '00') {
                $side = [int]$fields[23] # links 0, rechts 1
                $ms = [int]$fields[0]
                $pos = [int][int16]$fields[36]
                $target = [int][int16]$fields[37]
                $extra[$side] = $pos
                $extra[2+$side] = $target
                $old = $previous[$side]
                if ($null -ne $old) {
                    $dt = $ms - $old.Time
                    if ($dt -le 0) { throw "Ungueltiges Radintervall in Zeile $($i+1)." }
                    # Der Treiberzaehler laeuft nach 16 Bit um. Beim Lesen
                    # galt noch das Ziel des vorigen Befehls desselben Rads.
                    $delta = (($pos - $old.Pos + 32768) -band 65535) - 32768
                    $rest = (($old.Target - $pos + 32768) -band 65535) - 32768
                    $extra[4+$side] = $dt
                    $extra[6+$side] = $delta
                    $extra[8+$side] = ($delta * $mmPerStep * 1000 / $dt).ToString('F2', $culture)
                    $extra[10+$side] = $rest
                    $maxInterval[$side] = [Math]::Max($maxInterval[$side],$dt)
                    $maxRest[$side] = [Math]::Max($maxRest[$side],[Math]::Abs($rest))
                    $pathSteps[$side] += [Math]::Abs($delta)
                }
                $samples[$side]++
                $previous[$side] = @{Time=$ms; Pos=$pos; Target=$target}
            }
            $fields = $fields[0..35] + $extra
            if ($geometry) { $fields += $model }
        }
        if ($blockSize) {
            $blockIndex = [int][Math]::Floor($i / $blockSize)
            $fields += @(($blockIndex+1),$kpValues[$blockIndex])
        }
        if ($timedGyro) {
            $fields += @($mpuInterval,$biasText,$gyro[$i].ToString('F3',$culture))
        }
        if ($driveTest) { $fields += $motion }
        $csv.Add($fields -join ';')
    }
    if ($timedGyro -and $intervals.Count) {
        $stats = $intervals | Measure-Object -Minimum -Maximum -Average
        $summary.Add("MPU Fahrt dt [ms] min/mittel/max $($stats.Minimum)/$($stats.Average.ToString('F2',$culture))/$($stats.Maximum)")
    }
    if ($wheel14 -and $expected) {
        $summary.Add("Einzelrad L/R: $($samples -join '/') Proben | max. dt $($maxInterval -join '/') ms | ABS $($pathSteps -join '/') Mikroschritte | max. Rest $($maxRest -join '/') Mikroschritte")
    }
    if ((Read-BaliLine) -cne "END BALi $expected") { throw 'Abschluss oder Zeilenzahl fehlt.' }
} finally {
    if ($serial) { $serial.Dispose() }
    if ($reader) { $reader.Dispose() }
}

# V3.21: Je Bewegungsphase robuste Wegschaetzung aus je drei
# TOF-Messungen am Anfang und Ende. Nur bei feststehendem Ziel.
if ($driveTest -and $expected) {
    foreach ($k in 0..4) {
        $part = $phaseData[$k]
        if (!$part.Count) { continue }
        $n = $part.ToF.Count
        $tofText = 'zu wenige Werte'
        if ($n -ge 6) {
            $dx = ($part.ToF[-3..-1] | Sort-Object)[1] - ($part.ToF[0..2] | Sort-Object)[1]
            $tofText = "$dx mm"
            if ($k -in 1,3 -and $part.Count -eq 143) {
                $direction = if ($k -eq 1) { 1 } else { -1 }
                $tofText += if ($dx*$direction -ge 8 -and $part.Axle*$direction -gt 0) { ' (Weg OK)' } else { ' (Weg/Richtung pruefen)' }
            }
        }
        $rms = [Math]::Sqrt($part.SumSq/$part.Count)
        $summary.Add(('{0} ({1}/143): Achse {2:F1} mm | TOF {3} | Modell {4:F1} mm, aufgeschaltet {5:F1} mm | RMS v-Fehler {6:F1} mm/s' -f
            $phases[$k],$part.Count,$part.Axle,$tofText,$part.Model,($part.Model*$feed),$rms))
    }
}

# V3.15: Spektralanalyse erst nach dem Empfang, damit der serielle
# Puffer auch bei langsamen PCs waehrend der Fahrtuebertragung frei bleibt.
if ($geometry -and $expected -ge 5) {
    $n = $expected - 2
    $varX = $n*$sumXX - $sumX*$sumX
    $varY = $n*$sumYY - $sumY*$sumY
    if ($varX -gt 1e-8 -and $varY -gt 1e-8) {
        $rho = ($n*$sumXY - $sumX*$sumY) / [Math]::Sqrt($varX*$varY)
        $summary.Add('Korrelation AY/Alpha: ' + $rho.ToString('F3',$culture))
    } else { $summary.Add('Korrelation AY/Alpha: keine messbare Streuung') }

    # Goertzel berechnet die Leistung je DFT-Frequenz ohne externe Module.
    # Getrennte Maxima fuer langsames Pendeln und schnelle Schwingungen.
    $n = $gyro.Length - 1
    if ($uniform -and $n -ge 286) {
        $mean = 0.0
        for ($j=1; $j -le $n; $j++) { $mean += $gyro[$j] / $n }
        for ($j=1; $j -le $n; $j++) { $gyro[$j] -= $mean }
        $peak = @(1e-12,1e-12)
        $freq = @('-','-')
        for ($k=1; $k -le $n/2; $k++) {
            $hz = $k / ($n * 0.007)
            if ($hz -lt 1 -or $hz -gt 60) { continue }
            $band = [int]($hz -ge 5)
            $coef = 2 * [Math]::Cos(2 * [Math]::PI * $k / $n)
            $u = $v = 0.0
            for ($j=1; $j -le $n; $j++) {
                $next = $gyro[$j] + $coef*$u - $v
                $v = $u
                $u = $next
            }
            $power = $u*$u + $v*$v - $coef*$u*$v
            if ($power -gt $peak[$band]) {
                $peak[$band] = $power
                $freq[$band] = $hz.ToString('F2',$culture)
            }
        }
        $summary.Add("Gyro Z Maxima (1 bis <5 / 5 bis 60 Hz): $($freq -join ' / ') Hz")
    } else { $summary.Add('Gyro Z: Reihe zu kurz oder Takt unregelmaessig') }
}

# Erst den vollstaendig geprueften Block speichern. Die Zwischenablage
# erhaelt nur die Kurzdiagnose, das TXT zusaetzlich alle Parametersaetze.
$folder = New-Item -ItemType Directory -Path $OutputDirectory -Force
$base = Join-Path $folder.FullName ('LearnDist_' + (Get-Date -Format 'yyyyMMdd_HHmmss_fff'))
$text = $summary -join [Environment]::NewLine
$report = @($summary) + @('', 'Parametersaetze') + @($parameters)
if ($hasTft) { $report += @('', 'TFT-Laufzeiten') + @($tft) }
[IO.File]::WriteAllLines("$base.txt", [string[]]$report, [Text.Encoding]::UTF8)
# Ohne Motorfahrt ist die MPU-Reihe die Hauptdatei. Dadurch bekommt
# auch ein fehlgeschlagener Vorzeichentest eine auswertbare CSV.
if ($hasMpu -and $expected -eq 0) { $csv = $mpu }
[IO.File]::WriteAllLines("$base.csv", $csv.ToArray(), [Text.Encoding]::UTF8)
if ($zeroTest) {
    [IO.File]::WriteAllLines("${base}_Null.csv", $zeros.ToArray(), [Text.Encoding]::UTF8)
    Write-Host "Nulllage: ${base}_Null.csv"
}
if ($hasStart) {
    [IO.File]::WriteAllLines("${base}_Start.csv", $startRows.ToArray(), [Text.Encoding]::UTF8)
    Write-Host "Startphase: ${base}_Start.csv"
}
if ($hasMpu -and $expected -gt 0) {
    [IO.File]::WriteAllLines("${base}_MPU.csv", $mpu.ToArray(), [Text.Encoding]::UTF8)
    Write-Host "MPU-Vorpruefung: ${base}_MPU.csv"
}
if ($hasTft) {
    [IO.File]::WriteAllLines("${base}_TFT.csv", $tft.ToArray(), [Text.Encoding]::UTF8)
    Write-Host "TFT-Laufzeiten: ${base}_TFT.csv"
}
Write-Host $text
Write-Host "Gespeichert: $base.txt und $base.csv"
if (!$NoClipboard) {
    try {
        Set-Clipboard -Value $text
        Write-Host 'Kurzdiagnose kopiert. Mit Strg+V in den Chat einfuegen.'
    } catch {
        Write-Warning 'Zwischenablage nicht verfuegbar. Kurzdiagnose bitte aus der TXT-Datei kopieren.'
    }
}
