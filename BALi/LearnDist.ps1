<#
.SYNOPSIS
Empfaengt eine BALi-Lernfahrt vom ST-LINK und kopiert die Kurzdiagnose.
.EXAMPLE
.\LearnDist.ps1 -Port COM12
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
        throw "ST-LINK nicht eindeutig erkannt. Mit -Port COM12 starten. Vorhandene Ports: $($live -join ', ')"
    }
    return $ports[0]
}

function Read-BaliLine {
    # Die Firmware sendet CRLF. Auch gespeicherte Terminalmitschnitte
    # mit einfachem LF koennen zur Auswertung eingelesen werden.
    if ($reader) {
        $line = $reader.ReadLine()
        if ($null -eq $line) { throw 'Datei endet vor dem vollstaendigen Datenblock.' }
    } else {
        $line = $serial.ReadLine()
    }
    return $line.TrimEnd([char]13)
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
    }

    # Vor dem Beginn sind minutenlange Pausen normal. Im Datenblock
    # deutet eine solche Pause auf eine unterbrochene Verbindung hin.
    do {
        try { $line = Read-BaliLine }
        catch [System.TimeoutException] { continue }
    } until ($line -cin 'BEGIN BALi 1','BEGIN BALi 2','BEGIN BALi 3','BEGIN BALi 4','BEGIN BALi 5','BEGIN BALi 6','BEGIN BALi 7','BEGIN BALi 8')
    # Protokoll 1 (V3.6) bleibt fuer alte Geraete und Mitschnitte lesbar.
    $wheel14 = $line -ceq 'BEGIN BALi 8'
    $hasTft = $wheel14 -or $line -ceq 'BEGIN BALi 7'
    $hasMpu = $hasTft -or $line -ceq 'BEGIN BALi 6'
    $fast = $hasMpu -or $line -ceq 'BEGIN BALi 5'
    $pitchTest = $fast -or $line -ceq 'BEGIN BALi 4'
    $diagnostic = $pitchTest -or $line -ceq 'BEGIN BALi 3'
    $extended = $diagnostic -or $line -ceq 'BEGIN BALi 2'
    if ($serial) { $serial.ReadTimeout = 5000 }
    Write-Host 'Empfange Lernprotokoll ...'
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
        if ($countTft -lt 1 -or $countTft -gt 16) { throw 'Ungueltige TFT-Anzahl.' }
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
    # Ab V3.12 hat die Vorpruefung einen eigenen Datenblock. Seine
    # Zeitbasis startet mit der ersten MPU-Probe, vor dem Motorstart.
    $culture = [Globalization.CultureInfo]::GetCultureInfo('de-DE')
    if ($hasMpu) {
        $mpu = [Collections.Generic.List[string]]::new()
        $mpu.Add('ms;dt_ms;Phase;Acc_Grad;GyroZ_Grad_s;Bias_Grad_s;GyroInt_Grad;Start_Grad;AccDelta_Grad;GyroAbsolut_Grad')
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
            $delta = $absolute = ''
            if ($f[2] -ne 'Ruhe') {
                $delta = (([int]$f[3] - [int]$f[7]) / 100).ToString('F2', $culture)
                $absolute = (([int]$f[7] + [int]$f[6]) / 100).ToString('F2', $culture)
            }
            foreach ($k in 3,4,6,7) { $f[$k] = ([int]$f[$k] / 100).ToString('F2', $culture) }
            $f[5] = ([int]$f[5] / 1000).ToString('F3', $culture)
            if ($f[2] -eq 'Ruhe') { $f[5] = $f[6] = $f[7] = '' }
            $mpu.Add(($f -join ';') + ";$delta;$absolute")
        }
        if ((Read-BaliLine) -cne "END MPU $countMpu") { throw 'MPU-Abschluss fehlt.' }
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
        $mmPerStep = 375.0 / 3200 # Radumfang / Mikroschritte je Umdrehung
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
            $fields[3] = $fields[8] = ''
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
        }
        $csv.Add($fields -join ';')
    }
    if ($wheel14 -and $expected) {
        $summary.Add("Einzelrad L/R: $($samples -join '/') Proben | max. dt $($maxInterval -join '/') ms | ABS $($pathSteps -join '/') Mikroschritte | max. Rest $($maxRest -join '/') Mikroschritte")
    }
    if ((Read-BaliLine) -cne "END BALi $expected") { throw 'Abschluss oder Zeilenzahl fehlt.' }
} catch [System.TimeoutException] {
    throw 'Empfang unterbrochen. Skript erneut starten und am Ergebnisbildschirm B1 druecken.'
} finally {
    if ($serial) { $serial.Dispose() }
    if ($reader) { $reader.Dispose() }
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
