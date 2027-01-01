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
    [Parameter(Mandatory, ParameterSetName='Compare')][switch]$Compare,
    [string]$OutputDirectory,
    [switch]$NoClipboard,
    # Summe der beiden Radtraegheiten um ihre Achsen, optional in kg m^2.
    [ValidateRange(0,1)][double]$WheelInertia=0,
    # Nur bei gemessener Aufhaengungsgeometrie ein Traegheitsmoment ausgeben.
    [ValidateRange(0,2000)][double]$Pivot_mm=0,
    [ValidateRange(0,100)][double]$Mass_kg=0,
    [switch]$Compact,
    [switch]$Continuous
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
# V3.26: Q waehrend eines Blocks vormerken, aber erst nach dem Speichern
# beenden. Ohne echte Konsole bleibt der Dateiimport unveraendert.
function Test-BaliQuit {
    if (!$Continuous -or [Console]::IsInputRedirected) { return $false }
    while ([Console]::KeyAvailable) {
        if ([Console]::ReadKey($true).Key -eq [ConsoleKey]::Q) { return $true }
    }
    return $false
}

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

# V3.86: Die ausloesende MPU-Probe hat keinen Motorauftrag mehr.
function Format-BaliStop([string]$line) {
    if ($line -notmatch '^Zentrierstop (\d+) (-?\d+) (-?\d+) (-?\d+) (-?\d+) (\d+)$') { throw 'Zentrierdiagnose defekt.' }
    if ([int]$Matches[1]) {
        "Zentrierung Stopp $($Matches[1]) ms | Pitch $([int]$Matches[2]/1000) Grad | >24 seit $($Matches[6]) ms"
        "Zentrierung Gyro roh/korr/eff $([int]$Matches[3]/1000)/$([int]$Matches[4]/1000)/$([int]$Matches[5]/1000) Grad/s"
    }
}

# Je L/R-Paar einmal auswerten. Vorzeichen auf den ersten Zielschritt
# beziehen. Unvollstaendige Fenster und Luecken nicht interpolieren.
function Measure-BaliCentering($samples) {
    if (!$samples.Count -or !$samples[0].PSObject.Properties['Zentrierschritt'] -or
        !$samples[0].PSObject.Properties['GyroZ_Eff_Grad_s']) { return }
    $de=[Globalization.CultureInfo]::GetCultureInfo('de-DE')
    # V3.94: Mechanik allein darf nach der Feinzentrierung weiter starten.
    $relax=$samples[0].Firmware -in 'V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05' -and
        ($samples[0].PSObject.Properties['SerieNr'] -or $samples[0].Profil -eq 'Mechanik')
    $bins=if ($samples[0].Firmware -in 'V3.86','V3.87','V3.88','V3.89','V3.90','V3.91','V3.92','V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') {14} else {7}
    # V3.87: Jedes Zentrierfenster separat, auch bei einem Abbruch.
    if ($samples[0].Firmware -in 'V3.87','V3.88','V3.89','V3.90','V3.91','V3.92','V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') {
        $begin=$null; $index=0
        for ($i=0;$i -le $samples.Count;$i++) {
            if ($i -lt $samples.Count -and [string]$samples[$i].Zentrierschritt -ne '') {
                $pitch=[double]::Parse($samples[$i].Pitch_Grad,$de)
                if ($null -eq $begin) {
                    $index++; $begin=[int]$samples[$i].ms; $initial=$pitch; $over=0.0; $inBand=$null
                }
                $last=[int]$samples[$i].ms
                $band=0.2
                if ($relax) {
                    $delay=if ($index -eq 1 -or $samples[0].Firmware -in 'V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') {6000} else { [Math]::Min(6000,9200-[int]$samples[0].MechanikStart_ms) }
                    if ($last-$begin -ge $delay) { $band=if ($samples[0].Firmware -in 'V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') {0.8} else {0.6} }
                }
                if ([Math]::Abs($pitch) -gt $band) { $inBand=$null }
                elseif ($null -eq $inBand) { $inBand=$last }
                $over=[Math]::Max($over,-[Math]::Sign($initial)*$pitch)
            } elseif ($null -ne $begin) {
                $ok=if ($null -ne $inBand -and $last-$inBand -ge 500) {'ja'} else {'nein'}
                "Zentrierung $index | $initial bis $pitch Grad | $($last-$begin) ms | 500 ms im Band +/-$band Grad $ok | Ueberschwingen $over Grad"
                $begin=$null
            }
        }
    }
    $sum=[double[]]::new($bins)
    $pairs=$n=$gapN=$gapSum=$delay=$early=$late=0
    $previous=-1
    for ($i=0;$i+1 -lt $samples.Count;$i++) {
        $r=$samples[$i]; $next=$samples[$i+1]
        if ([string]$r.Zentrierschritt -eq '') { $previous=-1; continue }
        $dir=[int]$r.Zentrierschritt
        $t=[int]$r.ms
        if (!$dir -or $dir -ne [int]$next.Zentrierschritt -or $r.Rad -eq $next.Rad -or [int]$next.ms-$t -gt 21) { continue }
        $pairs++
        if ($previous -ge 0) { $gapN++; $gapSum+=$t-$previous }
        $previous=$t
        $v=[double[]]::new($bins)
        $peak=0; $peakMs=0
        for ($j=0;$j -lt $bins -and $i+$j -lt $samples.Count;$j++) {
            $q=$samples[$i+$j]; $age=[int]$q.ms-$t
            if ([string]$q.Zentrierschritt -eq '' -or ($j -ge 2 -and [int]$q.Zentrierschritt) -or [Math]::Abs($age-7*$j) -gt 3) { break }
            $v[$j]=$dir*[double]::Parse($q.GyroZ_Eff_Grad_s,$de)
            if ([Math]::Abs($v[$j]) -gt $peak) { $peak=[Math]::Abs($v[$j]); $peakMs=$age }
        }
        $i++
        if ($j -ne $bins) { continue }
        $n++; $delay+=$peakMs
        for ($j=0;$j -lt $bins;$j++) {
            $sum[$j]+=$v[$j]
            if ($j -lt 3) { $early+=$v[$j]*$v[$j] }
            if ($j -ge $bins-3) { $late+=$v[$j]*$v[$j] }
        }
    }
    $gap=if ($gapN) { [Math]::Round($gapSum/$gapN,1) } else {'-'}
    "Zentrierung L/R-Paare $pairs | Abstand Mittel $gap ms | volle Fenster $n"
    if (!$n) { return }
    "Zentrierung Gyro RMS Anfang/Ende $([Math]::Round([Math]::Sqrt($early/(3*$n)),2))/$([Math]::Round([Math]::Sqrt($late/(3*$n)),2)) Grad/s | Peak nach $([Math]::Round($delay/$n,1)) ms"
    'Schrittbezogener Gyro eff. (Grad/s, Richtung normiert, ab 0 ms alle 7 ms) '+(($sum | ForEach-Object { [Math]::Round($_/$n,2) }) -join ' ')
}

# V3.83: Die Begrenzung betrifft nur die CMD, nicht TXT und Zwischenablage.
function Write-BaliCompact([string]$message) {
    if ($script:screenLines -ge 20) { return }
    $width=78
    try { if ($Host.UI.RawUI.WindowSize.Width -gt 10) { $width=[Math]::Min(100,$Host.UI.RawUI.WindowSize.Width-1) } } catch {}
    $message=$message -replace '[\r\n\t]+',' '
    if ($message.Length -gt $width) { $message=$message.Substring(0,$width-3)+'...' }
    Write-Host $message
    $script:screenLines++
}
function Show-BaliTest([string]$report,[string]$path) {
    if (!$Compact) { Write-Host $report; return }
    foreach ($line in ($report -split '\r?\n')) {
        if ($script:screenLines -ge 17) { break }
        if ($line -match '^(Reifen |Kalibrierung|Pendel |Diagnose |Rueckstellung |Bala-|Ergebnis|Profil |Versuche|Mechanik ab|Balance Pitch Mittel|Balance Pitch 1 bis|Begrenzte Takte|Fahrzeug |USB |DMA |MPU Intervalle|MPU max|WARNUNG|M[12] (Mittel Rad|Nullfenster|Startpitch|Rad ab|Gegenneigung|Sperrzeit)|Keine Profilfreigabe|Startphase|Reset L/R|Gyro Z Offset|Zentrierung|M2 Wartezeit)') {
            Write-BaliCompact $line
        }
    }
    Write-BaliCompact ("Datei "+[IO.Path]::GetFileName($path)+".txt")
}
$script:screenLines=0

function Receive-BaliBlock($Connection, $Session) {
    # V3.20: Erst den kompletten ASCII-Block puffern. Die aufwendige
    # CSV-Auswertung darf den COM-Empfang nicht ausbremsen.
    $buffer = [byte[]]::new(8192)
    $block = [Text.StringBuilder]::new()
    $pending = $Session.Tail
    $Session.Tail = ''
    $timer = [Diagnostics.Stopwatch]::new()
    $lines = 0
    while ($true) {
        # Bei Q im Leerlauf sofort beenden. Nie einen begonnenen Block teilen.
        if (!$lines -and (Test-BaliQuit)) { return }
        if ($pending.IndexOf([char]10) -lt 0) {
            try {
                $n = $Connection.Read($buffer, 0, $buffer.Length)
            } catch [System.TimeoutException] {
                # Vor BEGIN unbegrenzt warten. Nach einer Unterbrechung
                # keine Daten zweier B1-Uebertragungen zusammenfuegen.
                if ($lines -and $timer.ElapsedMilliseconds -ge 10000) {
                    if ($Compact) { Write-BaliCompact "10 s ohne Daten. USB erneut waehlen." } else { Write-Warning "$($Connection.PortName) - 10 s ohne Daten. Abschnitt $section, $lines Zeilen, $($block.Length) Zeichen. Im Lernmenue USB erneut waehlen oder am Ergebnisbildschirm B1 druecken. Warte auf neuen Beginn." }
                    $lines = 0
                    $pending = ''
                    [void]$block.Clear()
                }
                continue
            }
            $timer.Restart()
            $pending += [Text.Encoding]::ASCII.GetString($buffer, 0, $n)
        }
        $pos = 0
        while (($end = $pending.IndexOf([char]10, $pos)) -ge 0) {
            $row = $pending.Substring($pos, $end - $pos).TrimEnd([char]13)
            $pos = $end + 1
            # B1 darf auch direkt nach einer abgebrochenen Teilzeile kommen.
            if ($row -cmatch 'BEGIN BALi (?:[1-9]|1[0-9]|2[0-9]|3[012345])$') {
                $row = $Matches[0]
                # Ein erneutes BEGIN trennt defekte Fragmente strikt vom Folgetest.
                if ($lines) {
                    $folder=New-Item -ItemType Directory -Force -Path $OutputDirectory
                    $fragment=Join-Path $folder.FullName ("Teilblock_$(Get-Date -Format 'yyyyMMdd_HHmmss_fff').raw")
                    [IO.File]::WriteAllText($fragment,$block.ToString(),[Text.Encoding]::ASCII)
                    Write-BaliCompact "WARNUNG Teilblock gesichert, neuer Messbeginn."
                }
                [void]$block.Clear()
                $lines = 0
                $section = 'Diagnose'
                if ($Compact) { Write-BaliCompact "Empfange $row" } else { Write-Host "Empfange $row ..." }
            } elseif (!$lines) { continue }
            if ($row -cmatch '^(PARAMETERS|TFT|MPU|START|ZERO|FAST|CSV)( \d+)?$') {
                $section = $row
                if (!$Compact) { Write-Host "Empfang $section" }
            }
            [void]$block.AppendLine($row)
            $lines++
            if ($row -cmatch '^END BALi \d+$') {
                # Ein Lesezugriff kann schon den naechsten BEGIN enthalten.
                $Session.Tail = $pending.Substring($pos)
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

# V3.28: Dieselbe Auswertung fuer neue Messungen und gespeicherte CSVs.
# Erst nach END BALi rechnen. Keine Abhaengigkeit von Excel oder FFT-Modulen.
function Measure-BaliVibration($Rows, [string]$Label, [int]$SkipMs, [int]$RmsStartMs, [switch]$Phase) {
    $de = [Globalization.CultureInfo]::GetCultureInfo('de-DE')
    $rates = [Collections.Generic.List[double]]::new()
    $sumP = @(0.0,0.0)
    $sumD = @(0.0,0.0)
    $count = @(0,0)
    $last = -1
    $regular = $true
    foreach ($r in $Rows) {
        $ms = [int]$r.ms
        if ($ms -ge $SkipMs) {
            if ($last -ge 0 -and $ms-$last -ne 7) { $regular = $false }
            $last = $ms
            $rates.Add([double]::Parse($r.GyroZ_korr_Grad_s,$de))
        }
        if ($ms -lt $RmsStartMs) { continue }
        # Leeres Radfeld ist kein Nullwert. Auch echte Nullbefehle zaehlen.
        foreach ($i in 0,1) {
            if ($i -eq 0) { $p = $r.P_L; $d = $r.D_L; $cmd = $r.Befehle_L }
            else          { $p = $r.P_R; $d = $r.D_R; $cmd = $r.Befehle_R }
            if ($p -eq '' -or $d -eq '' -or $cmd -eq '0') { continue }
            $sumP[$i] += [Math]::Pow([double]::Parse($p,$de),2)
            $sumD[$i] += [Math]::Pow([double]::Parse($d,$de),2)
            $count[$i]++
        }
    }
    $total = $count[0]+$count[1]
    if ($total) {
        $values = foreach ($s in 0,1,2) {
            if ($s -eq 2) {
                $n = $total
                $p2 = $sumP[0]+$sumP[1]
                $d2 = $sumD[0]+$sumD[1]
            } else {
                $n = $count[$s]
                $p2 = $sumP[$s]
                $d2 = $sumD[$s]
            }
            if (!$n) { '-'; continue }
            [Math]::Sqrt($p2/$n).ToString('F3',$de) + '/' + [Math]::Sqrt($d2/$n).ToString('F3',$de)
        }
        "$Label RMS P/D ab $RmsStartMs ms [Mikroschritte] gesamt $($values[2]) | L $($values[0]) | R $($values[1]) | n=$total"
    } else { "$Label RMS P/D ab $RmsStartMs ms ohne Radbefehle" }

    # Mindestens zwei Sekunden gleichmaessige Abtastung. Kein Auffuellen
    # von Luecken. Mittelwert entfernen und Hann-Fenster normieren.
    $n = $rates.Count
    # V3.29: Fuer die kurze Rampe reicht die Zeit zur Untersuchung
    # des Zitterns um 19 Hz. Keine langsame Frequenz unter 2 s schaetzen.
    $minSamples = if ($Phase) { 50 } else { 286 }
    if (!$regular -or $n -lt $minSamples) {
        "$Label Gyro Z ab $SkipMs ms: zu kurz oder Takt unregelmaessig"
        return
    }
    $mean = ($rates | Measure-Object -Average).Average
    $x = [double[]]::new($n)
    for ($i=0; $i -lt $n; $i++) {
        $x[$i] = ($rates[$i]-$mean)*(0.5-0.5*[Math]::Cos(2*[Math]::PI*$i/($n-1)))
    }
    # Goertzel mit Nachbarfrequenzen fuer die parabolische Spitzenlage.
    $df = 1.0/($n*0.007)
    $lastBin = [int][Math]::Floor(60/$df)
    $amp = [double[]]::new($lastBin+2)
    for ($k=1; $k -le $lastBin+1; $k++) {
        $coef = 2*[Math]::Cos(2*[Math]::PI*$k/$n)
        $u = $v = 0.0
        for ($i=0; $i -lt $n; $i++) {
            $next = $x[$i]+$coef*$u-$v
            $v = $u
            $u = $next
        }
        $amp[$k] = 4*[Math]::Sqrt([Math]::Max(0.0,($u*$u+$v*$v-$coef*$u*$v)))/($n-1)
    }
    $peaks = foreach ($band in 0,1) {
        if ($band -eq 0 -and $n -lt 286) { 'zu kurz'; continue }
        $best = 0
        for ($k=1; $k -le $lastBin; $k++) {
            $hz = $k*$df
            if ($hz -lt 1 -or [int]($hz -ge 5) -ne $band) { continue }
            if ($amp[$k] -gt $amp[$best]) { $best = $k }
        }
        if ($amp[$best] -lt 0.005) { '-'; continue }
        $a = $amp[$best-1]; $b = $amp[$best]; $c = $amp[$best+1]
        $delta = 0.0
        if ($b -gt $a -and $b -gt $c) { $delta = 0.5*($a-$c)/($a-2*$b+$c) }
        $peakHz = ($best+$delta)*$df
        if ($peakHz -lt 1 -or $peakHz -gt 60 -or [int]($peakHz -ge 5) -ne $band) {
            $delta = 0.0
            $peakHz = $best*$df
        }
        $amplitude = $b-0.25*($a-$c)*$delta
        $peakHz.ToString('F2',$de)+' Hz ('+$amplitude.ToString('F2',$de)+' Grad/s)'
    }
    "$Label Gyro Z ab $SkipMs ms [1 bis <5 / 5 bis 60 Hz] $($peaks -join ' / ') | Raster $($df.ToString('F2',$de)) Hz"
}

# V3.29: Keine 49-ms-Werte auf 7 ms interpolieren. Den letzten
# Radpaarwert vor der Rampe als Wegursprung mitnehmen, aber niemals
# Rampenwerte zur Entscheidung ueber die Haltephasen heranziehen.
function Measure-BaliPhases($Fast, $Slow, [string]$Column) {
    $de = [Globalization.CultureInfo]::GetCultureInfo('de-DE')
    foreach ($group in ($Fast | Group-Object -Property $Column | Sort-Object { [int]$_.Group[0].ms })) {
        $name = $group.Name
        $samples = $group.Group
        $start = [int]$samples[0].ms
        $end = [int]$samples[-1].ms
        $label = "$name [$start..$end ms]"
        # Startintervalle koennen direkt an die Freigabe anschliessen.
        $skip = if ($name -eq 'Beruhigen') { 14 } else { 0 }
        Measure-BaliVibration $samples $label $skip 0 -Phase
        if (!$Slow) { continue }
        $window = @($Slow | Where-Object Phase -eq $name)
        if (!$window.Count) { continue }
        $baseline = $window[0]
        if ($name -in 'RampePlus','RampeMinus','RueckPlus','RueckMinus') {
            $before = $Slow | Where-Object { [int]$_.ms -lt [int]$window[0].ms } | Select-Object -Last 1
            if ($before) { $baseline = $before }
        }
        $x0 = [double]::Parse($baseline.WegAchse_mm,$de)
        $counter = 0.0
        $direction = if ($name -eq 'RampePlus') { 1 } else { -1 }
        foreach ($row in $window) {
            $dx = [double]::Parse($row.WegAchse_mm,$de)-$x0
            $counter = [Math]::Max($counter,(-$direction*$dx))
        }
        $detail = "$name Radweg $($dx.ToString('F2',$de)) mm"
        if ($name -in 'RampePlus','RampeMinus') {
            $detail += " | max. Gegenweg $($counter.ToString('F2',$de)) mm"
        }
        $valid = @(@($baseline) + $window | Where-Object { $_.TOF_AchseX_mm -ne '' })
        if ($valid.Count -ge 2 -and $valid[-1].ms -ne $valid[0].ms) {
            $tof = [int]$valid[0].TOF_AchseX_mm - [int]$valid[-1].TOF_AchseX_mm
            $detail += " | TOF-Weg $tof mm"
        }
        $detail
    }
}

# V3.30: 800 ms Rampe, 1500 ms Halten, 800 ms zurueck, 500 ms Pause.
function Test-BaliHold($Phase, $TimeMs, $StartMs, $Rolling) {
    $ramp = if ($Rolling) { 500 } else { 800 }
    $duration = if ($Rolling) { 2100 } else { 1500 }
    $age = $TimeMs - $StartMs - $ramp
    if ($Phase -eq 'Minus') { $age -= 3600 }
    return ($Phase -in 'Plus','Minus' -and $age -ge 300 -and $age -lt $duration)
}

# V3.30: Ein Rad je 7-ms-Takt. Die zeitversetzten Zaehler nie als
# gleichzeitiges Radpaar behandeln. Der erste Wert je Seite ist der Ursprung.
function Get-BaliWheels($Rows, [double]$Step, [double]$Radius) {
    $de = [Globalization.CultureInfo]::GetCultureInfo('de-DE')
    $prev = @{}
    $header='ms;Phase;Rad;dt_Rad_ms;Pos_Schritte;Delta_Schritte;Pitch_Grad;WegRoh_mm;Kipp_mm;WegPlus_mm;WegMinus_mm;VRoh_mm_s;VPlus_mm_s;VMinus_mm_s;Regression'
    $piMode=$null -ne $Rows[0].Ziel_Schritte
    $hasFeed=$piMode -or $null -ne $Rows[0].VVor_mm_s
    if ($hasFeed) {
        if ($piMode) { $header+=';Sollanteil_mm;PD_mm;SollVor_mm;PDVor_mm;Ziel_Schritte;RestAlt_Schritte' }
        else { $header+=';Vorsteuerung_mm;PD_mm;SollVor_mm;PDVor_mm' }
        $pending=@{L=0.0;R=0.0}
    }
    $header
    foreach ($r in $Rows) {
        if ($hasFeed) {
            # Wie IntegrateWheelTravel den nominellen 7-ms-Schritt auf beide
            # Raeder verteilen. Pro Befehl nur die aktive Seite verbuchen.
            # In der Kaskade nur Vergleichsweg, kein Radbefehl.
            $ref=if ($piMode) { $r.VSoll_mm_s } else { $r.VVor_mm_s }
            $inc=[double]::Parse($ref,$de)*0.007
            $pending.L+=$inc
            $pending.R+=$inc
        }
        $side = $r.Rad
        if ($side -eq '-') { continue }
        $pos = [int]$r.Pos_Schritte
        $pitch = [double]::Parse($r.Pitch_Grad,$de)
        $dt = $delta = $v = $vp = $vm = ''
        $state = $prev[$side]
        if (!$state) {
            $state = @{ Origin=$pitch; Steps=0; Goal=0.0; PD=0.0 }
            $prev[$side] = $state
        } else {
            $dt = [int]$r.ms - $state.Time
            if ($dt -le 0) { throw "Zeitfehler Rad $side" }
            $delta = (($pos - $state.Pos + 32768) -band 65535) - 32768
            $state.Steps += $delta
            $speed = $delta*$Step*1000/$dt
            $tilt = ($pitch-$state.Pitch)*$Radius*[Math]::PI/180*1000/$dt
            $v = $speed.ToString('F3',$de)
            $vp = ($speed+$tilt).ToString('F3',$de)
            $vm = ($speed-$tilt).ToString('F3',$de)
        }
        # V3.34: Ist vor SetPos gegen das vorherige Ziel derselben Seite.
        $restOld=''
        if ($piMode) {
            if ($state.ContainsKey('Target')) { $restOld=(($state.Target-$pos+32768) -band 65535)-32768 }
            $state.Target=[int]$r.Ziel_Schritte
        }
        $state.Pos=$pos
        $state.Time=[int]$r.ms
        $state.Pitch=$pitch
        $raw = $state.Steps*$Step
        $c = ($pitch-$state.Origin)*$Radius*[Math]::PI/180
        $values=@($r.ms,$r.Phase,$side,$dt,$pos,$delta,$r.Pitch_Grad,$raw.ToString('F5',$de),
          $c.ToString('F5',$de),($raw+$c).ToString('F5',$de),($raw-$c).ToString('F5',$de),
          $v,$vp,$vm,$r.Regression)
        if ($hasFeed) {
            $command=([double]::Parse($r.("P_"+$side),$de)+[double]::Parse($r.("D_"+$side),$de))*$Step
            $values+=@($pending[$side].ToString('F6',$de),$command.ToString('F6',$de),
                       $state.Goal.ToString('F6',$de),$state.PD.ToString('F6',$de))
            $state.Goal+=$pending[$side]
            $state.PD+=$command
            $pending[$side]=0.0
        }
        if ($piMode) { $values+=@($state.Target,$restOld) }
        $values -join ';'
    }
}

# V3.31: Positionszaehler werden vor dem Stellbefehl gelesen. Daher
# stehen in SollVor_mm und PDVor_mm nur die bisher ausgegebenen Anteile.
# L und R getrennt auf den Zeitpunkt einer echten TOF-Probe interpolieren.
function Get-BaliAtTime($Wheel, [int]$Ms, $De) {
    $lo=0; $hi=$Wheel.Count-1
    if ($hi -lt 1 -or $Ms -lt [int]$Wheel[0].ms -or $Ms -gt [int]$Wheel[$hi].ms) { return }
    while ($hi-$lo -gt 1) {
        $mid=($hi+$lo) -shr 1
        if ([int]$Wheel[$mid].ms -lt $Ms) { $lo=$mid } else { $hi=$mid }
    }
    $a=$Wheel[$lo]; $b=$Wheel[$hi]
    $span=[int]$b.ms-[int]$a.ms
    if ($span -le 0 -or $span -gt 28) { return }
    $w=($Ms-[int]$a.ms)/$span
    foreach ($key in 'SollVor_mm','WegPlus_mm','PDVor_mm') {
        (1-$w)*[double]::Parse($a.$key,$De)+$w*[double]::Parse($b.$key,$De)
    }
}

function Measure-BaliTravel($Rows,$Slow) {
    $de=[Globalization.CultureInfo]::GetCultureInfo('de-DE')
    # V3.33: Die Wegbilanz umfasst Anfahren, Rollen und Bremsen.
    # Protokolle ab V3.31 ohne Rampenanteil behalten die alte Auswertung.
    $piMode=$null -ne $Rows[0].Ziel_Schritte
    $column=if ($piMode) { 'Sollanteil_mm' } else { 'Vorsteuerung_mm' }
    if ($piMode) {
        foreach ($side in 'L','R') {
            $n=$peak=$miss=0
            $sq=0.0
            foreach ($r in $Rows) {
                if ($r.Rad -ne $side -or $r.RestAlt_Schritte -eq '') { continue }
                $a=[math]::Abs([int]$r.RestAlt_Schritte)
                $n++; $sq+=[double]$a*$a
                if ($a) { $miss++ }
                if ($a -gt $peak) { $peak=$a }
            }
            if ($n) { "Null Rad $side Rest zum vorigen Ziel [Schritte] RMS $([Math]::Sqrt($sq/$n).ToString('F2',$de)) | Max $peak | ungleich Null $miss/$n" }
        }
    }
    $roll = $Rows | Where-Object { $_.Phase -like 'Rampe*' -and [double]::Parse($_.$column,$de) -ne 0 } | Select-Object -First 1
    $left=@($Rows | Where-Object Rad -eq 'L')
    $right=@($Rows | Where-Object Rad -eq 'R')
    foreach ($phase in 'Plus','Minus') {
        $groupNames=@($phase)
        $minSpan=1350
        if ($roll) { $groupNames+=@("Rampe$phase","Rueck$phase"); $minSpan=2950 }
        $part=@($Rows | Where-Object { $_.Phase -in $groupNames })
        if (!$part.Count) { continue }
        $cmd=$pd=0.0
        foreach ($r in $part) {
            $cmd+=[double]::Parse($r.$column,$de)/2
            $pd+=[double]::Parse($r.PD_mm,$de)/2
        }
        $comp='-'
        if ([Math]::Abs($cmd) -gt 0.1) { $comp=(-100*$pd/$cmd).ToString('F1',$de)+' %' }
        if ($piMode) { "$phase Kaskade [mm] Sollweg $($cmd.ToString('F2',$de)) | PD $($pd.ToString('F2',$de)) | direkte Aufschaltung 0" }
        else { "$phase Befehl [mm] Vorsteuerung $($cmd.ToString('F2',$de)) | PD $($pd.ToString('F2',$de)) | PD-Kompensation $comp" }
        # Keine fehlenden TOF-Proben erfinden. Zwei Randmittel reduzieren
        # das Rauschen. Fuer alle Wege exakt dieselben Zeitpunkte nutzen.
        $window=@($Slow | Where-Object { $_.Phase -in $groupNames })
        if ($window.Count -lt 8 -or ([int]$window[-1].ms-[int]$window[0].ms) -lt $minSpan) {
            "$phase Wegvergleich unvollstaendig"; continue
        }
        $delta=@(0.0,0.0,0.0,0.0)
        $ok=$true
        foreach ($sign in -1,1) {
            $edge=if ($sign -lt 0) { $window[0..3] } else { $window[-4..-1] }
            $sum=@(0.0,0.0,0.0,0.0); $n=0
            foreach ($z in $edge) {
                if ($z.TOF_AchseX_mm -eq '') { continue }
                $a=@(Get-BaliAtTime $left $z.ms $de)
                $b=@(Get-BaliAtTime $right $z.ms $de)
                if ($a.Count -ne 3 -or $b.Count -ne 3) { continue }
                for ($i=0;$i -lt 3;$i++) { $sum[$i]+=($a[$i]+$b[$i])/2 }
                $sum[3]-=[int]$z.TOF_AchseX_mm
                $n++
            }
            if ($n -lt 2) { $ok=$false; break }
            for ($i=0;$i -lt 4;$i++) { $delta[$i]+=$sign*$sum[$i]/$n }
        }
        if (!$ok -or [Math]::Abs($delta[0]) -lt 0.1) { "$phase Wegvergleich unvollstaendig"; continue }
        $goal,$actual,$control,$tof=$delta
        "$phase Weg [mm] Soll $($goal.ToString('F2',$de)) | Ist +R $($actual.ToString('F2',$de)) | TOF $($tof.ToString('F2',$de)) | PD $($control.ToString('F2',$de))"
        "$phase Ist/Soll $((100*$actual/$goal).ToString('F1',$de)) % | TOF/Soll $((100*$tof/$goal).ToString('F1',$de)) % | Ist-TOF $(($actual-$tof).ToString('F2',$de)) mm"
    }
}

# Gleiche Zeitfenster wie in ZeroDirection. Erst die Steigung je Rad
# berechnen, dann beide Seiten gleich gewichten. Keine automatische Umpolung.
function Measure-BaliWheels($Rows, $Slow) {
    $de = [Globalization.CultureInfo]::GetCultureInfo('de-DE')
    $fits = @{}
    if ($Rows -and $null -ne $Rows[0].SollVor_mm) { Measure-BaliTravel $Rows $Slow }
    $tofFit = @{}
    foreach ($side in 'L','R') {
        $wheel = @($Rows | Where-Object Rad -eq $side)
        $bad = @($wheel | Where-Object { $_.dt_Rad_ms -and [int]$_.dt_Rad_ms -ne 14 })
        "Rad $side | $($wheel.Count) Werte | Abweichungen von 14 ms: $($bad.Count)"
        foreach ($phase in 'Plus','Minus') {
            $a = @($wheel | Where-Object { $_.Phase -eq $phase -and $_.Regression -eq '1' })
            if ($a.Count -lt 70 -or ([int]$a[-1].ms-[int]$a[0].ms) -lt 1050) { continue }
            $t = $tt = $x = $tx = $c = $tc = 0.0
            $last = [int]$a[0].ms
            foreach ($r in $a) {
                if ([int]$r.ms-$last -gt 28) { break }
                $last = [int]$r.ms
                $sec = ($last-[int]$a[0].ms)/1000
                $raw = [double]::Parse($r.WegRoh_mm,$de)
                $tilt = [double]::Parse($r.Kipp_mm,$de)
                $t+=$sec; $tt+=$sec*$sec
                $x+=$raw; $tx+=$sec*$raw
                $c+=$tilt; $tc+=$sec*$tilt
            }
            if ($last -ne [int]$a[-1].ms) { continue }
            $den = $a.Count*$tt-$t*$t
            $fits[$phase+$side] = @(($a.Count*$tx-$t*$x)/$den; ($a.Count*$tc-$t*$c)/$den)
        }
    }
    foreach ($phase in 'Plus','Minus','Differenz') {
        if ($phase -eq 'Differenz') {
            if (!$fits.Plus -or !$fits.Minus) { return }
            $raw=$fits.Plus[0]-$fits.Minus[0]
            $tilt=$fits.Plus[1]-$fits.Minus[1]
        } else {
            $l=$fits[$phase+'L']; $r=$fits[$phase+'R']
            if (!$l -or !$r) { continue }
            $raw=($l[0]+$r[0])/2
            $tilt=($l[1]+$r[1])/2
            $fits[$phase]=@($raw,$tilt)
            # Die TOF-Proben behalten ihren 49-ms-Takt. Steigung der
            # negativen Entfernung ist positiv bei Annaeherung.
            $window = @($Slow | Where-Object { $_.Phase -eq $phase -and $_.Regression -eq '1' })
            $valid = @($window | Where-Object { $_.TOF_AchseX_mm -ne '' })
            if ($valid.Count -ge 10 -and ([int]$window[-1].ms-[int]$window[0].ms) -ge 1050 -and
                @($window[0..3] | Where-Object TOF_AchseX_mm -ne '').Count -ge 2 -and
                @($window[-4..-1] | Where-Object TOF_AchseX_mm -ne '').Count -ge 2) {
                $t = $tt = $x = $tx = 0.0
                foreach ($row in $valid) {
                    $sec = ([int]$row.ms-[int]$window[0].ms)/1000
                    $t+=$sec; $tt+=$sec*$sec
                    $x-=[int]$row.TOF_AchseX_mm; $tx-=$sec*[int]$row.TOF_AchseX_mm
                }
                $tofFit[$phase]=($valid.Count*$tx-$t*$x)/($valid.Count*$tt-$t*$t)
            }
        }
        if ($phase -eq 'Differenz' -and $tofFit.Count -eq 2) {
            $tofFit.Differenz=$tofFit.Plus-$tofFit.Minus
        }
        if ($tofFit.ContainsKey($phase)) {
            $vtof=$tofFit[$phase]
            "$phase TOF [mm/s] $($vtof.ToString('F3',$de)) | Betrag Fehler +R / -R: $([Math]::Abs($raw+$tilt-$vtof).ToString('F3',$de)) / $([Math]::Abs($raw-$tilt-$vtof).ToString('F3',$de))"
        }
        "$phase Rad 14 ms [mm/s] roh $($raw.ToString('F3',$de)) | +R*dPhi $(($raw+$tilt).ToString('F3',$de)) | -R*dPhi $(($raw-$tilt).ToString('F3',$de))"
    }
}

# V3.36: Beschleunigung und beide Integratoren im gleichen 7-ms-Satz.
# Die gelesene Position gehoert noch zum letzten Ziel derselben Seite.
function Read-BaliAcceleration($csv,$summary,$expected,$trials,$de,$variant,$caughtMs,$gyroTest,$testLabel,$profile,$profileMs) {
    $header='ms;dt;Pitch_mdeg;Gz100;Rad;Ist;Ziel;P;D;A;V100;S100;Limit[;TOF;Achse10;Weg100]'
    # V3.45: Nur fuer bekannte TMC222-Parameter die Stromzustaende schaetzen.
    # Format 29 und die Rohdaten der V3.43/44 bleiben unveraendert.
    # V3.50: Normalstrom und ein zusaetzliches Bit pro Motorbefehl.
    $v351=$summary[0] -like 'Bala-V3.5[123456789] *' -or $summary[0] -like 'Bala-V3.6[0123456789] *' -or ($summary[0] -like 'Bala-V3.7[0123456789] *' -or ($summary[0] -like 'Bala-V3.8[0123456789] *' -or ($summary[0] -like 'Bala-V3.9[0123456789] *' -or ($summary[0] -like 'Bala-V3.100 *' -or $summary[0] -like 'Bala-V4.0[12345] *'))))
    $v350=$v351 -or $summary[0] -like 'Bala-V3.50 *'
    # V3.51: H ist pro Lauf konstant. Alte Messungen ohne Sperre entsprechen H=1.
    $hyst=1
    if ($v350) {
        $hLine=@($summary | Where-Object { $_ -like 'Hysterese:*' })
        if ($hLine.Count -ne 1 -or $hLine[0] -cnotmatch '^Hysterese: Umkehr ab ([1-4]) Mikroschritten$') {
            throw 'Hysterese fehlt oder ausserhalb 1..4.'
        }
        $hyst=[int]$Matches[1]
        if (!$v351 -and $hyst -ne 2) { throw 'V3.50 erwartet H=2.' }
    }
    # V3.52: Die Kennung trennt auch fruehe V3.52-Mitschnitte ohne Kaskade.
    $v357=$summary[0] -like 'Bala-V3.5[789] *' -or $summary[0] -like 'Bala-V3.6[0123456789] *' -or ($summary[0] -like 'Bala-V3.7[0123456789] *' -or ($summary[0] -like 'Bala-V3.8[0123456789] *' -or ($summary[0] -like 'Bala-V3.9[0123456789] *' -or ($summary[0] -like 'Bala-V3.100 *' -or $summary[0] -like 'Bala-V4.0[12345] *'))))
    $filterMs=if ($v357) { 0 } else { 150 }
    $extended25=$summary -ccontains "Rueck25 | Kx100 100 | Kv1000 50 | PitchMax_mdeg 500 | Filter_ms $filterMs"
    # V3.59: Der Freigabetakt gehoert noch zum Kippimpuls.
    $v359=$summary[0] -like 'Bala-V3.59 *' -or $summary[0] -like 'Bala-V3.6[0123456789] *' -or ($summary[0] -like 'Bala-V3.7[0123456789] *' -or ($summary[0] -like 'Bala-V3.8[0123456789] *' -or ($summary[0] -like 'Bala-V3.9[0123456789] *' -or ($summary[0] -like 'Bala-V3.100 *' -or $summary[0] -like 'Bala-V4.0[12345] *'))))
    # V3.61: Vorherige Profilvarianten weiterhin unveraendert einlesen.
    $v361=$summary[0] -like 'Bala-V3.6[123456789] *' -or ($summary[0] -like 'Bala-V3.7[0123456789] *' -or ($summary[0] -like 'Bala-V3.8[0123456789] *' -or ($summary[0] -like 'Bala-V3.9[0123456789] *' -or ($summary[0] -like 'Bala-V3.100 *' -or $summary[0] -like 'Bala-V4.0[12345] *'))))
    $v368=$summary[0] -like 'Bala-V3.6[89] *' -or ($summary[0] -like 'Bala-V3.7[0123456789] *' -or ($summary[0] -like 'Bala-V3.8[0123456789] *' -or ($summary[0] -like 'Bala-V3.9[0123456789] *' -or ($summary[0] -like 'Bala-V3.100 *' -or $summary[0] -like 'Bala-V4.0[12345] *'))))
    $lastProof=$lastProofMs=$lastPitchCmd=0
    $proofSeen=$false
    $v364=$summary[0] -like 'Bala-V3.6[456789] *' -or ($summary[0] -like 'Bala-V3.7[0123456789] *' -or ($summary[0] -like 'Bala-V3.8[0123456789] *' -or ($summary[0] -like 'Bala-V3.9[0123456789] *' -or ($summary[0] -like 'Bala-V3.100 *' -or $summary[0] -like 'Bala-V4.0[12345] *'))))
    $dPct=100; $caughtTip=$false
    $v362=$summary[0] -like 'Bala-V3.6[23456789] *' -or ($summary[0] -like 'Bala-V3.7[0123456789] *' -or ($summary[0] -like 'Bala-V3.8[0123456789] *' -or ($summary[0] -like 'Bala-V3.9[0123456789] *' -or ($summary[0] -like 'Bala-V3.100 *' -or $summary[0] -like 'Bala-V4.0[12345] *'))))
    $pdMax=if ($v361) { 35.0 } else { 8.0 }
    if ($v361 -and !$v362 -and $summary -cnotcontains 'Impuls 1500 um | 250 ms | Delta 800 mGrad | Freigabe 500..1500 mGrad') {
        throw 'V3.61 Impuls- oder Freigabedaten fehlen.'
    }
    if ($v359 -and (!$extended25 -or $summary -cnotcontains "Radkreis K 12 | PDmax $pdMax mm/s | Fenster 6 | g 9810 mm/s2")) {
        throw 'V3.59 Radreglerdaten fehlen oder sind unbekannt.'
    }
    $inner=$false
    $pathTrim=$previousProfile=0.0
    $reverse25=$extended25 -and $profile -eq 'Fahrt'
    $v353=$summary[0] -like 'Bala-V3.5[3456789] *' -or $summary[0] -like 'Bala-V3.6[0123456789] *' -or ($summary[0] -like 'Bala-V3.7[0123456789] *' -or ($summary[0] -like 'Bala-V3.8[0123456789] *' -or ($summary[0] -like 'Bala-V3.9[0123456789] *' -or ($summary[0] -like 'Bala-V3.100 *' -or $summary[0] -like 'Bala-V4.0[12345] *'))))
    $v356=$summary[0] -like 'Bala-V3.5[6789] *' -or $summary[0] -like 'Bala-V3.6[0123456789] *' -or ($summary[0] -like 'Bala-V3.7[0123456789] *' -or ($summary[0] -like 'Bala-V3.8[0123456789] *' -or ($summary[0] -like 'Bala-V3.9[0123456789] *' -or ($summary[0] -like 'Bala-V3.100 *' -or $summary[0] -like 'Bala-V4.0[12345] *'))))
    if ($v356) {
        $filterInfo=@($summary | Where-Object { $_ -like 'Notch Prozent *' })
        if ($filterInfo.Count -ne 1 -or $filterInfo[0] -cnotmatch '^Notch Prozent (\d+) \| f0_mHz (\d+) \| Q 3$') {
            throw 'Daten der Gyrosperre fehlen.'
        }
        $notchPct=[int]$Matches[1]; $notchHz=[int]$Matches[2]/1000.0
        if (($v364 -and ($notchPct -lt 1 -or $notchPct -gt 100 -or $notchHz -le 0 -or $notchHz -ge 1000/42)) -or
            (!$v364 -and ($notchPct -gt 50 -or $notchPct%10 -or $notchHz -ne 2.35))) {
            throw 'Ungueltige Gyrosperre.'
        }
        $bandState=$lowState=0.0
    }
    $v355=$summary[0] -like 'Bala-V3.5[56789] *' -or $summary[0] -like 'Bala-V3.6[0123456789] *' -or ($summary[0] -like 'Bala-V3.7[0123456789] *' -or ($summary[0] -like 'Bala-V3.8[0123456789] *' -or ($summary[0] -like 'Bala-V3.9[0123456789] *' -or ($summary[0] -like 'Bala-V3.100 *' -or $summary[0] -like 'Bala-V4.0[12345] *'))))
    if ($v355) {
        $infoKv=@($summary | Where-Object { $_ -like 'Kv10 *' })
        $kvPattern=if ($v357) {
            '^Kv10 (\d+) \| Interpolation 7 ms \| Fenster 6/28 \| Schwellen 3/7 mm/s \| Gyrogewicht 995/1000$'
        } else { '^Kv10 (\d+) \| Beobachter Alpha100 65 Beta100 20 \| Gyrogewicht 995/1000$' }
        if ($infoKv.Count -ne 1 -or $infoKv[0] -cnotmatch $kvPattern) {
            throw 'V3.55 Beobachterdaten fehlen.'
        }
        $kv=[int]$Matches[1]/10.0
        if ($kv -gt 2) { throw 'Kv ausserhalb des Einstellbereiches.' }
        $observed=$kvPath=$kvSpeed=0.0
        $pitchBase=$null
    }
    # V3.75: Mechanik nutzt nach Freigabe den Radkreis ohne Kv-Integrator.
    $mechWheel=$false
    if ($mech75) {
        $rimM=New-Object 'double[]' $expected
        $prevProfileM=0.0
    }
    $profileEnd=3500; $maxCommand=1000
    if ($v353) {
        $ffInfo=@($summary | Where-Object { $_ -like 'FF Prozent *' })
        $ffPattern=if ($mech75) { '^FF Prozent (100) \| Profil '+$peakSpeedM+' mm/s \| Rampe je Paar$' }
                   elseif ($long92) { '^FF Prozent (\d{1,3}) \| Spitze 7911 um/s \| Rampe 49446 um/s2$' }
                   elseif ($hold88 -eq 2000) { '^FF Prozent (\d{1,3}) \| Spitze 11236 um/s \| Rampe 49938 um/s2$' }
                   elseif ($distance88 -ne 25) { '^FF Prozent (\d{1,3}) \| Spitze '+(50*$ramp88)+' um/s \| Rampe 50 mm/s2$' }
                   else { '^FF Prozent (\d{1,3}) \| Profil 25 mm/s \| Rampe 50 mm/s2$' }
        if ($ffInfo.Count -ne 1 -or $ffInfo[0] -cnotmatch $ffPattern) {
            throw 'V3.53: FF oder Profil fehlt.'
        }
        $ffPercent=[int]$Matches[1]
        if ($ffPercent -gt 100 -or $ffPercent%5 -or (!$reverse25 -and !$mech75 -and $ffPercent)) { throw 'FF ausserhalb des Einstellrasters.' }
        $profileEnd=2*$ramp88+$hold88; $maxCommand=2500
        $kvPath=0.0
        $prevTip=$tipPath=$pathP=$pathD=$speedP=$speedD=0.0
        $prevFeed=$prevBalance=$ffPath=$balPath=0.0
    }
    $model=$v350 -or $summary[0] -like 'Bala-V3.4[56789] *'
    $holdCode=if ($v350) { 7 } else { 11 }
    $holdPeak=if ($v350) { 200 } else { 400 }
    if ($model) {
        $config=@($summary | Where-Object { $_ -like 'TMC222 Modell:*' })
        if ((!$v377 -and ($config.Count -ne 1 -or $config[0] -cne "TMC222 Modell: IRun 15 | IHold $holdCode | Vmax 0 | Vmin 1 | Nachlauf 323 ms")) -or
            $summary[0] -cnotmatch 'Motor L/R (TMC222|AMIS30624|[?])/(TMC222|AMIS30624|[?])$') {
            throw 'Strommodell oder Motortyp unbekannt.'
        }
        $motors=@{L=$Matches[1];R=$Matches[2]}
        $delayMs=323
    }
    $leadMax=10
    $extraHeader=''
    $pattern='^\d+;\d+;-?\d+;-?\d+;[LR](;-?\d+){7};[0-7]'
    if ($variant) {
        # V3.37: Vorlauf vor dem Eingriff, wirksames Delta-v und Anteil
        # der Rueckfuehrung. Die Radpaarwerte bleiben optional.
        $leadMax=16
        $header=$header.Replace(';Limit[',';Limit;dV100;Korr100;Vorlauf100[')
        $extraHeader=';Variante;Phase;DeltaV_mm_s;KorrekturV_mm_s;VorlaufRoh_Schritte;AEff_mm_s2'
        $pattern+='(;-?\d+){3}'
        if ($gyroTest) {
            # V3.38: Beide Gyrowerte stammen aus demselben Regeltakt.
            $header=$header.Replace('Vorlauf100[','Vorlauf100;GzD100[')
            $pattern+=';-?\d+'
            $extraHeader+=';GyroZ_D_Grad_s;Kp;Kd;Alpha;Ergebnis'
            $pd=$summary | Where-Object { $_ -like "$testLabel Pitch-PD *" }
            $kp,$kd=($pd.Split(' '))[3,5]
            $result=$summary[1].Substring(10)
            $lastD=0
            if ($profile) {
                $header=$header.Replace(';GzD100[',';GzD100;VRef100;Ruhig[')
                $pattern+=';-?\d+;[01]'
                $extraHeader+=';Profil;Fahrphase;VSoll_mm_s;Ruhig'
                if ($v350) {
                    $header=$header.Replace(';Ruhig[',';Ruhig;Halt1[')
                    if ($v383) { $pattern+=';[0-4]' } else { $pattern+=';[01]' }
                    $extraHeader+=';UmkehrGesperrt;Hysterese'
                    $direction=@{L=0;R=0}
                }
            }
        }
        $previousV=$maxDv=$maxCorrection=$maxRaw=$catchCount=$catchHits=0
        $catchSq=$balanceSq=0.0
    }
    if ($extended25) {
        $header=$header.Replace('Halt1[;TOF;Achse10;Weg100]','Halt1;XSoll100;PitchSoll_mdeg[;TOF;Achse10;Weg100;XIst100;VReg100;VErr100]')
        if ($v353) {
            $header=$header.Replace('PitchSoll_mdeg[','PitchSoll_mdeg;VFF100;VBal100[')
            if ($v354) {
                $header=$header.Replace('VBal100[','VBal100;VKipp100[')
                $pattern+=';-?\d+'
            }
            $pattern+='(;-?\d+){2}'
        }
        if ($v355) {
            if ($v356) { $pattern+='(;-?\d+){2}' }
            $header=$header.Replace('VKipp100[','VKipp100;GyroPitch1000;AccPitch100[').Replace('VErr100]','VErr100;RadSum;VObs100]')
            if ($v368) { $pattern+='(;-?\d+){3}' }
            if ($v364) { $pattern+='(;-?\d+){2}' }
            if ($v361) { $pattern+='(;-?\d+){3}' }
            if ($v359) { $pattern+='(;-?\d+){6}' }
            if ($v357) { $pattern+='(;-?\d+){5}(?:;\d+(;-?\d+){6})?$' }
            else { $pattern+='(;-?\d+){4}(?:;\d+(;-?\d+){7})?$' }
        } else { $pattern+=';-?\d+;-?\d+(?:;\d+(;-?\d+){5})?$' }
        $extraHeader+=';Dauer_ms;Sollweg_mm;Sollpitch_Grad;Istweg_mm;Wegfehler_mm;VReg_mm_s;VIstFilter_mm_s;VFehler_mm_s;TOFAchse_mm'
        if ($v353) { $extraHeader+=';FF_Prozent;FF_Phase;VFF_mm_s;VBalance_mm_s;VGesamt_mm_s;WegFF_mm;WegBalance_mm;WegGesamt_mm' }
        if ($v354) { $extraHeader+=';VKipp_mm_s;WegKipp_mm;WegP_mm;WegD_mm;WegRest_mm' }
        if ($v356) { $header=$header.Replace('AccPitch100[','AccPitch100;GzNotch100;GzEff100[') }
        if ($v355) { $extraHeader+=';Kv_1_s;PitchGyro_Grad;PitchAcc_Grad;Radweg_mm;Kippweg_mm;VBeobachter_mm_s;AKv_mm_s2;WegKv_mm' }
        if ($v356) { $extraHeader+=';Sperre_pct;GyroZ_Notch_Grad_s;GyroZ_Eff_Grad_s' }
        if ($v357) {
            $header=$header.Replace('RadSum;VObs100]','RadSum]').Replace('GzEff100[','GzEff100;VObs100[')
            $extraHeader+=';Vkurz_mm_s;Vlang_mm_s;AnteilKurz_pct;Verzug_ms'
            if ($v359) {
                $header=$header.Replace('VObs100[','VObs100;Innen;VRad100;VRadSoll100;VPD100;AV10;AFF10[')
                $extraHeader+=';Radkreis;VRadIst_mm_s;VRadSoll_mm_s;VRadFehler_mm_s;VPD_mm_s;ARad_mm_s2;AFF_mm_s2;PitchFF_Grad;VBasis_mm_s;PD_begrenzt'
                if ($v361) {
                    $header=$header.Replace('AFF10[','AFF10;Anteil1000;VKippGyro100;VAchseGyro100[')
                    if ($v364) {
                        $header=$header.Replace('VAchseGyro100[','VAchseGyro100;KippPhase;DProzent[')
                        $extraHeader+=';ImpulsRampe_ms;ImpulsSpitze_mm_s;ImpulsZiel_mGrad'
                    }
                    elseif ($v362) { $extraHeader+=';ImpulsRampe_ms;ImpulsSpitze_mm_s;ImpulsDelta_mGrad' }
                    $extraHeader+=';Fahranteil_pct;VBasisRoh_mm_s;VReduktion_mm_s;PDReserve_mm_s;VKippGyro_mm_s;VAchseGyro_mm_s'
                }
            }
            if ($v364) { $extraHeader+=';KippPhase;D_pct;D_voll_mm_s2;D_entfallen_mm_s2;Sperre_Hz;KippZiel_Grad;RadAbImpuls_mm' }
            if ($v368) {
                $header=$header.Replace('DProzent[','DProzent;Vx100;Vtof100;Treffer[')
                $extraHeader+=';VAchseFenster_mm_s;VTOFFenster_mm_s;Treffer;Aufrichten;AAchse_mm_s2'
                $prevProofV=0.0
            }
            $timeSeries=New-Object 'double[]' $expected
            $axisSeries=New-Object 'double[]' $expected
        }
    } else { $pattern+='(?:;\d+;-?\d+;-?\d+)?$' }
    if ($model) {
        # V3.46: Firmware beim Offline-Vergleich aus der CSV erkennen.
        $firmware=$summary[0].Split(' ')[0].Substring(5)
        if ($firmware -ne 'V3.45') { $extraHeader+=';Firmware' }
        $extraHeader+=';Motor_LR;Stillstand_ms;Strom_erwartet;Spitzenstrom_erwartet_mA;Wechsel_erwartet;Wechsel_ms'
        if ($v377) { $extraHeader+=';Fahrzeug;Paar;GyroBias_mGrad_s;GyroSigma_mGrad_s;Montage_cGrad' }
        if ($v378 -and $pairName) { $extraHeader+=';Startmaske;Startpruefung;MechanikStart_ms;RadL_abStart_mm;RadR_abStart_mm' }
    }
    if ($v383) { $extraHeader+=';Zentrierschritt' }
    elseif ($v380 -and $pairName) { $extraHeader+=';Zentrierung_mm_s' }
    $pdLog=$v387 -and $profile -eq 'Mechanik'
    if ($pdLog) {
        $header=$header.Replace(';P;D;', ';VP1000;VD100;')
        $extraHeader+=';VP_mm_s;VD_mm_s;AnlaufKd_pct;M1Dauer_ms'
    }
    $capacity=if ($reverse25 -or ($v351 -and $profile -in 'Stand','Mechanik','Kippgrenze')) { 2160 } elseif ($profile) { 1450 } else { 715 }
    # SYNC und TRIM20 erst nach dem Stopp. Keine mehrfachen TOF-Zeiten.
    $syncRows=@{}; $prevRead=0; $prevSync=0
    if ($sync88) {
        while (($item=Read-BaliLine) -cmatch '^SYNC (\d+) (\d+) ([0-7]) ([0-9]) (-1|[012])$') {
            $stamp=[int]$Matches[1]; $readMs=[int]$Matches[2]; $lag=[int]$Matches[3]
            $fill=[int]$Matches[4]; $hit=[int]$Matches[5]
            if ($fill -gt $proofCount -or $syncRows.Count -ge $syncCapacity -or $stamp -le $prevSync -or !$profileMs -or
                $stamp -le $profileMs -or ($proofLimit -and $stamp-$profileMs -ge $proofLimit) -or
                ($readMs -and ($readMs -le $prevRead -or $readMs -lt $stamp -or $readMs-$stamp -gt 7)) -or
                ($hit -ge 0 -and (!$readMs -or $fill -ne $proofCount))) { throw 'SYNC Zeit oder Fenster ungueltig.' }
            $prevSync=$stamp
            if ($readMs) { $prevRead=$readMs }
            $syncRows[$stamp]=@($readMs,$lag,$fill,$hit)
        }
        if ($item -cne "TRIM20 $($syncRows.Count)") { throw 'SYNC Block unvollstaendig.' }
        $header+=';Trim20'
        $extraHeader+=';Modus388;Ziel_mm;RotationKandidat_mm_s;RotationAktiv_mm_s;TofLesezeit_ms;RadVerzug_ms;SyncAnzahl;SyncTreffer'
    }
    if ($expected -gt $capacity -or (!$trials -and $expected) -or
        (Read-BaliLine) -cne "CSV $expected" -or (Read-BaliLine) -cne $header) {
        throw 'Standtest: Kopf oder Probenzahl fehlerhaft.'
    }
    $csv.Add('ms;Regler_dt_ms;Pitch_Grad;GyroZ_korr_Grad_s;Rad;Pos_Schritte;Ziel_Schritte;Vorlauf_Schritte;RestAlt_Schritte;Rad_dt_ms;VRad_mm_s;P_mm_s2;D_mm_s2;ASoll_mm_s2;VIntegriert_mm_s;Sollposition_Schritte;LimitA;LimitV;LimitPos;TOF_mm;VAchse_mm_s;WegAchse_mm'+$extraHeader)
    $geo=$summary | Where-Object { $_ -like 'Geometrie: *' }
    if ($geo -notmatch '^Geometrie: Rad_um (\d+) \| Schritte (\d+) ' -or ![int]$Matches[2]) { throw 'Radgeometrie fehlt.' }
    $step=[double]$Matches[1]/1000/[int]$Matches[2]
    $prev=@{}
    $hits=@(0,0,0)
    $maxV=$maxA=$maxLead=$maxRest=$jitter=0
    $origin=$null; $expectedPitch=0.0
    for ($i=0;$i -lt $expected;$i++) {
        $line=Read-BaliLine
        # V3.82: Nur leere Trennzeilen und Randzeichen tolerieren.
        # Keine fehlenden Reglerwerte erfinden oder dt-Pruefungen umgehen.
        $line=$line.Trim()
        while (!$line) { $line=(Read-BaliLine).Trim() }
        $trim88=0.0
        if ($sync88) {
            if ($line -cnotmatch ';(-?[0-9]{1,3})$' -or [int]$Matches[1] -notin (-100..0)) { throw 'Trim20 ungueltig.' }
            $trim88=[int]$Matches[1]/20.0
            $line=$line.Substring(0,$line.LastIndexOf(';'))
        }
        if ($line -cnotmatch $pattern) {
            $fields=$line.Split(';')
            $detail="Standtest Probe $i, $($fields.Length) Felder"
            if ($v380) {
                $invalid=@(for ($j=0;$j -lt $fields.Count;$j++) {
                    $rule=switch ($j) {
                        4 {'^[LR]$'}
                        12 {'^[0-7]$'}
                        18 {'^[01]$'}
                        19 {if ($v383) {'^[0-4]$'} else {'^[01]$'}}
                        default {if ($j -in 0,1,44) {'^\d+$'} else {'^-?\d+$'}}
                    }
                    if ($fields[$j] -cnotmatch $rule) { $j+1 }
                })
                $detail+=", erwartet 44 oder 51, ungueltige Felder (ab 1) $($invalid -join ',')"
            }
            throw "$detail. Rohzeile [$line]"
        }
        $f=$line.Split(';')
        $ms=[int]$f[0]; $dt=[int]$f[1]; $side=$f[4]
        # Die beiden Messwerte sind vor der gemeinsamen Begrenzung gespeichert.
        # Fuer bestehende Auswertungen wieder in mm/s2 umrechnen.
        $expectedKd=100
        if ($pdLog) {
            $vpLog=[int]$f[7]/1000.0; $vdLog=[int]$f[8]/100.0
            $f[7]=[Math]::Round(12*$vpLog); $f[8]=[Math]::Round(12*$vdLog)
            if ($mechanicsMs -and $ms -gt $mechanicsMs) {
                $u87=($ms-$mechanicsMs)%$periodPair
                if ($u87 -gt 0 -and $u87 -lt $rampsM[0]+$holds[0]) { $expectedKd=$kdStart }
            }
        }
        # V3.80: Ohne Sollweg transportiert XSoll100 den Zentrierbefehl.
        # V3.83: Halt1=2/3/4 fuer -1/0/+1 direkt vorgegebene Schritte.
        $level=$v383 -and [int]$f[19] -ge 2
        $levelStep=if ($level) { [int]$f[19]-3 } else { '' }
        if ($level) { $f[19]='0' }
        $trimM=0.0
        if ($v380 -and $pairName) {
            $trimM=[int]$f[20]/100.0
            if ([Math]::Abs($trimM) -gt 2) { throw 'Zentrierung unplausibel.' }
            $f[20]='0'
        }
        # V3.78: Bei Mechanik enthaelt VReg100 die Startpruefung.
        # Vor dem Entfernen der optionalen 49-ms-Felder sichern.
        $gateCode=if ($v378 -and $pairName -and $f.Length -eq 51) { [int]$f[48] } else { -1 }
        # V3.68: Ein Treffer entsteht nach dem Motorbefehl. Die Rampe
        # darf daher erst im naechsten MPU-Takt beginnen.
        if ($v368) {
            $vx=[int]$f[41]/100.0; $vt=[int]$f[42]/100.0; $hitsNow=[int]$f[43]
            $rise=$translationMs -and $ms -gt $translationMs
            $proofCols=@('','','',[int]$rise,'')
            if ($hitsNow -lt -1 -or $hitsNow -gt 2) { throw 'Trefferzahl ungueltig.' }
            if ($hitsNow -ge 0) {
                if (!$profileMs -or $ms -le $profileMs -or ($proofLimit -and $ms-$profileMs -ge $proofLimit) -or
                    $f.Length -ne 51 -or ![int]$f[44] -or $rise -or
                    ($hitsNow -gt 0 -and ($vx -ge 0 -or $vt -ge 0 -or $ms-$profileMs -lt 280 -or [int]$f[31] -gt 0 -or [int]$f[29] -gt 0)) -or
                    ($hitsNow -eq 2 -and ($lastProof -ne 1 -or $ms-$lastProofMs -gt 70 -or $ms -ne $translationMs))) {
                    throw "Translationsnachweis bei $ms ms inkonsistent."
                }
                $aa=if ($lastProofMs -and $ms-$lastProofMs -le 70) { (1000*($vx-$prevProofV)/($ms-$lastProofMs)).ToString('F2',$de) } else { '' }
                $proofCols=@($vx.ToString('F2',$de),$vt.ToString('F2',$de),$hitsNow,0,$aa)
                $lastProof=$hitsNow; $lastProofMs=$ms; $prevProofV=$vx
                if ($hitsNow -eq 2) { $proofSeen=$true }
            }
            if ($rise -and !$proofSeen) { throw 'Aufrichten ohne Translationsnachweis.' }
            if ($f.Length -eq 51) { $f=$f[0..40]+$f[44..50] } else { $f=$f[0..40] }
        }
        # V3.64: Der erste Impulstakt folgt auf den Startzeitstempel.
        # Das Abfangen beginnt vor der zweiten Bestaetigungsprobe.
        if ($v364) {
            $tipState=[int]$f[39]; $dPct=[int]$f[40]
            $tipOn=$tipMs -and $ms -gt $tipMs -and (!$profileMs -or $ms -le $profileMs)
            $negativeLimit=if ($tipMs -and $ms -gt $tipMs) { $rearStop } else { $stopAngle }
            if ($tipState -lt 0 -or $tipState -gt 3 -or ($tipState -ne 0) -ne [bool]$tipOn -or
                $dPct -ne $(if ($tipState -eq 2) { $tipD } else { $expectedKd }) -or
                ($tipState -eq 2 -and ([int]$f[16] -gt 0 -or [int]$f[28] -gt 0)) -or
                ($tipOn -and ($caughtTip -or $ms-$tipMs -ge $tipDuration -or [int]$f[2] -lt $tipDelta) -and $tipState -ne 3) -or
                [int]$f[2] -gt $stopAngle -or [int]$f[2] -lt -$negativeLimit) { throw "Kippzustand bei $ms ms inkonsistent." }
            if ($tipState -eq 3) { $caughtTip=$true }
            if ($f.Length -eq 48) { $f=$f[0..38]+$f[41..47] } else { $f=$f[0..38] }
        }
        if ($v359) {
            $inner=$reverse25 -and $profileMs -and $ms -gt $profileMs
            $innerCols=@(0,'','','','','','','','','')
            if ($v362) { $innerCols+=@($tipRamp,($tipPeak/1000.0).ToString('F3',$de),$tipDelta) }
            $share=1.0
            $catch87=$false
            if ($v361) {
                $share=[int]$f[36]/1000.0
                $gyroTilt=[int]$f[37]; $gyroAxis=[int]$f[38]
                $expectedShare=if ($inner) { [Math]::Max(0.0,[Math]::Min(1.0,(1.5-[int]$f[2]/1000.0))) } else { 0.0 }
                # Gleicher linearer Uebergang wie LearnDriveShare beim Bremsen.
                if ($long92 -and $inner) {
                    $mix92=[Math]::Max(0.0,[Math]::Min(1.0,($profileEnd-($ms-$profileMs))/$ramp88))
                    $run92=[Math]::Max(0.0,[Math]::Min(1.0,(3.0-[int]$f[2]/1000.0)/2.5))
                    $expectedShare+=$mix92*($run92-$expectedShare)
                }
                # V3.87: Im Fangbereich ab -10 Grad entfallen Profil und FF.
                $catch87=$v387 -and $inner -and [int]$f[2] -le -10000 -and $share -eq 0
                if ($catch87) { $expectedShare=0.0 }
                if ($v387 -and $inner -and [int]$f[2] -lt -10000 -and !$catch87) { throw 'Fanggrenze ohne Profilsperre.' }
                if ($share -lt 0 -or $share -gt 1 -or [Math]::Abs($share-$expectedShare) -gt 0.0011 -or
                    (!$inner -and ($gyroTilt -or $gyroAxis)) -or
                    ($inner -and [Math]::Abs($gyroTilt-55*[int]$f[16]*[Math]::PI/180) -gt 0.51) -or
                    $gyroAxis -ne ($gyroTilt+[int]$f[31])) { throw "V3.61 Fahranteil oder Gyro bei $ms ms." }
                if ($f.Length -eq 46) { $f=$f[0..35]+$f[39..45] } else { $f=$f[0..35] }
                $innerCols+=@('','','','','','')
            }
            if ([int]$f[30] -ne [int]$inner -or (!$inner -and ($f[31..35] -match '^-?[1-9]'))) {
                throw "Radkreis ausserhalb der Freigabe bei $ms ms."
            }
            $wheelIn=[int]$f[31]/100.0; $wheelSet=[int]$f[32]/100.0
            $pitchV=[int]$f[33]/100.0; $speedA=[int]$f[34]/10.0; $feedA=[int]$f[35]/10.0
            if ($f.Length -eq 43) { $f=$f[0..29]+$f[36..42] } else { $f=$f[0..29] }
        }
        # V3.57: Die gemessene Geschwindigkeit gilt bereits im selben
        # Takt. Aus den gerundeten Pitchwerten beide Fenster nachrechnen.
        if ($v357) {
            $mechWheel=$mech75 -and $mechanicsMs -and $ms -gt $mechanicsMs
            $observed=[int]$f[29]/100.0
            if ([Math]::Abs($observed) -gt 60) { throw "Geschwindigkeitsgrenze bei $ms ms." }
            $timeSeries[$i]=$ms
            $speedCols=@('','','','')
            if ($i -ge 2) {
                $frac=($lastMs-$timeSeries[$i-2])/($ms-$timeSeries[$i-2])
                $interp=$olderWheel+$frac*([int]$f[5]-$olderWheel)
                if ($mech75) { $rimM[$i]=0.5*$step*($interp+$lastWheel) }
                $axisSeries[$i]=0.5*$step*($interp+$lastWheel)+55*$lastPitch*[Math]::PI/180000
            }
            if ($i -ge 3) {
                $short=[Math]::Max(2,($i-6)); $longIndex=[Math]::Max(2,($i-28))
                $ts=$lastMs-$timeSeries[$short-1]; $tl=$lastMs-$timeSeries[$longIndex-1]
                $fast=1000*($axisSeries[$i]-$axisSeries[$short])/$ts
                $slow=1000*($axisSeries[$i]-$axisSeries[$longIndex])/$tl
                $activity=[Math]::Max([Math]::Abs($fast),[Math]::Abs($fast-$slow))
                $weight=[Math]::Max(0.0,[Math]::Min(1.0,(($activity-3)/4)))
                $delay=$dt+0.5*($ts*$weight+$tl*(1-$weight))
                $speedCols=@($fast.ToString('F3',$de),$slow.ToString('F3',$de),
                    ($weight*100).ToString('F1',$de),$delay.ToString('F1',$de))
            }
            $olderWheel=$lastWheel; $lastWheel=[int]$f[5]; $lastPitch=[int]$f[2]
            if ($f.Length -eq 37) { $f=$f[0..28]+$f[30..36]+$f[29] } else { $f=$f[0..28] }
        }
        # V3.56: Tiefpass, reine Sperre und wirksame Mischung getrennt
        # pruefen. Toleranz beruecksichtigt die Rundung auf 0,01 Grad/s.
        if ($v353) { $effective=[int]$f[16] }
        if ($v356) {
            $notch=[int]$f[27]; $effective=[int]$f[28]; $lp=[int]$f[16]
            $g=[Math]::Tan([Math]::PI*$notchHz*$dt/1000)
            $hp=($lp-($g+1.0/3)*$bandState-$lowState)/(1+$g*($g+1.0/3))
            $bp=$bandState+$g*$hp
            $bandState=$bp+$g*$hp; $lowState+=2*$g*$bp
            if ([Math]::Abs($notch-($lp-$bp/3)) -gt 3 -or
                [Math]::Abs($effective-($lp+($notch-$lp)*$notchPct/100)) -gt 1.01 -or
                (!$notchPct -and $effective -ne $lp) -or
                ($level -and ([int]$f[7] -or [int]$f[8] -or [int]$f[10])) -or
                (!$level -and [Math]::Abs([int]$f[8]-[double]$kd*$effective*[Math]::PI/18000*($dPct/100.0)) -gt 0.80)) {
                throw "V3.56 Bandsperre oder D-Anteil bei $ms ms inkonsistent."
            }
            if ($f.Length -eq 37) { $f=$f[0..26]+$f[29..36] } else { $f=$f[0..26] }
        }
        # V3.55: Das neue Radpaar korrigiert erst den naechsten Befehl.
        # Am 7-ms-Zeitstempel die tatsaechlich verwendete Schaetzung ausgeben.
        if ($v355) {
            $gyroAngle=[int]$f[25]/1000.0; $accAngle=[int]$f[26]/100.0
            $wheelPath=$tiltPath=''
            $usedV=$observed; $aKv=if ($inner -or $mechWheel -or $level) { 0.0 } else { -$kv*$usedV }
            if ($f.Length -eq 35) {
                if ($null -eq $pitchBase) { $pitchBase=[int]$f[2] }
                $rim=[int]$f[33]*$step/2
                $tilt=([int]$f[2]-$pitchBase)*[Math]::PI/180000*55
                $observed=[int]$f[34]/100.0
                if ([Math]::Abs($observed) -gt 60 -or [Math]::Abs($rim+$tilt-[int]$f[29]/100.0) -gt 0.008) {
                    throw "V3.55 Achsweg oder Beobachter bei $ms ms unplausibel."
                }
                $wheelPath=$rim.ToString('F4',$de); $tiltPath=$tilt.ToString('F4',$de)
                $f=$f[0..24]+$f[27..32]
            } else { $f=$f[0..24] }
        }
        $pos=[int][int16]$f[5]; $goal=[int][int16]$f[6]
        $lead=$goal-$pos
        # V3.50: Ziel ist der gesendete Wert. Nur beim Halten darf die
        # Sollposition um H-1 Schritte plus 0,5 Rundung abweichen.
        $held=$v350 -and $f[19] -eq '1'
        $tol=if ($held) { 100*$hyst-50 } else { 50 }
        if ($v350) {
            $lastGoal=if ($prev[$side]) { $prev[$side].Goal } else { 0 }
            $delta=$goal-$lastGoal
            $back=([int]$f[11]-100*$goal)*$direction[$side]
            $reverse=-($delta*$direction[$side])
            if ($level -and $delta -ne $levelStep) { throw "Zentrierschritt bei $ms ms inkonsistent." }
            if (($held -and ($hyst -eq 1 -or $delta -ne 0 -or $back -gt -50)) -or
                (!$level -and $reverse -gt 0 -and $reverse -lt $hyst)) { throw "Hysterese unplausibel bei $ms ms." }
            if ($delta) { $direction[$side]=[Math]::Sign($delta) }
        }
        if ($dt -lt 1 -or $dt -gt 21 -or ($i -and ($ms-$lastMs -ne $dt -or $side -eq $lastSide)) -or
            [Math]::Abs($lead) -gt $leadMax -or [Math]::Abs([int]$f[9]) -gt 1500 -or
            [Math]::Abs([int]$f[10]) -gt 6000 -or [Math]::Abs([int]$f[11]-100*$goal) -gt $tol) {
            throw "Standtest: Takt oder Stellgrenze verletzt bei $ms ms."
        }
        if ($dt -ne 7) { $jitter++ }
        $lastMs=$ms; $lastSide=$side
        $old=$prev[$side]
        $rest=$wheelDt=$speed=''
        if ($old) {
            $rest=$old.Goal-$pos
            $wheelDt=$ms-$old.Time
            $speed=(($pos-$old.Pos)*$step*1000/$wheelDt).ToString('F2',$de)
            $maxRest=[Math]::Max($maxRest,[Math]::Abs($rest))
        }
        $prev[$side]=@{Goal=$goal;Pos=$pos;Time=$ms}
        if ($model) {
            # Das Rad wird vor dem neuen Ziel gelesen. Erst bei erreichtem
            # altem Ziel den Nachlauf starten. Aufloesung ca. 14 ms je Rad.
            # Vor der ersten Bewegung ist der Anfangszustand unbekannt.
            $idle=$peak=$event=$when=''
            $state='n/a'
            if ($motors[$side] -eq 'TMC222') {
                $state='Unbekannt'
                $since=$null
                if ($old) {
                    $state=$old.State
                    if ($pos -ne $old.Pos -or $old.Goal -ne $pos) { $state='IRun' }
                    if ($old.Goal -eq $pos) {
                        $since=if ($null -ne $old.Since -and $old.Pos -eq $pos) { $old.Since } else { $ms }
                        $idle=$ms-$since
                        if ($idle -ge $delayMs -and $state -ne 'IHold') {
                            # Keine erfundene Umschaltung ohne vorangegangene Bewegung.
                            if ($state -eq 'IRun') {
                                $event='IRun>IHold'
                                $when=$since+$delayMs
                            }
                            $state='IHold'
                        }
                    }
                }
                # Ein neuer Fahrauftrag kann im selben Intervall auf den
                # Ablauf des Nachlaufs folgen. Beide Zeitpunkte behalten.
                if ($lead -ne 0) {
                    if ($state -eq 'IHold') {
                        if ($event) { $event+='|'; $when="$when|" }
                        $event+='IHold>IRun'
                        $when+="$ms"
                    }
                    $state='IRun'
                    $since=$null
                }
                if ($state -eq 'IRun') { $peak=800 }
                elseif ($state -eq 'IHold') { $peak=$holdPeak }
                $prev[$side].State=$state
                $prev[$side].Since=$since
            }
            $currentCols=@(("$($motors.L)/$($motors.R)"),$idle,$state,$peak,$event,$when)
        }
        $maxV=[Math]::Max($maxV,[Math]::Abs([int]$f[10]))
        $maxA=[Math]::Max($maxA,[Math]::Abs([int]$f[9]))
        $maxLead=[Math]::Max($maxLead,[Math]::Abs($lead))
        $flags=foreach ($k in 0..2) {
            $bit=([int]$f[12] -shr $k) -band 1
            $hits[$k]+=$bit
            $bit
        }
        $tof=$axle=$path=''
        $extra=@()
        if ($variant) {
            $dv=[int]$f[13]; $correction=[int]$f[14]; $raw=[int]$f[15]
            # Rundungsreserve 0.01 mm/s zwischen zwei Festkommawerten.
            if ([Math]::Abs($dv-([int]$f[10]-$previousV)) -gt 1 -or
                [Math]::Abs($dv) -gt 150*$dt -or (!$flags[2] -and $correction -ne 0)) {
                throw "Unplausible Geschwindigkeitsaenderung bei $ms ms."
            }
            $previousV=[int]$f[10]
            $maxDv=[Math]::Max($maxDv,[Math]::Abs($dv))
            $maxCorrection=[Math]::Max($maxCorrection,[Math]::Abs($correction))
            $maxRaw=[Math]::Max($maxRaw,[Math]::Abs($raw))
            $square=[Math]::Pow([int]$f[2]/1000,2)
            if (!$caughtMs -or $ms -lt $caughtMs) {
                $phase='Abfangen'; $catchCount++; $catchSq+=$square; $catchHits+=$flags[2]
            } else {
                $phase='Balance'; $balanceSq+=$square
            }
            $extra=@($variant,$phase,($dv/100).ToString('F2',$de),($correction/100).ToString('F2',$de),
                ($raw/100).ToString('F2',$de),($dv*10/$dt).ToString('F1',$de))
            if ($gyroTest) {
                $filtered=[int][int16]$f[16]
                # Rundung von Eingang, Zustand und Ausgabe auf 0,01 Grad/s.
                if ([Math]::Abs($filtered-0.3*$lastD-0.7*[int]$f[3]) -gt 1.01) {
                    throw "D-Filter inkonsistent bei $ms ms."
                }
                $lastD=$filtered
                $extra+=@(($filtered/100).ToString('F2',$de),$kp,$kd,'0,70',$result)
                if ($profile) {
                    $ref=[int]$f[17]; $elapsed=$ms-$profileMs
                    if ($extended25) {
                        # V3.52: Profil und tatsaechlich angewandten Sollpitch
                        # unabhaengig von der 49-ms-Abtastung kontrollieren.
                        $active=$reverse25 -and $profileMs -and $elapsed -ge 0
                        $part=if (!$active) { 'Stand' } elseif ($elapsed -lt $profileEnd) { 'Rueck' } else { 'Nachlauf' }
                        $t=if ($active) { $elapsed/1000.0 } else { 0.0 }
                        if ($v353) {
                            # Zeitstempel statt fester Anzahl 7-ms-Takte.
                            $ffPhase=if (!$active) { 'Stand' } elseif ($elapsed -lt $ramp88) { 'Anfahren' }
                                     elseif ($elapsed -lt $ramp88+$hold88) { 'Konstant' } elseif ($elapsed -lt $profileEnd) { 'Bremsen' } else { 'Nachlauf' }
                            $peak88=1000.0*$distance88/($ramp88+$hold88); $acc88=1000.0*$peak88/$ramp88
                            if ($t -lt $ramp88/1000.0) { $x=-0.5*$acc88*$t*$t; $v=-$acc88*$t }
                            elseif ($t -lt ($ramp88+$hold88)/1000.0) { $x=-$peak88*($t-$ramp88/2000.0); $v=-$peak88 }
                            elseif ($t -lt $profileEnd/1000.0) { $left88=$profileEnd/1000.0-$t; $x=-$distance88+0.5*$acc88*$left88*$left88; $v=-$acc88*$left88 }
                            else { $x=-$distance88; $v=0 }
                            $feed=[int]$f[22]; $balance=[int]$f[23]
                            $tip=0
                            $tipping=$v354 -and $tipMs -and $ms -ge $tipMs -and (!$active -or !$elapsed)
                            if ($v354) {
                                $tip=[int]$f[24]
                                $age=$ms-$tipMs
                                $desired=0.0
                                if ($tipping) {
                                    $feedCheck=0.0
                                $part=$ffPhase='Einleitung'
                                    if ($v364 -and $tipState -eq 3) { $desired=0.0 }
                                    elseif ($v362) { $desired=[Math]::Max(0.0,([Math]::Min($tipRamp,[Math]::Min($age,($tipDuration-$age)))*$tipPeak/10.0/$tipRamp)) }
                                    elseif ($v361) { $desired=[Math]::Max(0.0,([Math]::Min($age,(250-$age))*1200.0/125)) }
                                    elseif ($age -lt 150) { $desired=[Math]::Min($age,(150-$age))*1000.0/75 }
                                }
                                if ([Math]::Abs($desired-$tip) -gt 1) { throw "Kippimpuls bei $ms ms unplausibel." }
                                if ($f.Length -eq 31) { $f=$f[0..23]+$f[25..30] } else { $f=$f[0..23] }
                            }
                            # V3.69: Einspeisung in die Standregelung. Den Profilwert
                            # aus der tatsaechlichen MPU-Zeit unabhaengig nachrechnen.
                            $feedCheck=$v*$ffPercent*$share
                            $mechOn=$profile -in 'Mechanik','Kippgrenze' -and $mechanicsMs -and $ms -ge $mechanicsMs
                            if ($mechOn) {
                                $ageM=$ms-$mechanicsMs
                                $fall=$profile -eq 'Kippgrenze'
                                $periodM=if ($fall) { 1500 } else { $periodPair }
                                $slot=[Math]::Floor($ageM/$periodM); $u=$ageM%$periodM
                                $feedCheck=0.0
                                $part=$ffPhase='Nachlauf'
                                if ($slot -lt $(if ($fall) { 6 } else { $numSlots })) {
                                    $pairM=[int][Math]::Floor($slot/2)
                                    $rampM=if ($fall) { 80 } else { $rampsM[$pairM] }
                                    $brakeM=if ($fall) { 120+80*$pairM } else { $rampM+$holds[$pairM] }
                                    $peakM=if ($fall) { 2400 } else { 100*$peakSpeedM }
                                    $dirM=if ($slot%2) { 1 } else { -1 }
                                    $part=if ($fall) { "K$($slot+1)" } else { "M$($slot+1)" }
                                    $ffPhase=if ($u -lt $rampM) { 'Anfahren' } elseif ($u -lt $brakeM) { 'Konstant' } elseif ($u -lt $brakeM+$rampM) { 'Bremsen' } else { 'Pause' }
                                    $feedCheck=$dirM*$peakM*[Math]::Max(0,[Math]::Min($rampM,[Math]::Min($u,$brakeM+$rampM-$u)))/$rampM
                                }
                            }
                            if ([Math]::Abs($feed-$feedCheck) -gt 1 -or ($feed+$balance+$tip) -ne [int]$f[10]) {
                                throw "V3.53: Geschwindigkeitsanteile bei $ms ms unplausibel."
                            }
                            # V3.59: Das Sollprofil bleibt bei FF=0 erhalten.
                            # Ist und Soll sind IC-Geschwindigkeiten ohne Kippweg.
                            $pitchCheck=$expectedPitch
                            if ($inner) {
                                $acc=1000*($v-$previousProfile)/$dt
                                $previousProfile=$v
                                $tiltFF=$acc/9810*180/[Math]::PI
                                $pitchCheck=[Math]::Max(-500.0,[Math]::Min(500.0,($expectedPitch+1000*$tiltFF)))
                                $baseV=[Math]::Max(-25.0,[Math]::Min(25.0,($v+$pathTrim)))
                                # V3.61: Nur negative Basis drosseln. Die
                                # PD-Reserve bleibt unabhaengig vom Fahranteil.
                                $baseRaw=$baseV
                                if ($catch87) { $baseV=0.0 } elseif ($baseV -lt 0) { $baseV*=$share }
                                if ($mode88 -eq 3) { $baseV+=$trim88 }
                                $pitchCheck*=$share
                                $tiltFF*=$share
                                $errRad=$wheelSet-$wheelIn
                                $rawPD=([double]$kp*([int]$f[2]-[int]$f[21])/1000+[double]$kd*$effective/100)*[Math]::PI/180/12
                                $clipPD=[Math]::Max(-$pdMax,[Math]::Min($pdMax,$rawPD))
                                if ([Math]::Abs($wheelIn) -gt 60 -or [Math]::Abs($pitchV) -gt $pdMax -or
                                    [Math]::Abs($clipPD-$pitchV) -gt 0.07 -or
                                    [Math]::Abs($wheelSet-$pitchV-$baseV) -gt 0.036 -or
                                    [Math]::Abs($speedA-12*$errRad) -gt 0.18 -or
                                    [Math]::Abs($feedA-$acc*$share*$ffPercent/100) -gt 0.09 -or
                                    [Math]::Abs([int]$f[9]-$feedA-$speedA) -gt 0.62) {
                                    throw "Radkreis oder Vorsteuerung bei $ms ms unplausibel."
                                }
                                $innerCols=@(1,$wheelIn.ToString('F2',$de),$wheelSet.ToString('F2',$de),
                                    $errRad.ToString('F2',$de),$pitchV.ToString('F2',$de),$speedA.ToString('F1',$de),
                                    $feedA.ToString('F1',$de),$tiltFF.ToString('F4',$de),$baseV.ToString('F3',$de),[int]([Math]::Abs($rawPD) -gt $pdMax))
                                if ($v361) {
                                    if ($v362) { $innerCols+=@($tipRamp,($tipPeak/1000.0).ToString('F3',$de),$tipDelta) }
                                    $innerCols+=@(($share*100).ToString('F1',$de),$baseRaw.ToString('F3',$de),
                                        ($baseV-$baseRaw).ToString('F3',$de),($pdMax-[Math]::Abs($pitchV)).ToString('F2',$de),
                                        ($gyroTilt/100).ToString('F2',$de),($gyroAxis/100).ToString('F2',$de))
                                }
                            }
                            if ($mechWheel -and !$level) {
                                # V3.75: Gleiches interpoliertes Radpaar und reales dt wie in LearnAxleSpeed.
                                $wheelIn=[Math]::Max(-60.0,[Math]::Min(60.0,1000*($rimM[$i]-$rimM[$short])/$ts))
                                $baseV=$feedCheck/100.0
                                $feedA=1000*($baseV-$prevProfileM)/$dt
                                $prevProfileM=$baseV
                                $rawPD=if ($pdLog) { $vpLog+$vdLog } else { ([double]$kp*[int]$f[2]/1000+[double]$kd*$effective/100)*[Math]::PI/180/12 }
                                $pitchV=[Math]::Max(-35.0,[Math]::Min(35.0,$rawPD))
                                $wheelSet=$baseV+$pitchV+$trimM
                                $errRad=$wheelSet-$wheelIn
                                $speedA=12*$errRad
                                $innerCols[0]=1
                                $vals=@($wheelIn,$wheelSet,$errRad,$pitchV,$speedA,$feedA,0.0,$baseV)
                                for ($m=0;$m -lt $vals.Count;$m++) { $innerCols[$m+1]=$vals[$m].ToString('F3',$de) }
                                $innerCols[9]=[int]([Math]::Abs($rawPD) -gt 35)
                                $tiltV=55*$lp*[Math]::PI/18000
                                $innerCols[13]=100
                                $innerCols[14]=$baseV.ToString('F3',$de)
                                $innerCols[15]='0'
                                $innerCols[16]=(35-[Math]::Abs($pitchV)).ToString('F3',$de)
                                $innerCols[17]=$tiltV.ToString('F3',$de)
                                $innerCols[18]=($wheelIn+$tiltV).ToString('F3',$de)
                            }
                            # Trapezintegration ab Freigabe. VBalance enthaelt
                            # auch die Rueckwirkung der Stellgrenzen.
                            if (($mechOn -and !$level) -or ($active -and $elapsed -gt 0) -or ($tipping -and $ms -gt $tipMs)) {
                                # V3.54: Genaue Winkel statt gerundeter P/D-Beschleunigung.
                                # Anfangstempo, Rundung und Begrenzungen bleiben im Rest.
                                if ($v354) {
                                    $h=$dt/1000.0
                                    $dvP=[double]$kp*([int]$f[2]-[int]$f[21])*[Math]::PI/180000*$h
                                    $dvD=[double]$kd*$effective*[Math]::PI/18000*$h*($dPct/100.0)
                                    # PD-Saettigung proportional auf P und D verteilen.
                                    if (($inner -or $mechWheel) -and [Math]::Abs($rawPD) -gt $pdMax) {
                                        $dvP*=$pdMax/[Math]::Abs($rawPD); $dvD*=$pdMax/[Math]::Abs($rawPD)
                                    }
                                    if ($mechWheel) {
                                        # Sollanteile am Radtempo, keine zweite Integration.
                                        $pathP+=$dvP/12; $pathD+=$dvD/12
                                    } else {
                                        $pathP+=($speedP+0.5*$dvP)*$h
                                        $pathD+=($speedD+0.5*$dvD)*$h
                                    }
                                    if ($v355) {
                                        $kvPath+=($kvSpeed+0.5*$aKv*$h)*$h
                                        $kvSpeed+=$aKv*$h
                                    }
                                    $speedP+=$dvP; $speedD+=$dvD
                                    $tipPath+=($prevTip+$tip)*$dt/200000.0
                                }
                                $ffPath+=($prevFeed+$feed)*$dt/200000.0
                                $balPath+=($prevBalance+$balance)*$dt/200000.0
                            }
                            $prevFeed=$feed; $prevBalance=$balance; $prevTip=$tip
                            $ffValues=@($(if ($mech75 -and !$mechWheel) { 0 } else { $ffPercent }),$ffPhase,($feed/100).ToString('F2',$de),($balance/100).ToString('F2',$de),
                                ([int]$f[10]/100).ToString('F2',$de),$ffPath.ToString('F3',$de),$balPath.ToString('F3',$de),
                                ($ffPath+$balPath+$tipPath).ToString('F3',$de))
                            if ($v354) {
                                $ffValues+=@(($tip/100).ToString('F2',$de),$tipPath.ToString('F3',$de),
                                    $pathP.ToString('F3',$de),$pathD.ToString('F3',$de),($balPath-$pathP-$pathD-$kvPath).ToString('F3',$de))
                            }
                            if ($f.Length -eq 30) { $f=$f[0..21]+$f[24..29] } else { $f=$f[0..21] }
                        }
                        elseif ($t -lt 1) { $x=-5*$t*$t; $v=-10*$t }
                        elseif ($t -lt 2.5) { $x=5-10*$t; $v=-10 }
                        elseif ($t -lt 3.5) { $x=-25+5*(3.5-$t)*(3.5-$t); $v=-10*(3.5-$t) }
                        else { $x=-25; $v=0 }
                        if (!$v359) { $pitchCheck=$expectedPitch }
                        $xs=[int]$f[20]; $phi=[int]$f[21]
                        $phiLimit=500
                        if ($v368) {
                            $phiLimit=10500
                            if ($tipState -eq 3) { $pitchCheck=$tipDelta }
                            if ($inner -and !$rise) {
                                $pitchCheck=$(if ($v387) {-6000} else {$tipDelta})+[Math]::Min(0.0,[Math]::Max(-500.0,($expectedPitch+1000*$acc/9810*180/[Math]::PI)))
                            } elseif ($inner) {
                                if ($elapsed -ge $profileEnd) { $pitchCheck=0.0 }
                                $stepPhi=18.0*$dt
                                $pitchCheck=$lastPitchCmd+[Math]::Max(-$stepPhi,[Math]::Min($stepPhi,($pitchCheck-$lastPitchCmd)))
                            }
                            $lastPitchCmd=$phi
                        }
                        if ([Math]::Abs($ref-100*$v) -gt 1 -or [Math]::Abs($xs-100*$x) -gt 1 -or
                            [Math]::Abs($phi) -gt $phiLimit -or [Math]::Abs($phi-$pitchCheck) -gt 1.1) {
                            throw "Rueck25: Profil oder Sollpitch unplausibel bei $ms ms."
                        }
                        $out25=@($duration,($xs/100).ToString('F2',$de),($phi/1000).ToString('F3',$de))
                        $xi=$xe=$vr=$vf=$ve=$tofAxis=''
                        if ($f.Length -eq 28) {
                            # TOF horizontal gegen die Radachse projizieren (Rev. 1.1).
                            if ([int]$f[22] -gt 0) {
                                $p=[int]$f[2]*[Math]::PI/180000
                                $tofAxis=(80*[Math]::Cos($p)+60*[Math]::Sin($p)+[int]$f[22]*[Math]::Cos($p+19*[Math]::PI/180)).ToString('F3',$de)
                            }
                            if ([int]$f[25] -ne -32768) {
                                $actual=[int]$f[25]; $command=[int]$f[26]; $errorV=[int]$f[27]
                                if ($null -eq $origin) { $origin=[int]$f[24] }
                                $demand=[Math]::Max(-$maxCommand,[Math]::Min($maxCommand,($ref+$xs-$actual)))
                                if ($tipping) { $demand=0 }
                                if ((!$active -and !$tipping) -or [Math]::Abs([int]$f[24]-$origin-$actual) -gt 1 -or
                                    [Math]::Abs($command-$demand) -gt 2) { throw "Rueck25: Wegregler bei $ms ms." }
                                if ($inner) { $pathTrim=($xs-$actual)/100.0 }
                                $expectedPitch=[Math]::Max(-500.0,[Math]::Min(500.0,0.5*$errorV))
                                $xi=($actual/100).ToString('F2',$de); $xe=(($xs-$actual)/100).ToString('F2',$de)
                                $vr=($command/100).ToString('F2',$de); $ve=($errorV/100).ToString('F2',$de)
                                $vf=(($command-$errorV)/100).ToString('F2',$de)
                                if ($tipping) { $vr=$ve=$vf=''; $expectedPitch=0.0 }
                            }
                            $f=$f[0..19]+$f[22..24]
                        } else { $f=$f[0..19] }
                        $out25+=@($xi,$xe,$vr,$vf,$ve,$tofAxis)
                        if ($v353) { $out25+=$ffValues }
                        if ($v355) {
                            $out25+=@($kv.ToString('F1',$de),$gyroAngle.ToString('F3',$de),$accAngle.ToString('F2',$de),
                                $wheelPath,$tiltPath,$usedV.ToString('F2',$de),$aKv.ToString('F3',$de),$kvPath.ToString('F3',$de))
                            if ($v356) { $out25+=@($notchPct,($notch/100).ToString('F2',$de),($effective/100).ToString('F2',$de)) }
                            if ($v357) { $out25+=$speedCols }
                            if ($v359) { $out25+=$innerCols }
                            if ($v364) {
                                $fullD=[double]$kd*$effective*[Math]::PI/18000
                                $radTip=$targetTip=''
                                if ($tipMs -and $ms -ge $tipMs -and $wheelPath) {
                                    $rimNow=[double]::Parse($wheelPath,$de)
                                    if ($ms -eq $tipMs) { $rimStart=$rimNow }
                                    $radTip=($rimNow-$rimStart).ToString('F3',$de)
                                }
                                if ($tipOn) { $targetTip=($tipDelta/1000).ToString('F3',$de) }
                                $out25+=@(@('Aus','Impuls','Impuls reduziert','Abfangen')[$tipState],$dPct,
                                    $fullD.ToString('F3',$de),($fullD*(1-$dPct/100.0)).ToString('F3',$de),
                                    $notchHz.ToString('F3',$de),$targetTip,$radTip)
                            }
                        }
                    } else {
                        $part=if (!$profileMs -or $elapsed -lt 0) { 'Stand' }
                              elseif ($elapsed -lt 2000) { 'Rueck' }
                              elseif ($elapsed -lt 4000) { 'Vor' }
                              else { 'Nachlauf' }
                        if ([Math]::Abs($ref) -gt 500 -or ($part -eq 'Stand' -and $ref) -or
                            ($part -eq 'Nachlauf' -and $elapsed -gt 4021 -and $ref) -or
                            ($part -eq 'Rueck' -and $ref -gt 0) -or
                            ($part -eq 'Vor' -and $elapsed -gt 2021 -and $ref -lt 0)) {
                            throw "Fahrprofil unplausibel bei $ms ms."
                        }
                    }
                    $extra+=@($profile,$part,($ref/100).ToString('F2',$de),$f[18])
                    if ($v350) {
                        $extra+=@($f[19],$hyst)
                        if ($extended25) { $extra+=$out25 }
                        if ($v368) { $extra+=$proofCols }
                        if ($f.Length -eq 23) { $f=$f[0..16]+$f[20..22] }
                        else { $f=$f[0..16] }
                    }
                    elseif ($f.Length -eq 22) { $f=$f[0..16]+$f[19..21] }
                    else { $f=$f[0..16] }
                }
                if ($f.Length -eq 20) { $f=$f[0..15]+$f[17..19] }
                else { $f=$f[0..15] }
            }
            if ($f.Length -eq 19) { $f=$f[0..12]+$f[16..18] }
            else { $f=$f[0..12] }
        }
        if ($f.Length -eq 16) {
            if ([int]$f[13]) { $tof=$f[13] }
            $axle=([int]$f[14]/10).ToString('F1',$de)
            $path=([int]$f[15]/100).ToString('F2',$de)
        }
        if ($model) {
            if ($firmware -ne 'V3.45') { $extra+=$firmware }
            $extra+=$currentCols
            if ($v377) { $extra+=@($vehicle,$pairName,$bias77,$sigma77,$mount77) }
            if ($v378 -and $pairName) {
                $block=$gateText=$dl=$dr=''
                if ($gateCode -lt -1 -or $gateCode -gt 2047) { throw 'Startmaske ungueltig.' }
                if ($gateCode -ge 0) {
                    $block=$gateCode
                    $gateText=if (!$gateCode) { 'frei' } else {
                        @(for ($bit=0;$bit -lt 11;$bit++) {
                            if ($gateCode -band (1 -shl $bit)) { $gateNames[$bit] }
                        }) -join ','
                    }
                }
                if ($mechanicsMs -and $ms -ge $mechanicsMs) {
                    if ($side -eq 'L') { $dl=(($pos-$baseL)*$step).ToString('F3',$de) }
                    else { $dr=(($pos-$baseR)*$step).ToString('F3',$de) }
                }
                $extra+=@($block,$gateText,$mechanicsMs,$dl,$dr)
                if ($v380 -and !$v383) { $extra+=$trimM.ToString("F2",$de) }
            }
        }
        if ($v383) { $extra+=$levelStep }
        if ($sync88) {
            if ($mode88 -eq 3 -and $hitsNow -ge 0 -and !$syncRows.ContainsKey($ms)) { throw "Treffer ohne SYNC." }
            $applied88=if ($mode88 -eq 3) { $trim88 } else { 0.0 }
            if ($trim88 -and (!$inner -or $rise -or !$share -or $elapsed -ge $ramp88+$hold88 -or $effective -lt 0)) { throw "Rotation ausserhalb Freigabe bei $ms ms." }
            $extra+=@($mode88,(-$distance88),$trim88.ToString('F2',$de),$applied88.ToString('F2',$de))
            if ($syncRows.ContainsKey($ms)) {
                $block88=$syncRows[$ms]
                if ($block88[0] -and !$tof) { throw 'SYNC ohne TOF-Messwert.' }
                if ($mode88 -eq 3 -and $hitsNow -ne $block88[3]) { throw 'Treffer widersprechen SYNC.' }
                $extra+=$block88
                $syncRows.Remove($ms)
            } else { $extra+=@('','','','') }
        }
        if ($pdLog) { $extra+=@($vpLog.ToString('F3',$de),$vdLog.ToString('F2',$de),$kdStart,$periodPair) }
        $csv.Add((@($ms,$dt,([int]$f[2]/1000).ToString('F3',$de),([int]$f[3]/100).ToString('F2',$de),
            $side,$pos,$goal,$lead,$rest,$wheelDt,$speed,$f[7],$f[8],$f[9],
            ([int]$f[10]/100).ToString('F2',$de),([int]$f[11]/100).ToString('F2',$de),
            $flags[0],$flags[1],$flags[2],$tof,$axle,$path)+$extra) -join ';')
    }
    if ($syncRows.Count) { throw 'SYNC ohne Messzeile.' }
    if ($v368 -and $translationMs -and !$proofSeen) { throw "Translationsnachweis fehlt." }
    if ($expected) {
        if ($variant) {
            $summary.Add("Variante $variant - Max |Delta v| $(($maxDv/100).ToString('F2',$de)) mm/s | Korrektur max $(($maxCorrection/100).ToString('F2',$de)) mm/s | Vorlauf roh max $(($maxRaw/100).ToString('F2',$de)) Schritte")
            if ($catchCount) {
                $summary.Add("Abfangen: $catchCount Takte | Pitch RMS $([Math]::Sqrt($catchSq/$catchCount).ToString('F3',$de)) Grad | Vorlauf begrenzt $catchHits")
            }
            if ($expected -gt $catchCount) {
                $summary.Add("Balance: $($expected-$catchCount) Takte | Pitch RMS $([Math]::Sqrt($balanceSq/($expected-$catchCount)).ToString('F3',$de)) Grad | Vorlauf begrenzt $($hits[2]-$catchHits)")
            } else { $summary.Add('Abfangen nicht abgeschlossen') }
        }
        $summary.Add("Max |a| $maxA mm/s2 | |v| $(($maxV/100).ToString('F2',$de)) mm/s | Vorlauf/Rest $maxLead/$maxRest Schritte")
        $summary.Add("Begrenzte Takte a/v/Pos $($hits -join '/') von $expected | Abweichungen von 7 ms $jitter")
    }
}

# V3.38: Betrag und Phase der Hann-gewichteten Grundschwingung.
# Die Zaehlerdifferenz ist ein Intervallmittel, zeitlich in dessen Mitte.
function Get-BaliComponent($samples,$field,$freq,$de) {
    $values=foreach ($row in $samples) { [double]::Parse($row.$field,$de) }
    $mean=($values | Measure-Object -Average).Average
    $a=$b=$sum=0.0
    for ($j=0;$j -lt $samples.Count;$j++) {
        $ms=[double]$samples[$j].ms
        if ($field -eq 'VRad_mm_s') { $ms-=[int]$samples[$j].Rad_dt_ms/2 }
        $angle=2*[Math]::PI*$freq*$ms/1000
        $w=1-[Math]::Cos(2*[Math]::PI*$j/($samples.Count-1))
        $a+=$w*($values[$j]-$mean)*[Math]::Cos($angle)
        $b+=$w*($values[$j]-$mean)*[Math]::Sin($angle)
        $sum+=$w
    }
    @{Amplitude=2*[Math]::Sqrt($a*$a+$b*$b)/$sum; Angle=[Math]::Atan2($b,$a)}
}

function Measure-BaliDelay($samples,$freq,$de) {
    # Positive Phase bedeutet Nachlauf. Nur bei ausreichender Anregung
    # schaetzen, keine Aussage ueber mechanischen Schlupf der Reifen.
    foreach ($side in 'Gyro','L','R') {
        if ($side -eq 'Gyro') {
            if (!$samples[0].PSObject.Properties['GyroZ_D_Grad_s']) { continue }
            $signal=$samples
            $source='GyroZ_korr_Grad_s'; $response='GyroZ_D_Grad_s'; $minAmp=0.1
        } else {
            $signal=@($samples | Where-Object { $_.Rad -eq $side -and $_.VRad_mm_s })
            $source='VIntegriert_mm_s'; $response='VRad_mm_s'; $minAmp=1
        }
        if ($signal.Count -lt 10) { continue }
        $inputWave=Get-BaliComponent $signal $source $freq $de
        $outputWave=Get-BaliComponent $signal $response $freq $de
        if ([Math]::Min($inputWave.Amplitude,$outputWave.Amplitude) -lt $minAmp) {
            "$side - Signal zu klein fuer Phasenvergleich"
            continue
        }
        $deg=($outputWave.Angle-$inputWave.Angle)*180/[Math]::PI
        $deg=($deg+540)%360-180
        $lag=$deg*1000/(360*$freq)
        "$side - Phasenverzug bei $($freq.ToString('F2',$de)) Hz: $($deg.ToString('F1',$de)) Grad / $($lag.ToString('F1',$de)) ms | Amplitudenverhaeltnis $(( $outputWave.Amplitude/$inputWave.Amplitude).ToString('F2',$de))"
    }
}

# V3.39: Fenster ab Motorfreigabe. Die Differenz zweier Radzaehler
# gehoert zum Endzeitpunkt. Vorwerte ueber Fenstergrenzen behalten.
# V3.43: Streuung und lineare Steigung der vier letzten Halbsekunden.
# Nur komplette 10/15-s-Laeufe gehen in die Langzeitmittel ein.
# V3.78: Die letzte Standphase separat beurteilen. Lineare Regression
# mit echten Zeitstempeln trennt langsame Aufrichtung und Restschwingung.
function Get-BaliStandEnd($data) {
    $de=[Globalization.CultureInfo]::GetCultureInfo('de-DE')
    $end=[int]$data[-1].ms
    $n=$st=$sx=$stt=$stx=$sxx=$limits=0.0
    $peak=0.0
    foreach ($r in $data) {
        $age=$end-[int]$r.ms
        if ($age -ge 3000) { continue }
        $t=-0.001*$age
        $x=[double]::Parse($r.Pitch_Grad,$de)
        $n++; $st+=$t; $sx+=$x; $stt+=$t*$t; $stx+=$t*$x; $sxx+=$x*$x
        $limits+=[int]$r.LimitV
        $peak=[Math]::Max($peak,[Math]::Abs($x))
        if ($n -eq 1) { $firstAge=$age }
    }
    if ($n -lt 3 -or $firstAge -lt 2979) { return }
    $cov=$stx-$st*$sx/$n
    $slope=$cov/($stt-$st*$st/$n)
    $var=$sxx/$n-($sx/$n)*($sx/$n)
    $sigma=[Math]::Sqrt([Math]::Max(0.0,$var-$slope*$cov/$n))
    # Die Geradenkorrektur darf eine anhaltende Drift nicht verdecken.
    $ok=$sigma -lt 0.5 -and [Math]::Abs($slope) -le 0.10 -and $peak -le 5 -and
        100*$limits/$n -lt 5 -and $data[-1].Ruhig -eq '1'
    @{Mean=$sx/$n; Raw=[Math]::Sqrt([Math]::Max(0.0,$var)); Sigma=$sigma; Slope=$slope; OK=$ok}
}

function Get-BaliTail($data) {
    $de=[Globalization.CultureInfo]::GetCultureInfo('de-DE')
    $end=[int]$data[-1].ms
    if ($end -lt 2000) { return }
    $bins=@(0,0,0,0); $sum=@(0.0,0.0,0.0,0.0); $sq=@(0.0,0.0,0.0,0.0)
    $n=$s=$ss=0.0
    foreach ($r in $data) {
        $age=$end-[int]$r.ms
        if ($age -ge 2000) { continue }
        $i=3-[int][Math]::Floor($age/500)
        $v=[double]::Parse($r.Pitch_Grad,$de)
        $bins[$i]++; $sum[$i]+=$v; $sq[$i]+=$v*$v
        $s+=$v; $ss+=$v*$v; $n++
    }
    $trend=0.0
    for ($i=0;$i -lt 4;$i++) {
        if (!$bins[$i]) { return }
        $sd=[Math]::Sqrt([Math]::Max(0.0,$sq[$i]/$bins[$i]-[Math]::Pow($sum[$i]/$bins[$i],2)))
        $trend+=($i*0.5-0.75)*$sd/1.25
    }
    @{Sigma=[Math]::Sqrt([Math]::Max(0.0,$ss/$n-[Math]::Pow($s/$n,2))); Trend=$trend; Mean=$s/$n}
}

# V3.46: Die letzten 1,5 s entsprechen dem Fenster der Pendelwache.
# Sigma ist ein Mass fuer die Amplitude. Bei konstantem Schwingungsverlauf
# gilt ln(Sigma) = Konstante + lambda*t. Anders als der lineare Trend
# in Grad/s ist lambda unabhaengig von der absoluten Winkelskala.
function Get-BaliAmplitudeGrowth($data,$de) {
    if (!$data.Count) { return }
    $end=[int]$data[-1].ms
    if ($end-[int]$data[0].ms -lt 1493) { return }
    $sum=@(0.0,0.0,0.0); $sq=@(0.0,0.0,0.0); $n=@(0,0,0)
    for ($j=$data.Count-1;$j -ge 0;$j--) {
        $age=$end-[int]$data[$j].ms
        if ($age -ge 1500) { break }
        $i=2-[int][Math]::Floor($age/500)
        $v=[double]::Parse($data[$j].Pitch_Grad,$de)
        $sum[$i]+=$v; $sq[$i]+=$v*$v; $n[$i]++
    }
    $log=@(0.0,0.0,0.0)
    for ($i=0;$i -lt 3;$i++) {
        # Keine Extrapolation aus lueckenhaften oder auf 1 mGrad
        # quantisierten, praktisch konstanten Fenstern.
        if ($n[$i] -lt 60) { return }
        $variance=$sq[$i]/$n[$i]-[Math]::Pow($sum[$i]/$n[$i],2)
        if ($variance -lt 0.000001) { return }
        $log[$i]=[Math]::Log([Math]::Sqrt($variance))
    }
    # Regressionsgerade durch die drei Fenstermitten (-0,5 / 0 / +0,5 s).
    $rate=($log[2]-$log[0])/1.0
    $avg=($log[0]+$log[1]+$log[2])/3
    $ss=0.0
    foreach ($y in $log) { $ss+=($y-$avg)*($y-$avg) }
    $r2=if ($ss -gt 1e-12) { [Math]::Min(1.0,0.5*$rate*$rate/$ss) } else { 0.0 }
    # R2 ist ein Plausibilitaetsfilter, kein Nachweis fuer Instabilitaet.
    $td=if ($rate -gt 0 -and $r2 -ge 0.8) { [Math]::Log(2)/$rate }
    # V3.47: Gleiche Qualitaetsgrenze fuer das Abklingen der Amplitude.
    $half=if ($rate -lt 0 -and $r2 -ge 0.8) { -[Math]::Log(2)/$rate }
    [pscustomobject]@{Rate=$rate; R2=$r2; DoubleTime=$td; HalfTime=$half}
}

# V3.47: Gemeinsames Zeitfenster fuer D/P, Pitchspitzen und Phase.
# Auch der letzte unvollstaendige Reglerabschnitt vor Abbruch geht ein.
function Get-BaliEndWindow($data,$de) {
    if (!$data.Count -or ([int]$data[-1].ms-[int]$data[0].ms) -lt 1493) { return }
    $start=[int]$data[-1].ms-1500
    $rows=@($data | Where-Object { [int]$_.ms -gt $start })
    if ($rows.Count -lt 180) { return }
    $p2=$d2=0.0
    $min=$max=[double]::Parse($rows[0].Pitch_Grad,$de)
    $minMs=$maxMs=$rows[0].ms
    foreach ($r in $rows) {
        $p2+=[Math]::Pow([double]$r.P_mm_s2,2)
        $d2+=[Math]::Pow([double]$r.D_mm_s2,2)
        $x=[double]::Parse($r.Pitch_Grad,$de)
        if ($x -lt $min) { $min=$x; $minMs=$r.ms }
        if ($x -gt $max) { $max=$x; $maxMs=$r.ms }
    }
    # Die Firmware liefert gerundete P/D-Werte. Bei P=0 keinen Quotienten bilden.
    $ratio=if ($p2 -gt 0) { [Math]::Sqrt($d2/$p2) }
    [pscustomobject]@{Rows=$rows; Min=$min; Max=$max; MinMs=$minMs; MaxMs=$maxMs
        P=[Math]::Sqrt($p2/$rows.Count); D=[Math]::Sqrt($d2/$rows.Count); DP=$ratio}
}

function Measure-BaliEndWindow($data,$de) {
    $w=Get-BaliEndWindow $data $de
    if (!$w) { return 'Endfenster: zu kurz oder zu wenige Messwerte' }
    $ratio=if ($null -ne $w.DP) { $w.DP.ToString('F2',$de) } else { 'n/a' }
    "Letzte 1,5 s: RMS P/D $($w.P.ToString('F2',$de))/$($w.D.ToString('F2',$de)) mm/s2 | D/P $ratio"
    "Pitch min/max $($w.Min.ToString('F3',$de)) Grad bei $($w.MinMs) ms / $($w.Max.ToString('F3',$de)) Grad bei $($w.MaxMs) ms | Spitze-Spitze $(($w.Max-$w.Min).ToString('F3',$de)) Grad"
    # Gleiche Hann-Auswertung wie im Gesamtlauf. Bei kleinen Signalen
    # greifen zusaetzlich die Amplitudenschwellen in Measure-BaliDelay.
    $freq=Measure-BaliPitch $w.Rows 0 -FrequencyOnly
    if (!$freq) { return 'Endfenster: Pitch zu klein fuer Phasenvergleich' }
    foreach ($line in (Measure-BaliDelay $w.Rows $freq $de)) { "Letzte 1,5 s | $line" }
}

# V3.52: Achse relativ zur Freigabe. Die TOF-Differenz ist nur bei
# ruhendem Objekt mit dem Radweg vergleichbar. Vier Proben mitteln.
function Get-BaliReverseResult($data,$de) {
    $pairs=@($data | Where-Object { $_.Istweg_mm -ne '' })
    if (!$pairs.Count) { return }
    $start=[int]$pairs[0].ms
    $baseline=@($data | Where-Object { $_.TOFAchse_mm -and [int]$_.ms -le $start } | Select-Object -Last 4)
    $rims=@{}; $rad=0.0; $ramp=$null
    foreach ($r in $data) {
        $side=$r.Rad
        if ([int]$r.ms -gt $start -and $rims.ContainsKey($side)) {
            $rad+=([int]$r.Pos_Schritte-$rims[$side])*345.575/6400
        }
        $rims[$side]=[int]$r.Pos_Schritte
        if (!$ramp -and $r.Fahrphase -eq 'Nachlauf' -and $r.Istweg_mm) { $ramp=$r }
    }
    $last=$pairs[-1]
    # V3.58: Gleiche Radpaare fuer Rad- und Achsweg. Einzelradwerte
    # nach dem letzten 49-ms-Paar gehoeren nicht in diese Wegbilanz.
    if ($pairs[0].Radweg_mm -and $last.Radweg_mm) {
        $rad=[double]::Parse($last.Radweg_mm,$de)-[double]::Parse($pairs[0].Radweg_mm,$de)
    }
    $tail=@($pairs | Where-Object { $_.TOFAchse_mm } | Select-Object -Last 4)
    $tof=$null
    if ($baseline.Count -eq 4 -and $tail.Count -eq 4 -and [int]$tail[0].ms -gt $start) {
        $tof=0.0
        for ($j=0;$j -lt 4;$j++) {
            $tof+=([double]::Parse($baseline[$j].TOFAchse_mm,$de)-[double]::Parse($tail[$j].TOFAchse_mm,$de))/4
        }
    }
    # V3.53: 100 % Kompensation bedeutet vollstaendige Aufhebung des
    # FF-Wegs. Bei FF=0 oder Abbruch vor dem Anfahren kein Quotient.
    $comp=$eff=$null
    if ($data[0].FF_Phase) {
        $ff=[double]::Parse($data[-1].WegFF_mm,$de)
        if ([Math]::Abs($ff) -gt 0.001) {
            # V3.54: Die Balance waehrend des Gegenimpulses kann
            # keine Kompensation der erst spaeter gestarteten FF sein.
            $bal=[double]::Parse($data[-1].WegBalance_mm,$de)
            if ($data[0].Firmware -in 'V3.54','V3.55','V3.56','V3.57','V3.58','V3.59','V3.60','V3.61','V3.62','V3.63','V3.64','V3.65','V3.66','V3.67','V3.68','V3.69','V3.70','V3.71','V3.72','V3.73','V3.74','V3.75','V3.76','V3.77','V3.78','V3.79','V3.80','V3.81','V3.82','V3.83','V3.84','V3.85','V3.86','V3.87','V3.88','V3.89','V3.90','V3.91','V3.92','V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') {
                $gate=$data | Where-Object { $_.FF_Phase -eq 'Einleitung' } | Select-Object -Last 1
                if ($gate) { $bal-=[double]::Parse($gate.WegBalance_mm,$de) }
            }
            $comp=-100*$bal/$ff
        }
        if ($data[-1].Ergebnis -eq 'Fahrtest beendet' -and [double]::Parse($last.Sollweg_mm,$de) -ne 0) {
            $eff=100*[double]::Parse($last.Istweg_mm,$de)/[double]::Parse($last.Sollweg_mm,$de)
        }
    }
    [pscustomobject]@{Kompensation=$comp; Wirkungsgrad=$eff; Rad=$rad; Achse=[double]::Parse($last.Istweg_mm,$de); TOF=$tof
        Soll=$last.Sollweg_mm; Fehler=[double]::Parse($last.Wegfehler_mm,$de)
        Rampe=if ($ramp) { $ramp.Istweg_mm } else { '-' }}
}

# V3.55: Keine Radwerte interpolieren. Fuer alle vier Signale dieselben
# 49-ms-Zeitpunkte im Stand verwenden und lineare Drift entfernen.
function Measure-BaliCoupling($data,$de) {
    $rows=@($data | Where-Object { $_.FF_Phase -eq 'Stand' -and $_.Radweg_mm -and [int]$_.ms -ge 500 })
    $n=$rows.Count
    if ($n -lt 30 -or ([int]$rows[-1].ms-[int]$rows[0].ms) -lt 1400) {
        'Kopplung: Standfenster zu kurz'
        return
    }
    $span=([int]$rows[-1].ms-[int]$rows[0].ms)/1000.0
    "Kopplung im Stand ab 500 ms | $n Radpaare | Kv $($rows[0].Kv_1_s) 1/s | Aufloesung ca. $((1/$span).ToString('F2',$de)) Hz"
    $fields='PitchGyro_Grad','PitchAcc_Grad','Radweg_mm','WegAchse_mm'
    $waves=@{}; $power=@{}; $peak=@{}
    $t=foreach ($r in $rows) { [double]$r.ms }
    $mt=($t | Measure-Object -Average).Average
    foreach ($key in $fields) {
        $x=foreach ($r in $rows) { [double]::Parse($r.$key,$de) }
        $mx=($x | Measure-Object -Average).Average
        $xx=$xy=$ss=0.0
        for ($j=0;$j -lt $n;$j++) {
            $u=$t[$j]-$mt; $xx+=$u*$u; $xy+=$u*($x[$j]-$mx)
        }
        $wave=for ($j=0;$j -lt $n;$j++) {
            $value=$x[$j]-$mx-($t[$j]-$mt)*$xy/$xx
            $ss+=$value*$value
            [pscustomobject]@{ms=$t[$j]; Pitch_Grad=$value.ToString('F7',$de); Value=$value}
        }
        $waves[$key]=$wave; $power[$key]=$ss
        $peak[$key]=Measure-BaliPitch $wave 0 -FrequencyOnly
        $label=if ($peak[$key]) { $peak[$key].ToString('F2',$de)+' Hz' } else { 'zu klein' }
        "$key | Maximum 1 bis <5 Hz $label | Sigma $([Math]::Sqrt($ss/$n).ToString('F4',$de))"
    }
    # Positive Phase bedeutet Nachlauf des zweiten Signals am Gyro-Peak.
    # Pearson-r beschreibt dagegen die gesamte detrendete Zeitreihe.
    $freq=$peak['PitchGyro_Grad']
    $component=@{}
    if ($freq) {
        foreach ($key in $fields) { $component[$key]=Get-BaliComponent $waves[$key] 'Pitch_Grad' $freq $de }
    }
    for ($i=0;$i -lt 3;$i++) {
        for ($k=$i+1;$k -lt 4;$k++) {
            $u=$fields[$i]; $v=$fields[$k]
            $cross=0.0; $corr=$phase='n/a'
            if ($power[$u] -gt 1e-8 -and $power[$v] -gt 1e-8) {
                for ($j=0;$j -lt $n;$j++) { $cross+=$waves[$u][$j].Value*$waves[$v][$j].Value }
                $corr=($cross/[Math]::Sqrt($power[$u]*$power[$v])).ToString('F3',$de)
            }
            if ($freq -and $component[$u].Amplitude -ge 0.01 -and $component[$v].Amplitude -ge 0.01) {
                $deg=($component[$v].Angle-$component[$u].Angle)*180/[Math]::PI
                $phase=((($deg+540)%360)-180).ToString('F1',$de)+' Grad'
            }
            "$u -> $v | r $corr | Phase am Gyro-Maximum $phase"
        }
    }
}

# V3.56: Vergleichbare Standphase vor Kippimpuls und Fahrt. Fuer
# Wachstum dieselben zehn 500-ms-Fenster wie in der Auswertung V3.55.
function Get-BaliNotchStats($data,$de) {
    $samples=@($data | Where-Object { $_.FF_Phase -eq 'Stand' -and [int]$_.ms -ge 500 })
    if ($samples.Count -lt 2) { return }
    $sq=@(0.0,0.0,0.0,0.0)
    $keys='GyroZ_korr_Grad_s','GyroZ_D_Grad_s','GyroZ_Notch_Grad_s','GyroZ_Eff_Grad_s'
    $bins=0..9 | ForEach-Object { [pscustomobject]@{N=0; Sum=0.0; Sq=0.0} }
    foreach ($r in $samples) {
        for ($j=0;$j -lt 4;$j++) {
            $value=[double]::Parse($r.($keys[$j]),$de)
            $sq[$j]+=$value*$value
        }
        if ([int]$r.ms -ge 1000 -and [int]$r.ms -lt 6000) {
            $bin=$bins[[int][Math]::Floor(([int]$r.ms-1000)/500)]
            $pitch=[double]::Parse($r.Pitch_Grad,$de)
            $bin.N++; $bin.Sum+=$pitch; $bin.Sq+=$pitch*$pitch
        }
    }
    $rms=foreach ($v in $sq) { [Math]::Sqrt($v/$samples.Count) }
    $reduction=if ($rms[1] -ge 0.01) { 100*(1-$rms[3]/$rms[1]) }
    $lambda=$quality=$null
    if ([int]$samples[-1].ms -ge 5993) {
        $logs=@(foreach ($bin in $bins) {
            if ($bin.N -lt 60) { continue }
            $variance=$bin.Sq/$bin.N-[Math]::Pow($bin.Sum/$bin.N,2)
            if ($variance -ge 1e-6) { 0.5*[Math]::Log($variance) }
        })
        if ($logs.Count -eq 10) {
            $mean=($logs | Measure-Object -Average).Average
            $xy=$yy=0.0
            for ($j=0;$j -lt 10;$j++) {
                $xy+=($j-4.5)*0.5*($logs[$j]-$mean)
                $yy+=[Math]::Pow($logs[$j]-$mean,2)
            }
            $lambda=$xy/20.625
            $quality=if ($yy -gt 1e-12) { $xy*$xy/(20.625*$yy) } else { 0.0 }
        }
    }
    [pscustomobject]@{Rows=$samples; RMS=$rms; Reduction=$reduction; Rate=$lambda; R2=$quality}
}

function Measure-BaliNotch($data,$de) {
    $stats=Get-BaliNotchStats $data $de
    if (!$stats) { 'Bandsperre: Standfenster zu kurz'; return }
    $rows=$stats.Rows
    $values=($stats.RMS | ForEach-Object { $_.ToString('F3',$de) }) -join ' / '
    $center=if ($data[0].Firmware -in 'V3.64','V3.65','V3.66','V3.67','V3.68','V3.69','V3.70','V3.71','V3.72','V3.73','V3.74','V3.75','V3.76','V3.77','V3.78','V3.79','V3.80','V3.81','V3.82','V3.83','V3.84','V3.85','V3.86','V3.87','V3.88','V3.89','V3.90','V3.91','V3.92','V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') { [double]::Parse($data[0].Sperre_Hz,$de) } else { 2.35 }
    "Bandsperre $($center.ToString('0.00#',$de)) Hz Q 3 | Mischung $($data[0].Sperre_pct) % | Stand ab 500 ms"
    "Gyro RMS [Grad/s] korrigiert / Tiefpass / Sperre / wirksam $values"
    if ($null -ne $stats.Reduction) { "RMS-Abnahme gegen Tiefpass $($stats.Reduction.ToString('F1',$de)) %" }
    if ($null -ne $stats.Rate) {
        "Pitchwachstum 1 bis 6 s $($stats.Rate.ToString('F3',$de)) 1/s | R2 $($stats.R2.ToString('F2',$de))"
    } else { 'Pitchwachstum 1 bis 6 s nicht auswertbar' }
    if ([int]$rows[-1].ms-[int]$rows[0].ms -lt 1400) { 'Frequenzgang: Standfenster zu kurz'; return }
    # Gemessene komplexe Verhaeltnisse am Eingang des Notch-Filters.
    # Positive Winkel bedeuten Nachlauf. Keine Phase nahe der Nullstelle.
    foreach ($hz in 1.6,2.0,2.15,$center,2.5,2.65,3.0) {
        $src=Get-BaliComponent $rows 'GyroZ_D_Grad_s' $hz $de
        if ($src.Amplitude -lt 0.1) { continue }
        $parts=foreach ($field in 'GyroZ_Notch_Grad_s','GyroZ_Eff_Grad_s') {
            $wave=Get-BaliComponent $rows $field $hz $de
            $gain=($wave.Amplitude/$src.Amplitude).ToString('F3',$de)
            $angle=if ($wave.Amplitude -ge 0.05) {
                (((($wave.Angle-$src.Angle)*180/[Math]::PI+540)%360)-180).ToString('F1',$de)+' Grad'
            } else { 'n/a' }
            "$gain / $angle"
        }
        "$($hz.ToString('F2',$de)) Hz | Sperre $($parts[0]) | wirksam $($parts[1]) | Betrag / Nachlauf"
    }
}

# V3.68: Nur Diagnose nach dem Motorstopp. Steigung der Differenz aus
# reinem Gyrointegral und Acc-Winkel gegen die echte MPU-Zeit. Keine
# Rueckschreibung. Ueberlappende Fenster sind keine unabhaengigen Tests.
function Measure-BaliBias68($rows,$de,$bias) {
    $stand=@($rows | Where-Object { [int]$_.ms -ge 500 -and $_.FF_Phase -eq 'Stand' -and $_.Phase -eq 'Balance' })
    $estimates=@()
    for ($i=0; $i -lt $stand.Count; $i+=70) {
        $n=$tSum=$tt=$diff=$td=$vv=$lastV=$lastT=0.0
        $ok=$true
        for ($j=$i; $j -lt $stand.Count; ++$j) {
            $r=$stand[$j]; $t=([int]$r.ms-[int]$stand[$i].ms)/1000.0
            $v=[double]::Parse($r.VBeobachter_mm_s,$de)
            $y=[double]::Parse($r.PitchGyro_Grad,$de)-[double]::Parse($r.PitchAcc_Grad,$de)
            if ([int]$r.Regler_dt_ms -gt 14 -or [Math]::Abs($v) -gt 5 -or
                [Math]::Abs([double]::Parse($r.GyroZ_korr_Grad_s,$de)) -gt 5 -or
                [int]$r.LimitA -or [int]$r.LimitV -or [int]$r.LimitPos) { $ok=$false; break }
            # Beschleunigung ueber etwa 100 ms statt verrauschter 7-ms-Differenzen.
            if ($t-$lastT -ge 0.098) {
                if ([Math]::Abs(($v-$lastV)/($t-$lastT)) -gt 25) { $ok=$false; break }
                $lastT=$t; $lastV=$v
            } elseif (!$n) { $lastV=$v }
            $n++; $tSum+=$t; $tt+=$t*$t; $td+=$t*$y; $diff+=$y; $vv+=$v*$v
            if ($t -ge 1.5) { break }
        }
        if ($ok -and $t -ge 1.5 -and $vv/$n -le 4) {
            $estimates+=($n*$td-$tSum*$diff)/($n*$tt-$tSum*$tSum)
        }
    }
    if (!$estimates.Count) { 'Gyro-Diagnose: kein geeignetes Standfenster ab 1,5 s'; return }
    $stats=$estimates | Measure-Object -Average -Minimum -Maximum
    $span=$stats.Maximum-$stats.Minimum
    $quality=if ($estimates.Count -ge 2 -and $span -le 0.15) { 'konsistent' } else { 'unsicher' }
    "Gyro-Diagnose $($estimates.Count) Fenster | Restbias $($stats.Average.ToString('F3',$de)) Grad/s | Spannweite $($span.ToString('F3',$de)) | Offset geschaetzt $((($bias/1000.0)+$stats.Average).ToString('F3',$de)) Grad/s | $quality, nicht uebernommen"
}

function Measure-BaliProfile($data,$de) {
    if ($data[0].Firmware -in 'V3.59','V3.60','V3.61','V3.62','V3.63','V3.64','V3.65','V3.66','V3.67','V3.68','V3.69','V3.70','V3.71','V3.72','V3.73','V3.74','V3.75','V3.76','V3.77','V3.78','V3.79','V3.80','V3.81','V3.82','V3.83','V3.84','V3.85','V3.86','V3.87','V3.88','V3.89','V3.90','V3.91','V3.92','V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') {
        foreach ($g in ($data | Where-Object { $_.Radkreis -eq '1' } | Group-Object FF_Phase)) {
            $sumGate=$sumAxis=$sumTilt=$off=0.0
            $sq=$sumRef=$sumWheel=$sumPD=$sat=0.0
            foreach ($r in $g.Group) {
                $sq+=[Math]::Pow([double]::Parse($r.VRadFehler_mm_s,$de),2)
                $sumRef+=[double]::Parse($r.VRadSoll_mm_s,$de)
                $sumWheel+=[double]::Parse($r.VRadIst_mm_s,$de)
                $sumPD+=[double]::Parse($r.VPD_mm_s,$de)
                $sat+=[int]$r.PD_begrenzt
                if ($r.Firmware -in 'V3.61','V3.62','V3.63','V3.64','V3.65','V3.66','V3.67','V3.68','V3.69','V3.70','V3.71','V3.72','V3.73','V3.74','V3.75','V3.76','V3.77','V3.78','V3.79','V3.80','V3.81','V3.82','V3.83','V3.84','V3.85','V3.86','V3.87','V3.88','V3.89','V3.90','V3.91','V3.92','V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') {
                    $gatePct=[double]::Parse($r.Fahranteil_pct,$de)
                    if ($gatePct -eq 0) { $off++ }
                    $sumGate+=$gatePct
                    $sumAxis+=[double]::Parse($r.VAchseGyro_mm_s,$de)
                    $sumTilt+=[double]::Parse($r.VKippGyro_mm_s,$de)
                }
            }
            $n=$g.Count
            if ($data[0].Firmware -in 'V3.61','V3.62','V3.63','V3.64','V3.65','V3.66','V3.67','V3.68','V3.69','V3.70','V3.71','V3.72','V3.73','V3.74','V3.75','V3.76','V3.77','V3.78','V3.79','V3.80','V3.81','V3.82','V3.83','V3.84','V3.85','V3.86','V3.87','V3.88','V3.89','V3.90','V3.91','V3.92','V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') {
                "$($g.Name) Fahranteil $(($sumGate/$n).ToString('F1',$de)) % | gesperrt $off/$n | Kipp/Achse Gyro $(($sumTilt/$n).ToString('F2',$de)) / $(($sumAxis/$n).ToString('F2',$de)) mm/s"
            }
            "$($g.Name) Radkreis | Mittel Soll/Ist/PD $(($sumRef/$n).ToString('F2',$de)) / $(($sumWheel/$n).ToString('F2',$de)) / $(($sumPD/$n).ToString('F2',$de)) mm/s | Fehler RMS $([Math]::Sqrt($sq/$n).ToString('F2',$de)) mm/s | PD begrenzt $sat/$n"
        }
    }
    if ($data[0].Firmware -in 'V3.57','V3.58','V3.59','V3.60','V3.61','V3.62','V3.63','V3.64','V3.65','V3.66','V3.67','V3.68','V3.69','V3.70','V3.71','V3.72','V3.73','V3.74','V3.75','V3.76','V3.77','V3.78','V3.79','V3.80','V3.81','V3.82','V3.83','V3.84','V3.85','V3.86','V3.87','V3.88','V3.89','V3.90','V3.91','V3.92','V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') {
        foreach ($group in ($data | Where-Object { $_.Verzug_ms } | Group-Object FF_Phase)) {
            $ss=$weightSum=$lagSum=0.0
            foreach ($r in $group.Group) {
                $ss+=[Math]::Pow([double]::Parse($r.VBeobachter_mm_s,$de),2)
                $weightSum+=[double]::Parse($r.AnteilKurz_pct,$de)
                $lagSum+=[double]::Parse($r.Verzug_ms,$de)
            }
            $n=$group.Count
            "$($group.Name) | Achse 7 ms RMS $([Math]::Sqrt($ss/$n).ToString('F2',$de)) mm/s | Anteil kurz $(($weightSum/$n).ToString('F1',$de)) % | mittleres Messalter $(($lagSum/$n).ToString('F1',$de)) ms"
        }
    }
    if ($data[0].Firmware -in 'V3.56','V3.57','V3.58','V3.59','V3.60','V3.61','V3.62','V3.63','V3.64','V3.65','V3.66','V3.67','V3.68','V3.69','V3.70','V3.71','V3.72','V3.73','V3.74','V3.75','V3.76','V3.77','V3.78','V3.79','V3.80','V3.81','V3.82','V3.83','V3.84','V3.85','V3.86','V3.87','V3.88','V3.89','V3.90','V3.91','V3.92','V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') { Measure-BaliNotch $data $de }
    if ($data[0].Firmware -in 'V3.55','V3.56','V3.57','V3.58','V3.59','V3.60','V3.61','V3.62','V3.63','V3.64','V3.65','V3.66','V3.67','V3.68','V3.69','V3.70','V3.71','V3.72','V3.73','V3.74','V3.75','V3.76','V3.77','V3.78','V3.79','V3.80','V3.81','V3.82','V3.83','V3.84','V3.85','V3.86','V3.87','V3.88','V3.89','V3.90','V3.91','V3.92','V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') { Measure-BaliCoupling $data $de }
    Measure-BaliEndWindow $data $de
    $fit=Get-BaliAmplitudeGrowth $data $de
    if ($fit) {
        $td=if ($null -ne $fit.DoubleTime) { $fit.DoubleTime.ToString('F3',$de)+' s' }
            elseif ($fit.Rate -le 0) { 'entfaellt (kein Wachstum)' }
            else { 'unsicher (R2 < 0,80)' }
        $half=if ($null -ne $fit.HalfTime) { $fit.HalfTime.ToString('F3',$de)+' s' }
              elseif ($fit.Rate -ge 0) { 'entfaellt (kein Abklingen)' }
              else { 'unsicher (R2 < 0,80)' }
        "Abklinghalbwertszeit $half"
        "Letzte 1,5 s: Wachstumsrate $($fit.Rate.ToString('F3',$de)) 1/s | R2 $($fit.R2.ToString('F2',$de)) | Amplitudenverdopplungszeit $td"
    } else { 'Wachstumsrate, Verdopplungszeit und Halbwertszeit: zu wenige Daten oder zu geringe Streuung' }
    $tail=Get-BaliTail $data
    if ($tail) {
        "Letzte 2 s: Mittel $($tail.Mean.ToString('F3',$de)) Grad | Sigma $($tail.Sigma.ToString('F3',$de)) Grad | Trend $($tail.Trend.ToString('F3',$de)) Grad/s"
    }
    # Je Rad nur zusammenhaengende ruhige Standintervalle zaehlen.
    $last=@{}; $abs=@{L=0.0;R=0.0}; $net=@{L=0.0;R=0.0}; $time=0
    $quietPrev=@{}; $prevV=0.0
    $parts=[ordered]@{}
    foreach ($r in $data) {
        $side=$r.Rad; $part=$r.Fahrphase
        $v=[double]::Parse($r.VSoll_mm_s,$de)
        $dx=($prevV+$v)*[int]$r.Regler_dt_ms/2000
        $prevV=$v
        if ($part -in 'Rueck','Vor') {
            if (!$parts.Contains($part)) {
                $parts[$part]=@{Soll=0.0;Rad=0.0;X=@();Tof=@();Dauer=0}
            }
            $q=$parts[$part]; $q.Soll+=$dx; $q.Dauer+=[int]$r.Regler_dt_ms
            if ($last.ContainsKey($side)) { $q.Rad+=([int]$r.Pos_Schritte-$last[$side])*345.575/6400 }
            if ($r.WegAchse_mm) { $q.X+=[double]::Parse($r.WegAchse_mm,$de) }
            if ($r.TOF_mm) { $q.Tof+=[int]$r.TOF_mm }
        }
        if ($r.Ruhig -eq '1' -and $part -in 'Stand','Nachlauf') {
            if ($quietPrev.ContainsKey($side)) {
                $d=([int]$r.Pos_Schritte-$quietPrev[$side])*345.575/3200
                $abs[$side]+=[Math]::Abs($d); $net[$side]+=$d
            }
            $quietPrev[$side]=[int]$r.Pos_Schritte
            $time+=[int]$r.Regler_dt_ms
        } else { $quietPrev=@{} }
        $last[$side]=[int]$r.Pos_Schritte
    }
    [string]::Format($de,'Ruhiger Stand inkl. Nachlauf {0} ms | Rad abs L/R {1:F2}/{2:F2} mm | netto {3:F2}/{4:F2} mm',[object[]]@($time,$abs.L,$abs.R,$net.L,$net.R))
    if ($data[0].Dauer_ms -and $data[0].Profil -eq 'Fahrt') {
        $rev=Get-BaliReverseResult $data $de
        if (!$rev) { 'Rueck25: Keine Fahrfreigabe mit Messwerten.'; return }
        $tof=if ($null -ne $rev.TOF) { $rev.TOF.ToString('F2',$de) } else { '-' }
        if ($data[0].FF_Phase) {
            $comp=if ($null -ne $rev.Kompensation) { $rev.Kompensation.ToString('F1',$de)+' %' } else { 'n/a' }
            $eff=if ($null -ne $rev.Wirkungsgrad) { $rev.Wirkungsgrad.ToString('F1',$de)+' %' } else { 'n/a' }
            if ($data[0].Firmware -in 'V3.59','V3.60','V3.61','V3.62','V3.63','V3.64','V3.65','V3.66','V3.67','V3.68','V3.69','V3.70','V3.71','V3.72','V3.73','V3.74','V3.75','V3.76','V3.77','V3.78','V3.79','V3.80','V3.81','V3.82','V3.83','V3.84','V3.85','V3.86','V3.87','V3.88','V3.89','V3.90','V3.91','V3.92','V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') {
                'Ab V3.59 | Balance/Kompensation = Gesamtabweichung von FF inklusive Radregelung und Starttempo. Kv nur vor Fahrfreigabe.'
            }
            "FF $($data[0].FF_Prozent) % | Kompensation $comp | Wegwirkungsgrad Achse $eff"
            # Phasenweise Wegdifferenzen aus den 7-ms-Integralen. Der
            # Achsweg aktualisiert sich nur bei einem frischen Radpaar.
            $lastFF=$lastBal=$lastAx=0.0
            $lastTip=$lastP=$lastD=0.0
            foreach ($phase in 'Einleitung','Anfahren','Konstant','Bremsen','Nachlauf') {
                $window=@($data | Where-Object { $_.FF_Phase -eq $phase })
                if (!$window.Count) { continue }
                $ff=[double]::Parse($window[-1].WegFF_mm,$de)
                $bal=[double]::Parse($window[-1].WegBalance_mm,$de)
                $pair=$window | Where-Object { $_.Istweg_mm } | Select-Object -Last 1
                $axDelta='-'
                if ($pair) {
                    $axNow=[double]::Parse($pair.Istweg_mm,$de)
                    $axDelta=($axNow-$lastAx).ToString('F2',$de)
                    $lastAx=$axNow
                }
                $detail=''
                $deltaTip=0.0
                if ($data[0].Firmware -in 'V3.54','V3.55','V3.56','V3.57','V3.58','V3.59','V3.60','V3.61','V3.62','V3.63','V3.64','V3.65','V3.66','V3.67','V3.68','V3.69','V3.70','V3.71','V3.72','V3.73','V3.74','V3.75','V3.76','V3.77','V3.78','V3.79','V3.80','V3.81','V3.82','V3.83','V3.84','V3.85','V3.86','V3.87','V3.88','V3.89','V3.90','V3.91','V3.92','V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') {
                    $end=$window[-1]
                    $pNow=[double]::Parse($end.WegP_mm,$de)
                    $dNow=[double]::Parse($end.WegD_mm,$de)
                    $tipNow=[double]::Parse($end.WegKipp_mm,$de)
                    $deltaTip=$tipNow-$lastTip
                    $detail=" / Kipp $($deltaTip.ToString('F3',$de)) / P $(($pNow-$lastP).ToString('F3',$de)) / D $(($dNow-$lastD).ToString('F3',$de))"
                    $lastP=$pNow; $lastD=$dNow; $lastTip=$tipNow
                }
                "$phase [mm] FF $(($ff-$lastFF).ToString('F2',$de)) / Balance $(($bal-$lastBal).ToString('F2',$de)) / Gesamt $(($ff+$bal+$deltaTip-$lastFF-$lastBal).ToString('F2',$de)) / Achse $axDelta$detail"
                $lastFF=$ff; $lastBal=$bal
            }
            if ($data[0].Firmware -in 'V3.54','V3.55','V3.56','V3.57','V3.58','V3.59','V3.60','V3.61','V3.62','V3.63','V3.64','V3.65','V3.66','V3.67','V3.68','V3.69','V3.70','V3.71','V3.72','V3.73','V3.74','V3.75','V3.76','V3.77','V3.78','V3.79','V3.80','V3.81','V3.82','V3.83','V3.84','V3.85','V3.86','V3.87','V3.88','V3.89','V3.90','V3.91','V3.92','V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') {
                $end=$data[-1]
                $pair=$data | Where-Object { $_.Istweg_mm } | Select-Object -Last 1
                $release=$data | Where-Object { $_.FF_Phase -eq 'Einleitung' } | Select-Object -Last 1
                # V3.63: Absolute Ruecklage und Aenderung zur Startlage getrennt
                # ausgeben, auch wenn der Impuls keine Fahrfreigabe ausloest.
                if ($release -and $end.Firmware -in 'V3.62','V3.63','V3.64','V3.65','V3.66','V3.67','V3.68','V3.69','V3.70','V3.71','V3.72','V3.73','V3.74','V3.75','V3.76','V3.77','V3.78','V3.79','V3.80','V3.81','V3.82','V3.83','V3.84','V3.85','V3.86','V3.87','V3.88','V3.89','V3.90','V3.91','V3.92','V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') {
                    $angles=@($data | Where-Object { $_.FF_Phase -eq 'Einleitung' } |
                        ForEach-Object { [double]::Parse($_.Pitch_Grad,$de) })
                    $low=($angles | Measure-Object -Minimum).Minimum
                    if ($end.Firmware -in 'V3.64','V3.65','V3.66','V3.67','V3.68','V3.69','V3.70','V3.71','V3.72','V3.73','V3.74','V3.75','V3.76','V3.77','V3.78','V3.79','V3.80','V3.81','V3.82','V3.83','V3.84','V3.85','V3.86','V3.87','V3.88','V3.89','V3.90','V3.91','V3.92','V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') {
                        $kick=@($data | Where-Object { $_.FF_Phase -eq 'Einleitung' })
                        $reduced=@($kick | Where-Object { [int]$_.D_pct -lt 100 })
                        $catch=$kick | Where-Object { $_.KippPhase -eq 'Abfangen' } | Select-Object -First 1
                        $peakRad=($kick | Where-Object { $_.RadAbImpuls_mm } | ForEach-Object { [double]::Parse($_.RadAbImpuls_mm,$de) } | Measure-Object -Maximum).Maximum
                        "Kippziel $($end.ImpulsZiel_mGrad) mGrad | Minimum $($low.ToString('F3',$de)) Grad | D reduziert $($reduced.Count) Takte | Rad max $peakRad mm | D-Weg $($release.WegD_mm) mm"
                        if ($end.Firmware -in 'V3.66','V3.67','V3.68','V3.69','V3.70','V3.71','V3.72','V3.73','V3.74','V3.75','V3.76','V3.77','V3.78','V3.79','V3.80','V3.81','V3.82','V3.83','V3.84','V3.85','V3.86','V3.87','V3.88','V3.89','V3.90','V3.91','V3.92','V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') {
                            $flat=@($kick | Where-Object { $_.VKipp_mm_s -and [Math]::Abs([double]::Parse($_.VKipp_mm_s,$de)-[double]::Parse($end.ImpulsSpitze_mm_s,$de)) -lt 0.005 })
                            $flatMs=($flat | Measure-Object -Property Regler_dt_ms -Sum).Sum
                            "Kippplateau erreicht in $($flat.Count) Takten (ca. $([int]$flatMs) ms)"
                        }
                        if ($catch) { "Abfangen ab $($catch.ms) ms | Pitch $($catch.Pitch_Grad) Grad | D $($catch.D_pct) %" }
                    } else {
                    "Kippimpuls Grad | Start $($angles[0].ToString('F3',$de)) | Minimum $($low.ToString('F3',$de)) | Delta $(($low-$angles[0]).ToString('F3',$de)) | geforderter Abfall $([int]$end.ImpulsDelta_mGrad) mGrad"
                    }
                }
                # V3.58: FF-Einstellung und tatsaechliche Aufschaltung unterscheiden.
                if ($end.FF_Phase -eq 'Einleitung') { 'Keine Fahrfreigabe. FF inaktiv, nur Kippimpuls und Balance.' }
                elseif ($release) {
                    $rampSamples=@($data | Where-Object { $_.FF_Phase -eq 'Anfahren' })
                    if ($rampSamples.Count) {
                        $lastRamp=$rampSamples[-1]
                        $reverseEnd=$rampSamples | Where-Object {
                            [double]::Parse($_.VFF_mm_s,$de) -lt 0 -and [double]::Parse($_.VGesamt_mm_s,$de) -ge 0
                        } | Select-Object -First 1
                        "Anfahren nach $([int]$lastRamp.ms-[int]$release.ms) ms | v FF / Balance / Gesamt $($lastRamp.VFF_mm_s) / $($lastRamp.VBalance_mm_s) / $($lastRamp.VGesamt_mm_s) mm/s"
                        if ($reverseEnd) { "Erster nichtnegativer Radbefehl trotz negativer FF bei $($reverseEnd.ms) ms" }
                    }
                    $pulse=@($data | Where-Object { $_.FF_Phase -eq 'Einleitung' })
                    $initial=[double]::Parse($pulse[0].Pitch_Grad,$de)
                    "Freigabe $($release.ms) ms nach $([int]$release.ms-[int]$pulse[0].ms) ms | Pitch $($release.Pitch_Grad) Grad | Gyro D $($release.GyroZ_D_Grad_s) Grad/s"
                    $drop=if ($end.Firmware -in 'V3.62','V3.63') { ([int]$end.ImpulsDelta_mGrad-1)/1000.0 }
                          elseif ($end.Firmware -eq 'V3.61') { 0.799 } else { 0.199 }
                    foreach ($sample in ($pulse | Select-Object -Last 2)) {
                        $angle=[double]::Parse($sample.Pitch_Grad,$de)
                        $badTip=if ($end.Firmware -in 'V3.87','V3.88','V3.89','V3.90','V3.91','V3.92','V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') { $angle -gt -6 } elseif ($end.Firmware -in 'V3.64','V3.65','V3.66','V3.67','V3.68','V3.69','V3.70','V3.71','V3.72','V3.73','V3.74','V3.75','V3.76','V3.77','V3.78','V3.79','V3.80','V3.81','V3.82','V3.83','V3.84','V3.85','V3.86','V3.87','V3.88','V3.89','V3.90','V3.91','V3.92','V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') { $angle -gt [int]$end.ImpulsZiel_mGrad/1000.0 -or $sample.KippPhase -ne 'Abfangen' }
                                else { $angle -gt -0.300 -or $angle-$initial -gt -$drop }
                        if ($badTip -or [double]::Parse($sample.GyroZ_D_Grad_s,$de) -gt -0.50) {
                            'WARNUNG Kippfreigabe in den letzten zwei MPU-Proben nicht nachvollziehbar'
                            break
                        }
                    }
                }
                "Letzter Regeltakt $($end.ms) ms | Pitch $($end.Pitch_Grad) Grad | letztes Radpaar $($pair.ms) ms | Soll/Ist $($pair.Sollweg_mm)/$($pair.Istweg_mm) mm"
                if ($end.Firmware -in 'V3.55','V3.56','V3.57','V3.58','V3.59','V3.60','V3.61','V3.62','V3.63','V3.64','V3.65','V3.66','V3.67','V3.68','V3.69','V3.70','V3.71','V3.72','V3.73','V3.74','V3.75','V3.76','V3.77','V3.78','V3.79','V3.80','V3.81','V3.82','V3.83','V3.84','V3.85','V3.86','V3.87','V3.88','V3.89','V3.90','V3.91','V3.92','V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') { "Weganteil Kv ab Kippstart $($end.WegKv_mm) mm" }
                "Kippimpuls $($end.WegKipp_mm) mm | Balance [mm] P $($end.WegP_mm) / D $($end.WegD_mm) / Rest $($end.WegRest_mm)"
            }
            "Weganteile [mm] FF $($data[-1].WegFF_mm) / Balance $($data[-1].WegBalance_mm) / Gesamt $($data[-1].WegGesamt_mm)"
        }
        $status=if ($data[-1].Ergebnis -eq 'Fahrtest beendet' -and [double]::Parse($last.Sollweg_mm,$de) -ne 0) { 'Ende' } else { 'Abbruch' }
        "Rueckfahrt | Achse nach Rampe $($rev.Rampe) mm | $status [mm] Soll $($rev.Soll) / Rad $($rev.Rad.ToString('F2',$de)) / Achse $($rev.Achse.ToString('F2',$de)) / TOF $tof"
        "Wegfehler Soll-Ist $($rev.Fehler.ToString('F2',$de)) mm | TOF mit Pitchkorrektur, festes Ziel erforderlich"
        return
    }
    foreach ($part in $parts.Keys) {
        $q=$parts[$part]
        $ax=if ($q.X.Count -gt 1) { ($q.X[-1]-$q.X[0]).ToString('F2',$de) } else { '-' }
        $tof=if ($q.Tof.Count -ge 8) {
            (($q.Tof[0..3] | Measure-Object -Average).Average-($q.Tof[-4..-1] | Measure-Object -Average).Average).ToString('F2',$de)
        } else { '-' }
        "$part $($q.Dauer) ms | Weg mm Soll $($q.Soll.ToString('F2',$de)) / Rad $($q.Rad.ToString('F2',$de)) / Achse $ax / TOF $tof"
    }
}

# V3.51: Pro Rad nur Vorzeichenwechsel nach einer Bewegung zaehlen.
# Ein zusammenhaengender Sperrvorgang kann mehrere Radtakte dauern
# und spaeter in eine freigegebene Umkehr muenden.
function Get-BaliTurns($data) {
    $first=$data[0]
    $h=if ($first.Hysterese) { [int]$first.Hysterese }
       elseif ($first.Firmware -eq 'V3.50') { 2 } else { 1 }
    $seconds=[Math]::Max(0.001,[int]$data[-1].ms/1000.0)
    $state=@{}
    foreach ($side in 'L','R') {
        $state[$side]=@{Goal=0; Pos=0; GDir=0; PDir=0; Goals=0; Positions=0; Held=0; Blocks=0; Active=$false}
    }
    foreach ($r in $data) {
        $w=$state[$r.Rad]
        $g=[Math]::Sign([int]$r.Ziel_Schritte-$w.Goal)
        $p=[Math]::Sign([int]$r.Pos_Schritte-$w.Pos)
        if ($g) {
            if ($g*$w.GDir -lt 0) { $w.Goals++ }
            $w.GDir=$g; $w.Goal=[int]$r.Ziel_Schritte
        }
        if ($p) {
            if ($p*$w.PDir -lt 0) { $w.Positions++ }
            $w.PDir=$p; $w.Pos=[int]$r.Pos_Schritte
        }
        if ($r.UmkehrGesperrt -eq '1') {
            if (!$w.Active) { $w.Blocks++ }
            $w.Held++; $w.Active=$true
        } else { $w.Active=$false }
    }
    [pscustomobject]@{
        H=$h; Wheels=$state; Seconds=$seconds
        Goals=($state.L.Goals+$state.R.Goals)/$seconds
        Positions=($state.L.Positions+$state.R.Positions)/$seconds
        Blocks=($state.L.Blocks+$state.R.Blocks)/$seconds
        Held=($state.L.Held+$state.R.Held)/$seconds
    }
}

function Get-BaliDuration($first) {
    if ($first.Dauer_ms) { return [int]$first.Dauer_ms }
    if ($first.Firmware -in 'V3.51','V3.52','V3.53','V3.54','V3.55','V3.56','V3.57','V3.58','V3.59','V3.60','V3.61','V3.62','V3.63','V3.64','V3.65','V3.66','V3.67','V3.68','V3.69','V3.70','V3.71','V3.72','V3.73','V3.74','V3.75','V3.76','V3.77','V3.78','V3.79','V3.80','V3.81','V3.82','V3.83','V3.84','V3.85','V3.86','V3.87','V3.88','V3.89','V3.90','V3.91','V3.92','V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05' -and $first.Profil -eq 'Stand') { return 15000 }
    return 10000
}

function Measure-BaliGrowth($rows,$de) {
    $end=[int]$rows[-1].ms
    $first=$rows[0]
    $long=$null -ne $first.PSObject.Properties['Profil']
    if ($long -and $first.Profil -in 'Mechanik','Kippgrenze') { return }
    if ($long) { Measure-BaliProfile $rows $de }
    if ($first.PSObject.Properties['Strom_erwartet']) {
        # Auch Offline-Auswertung und B1-Wiederholung nutzen dieselben Ereignisse.
        $holdPeak=if ($first.Firmware -in 'V3.50','V3.51','V3.52','V3.53','V3.54','V3.55','V3.56','V3.57','V3.58','V3.59','V3.60','V3.61','V3.62','V3.63','V3.64','V3.65','V3.66','V3.67','V3.68','V3.69','V3.70','V3.71','V3.72','V3.73','V3.74','V3.75','V3.76','V3.77','V3.78','V3.79','V3.80','V3.81','V3.82','V3.83','V3.84','V3.85','V3.86','V3.87','V3.88','V3.89','V3.90','V3.91','V3.92','V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') { 200 } else { 400 }
        if ($first.Motor_LR -like '*TMC222*') { "TMC222: erwartete Spitzenwerte IRun 800 / IHold $holdPeak mA, 323 ms Nachlauf. Keine Strommessung." }
        else { 'AMIS30624 ohne TMC-Strommodell.' }
        $turns=Get-BaliTurns $rows
        foreach ($wheel in 'L','R') {
            $w=$turns.Wheels[$wheel]
            "Rad $wheel | H=$($turns.H) | Umkehr Ziel/IC $($w.Goals)/$($w.Positions) | Sperrfolgen $($w.Blocks) | gesperrte Takte $($w.Held)"
            "Rad $wheel pro s | Ziel/IC $(($w.Goals/$turns.Seconds).ToString('F2',$de))/$(($w.Positions/$turns.Seconds).ToString('F2',$de)) | Sperrfolgen $(($w.Blocks/$turns.Seconds).ToString('F2',$de))"
        }
        "Beide Raeder pro s | Umkehr Ziel/IC $($turns.Goals.ToString('F2',$de))/$($turns.Positions.ToString('F2',$de)) | Sperrfolgen $($turns.Blocks.ToString('F2',$de)) | Sperrtakte $($turns.Held.ToString('F2',$de))"
        foreach ($wheel in 'L','R') {
            $samples=@($rows | Where-Object { $_.Rad -eq $wheel -and $_.Strom_erwartet -ne 'n/a' })
            if (!$samples.Count) { continue }
            $toHold=@($samples | Where-Object { $_.Wechsel_erwartet -like '*IRun>IHold*' }).Count
            $toRun=@($samples | Where-Object { $_.Wechsel_erwartet -like '*IHold>IRun*' }).Count
            $maxIdle=($samples | ForEach-Object { [int]$_.Stillstand_ms } | Measure-Object -Maximum).Maximum
            "Rad $wheel | IRun>IHold $toHold | IHold>IRun $toRun | max. Stillstand $maxIdle ms"
        }
    }
    if ($first.PSObject.Properties['Kp']) {
        "Regler Kp $($first.Kp) | Kd $($first.Kd) | Alpha $($first.Alpha)"
    }
    $prev=@{}
    $sigma=@()
    $sqB=$sumB=$vB=$nB=0.0
    $step=345.575/3200
    '500 ms: Sigma [Grad], RMS P/D [mm/s2], D/P, Limit a/v [%], Rad L/R absolut und netto [mm]'
    for ($start=0;$start -le $end;$start+=500) {
        $sum=$sq=$p2=$d2=$a=$v=$count=0.0
        $net=@{L=0;R=0}; $abs=@{L=0;R=0}
        foreach ($r in $rows) {
            if ([int]$r.ms -lt $start -or [int]$r.ms -ge $start+500) { continue }
            $x=[double]::Parse($r.Pitch_Grad,$de)
            $sum+=$x; $sq+=$x*$x; $count++
            $p2+=[Math]::Pow([double]$r.P_mm_s2,2)
            $d2+=[Math]::Pow([double]$r.D_mm_s2,2)
            $a+=[int]$r.LimitA; $v+=[int]$r.LimitV
            $s=$r.Rad
            if ($prev.ContainsKey($s)) {
                $dx=([int]$r.Pos_Schritte-$prev[$s])*$step
                $net[$s]+=$dx; $abs[$s]+=[Math]::Abs($dx)
            }
            $prev[$s]=[int]$r.Pos_Schritte
            if ($r.PSObject.Properties['Phase'] -and $r.Phase -eq 'Balance' -and
                (!$long -or $r.Fahrphase -in 'Stand','Nachlauf')) {
                $nB++; $sumB+=$x; $sqB+=$x*$x; $vB+=[int]$r.LimitV
            }
        }
        if (!$count -or $start+500 -gt $end+7) { continue }
        $sd=[Math]::Sqrt([Math]::Max(0.0,$sq/$count-[Math]::Pow($sum/$count,2)))
        # V3.41: Quotient der Effektivwerte vor der Beschleunigungsgrenze.
        $ratio=if ($p2 -gt 0) { [Math]::Sqrt($d2/$p2).ToString('F2',$de) } else { 'n/a' }
        $line='{0}-{1} ms | {2:F3} | {3:F0}/{4:F0} | {11} | {5:F1}/{6:F1} | abs {7:F1}/{8:F1} netto {9:F1}/{10:F1}'
        [string]::Format($de,$line,[object[]]@($start,($start+500),$sd,[Math]::Sqrt($p2/$count),[Math]::Sqrt($d2/$count),(100*$a/$count),(100*$v/$count),$abs.L,$abs.R,$net.L,$net.R,$ratio))
        if ($start) { $sigma+=$sd }
    }
    # Lineare Ausgleichsgerade durch die Vollfenster nach dem Anlauf.
    $n=$sigma.Count
    if ($n -ge 2) {
        $xy=$xx=0.0
        for ($i=0;$i -lt $n;$i++) {
            $t=0.5*($i-($n-1)/2)
            $xy+=$t*$sigma[$i]; $xx+=$t*$t
        }
        $rate=$xy/$xx
        "Wachstum Sigma ab 500 ms: $($rate.ToString('F3',$de)) Grad/s ($n Fenster)"
    }
    # Vergleich ueber genau eine Sekunde zwischen den Fenstermitten.
    if ($n -ge 3 -and $sigma[0] -ge 0.001) {
        $factor=$sigma[2]/$sigma[0]
        "Relatives Wachstum 0,5-1,0 zu 1,5-2,0 s: Faktor $($factor.ToString('F2',$de)) / $((100*($factor-1)).ToString('F1',$de)) %"
    } else { 'Relatives Wachstum: zu kurz oder Anfangsstreuung unter 0,001 Grad' }
    # 1,5 s Hann, 0,5 s Versatz. Auch bei fruehem Abbruch den Anlauf markieren.
    for ($i=0;$i+1500 -le $end+7;$i+=500) {
        $w=@($rows | Where-Object { [int]$_.ms -ge $i -and [int]$_.ms -lt $i+1500 })
        $peak=Measure-BaliPitch $w 0 -PeakOnly
        # V3.51: Derselbe Log-Sigma-Fit wie am Laufende, alle 500 ms.
        # Bei 7 ms koennen im Raster auch nur 214 Proben liegen.
        # Die vorangehende Probe fuer das volle 1500-ms-Fenster mitgeben.
        $last=[int]$w[-1].ms
        $slice=@($rows | Where-Object { [int]$_.ms -le $last -and [int]$_.ms -gt $last-1500 })
        $fit=Get-BaliAmplitudeGrowth $slice $de
        $growth=if ($fit) { "Lambda $($fit.Rate.ToString('F3',$de)) 1/s | R2 $($fit.R2.ToString('F2',$de))" }
                else { 'Lambda n/a' }
        "Pitch $i-$($i+1500) ms (Schaetzung): $peak | $growth"
    }
    if (!$first.PSObject.Properties['Phase']) { return }
    if (!$nB) { 'Keine Balancephase erreicht'; return }
    $sdB=[Math]::Sqrt([Math]::Max(0.0,$sqB/$nB-[Math]::Pow($sumB/$nB,2)))
    $pct=100*$vB/$nB
    if ($long) {
        if ($first.Profil -eq 'Stand' -and $first.Firmware -in 'V3.77','V3.78','V3.79','V3.80','V3.81','V3.82','V3.83','V3.84','V3.85','V3.86','V3.87','V3.88','V3.89','V3.90','V3.91','V3.92','V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') {
            $final=Get-BaliStandEnd $rows
            $status=if ($end -lt (Get-BaliDuration $first) -or $first.Ergebnis -ne 'Standtest beendet') { 'abgebrochen' }
                elseif ($final -and $final.OK) { 'Standziel erreicht' } else { 'Standziel verfehlt' }
            "Stand (Auswertung V3.78) | $status"
            if ($final) {
                "Letzte 3 s | Mittel $($final.Mean.ToString('F3',$de)) Grad | Sigma roh/bereinigt $($final.Raw.ToString('F3',$de))/$($final.Sigma.ToString('F3',$de)) Grad | Drift $($final.Slope.ToString('F3',$de)) Grad/s"
            }
            return
        }
        $tail=Get-BaliTail $rows
        $status=if ($end -lt (Get-BaliDuration $first) -or $first.Ergebnis -notin 'Standtest beendet','Fahrtest beendet') { 'abgebrochen' }
            elseif (!$tail -or $sdB -ge 0.5 -or $pct -ge 5 -or $tail.Sigma -ge 0.5 -or
                $tail.Trend -gt 0.05 -or $rows[-1].Ruhig -ne '1') { 'Standziel verfehlt' }
            else { 'Standziel erreicht' }
        "$($first.Profil): $status | Balance ohne Fahrt Sigma $($sdB.ToString('F3',$de)) Grad | Limit v $($pct.ToString('F1',$de)) %"
        return
    }
    # Nur eine Messbewertung. Abbrueche koennen kein bestandenes Ziel ergeben.
    $status=if ($first.PSObject.Properties['Ergebnis'] -and $first.Ergebnis -ne 'Standtest beendet') { 'abgebrochen' }
        elseif ($end -lt 4993 -or $rows.Count -lt 715) { 'unvollstaendig' }
        elseif ($n -lt 3) { 'zu wenige Fenster' }
        elseif ($sdB -ge 0.5 -or $pct -ge 5 -or $rate -gt 0.05) { 'Ziel verfehlt' }
        else { 'Messziele erreicht' }
    "Standtest: $status | Balance Sigma $($sdB.ToString('F3',$de)) Grad | Limit v $($pct.ToString('F1',$de)) %"
}

function Measure-BaliPitch($rows, $skip=500, [switch]$PeakOnly, [switch]$FrequencyOnly) {
    $de=[Globalization.CultureInfo]::GetCultureInfo('de-DE')
    if ($skip -and $rows.Count) { Measure-BaliGrowth $rows $de }
    $samples=@($rows | Where-Object { [int]$_.ms -ge $skip })
    $n=$samples.Count
    if ($n -lt 2) { return 'Pitch: zu kurze Reihe' }
    $span=([int]$samples[-1].ms-[int]$samples[0].ms)/1000
    $pitch=foreach ($r in $samples) { [double]::Parse($r.Pitch_Grad,$de) }
    $mean=($pitch | Measure-Object -Average).Average
    $sq=0.0
    $t=foreach ($r in $samples) { [int]$r.ms/1000 }
    for ($j=0;$j -lt $n;$j++) { $sq+=[Math]::Pow($pitch[$j]-$mean,2) }
    $label=if ($skip) { "Pitch ab $skip ms" } else { 'Pitch' }
    if (!$PeakOnly -and !$FrequencyOnly) {
    "$label Mittel $($mean.ToString('F3',$de)) | Sigma $([Math]::Sqrt($sq/$n).ToString('F3',$de)) Grad"
    if ($span -lt 1.4) { return 'Pitch-Spektrum: zu kurze Reihe (<1,4 s)' }
    if ($span -lt 2) { 'Kurzreihe <2 s: Frequenzen und Phasen nur grobe Schaetzwerte' }
    # Dichteres Frequenzraster im Tiefband, keine hoehere physikalische Aufloesung.
    "Aufloesung ca. $((1/$span).ToString('F2',$de)) Hz | Hochband 5 bis <60 Hz"
    }
    foreach ($band in 0,1) {
        $lo,$hi=if ($band) { 5,60 } else { 1,5 }
        $best=0.0; $freq=0
        $grid=if ($band) { $span } else { 20.0 }
        for ($k=[Math]::Ceiling($lo*$grid);$k -lt $hi*$grid;$k++) {
            $a=$b=$sum=0.0
            $omega=2*[Math]::PI*$k/$grid
            for ($j=0;$j -lt $n;$j++) {
                $w=1-[Math]::Cos(2*[Math]::PI*$j/($n-1))
                $v=$w*($pitch[$j]-$mean)
                $a+=$v*[Math]::Cos($omega*$t[$j]); $b+=$v*[Math]::Sin($omega*$t[$j])
                $sum+=$w
            }
            $amp=2*[Math]::Sqrt($a*$a+$b*$b)/$sum
            if ($amp -gt $best) { $best=$amp; $freq=$k/$grid }
        }
        # Frequenz numerisch weitergeben, keine lokalisierten Texte parsen.
        if ($FrequencyOnly) {
            if ($best -ge 0.001) { return $freq }
            return
        }
        if ($PeakOnly) {
            if ($best -lt 0.001) { return 'unter 0,001 Grad' }
            return "$($freq.ToString('F2',$de)) Hz / $($best.ToString('F3',$de)) Grad"
        }
        if ($best -lt 0.001) { "Pitch $lo bis <$hi Hz: unter 0,001 Grad" }
        else { "Pitch $lo bis <$hi Hz: $($freq.ToString('F2',$de)) Hz | Amplitude $($best.ToString('F3',$de)) Grad" }
        if (!$band -and $best -ge 0.001 -and $skip) { Measure-BaliDelay $samples $freq $de }
    }
}

# Eigener Geltungsbereich pro Messung, damit keine alten Summen, Felder
# oder Statuswerte in die naechste Datei gelangen.
# V3.71: passiver Handtest mit eigenem Ringpuffer. Zeit in ms ab Teststart.
# Keine Reglerstatistik fuer die motorlose Messung erzeugen.
function Save-BaliFall([bool]$extendedFall) {
    # V3.74: Format 31 dokumentiert Freigabe und Nachweis getrennt.
    $version=if ($extendedFall) { 'Bala-V3.7[4567] Kippgrenze manuell' } else { 'Bala-V3.7[123] Kippgrenze manuell' }
    $head=@(for ($i=0;$i -lt 5;$i++) { Read-BaliLine })
    if ($head[0] -cnotlike $version -or
        $head[1] -cnotlike 'Ergebnis: *' -or $head[3] -cnotlike 'Schwelle *' -or
        $head[4] -cnotlike 'Mechanik mGrad *' -or
        $head[2] -cnotmatch '^Start_mGrad (-?\d+) \| Beginn_ms (\d+) \| Pitch_mGrad (-?\d+) \| Delta_mGrad (-?\d+)$') {
        throw 'Kippdaten fehlen.'
    }
    $eventMs=[int]$Matches[2]; $angle=[int]$Matches[3]; $delta=[int]$Matches[4]
    if (($eventMs -gt 0) -ne ($head[1] -ceq 'Ergebnis: Fallbeginn')) { throw 'Fallstatus widerspruechlich.' }
    $columns='ms;Pitch_mGrad;Gyro_mGrad_s;Filter_mGrad_s;Alpha_mGrad_s2'
    $pattern='^(\d+);(-?\d+);(-?\d+);(-?\d+);(-?\d+)'
    $suffix=';Beginn'
    if ($extendedFall) {
        $head+=(Read-BaliLine)
        $head+=(Read-BaliLine)
        # Werte aus dem Firmwarekopf auch bei spaeteren Schwellenversuchen verwenden.
        if ($head[3] -cnotmatch '^Schwelle \d+ Grad/s2 \| Dauer (\d+) ms \| Zuwachs \d+ mGrad/s$') { throw 'Schwelle fehlt.' }
        $minDuration=[int]$Matches[1]
        if ($head[5] -cnotmatch '^Neigen .* \| Halten .* \| Speicher (\d+) ms \| Rueckblick (\d+) ms$') { throw 'Zeiten fehlen.' }
        $maxAge=[int]$Matches[1]; $lookback=[int]$Matches[2]
        if ($head[6] -cnotmatch '^Schwelle_ms (\d+) \| Bestaetigt_ms (\d+)$') { throw 'Freigabedaten fehlen.' }
        $trigger=[int]$Matches[1]; $confirmed=[int]$Matches[2]
        $columns+=';Richtung;Neigen_ms;Halten_ms;Quelle;Alter_ms;Pruefung_ms;Status'
        $pattern+=';(-1|0|1);(\d+);(\d+);([012]);(\d+);(\d+);([0-8])'
        $suffix+=';Freigabe;Phase;Schwelle;Bestaetigt'
        $sources='gesperrt','Neigen','Halten'
        $phases='Nullabgleich','Warten','Winkel fehlt','Beschleunigung fehlt','Pruefung','Fallbeginn','Winkelgrenze','Zeitgrenze','Freigabe abgelaufen'
        $armAt=$null; $expires=$checks=$maxCheck=$maxSlow=$maxRest=0
        $prev=0; $triggerSeen=$confirmationSeen=$false
    }
    $pattern+='$'
    $fall77=$head[0] -like 'Bala-V3.77 *'
    if ($fall77) {
        $metaFall=Read-BaliLine
        if ($metaFall -cnotmatch '^Fahrzeug (TMC222|AMIS30624) \| Bias (-?\d+) \| Rest (-?\d+) \| geprueft ([01]) \| Montage cGrad (-?\d+)$') { throw 'Kippabgleich fehlt.' }
        $car=$Matches[1]; $biasFall=[int]$Matches[2]; $residual=[int]$Matches[3]; $checked=[int]$Matches[4]
        $head+=$metaFall
        $suffix+=';Fahrzeug;Bias_mGrad_s;Rest_mGrad_s;Geprueft;GyroRoh_mGrad_s'
        if (!$checked) { $head+='Kein ruhiges Prueffenster vor dem Neigen.' }
        elseif ([Math]::Abs($residual) -gt 500 -or $head[1] -like '*Gyro: InitTest*') { $head+='Gyro-Offset abweichend. InitTest wiederholen.' }
        else { $head+="Gyro-Pruefung $car | Rest $($residual/1000.0) Grad/s" }
    }
    if ((Read-BaliLine) -cnotmatch '^CSV (\d+)$') { throw 'Kippdaten ohne Anzahl.' }
    $n=[int]$Matches[1]
    $header=Read-BaliLine
    if ($n -gt 1024 -or $header -cne $columns) { throw 'Kippformat ungueltig.' }
    $lines=[Collections.Generic.List[string]]::new()
    $lines.Add($header+$suffix)
    $first=$last=-1; $found=$false
    for ($i=0;$i -lt $n;$i++) {
        $raw=Read-BaliLine
        if ($raw -cnotmatch $pattern) { throw 'Kippzeile ungueltig.' }
        $t=[int]$Matches[1]
        if (!$i) { $first=$t }
        if ($t -le $last -or $t-$first -gt 5000) { throw 'Zeitfenster ungueltig.' }
        $last=$t
        $mark=[int]($eventMs -gt 0 -and $t -eq $eventMs)
        if ($mark) {
            if ($angle -ne [int]$Matches[2]) { throw 'Fallwinkel widerspruechlich.' }
            $found=$true; $alpha=[int]$Matches[5]/1000.0
        }
        $entry="$raw;$mark"
        if ($extendedFall) {
            $source=[int]$Matches[9]; $state=[int]$Matches[12]
            $maxSlow=[Math]::Max($maxSlow,[int]$Matches[7])
            $maxRest=[Math]::Max($maxRest,[int]$Matches[8])
            $maxCheck=[Math]::Max($maxCheck,[int]$Matches[11])
            if ($source -and $null -eq $armAt) { $armAt="$t ms ($($sources[$source]))" }
            if ($state -eq 8) { $expires++ }
            if ($state -eq 4 -and $prev -ne 4) { $checks++ }
            $prev=$state
            $cross=[int]($trigger -gt 0 -and $t -eq $trigger)
            $done=[int]($confirmed -gt 0 -and $t -eq $confirmed)
            if ($cross) { $triggerSeen=$true; $via=$sources[$source]; $triggerAlpha=[int]$Matches[5]/1000.0 }
            if ($done) { $confirmationSeen=$true }
            if (($source -and [int]$Matches[10] -gt $maxAge) -or ($state -eq 5) -ne [bool]$done -or (($state -in 2,3,4,5) -ne [bool]$source)) { throw 'Freigabestatus widerspruechlich.' }
            $entry+=";$($sources[$source]);$($phases[$state]);$cross;$done"
        }
        if ($fall77) { $entry+=";$car;$biasFall;$residual;$checked;$([int]$Matches[3]+$biasFall)" }
        $lines.Add($entry)
    }
    if ((Read-BaliLine) -cne "END BALi $n" -or ($eventMs -and !$found)) { throw 'Kipptest unvollstaendig.' }
    if ($extendedFall) {
        if (($found -and (!$triggerSeen -or !$confirmationSeen -or $eventMs -gt $trigger -or $confirmed -ne $last -or
            $confirmed-$trigger -lt $minDuration -or $trigger-$eventMs -gt $lookback)) -or (!$found -and ($trigger -or $confirmed))) { throw 'Fallzeiten unplausibel.' }
        if ($null -eq $armAt) { $armAt='keine' }
        $head+="Erste Freigabe im Fenster $armAt | abgelaufen $expires Mal"
        $head+="Max. Neigen/Halten $maxSlow/$maxRest ms | Pruefungen $checks | laengste $maxCheck ms"
        if ($found) {
            $side=if ($delta -lt 0) { 'hinten' } else { 'vorn' }
            $head+="Richtung $side | Freigabe durch $via | Schwelle bei $triggerAlpha Grad/s2 | Rueckrechnung $($trigger-$eventMs) ms"
        }
    }
    $head+="Fenster $($last-$first) ms | $n MPU-Werte"
    if ($found) {
        $head+=('Fallbeginn bei {0:F3} Grad | relativ {1:F3} Grad | Beschleunigung {2:F1} Grad/s2' -f ($angle/1000.0),($delta/1000.0),$alpha)
        $head+='Handkraft unbekannt. Nur bei langsamem Neigen ohne Stoss werten.'
    } else { $head+='Kein bestaetigter Fallbeginn.' }
    $folder=New-Item -ItemType Directory -Path $OutputDirectory -Force
    $base=Join-Path $folder.FullName ('LearnDist_'+(Get-Date -Format 'yyyyMMdd_HHmmss_fff')+'_Kippgrenze_Hand')
    if ($fall77) { $base=$base.Replace('_Kippgrenze_Hand',('_'+$car+'_Kippgrenze_Hand')) }
    [IO.File]::WriteAllLines("$base.csv",$lines.ToArray(),[Text.Encoding]::UTF8)
    [IO.File]::WriteAllLines("$base.txt",[string[]]$head,[Text.Encoding]::UTF8)
    $text=$head -join [Environment]::NewLine
    Show-BaliTest $text $base
    if (!$Compact) { Write-Host "Gespeichert: $base.txt und $base.csv" }
    if (!$NoClipboard) {
        try { Set-Clipboard -Value $text } catch { Write-Warning 'Zwischenablage nicht verfuegbar.' }
    }
}

function Save-BaliBlock($reader) {
try {
    do { $line = Read-BaliLine } until ($line -cmatch '^BEGIN BALi (?:[1-9]|1[0-9]|2[0-9]|3[012345])$')
    if ($line -ceq 'BEGIN BALi 35') {
        . (Join-Path $PSScriptRoot 'ReifenHyst.ps1')
        Save-BaliTire
        return
    }
    if ($line -ceq 'BEGIN BALi 34') {
        . (Join-Path $PSScriptRoot 'Pruefstand.ps1')
        Save-BaliBench
        return
    }
    if ($line -cin 'BEGIN BALi 32','BEGIN BALi 33') {
        . (Join-Path $PSScriptRoot 'Mechanik.ps1')
        Save-BaliSeries ($line -ceq 'BEGIN BALi 33')
        return
    }
    if ($line -cmatch '^BEGIN BALi 3[01]$') { Save-BaliFall ($line -ceq 'BEGIN BALi 31'); return }
    # Protokoll 1 (V3.6) bleibt fuer alte Geraete und Mitschnitte lesbar.
    $culture = [Globalization.CultureInfo]::GetCultureInfo('de-DE')
    # V3.28: Laengere Richtungstests erfordern 9 statt 8 s Nullpuffer.
    # V3.29: Eigene Phasennamen in beiden Zeitskalen und 11 s Puffer.
    # V3.30: Istposition des jeweils aktiven Rads auch im Nullabgleich.
    # V3.32: Bei schwacher Translation zuerst die begrenzte -8-mm/s-Probe.
    # V3.33: Geschwindigkeitsrampen bei 0 Grad Sollpitch.
    # V3.34: Sollgeschwindigkeit treibt nur den aeusseren PI.
    # V3.35: Kompaktes Drahtformat, gleiche Messspalten in der Auswertung.
    $longTest=$line -ceq 'BEGIN BALi 29'
    $gyroTest=$longTest -or $line -ceq 'BEGIN BALi 28'
    $abTest=$gyroTest -or $line -ceq 'BEGIN BALi 27'
    $accelTest=$abTest -or $line -ceq 'BEGIN BALi 26'
    $compact = $accelTest -or $line -ceq 'BEGIN BALi 25'
    $cascade = $compact -or $line -ceq 'BEGIN BALi 24'
    $rolling = $cascade -or $line -ceq 'BEGIN BALi 23'
    $staged = $rolling -or $line -ceq 'BEGIN BALi 22'
    $probeFeed = $staged -or $line -ceq 'BEGIN BALi 21'
    $wheelTest = $probeFeed -or $line -ceq 'BEGIN BALi 20'
    $phaseTest = $wheelTest -or $line -ceq 'BEGIN BALi 19'
    $longZero = $phaseTest -or $line -ceq 'BEGIN BALi 18'
    $zeroMs = if ($wheelTest) { 14600 } elseif ($phaseTest) { 11000 } elseif ($longZero) { 9000 } else { 8000 }
    $fastZero = $longZero -or $line -ceq 'BEGIN BALi 17'
    $reverseTest = $fastZero -or $line -ceq 'BEGIN BALi 16'
    $rampTest = $reverseTest -or $line -ceq 'BEGIN BALi 15'
    $zeroTest = $rampTest -or $line -ceq 'BEGIN BALi 14'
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
    if (!$Compact) { Write-Host 'Pruefe Lernprotokoll ...' }
    $summary = [Collections.Generic.List[string]]::new()
    $parameters = [Collections.Generic.List[string]]::new()
    $csv = [Collections.Generic.List[string]]::new()
    while (($line = Read-BaliLine) -cne 'PARAMETERS') {
        if ($summary.Count -ge 50 -or !$line) { throw 'Ungueltige Zusammenfassung.' }
        $summary.Add($line)
    }
    if ($summary.Count -lt 3 -or $summary[0] -notlike 'Bala-* LearnDistCtrl*' -or
        $summary[1] -notlike 'Ergebnis: *') { throw 'Fehlende Lern-Diagnose.' }
    # V3.77: Fahrzeug und beide Treiber pruefen, auch bei motorlosem InitTest.
    # V3.87: Fangwinkel und fruehere Fahrfreigabe getrennt pruefen.
    $v387=($summary[0] -like 'Bala-V3.8[789] *' -or ($summary[0] -like 'Bala-V3.9[0123456789] *' -or ($summary[0] -like 'Bala-V3.100 *' -or $summary[0] -like 'Bala-V4.0[12345] *')))
    # V3.88: Altprotokolle behalten die 25-mm-Referenz.
    # Ab V3.95 gilt die gemeinsame Versionskennung auch fuer den Referenzregler.
    $v395=($summary[0] -like 'Bala-V3.9[56789] *' -or ($summary[0] -like 'Bala-V3.100 *' -or $summary[0] -like 'Bala-V4.0[12345] *'))
    $mode88=0; $distance88=25; $ramp88=500; $hold88=500
    $drive88=($summary[0] -like 'Bala-V3.8[89] *' -or ($summary[0] -like 'Bala-V3.9[0123456789] *' -or ($summary[0] -like 'Bala-V3.100 *' -or $summary[0] -like 'Bala-V4.0[12345] *'))) -and ($summary -like 'Profil Fahrt *')
    if ($drive88) {
        $cfg=if ($v395) { ,@($summary -like 'Fahrprofil Modus *') } else { ,@($summary -like 'V388 Modus *') }
        if ($cfg.Count -ne 1 -or $cfg[0] -cnotmatch '^(?:V388|Fahrprofil) Modus ([0123]) Weg (5|10|25) Rampe (\d+) Plateau (\d+)$') { throw 'V3.88 Fahrprofil fehlt.' }
        $mode88=[int]$Matches[1]; $distance88=[int]$Matches[2]; $ramp88=[int]$Matches[3]; $hold88=[int]$Matches[4]
        # Eine Firmware fuer alle Strecken. Modus 3 bleibt die Drahtkennung.
        if ($summary[0] -like 'Bala-V4.0[345] *' -and $mode88 -ne 3) { throw 'Fahrprofil V4.03 erfordert Modus 3.' }
        # V3.89: Die Flaeche des Trapezes bleibt trotz laengerer Fahrt 25 mm.
        $long25=if ($v395 -and $mode88 -eq 0) { '25/500/500' } elseif ($mode88 -eq 3 -and ($summary[0] -like 'Bala-V3.9[23456789] *' -or ($summary[0] -like 'Bala-V3.100 *' -or $summary[0] -like 'Bala-V4.0[12345] *'))) { '25/160/3000' } elseif ($summary[0] -like 'Bala-V3.89 *' -or ($summary[0] -like 'Bala-V3.9[0123456789] *' -or ($summary[0] -like 'Bala-V3.100 *' -or $summary[0] -like 'Bala-V4.0[12345] *'))) { '25/225/2000' } else { '25/500/500' }
        if ("$distance88/$ramp88/$hold88" -notin '5/250/150','10/400/100',$long25 -or
            (!$v395 -and !$mode88) -or ($mode88 -ne 3 -and $distance88 -ne 25)) { throw 'V3.88 Rampen unplausibel.' }
    }
    # V3.90: Nachweis im gesamten Test, keine Freigabe durch Zeitablauf.
    $continuousProof=$mode88 -eq 3 -and ($summary[0] -like 'Bala-V3.9[0123456789] *' -or ($summary[0] -like 'Bala-V3.100 *' -or $summary[0] -like 'Bala-V4.0[12345] *'))
    # V3.92: 9 frische Proben fuer den langsameren 25-mm-Versuch.
    $long92=$hold88 -eq 3000
    $proofCount=if ($long92) { 9 } else { 7 }
    $proofLimit=if ($continuousProof) { 0 } else { 850 }
    $syncCapacity=if ($continuousProof) { 110 } else { 24 }
    $sync88=$mode88 -in 1,3
    $kdStart=100
    if ($v387) {
        $config=@($summary | Where-Object { $_ -like 'DMA USART2 *' })
        if ($config.Count -ne 1 -or $config[0] -notmatch '^DMA USART2 \| Freigabe -6000 mGrad \| Anlauf Kd (100|75|50)$') { throw 'V3.87 Konfiguration fehlt.' }
        $kdStart=[int]$Matches[1]
    }
    $v386=($summary[0] -like 'Bala-V3.8[6789] *' -or ($summary[0] -like 'Bala-V3.9[0123456789] *' -or ($summary[0] -like 'Bala-V3.100 *' -or $summary[0] -like 'Bala-V4.0[12345] *')))
    if ($v386) {
        foreach ($stopLine in @($summary | Where-Object { $_ -like 'Zentrierstop *' })) {
            foreach ($msg in (Format-BaliStop $stopLine)) { $summary.Add($msg) }
        }
    }
    $v383=($summary[0] -like 'Bala-V3.8[3456789] *' -or ($summary[0] -like 'Bala-V3.9[0123456789] *' -or ($summary[0] -like 'Bala-V3.100 *' -or $summary[0] -like 'Bala-V4.0[12345] *')))
    $v380=($summary[0] -like 'Bala-V3.8[0123456789] *' -or ($summary[0] -like 'Bala-V3.9[0123456789] *' -or ($summary[0] -like 'Bala-V3.100 *' -or $summary[0] -like 'Bala-V4.0[12345] *')))
    $v379=$v380 -or $summary[0] -like 'Bala-V3.79 *'
    $v378=$v379 -or $summary[0] -like 'Bala-V3.78 *'
    $v377=$v378 -or $summary[0] -like 'Bala-V3.77 *'
    $pairName=''
    $periodPair=1150
    $numSlots=8
    if ($v377) {
        $info=@($summary | Where-Object { $_ -like 'Fahrzeug *' })
        if ($info.Count -ne 1 -or $info[0] -cnotmatch '^Fahrzeug (TMC222|AMIS30624) \| Bias (-?\d+) \| Sigma (\d+) \| gueltig ([01]) \| Montage cGrad (-?\d+)$') { throw 'Fahrzeugdaten fehlen.' }
        $vehicle=$Matches[1]; $bias77=[int]$Matches[2]; $sigma77=[int]$Matches[3]; $valid77=[int]$Matches[4]; $mount77=[int]$Matches[5]
        if ($summary[0] -cnotlike "*Motor L/R $vehicle/$vehicle" -or [Math]::Abs($mount77) -gt 500 -or
            ($valid77 -and ([Math]::Abs($bias77) -gt 8000 -or $sigma77 -gt 600))) { throw 'Fahrzeug oder Kalibrierung unplausibel.' }
        foreach ($side in 'L','R') {
            $driver=@($summary | Where-Object { $_ -like "Treiber $side *" })
            if ($driver.Count -ne 1 -or $driver[0] -cnotmatch "^Treiber $side $vehicle \| IRun (\d+) \| IHold (\d+) \| Vmax (\d+) \| Vmin (\d+) \| Acc (\d+) \| Step (\d+) \| PWM (\d+)$") { throw "Treiberdaten $side fehlen." }
            $vmax=if ($vehicle -eq 'TMC222' -or ($summary[0] -like 'Bala-V3.8[23456789] *' -or ($summary[0] -like 'Bala-V3.9[0123456789] *' -or ($summary[0] -like 'Bala-V3.100 *' -or $summary[0] -like 'Bala-V4.0[12345] *')))) { 0 } else { 5 }
            if ($Matches[1] -ne '15' -or $Matches[2] -ne '7' -or [int]$Matches[3] -ne $vmax -or $Matches[4] -ne '1' -or
                $Matches[5] -ne '4' -or $Matches[6] -ne '3' -or [int]$Matches[7] -ne [int]($vehicle -eq 'AMIS30624')) { throw "Treiber $side weicht vom Profil ab." }
        }
        $summary.Add("MPU $vehicle | InitTest gueltig $valid77 | Offset $($bias77/1000.0) Grad/s | Sigma $($sigma77/1000.0) Grad/s | Montagekorrektur $($mount77/100.0) Grad")
    }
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
    if ($compact) {
        if ($trials -gt 1) { throw 'Unbekannte Versuchszahl.' }
        $hasTft=$false
        $hasMpu=$hasStart=($trials -eq 0)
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
        if (!$offsetLine -or $offsetLine -notmatch '^Gyro Z Offset \[0\.001 Grad/s\]: (-?\d+) \| Sigma (\d+) \| (kalibriert|kein neuer Abgleich|beibehalten)$') {
            throw 'Gyro-Nullpunkt fehlt.'
        }
        $biasDps = [int]$Matches[1] / 1000
        $biasText = $biasDps.ToString('F3',$culture)
        $sigmaText = ([int]$Matches[2] / 1000).ToString('F3',$culture)
        $summary.Add("Gyro Z [Grad/s] Offset $biasText | Streuung $sigmaText | $($Matches[3])")
    }
    # Ab V3.12 hat die Vorpruefung einen eigenen Datenblock. Seine
    # Zeitbasis startet mit der ersten MPU-Probe, vor dem Motorstart.
    if ($hasMpu) {
        $mpu = [Collections.Generic.List[string]]::new()
        $mpuHeader = 'ms;dt_ms;Phase;Acc_Grad;GyroZ_Grad_s;Bias_Grad_s;GyroInt_Grad;Start_Grad;AccDelta_Grad;GyroAbsolut_Grad'
        if ($timedGyro) { $mpuHeader += ';GyroZ_korr_Grad_s' }
        if ($v377) { $mpuHeader+=';Fahrzeug;Montage_cGrad;InitBias_mGrad_s;InitSigma_mGrad_s;InitGueltig' }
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
            if ($v377) { $corrected+=";$vehicle;$mount77;$bias77;$sigma77;$valid77" }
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
    if ($accelTest) {
        # Eigener Standtest ohne Nullfahrt und Geschwindigkeitsprofil.
        $driveTest=$geometry=$zeroTest=$fastZero=$false
        $variant=''
        $caughtMs=0
        # V3.43: Format 29 nennt den Profilstart auf der MPU-Zeitachse.
        $testLabel='Standtest:'
        # V3.53: Altes Drahtformat nur bei alten Versionen auswerten.
        $v353=$summary[0] -like 'Bala-V3.5[3456789] *' -or $summary[0] -like 'Bala-V3.6[0123456789] *' -or ($summary[0] -like 'Bala-V3.7[0123456789] *' -or ($summary[0] -like 'Bala-V3.8[0123456789] *' -or ($summary[0] -like 'Bala-V3.9[0123456789] *' -or ($summary[0] -like 'Bala-V3.100 *' -or $summary[0] -like 'Bala-V4.0[12345] *'))))
        $profile=''; $profileMs=0; $v348=$false; $v351=$summary[0] -like 'Bala-V3.5[123456789] *' -or $summary[0] -like 'Bala-V3.6[0123456789] *' -or ($summary[0] -like 'Bala-V3.7[0123456789] *' -or ($summary[0] -like 'Bala-V3.8[0123456789] *' -or ($summary[0] -like 'Bala-V3.9[0123456789] *' -or ($summary[0] -like 'Bala-V3.100 *' -or $summary[0] -like 'Bala-V4.0[12345] *'))))
        $v350=$v351 -or $summary[0] -like 'Bala-V3.50 *'
        if ($longTest) {
            $testLabel='Lerntest:'
            $meta=@($summary | Where-Object { $_ -like 'Profil *' })
            $v357=$summary[0] -like 'Bala-V3.5[789] *' -or $summary[0] -like 'Bala-V3.6[0123456789] *' -or ($summary[0] -like 'Bala-V3.7[0123456789] *' -or ($summary[0] -like 'Bala-V3.8[0123456789] *' -or ($summary[0] -like 'Bala-V3.9[0123456789] *' -or ($summary[0] -like 'Bala-V3.100 *' -or $summary[0] -like 'Bala-V4.0[12345] *'))))
            $filterMs=if ($v357) { 0 } else { 150 }
            $extended25=$summary -ccontains "Rueck25 | Kx100 100 | Kv1000 50 | PitchMax_mdeg 500 | Filter_ms $filterMs"
            if ($extended25 -and $summary[0] -notlike 'Bala-V3.5[23456789] *' -and $summary[0] -notlike 'Bala-V3.6[0123456789] *' -and ($summary[0] -notlike 'Bala-V3.7[0123456789] *' -and ($summary[0] -notlike 'Bala-V3.8[0123456789] *' -and ($summary[0] -notlike 'Bala-V3.9[0123456789] *' -and ($summary[0] -notlike 'Bala-V3.100 *' -and $summary[0] -notlike 'Bala-V4.0[12345] *'))))) { throw 'Rueck25 erfordert V3.52 bis V3.87.' }
            # V3.44 aendert nur den TMC222-Vmax-Index. Profil und PD-Raster
            # bleiben wie in V3.43 fuer beide Fahrprofile im Format 29.
            if (!$v350 -and $summary[0] -notlike 'Bala-V3.4[3456789] *') {
                throw "Firmwareversion fuer Format 29 nicht unterstuetzt: $($summary[0])"
            }
            if ($meta.Count -ne 1 -or
                $meta[0] -cnotmatch '^Profil (Stand|Mechanik|Kippgrenze|Fahrt|InitTest) \| Dauer (\d+) ms \| Ruhig ab (\d+) ms \| Fahrt ab (\d+) ms$') {
                throw 'Profilangabe fehlt oder ist ungueltig.'
            }
            # V3.48: Laengere Freigabefrist, weiterhin 4 s Sollprofil.
            $v348=$v350 -or $summary[0] -like 'Bala-V3.4[89] *'
            $startMax=if ($v387) {6900} else {5800}
            $latestStart=if ($v350) { 5800 } elseif ($v348) { 5500 } else { 4000 }
            $profile=$Matches[1]; $duration=[int]$Matches[2]
            if ($profile -eq 'Mechanik' -and ($summary[0] -like 'Bala-V3.9[456789] *' -or ($summary[0] -like 'Bala-V3.100 *' -or $summary[0] -like 'Bala-V4.0[12345] *'))) { $startMax=8900 }
            $quietMs=[int]$Matches[3]; $profileMs=[int]$Matches[4]
            # V3.70: Plateauzeiten aus dem Kopf auch fuer die Einzelwerte verwenden.
            $mechanicsMs=0; $holds=@(100,300,400,100)
            $mech75=($summary[0] -like 'Bala-V3.7[56789] *' -or ($summary[0] -like 'Bala-V3.8[0123456789] *' -or ($summary[0] -like 'Bala-V3.9[0123456789] *' -or ($summary[0] -like 'Bala-V3.100 *' -or $summary[0] -like 'Bala-V4.0[12345] *')))) -and $profile -eq 'Mechanik'
            $rampsM=@(400,200,100,200); $peakSpeedM=16
            if ($mech75) { $rampsM=@(250,180,120,180); $peakSpeedM=26 }
            # V3.79: Kurze AMIS-Impulse nur fuer dieses Fahrzeug. Die
            # Protokolle der bisherigen langen Paare bleiben lesbar.
            $slotMs=if ($v386) {4800} elseif ($v383) {2800} else {1400}
            $tailMs=if ($v386) {1400} else {$slotMs}
            $slotLabel=if ($v386) {'M1 4800 M2 1400'} else {"2 x $slotMs"}
            if ($v387 -and $profile -eq 'Mechanik') {
                $timing=@($summary | Where-Object { $_ -like 'Mechanik ab *' })
                if ($timing.Count -ne 1 -or $timing[0] -notmatch ' M1 (\d+) M2 (1100|2500) ms ') { throw 'M2-Zeit fehlt.' }
                $slotMs=[int]$Matches[1]; $tailMs=[int]$Matches[2]
                if (($summary[0] -like 'Bala-V3.9[3456789] *' -or ($summary[0] -like 'Bala-V3.100 *' -or $summary[0] -like 'Bala-V4.0[12345] *'))) {
                    if ($slotMs -lt 3000 -or $slotMs -gt $(if ($startMax -eq 8900) {9200} else {8600}) -or $tailMs -ne 2500) { throw 'M2-Zeit Mechanik unplausibel.' }
                } elseif ($slotMs -lt 1200 -or $slotMs -gt 6821 -or $tailMs -ne 1100) { throw 'M2-Zeit unplausibel.' }
                $slotLabel="M1 $slotMs M2 $tailMs"
            }
            $shortPulse=$v379 -and ($vehicle -eq 'AMIS30624' -or ($summary[0] -like 'Bala-V3.8[23456789] *' -or ($summary[0] -like 'Bala-V3.9[0123456789] *' -or ($summary[0] -like 'Bala-V3.100 *' -or $summary[0] -like 'Bala-V4.0[12345] *')))) -and $profile -eq 'Mechanik'
            if ($shortPulse) { $peakSpeedM=12 }
            if ($profile -in 'Mechanik','Kippgrenze') {
                $metaM=@($summary | Where-Object { $_ -like "$profile ab *" })
                $pattern=if ($profile -eq 'Kippgrenze') { '^Kippgrenze ab (\d+) ms \| 6 x 1500 ms \| 24 mm/s \| Rampe 80 ms \| Plateau 40/120/200 ms$' }
                         elseif ($v377) { '^Mechanik ab (\d+) ms \| Paar ([ABCDE]) \| '+$slotLabel+' ms \| '+$peakSpeedM+' mm/s \| Rampe (\d+) ms \| Plateau (\d+) ms$' }
                         elseif ($mech75) { '^Mechanik ab (\d+) ms \| 8 x 1150 ms \| 26 mm/s \| Rampen 250/180/120/180 ms \| Plateau (\d+)/(\d+)/(\d+)/(\d+) ms$' }
                         else { '^Mechanik ab (\d+) ms \| 8 x 1150 ms \| 16 mm/s \| Rampen 400/200/100/200 ms \| Plateau (\d+)/(\d+)/(\d+)/(\d+) ms$' }
                if ((($summary[0] -notlike 'Bala-V3.7[0123456789] *' -and ($summary[0] -notlike 'Bala-V3.8[0123456789] *' -and ($summary[0] -notlike 'Bala-V3.9[0123456789] *' -and ($summary[0] -notlike 'Bala-V3.100 *' -and $summary[0] -notlike 'Bala-V4.0[12345] *')))) -and ($profile -ne 'Mechanik' -or $summary[0] -notlike 'Bala-V3.69 *')) -or
                    $metaM.Count -ne 1 -or $metaM[0] -cnotmatch $pattern) { throw 'Mechanikprofil fehlt oder ist ungueltig.' }
                $mechanicsMs=[int]$Matches[1]
                if ($v377 -and $profile -eq 'Mechanik') {
                    $pairName=$Matches[2]; $periodPair=$slotMs; $numSlots=2
                    $rampsM=@([int]$Matches[3]); $holds=@([int]$Matches[4])
                    if ($v378) {
                        $gateNames='Ruhe','Rad L','Rad R','Achse','Tempo','TOF fehlt','Abstand','Pitch','Gyro98','Gyrospitze','Zentrierung'
                        $zeroLine=@($summary | Where-Object { $_ -like 'Mechanik Null *' })
                        if ($zeroLine.Count -ne 1 -or $zeroLine[0] -notmatch '^Mechanik Null L/R (-?\d+)/(-?\d+) \| Achse100 (-?\d+) \| Rel/Abs mm (\d+)/(\d+) \| pitchKipp mGrad (\d+)$') { throw 'Mechanikreferenz fehlt.' }
                        $baseL=[int]$Matches[1]; $baseR=[int]$Matches[2]; $baseAxis=[int]$Matches[3]/100.0
                        $reserve=[int]$Matches[5]-[int]$Matches[4]
                        if ($reserve -lt 0 -or [Math]::Abs($baseAxis) -gt $reserve+0.005 -or [int]$Matches[6] -le 4000 -or ($v395 -and [int]$Matches[6] -ne 12000) -or (!$v395 -and [int]$Matches[6] -gt 10000)) { throw 'Mechanikgrenzen unplausibel.' }
                    }
                    $spec=if ($shortPulse) { @{A='100/0';B='100/60';C='160/0'} } else { @{A='180/280';B='180/540';C='360/360'} }
                    if ($v387) { $spec.D='160/80'; $spec.E='160/160' }
                    if (($summary[0] -like 'Bala-V3.9[3456789] *' -or ($summary[0] -like 'Bala-V3.100 *' -or $summary[0] -like 'Bala-V4.0[12345] *'))) { $spec=@{A='700/0';B='700/420';C='1120/0'} }
                    if ("$($rampsM[0])/$($holds[0])" -ne $spec[$pairName]) { throw 'Rampenpaar ungueltig.' }
                } elseif ($profile -eq 'Mechanik') {
                    $holds=@([int]$Matches[2],[int]$Matches[3],[int]$Matches[4],[int]$Matches[5])
                    for ($j=0;$j -lt 4;$j++) {
                        if ($holds[$j]+2*$rampsM[$j]+240 -gt 1150) { throw 'Plateau zu lang.' }
                    }
                }
                if ($mechanicsMs -and ($mechanicsMs -lt 3000 -or $mechanicsMs -gt $startMax -or !$quietMs -or $mechanicsMs -lt $quietMs)) { throw 'Mechanikstart unplausibel.' }
            }
            # V3.54: Impuls und Rueckfahrt haben getrennte Zeitnullpunkte.
            $v354=$summary[0] -like 'Bala-V3.5[456789] *' -or $summary[0] -like 'Bala-V3.6[0123456789] *' -or ($summary[0] -like 'Bala-V3.7[0123456789] *' -or ($summary[0] -like 'Bala-V3.8[0123456789] *' -or ($summary[0] -like 'Bala-V3.9[0123456789] *' -or ($summary[0] -like 'Bala-V3.100 *' -or $summary[0] -like 'Bala-V4.0[12345] *'))))
            $tipMs=0
            if ($v354) {
                $metaTip=@($summary | Where-Object { $_ -like 'Kippstart *' })
                # V3.62: Impuls aus dem Mitschnitt rekonstruieren, auch wenn
                # die Defines seit dem Versuch erneut geaendert wurden.
                $tipTimeout=500
                if ($summary[0] -like 'Bala-V3.6[23456789] *' -or ($summary[0] -like 'Bala-V3.7[0123456789] *' -or ($summary[0] -like 'Bala-V3.8[0123456789] *' -or ($summary[0] -like 'Bala-V3.9[0123456789] *' -or ($summary[0] -like 'Bala-V3.100 *' -or $summary[0] -like 'Bala-V4.0[12345] *'))))) {
                    $newTip=$summary[0] -like 'Bala-V3.6[456789] *' -or ($summary[0] -like 'Bala-V3.7[0123456789] *' -or ($summary[0] -like 'Bala-V3.8[0123456789] *' -or ($summary[0] -like 'Bala-V3.9[0123456789] *' -or ($summary[0] -like 'Bala-V3.100 *' -or $summary[0] -like 'Bala-V4.0[12345] *'))))
                    if ($newTip) {
                        $tipInfo=@($summary | Where-Object { $_ -like 'Kipp-D *' })
                        if ($tipInfo.Count -ne 1 -or $tipInfo[0] -cnotmatch '^Kipp-D (\d+) Prozent \| Abfangen 100 Prozent \| (?:Abschaltung|Grundgrenze) \+/- (\d+) mGrad$') { throw 'Kipp-D fehlt.' }
                        $tipD=[int]$Matches[1]; $stopAngle=[int]$Matches[2]
                        if ($tipD -gt 100 -or $stopAngle -ne $(if ($v395 -and $profile -eq 'Mechanik') {12000} else {10000})) { throw 'Kipp-D oder Abschaltung unplausibel.' }
                    }
                    # V3.67: Erst nach Kippstart gilt die asymmetrische Abschaltung.
                    $rearStop=if ($newTip) { $stopAngle } else { 0 }
                    if ($summary[0] -like 'Bala-V3.6[789] *' -or ($summary[0] -like 'Bala-V3.7[0123456789] *' -or ($summary[0] -like 'Bala-V3.8[0123456789] *' -or ($summary[0] -like 'Bala-V3.9[0123456789] *' -or ($summary[0] -like 'Bala-V3.100 *' -or $summary[0] -like 'Bala-V4.0[12345] *'))))) {
                        $rearStop=12000
                        if ($profile -eq 'Fahrt') {
                            $limits=@($summary | Where-Object { $_ -like 'Fahrt mGrad *' })
                            if ($limits.Count -ne 1 -or $limits[0] -notmatch ' Ab Impuls -12000/\+10000 \|') { throw 'Fangreserve fehlt.' }
                        }
                    }
                    $imp=@($summary | Where-Object { $_ -like 'Impuls *' })
                    if ($imp.Count -ne 1 -or $imp[0] -cnotmatch '^Impuls (\d+) um \| (\d+) ms \| (?:Delta|Ziel) (-?\d+) mGrad \| (?:Freigabe|Fahranteil) 500\.\.(?:1500|3000) mGrad \| Spitze (\d+) um/s$') {
                        throw 'Impulsparameter fehlen.'
                    }
                    $tipPathUm=[int]$Matches[1]; $tipDuration=[int]$Matches[2]
                    $tipDelta=[int]$Matches[3]; $tipPeak=[int]$Matches[4]
                    if (($imp[0] -like '*500..3000 mGrad*') -ne $long92) { throw 'Fahranteil passt nicht zum Profil.' }
                    if ($newTip) {
                        if ($imp[0] -notlike '* Ziel *' -or $tipDelta -ge -2000 -or $tipDelta -le -$rearStop) { throw 'Absolutes Kippziel fehlt.' }
                    } elseif ($tipDelta -lt 0 -or $imp[0] -notlike '* Delta *') { throw 'Relativer Kippwinkel fehlt.' }
                    # V3.66: Trapez mit symmetrischen Rampen. Bisherige Dreiecke haben kein Plateau.
                    $tipHold=0
                    if ($summary[0] -like 'Bala-V3.6[6789] *' -or ($summary[0] -like 'Bala-V3.7[0123456789] *' -or ($summary[0] -like 'Bala-V3.8[0123456789] *' -or ($summary[0] -like 'Bala-V3.9[0123456789] *' -or ($summary[0] -like 'Bala-V3.100 *' -or $summary[0] -like 'Bala-V4.0[12345] *'))))) {
                        $plateau=@($summary | Where-Object { $_ -like 'Kippplateau *' })
                        if ($plateau.Count -ne 1 -or $plateau[0] -cnotmatch '^Kippplateau (\d+) ms$') { throw 'Kippplateau fehlt.' }
                        $tipHold=[int]$Matches[1]
                    }
                    $tipRamp=[int](($tipDuration-$tipHold)/2)
                    $translationMs=0
                    $is368=$summary[0] -like 'Bala-V3.6[89] *' -or ($summary[0] -like 'Bala-V3.7[0123456789] *' -or ($summary[0] -like 'Bala-V3.8[0123456789] *' -or ($summary[0] -like 'Bala-V3.9[0123456789] *' -or ($summary[0] -like 'Bala-V3.100 *' -or $summary[0] -like 'Bala-V4.0[12345] *'))))
                    if ($is368) {
                        $unlock=@($summary | Where-Object { $_ -like 'Translation ab *' })
                        if ($unlock.Count -ne 1 -or $unlock[0] -cnotmatch '^Translation ab (\d+) ms \| Timeout (850|0) ms \| Aufrichten 18000 mGrad/s$') { throw 'Translationsparameter fehlen.' }
                        if ($profile -eq 'Fahrt' -and [int]$Matches[2] -ne $proofLimit) { throw 'Falscher Translations-Timeout.' }
                        $translationMs=[int]$Matches[1]
                        if (($translationMs -and (!$profileMs -or $translationMs -le $profileMs -or ($proofLimit -and $translationMs-$profileMs -ge $proofLimit))) -or
                            $tipDelta -ne -10000 -or $tipHold -ne 300 -or $tipRamp -ne 80 -or $tipPeak -ne 25000) { throw 'V3.68 Profil unplausibel.' }
                    }
                    if ($metaTip.Count -ne 1 -or $metaTip[0] -cnotmatch '^Kippstart (\d+) ms \| Grenze (\d+) um \| Timeout (\d+) ms$') {
                        throw 'Kippstart oder Impulsgrenzen fehlen.'
                    }
                    $tipMs=[int]$Matches[1]; $limitUm=[int]$Matches[2]; $tipTimeout=[int]$Matches[3]
                    if ($tipRamp -le 0 -or ($tipDuration-$tipHold)%2 -or !$tipPeak -or $tipPeak -gt 60000 -or
                        [Math]::Abs($tipPathUm-$tipPeak*($tipRamp+$tipHold)/1000.0) -gt 1 -or
                        [Math]::Abs($limitUm-$tipPathUm-500) -gt 1 -or $limitUm -gt $(if ($is368) {10000} elseif ($newTip) {5500} else {5000}) -or
                        $tipTimeout -ne $tipDuration+250) { throw 'Impulsgrenzen inkonsistent.' }
                } else {
                    $tipLimit=if ($summary[0] -like 'Bala-V3.61 *') { 2 } else { 1 }
                    if ($metaTip.Count -ne 1 -or $metaTip[0] -cnotmatch "^Kippstart (\d+) ms \| Grenze $tipLimit mm \| Timeout 500 ms$") {
                        throw 'Kippstart fehlt.'
                    }
                    $tipMs=[int]$Matches[1]
                }
                if (($tipMs -and ($profile -ne 'Fahrt' -or !$quietMs -or $quietMs -gt $tipMs -or $tipMs -lt 3000 -or $tipMs -gt $startMax)) -or
                    ($profileMs -and (!$tipMs -or $profileMs -le $tipMs))) { throw 'Kippfolge unplausibel.' }
                $latestStart=$tipMs+$tipTimeout
                # Offset mit der Referenz beim Start vergleichen.
                $biasInfo=@($summary | Where-Object { $_ -like 'Gyro *Referenz *' })
                # V3.65: Handbewegungen sind Messdaten, keine Ablehnungsgruende.
                $handStart=$summary[0] -like 'Bala-V3.6[56789] *' -or ($summary[0] -like 'Bala-V3.7[0123456789] *' -or ($summary[0] -like 'Bala-V3.8[0123456789] *' -or ($summary[0] -like 'Bala-V3.9[0123456789] *' -or ($summary[0] -like 'Bala-V3.100 *' -or $summary[0] -like 'Bala-V4.0[12345] *'))))
                $biasPattern=if ($handStart) { '^Gyro \[mdeg/s\] Referenz (-?\d+) \| vorhanden ([01]) \| MPU kalibriert ([01])$' }
                             else { '^Gyro \[mdeg/s\] Referenz (-?\d+) \| vorhanden ([01]) \| verworfen (\d+) \| letzter Bias/Sigma (-?\d+)/(\d+)$' }
                if ($biasInfo.Count -ne 1 -or $biasInfo[0] -cnotmatch $biasPattern) { throw 'Gyroreferenz fehlt.' }
                $refBias=[int]$Matches[1]; $hadBias=[int]$Matches[2]
                if (!$v377 -and $handStart -and [int]$Matches[3] -eq 0) { $summary.Add('Hinweis: Kein vorheriger MPU-Abgleich. Startoffset beibehalten.') }
                $offsetLine=@($summary | Where-Object { $_ -like 'Gyro Z Offset *' })
                $statusBias=if ($handStart) { 'beibehalten' } else { 'kalibriert' }
                if ($expected -and (!$hadBias -or $offsetLine.Count -ne 1 -or
                    $offsetLine[0] -cnotmatch ": (-?\d+) \| Sigma (\d+) \| $statusBias$")) { throw 'Gyro-Offset fehlt.' }
                if ($expected) {
                    $deltaBias=[int]$Matches[1]-$refBias
                    if ($handStart) {
                        $summary.Add("Handlage ohne Gyro-Ruhetest | Offsetdifferenz $deltaBias mGrad/s | Handbewegung Sigma $($Matches[2]) mGrad/s")
                    } else {
                        $summary.Add("Gyro-Offset gegen Referenz $deltaBias mGrad/s | Sigma $($Matches[2]) mGrad/s")
                        if ([Math]::Abs($deltaBias) -gt 301 -or [int]$Matches[2] -gt 250) { $summary.Add('WARNUNG Gyroabgleich ausserhalb Toleranz') }
                    }
                }
            }
            $reverse25=$extended25 -and $profile -eq 'Fahrt'
            if ($v353 -and !$extended25) { throw 'Kaskadenkennung fehlt.' }
            $driveDuration=if ($hold88 -eq 2000 -or $long92) { [Math]::Max(3000,$profileMs)+5000 } elseif ($v353) { [Math]::Max(3000,$profileMs)+3500+2*$ramp88+$hold88 } else { [Math]::Max(3000,$profileMs)+7000 }
            if ($profile -eq 'InitTest') {
                if (!$v350 -or $expected -or $trials -or $duration -or $quietMs) {
                    throw 'InitTest darf keine Motorfahrt enthalten.'
                }
            } elseif ($duration -ne $(if ($reverse25) { $driveDuration } elseif ($pairName) { $(if ($mechanicsMs) { $mechanicsMs } else { $startMax })+$slotMs+$tailMs } elseif ($v351 -and $profile -in 'Stand','Mechanik','Kippgrenze') { 15000 } else { 10000 })) { throw 'Profildauer ungueltig.' }
            if ($profileMs -and ($profile -ne 'Fahrt' -or !$quietMs -or $quietMs -gt $profileMs -or
                $profileMs -lt 3000 -or $profileMs -gt $latestStart)) { throw 'Fahrfreigabe unplausibel.' }
        }
        if ($abTest) {
            # V3.49: Nur die Abfangfrist aendert sich. Aeltere Messungen
            # weiter gegen die bisherige 3500-ms-Frist pruefen.
            $catchLimit=if ($v387) {8000} elseif ($v386) {6200} elseif ($v350) { 4200 } elseif ($summary[0] -like 'Bala-V3.49 *') { 3900 } else { 3500 }
            $info=@($summary | Where-Object { $_ -like 'Variante *' })
            if ($info.Count -ne 1 -or $info[0] -cnotmatch '^Variante ([AB]) \| Abfangen bis (\d+) ms \| Balance ab (\d+) ms \| Rueckfuehrung 28 ms$') {
                throw 'Variantenkennung fehlt oder ist ungueltig.'
            }
            if ([int]$Matches[2] -ne $catchLimit) { throw 'Abfangfrist passt nicht zur Firmware.' }
            $variant=$Matches[1]; $caughtMs=[int]$Matches[3]
            if ($gyroTest -and ($variant -ne 'B' -or $summary -cnotcontains 'D-Filter Alpha100 70')) {
                throw 'Protokoll 28 erwartet B mit D-Filter alpha=0,70.'
            }
            # V3.39 nutzt die gleichen Felder wie V3.38. Parameter aus
            # dem empfangenen Kopf mit der Firmwareversion abgleichen.
            # V3.40: Nur im Learn-Editor angebotene Werte akzeptieren.
            # CSV und TXT behalten den bestaetigten Wert auch bei B1-Replay.
            # V3.41: Kd ist jetzt ebenfalls einstellbar. Alte Protokolle
            # behalten die versionsspezifische Pruefung ihrer festen Werte.
            # V3.42: Kp kann vierstellig sein. Bei V3.40/41 bleibt
            # der urspruengliche Mindestwert fuer alte Mitschnitte erhalten.
            $gains=if ($longTest -or ($gyroTest -and $summary[0] -like 'Bala-V3.4[0123] *')) {
                # V3.47: Kp 100 oder 250er-Raster. Fuer alte Protokolle
                # weiterhin das jeweilige Editor-Raster pruefen.
                $v347=$summary[0] -like 'Bala-V3.47 *'
                $maxKd=if ($v347 -or $v348) { 2400 } else { 1800 }
                # V3.72: Nur neue Firmware erlaubt Null und das feinere Raster.
                $v372=($summary[0] -like 'Bala-V3.7[23456789] *' -or ($summary[0] -like 'Bala-V3.8[0123456789] *' -or ($summary[0] -like 'Bala-V3.9[0123456789] *' -or ($summary[0] -like 'Bala-V3.100 *' -or $summary[0] -like 'Bala-V4.0[12345] *'))))
                $minKp=if ($v372) { 0 } elseif ($v348) { 50 }
                       elseif ($v347) { 100 }
                       elseif ($summary[0] -like 'Bala-V3.46 *') { 1000 }
                       elseif ($longTest -or $summary[0] -like 'Bala-V3.4[23] *') { 4000 } else { 14000 }
                $pdLine=@($summary | Where-Object { $_ -like "$testLabel Pitch-PD *" })
                if ($pdLine.Count -ne 1 -or $pdLine[0] -cnotmatch '^(?:Standtest|Lerntest): Pitch-PD KP (\d{1,5}) KD (\d{1,4}) ') {
                    throw 'Learn-Parametersatz fehlt oder ist ungueltig.'
                }
                $learnKp=[int]$Matches[1]
                # V3.48: Alle Werte von 50 bis 22000 in 25er-Schritten.
                $offGrid=if ($v372) { 0 } elseif ($v348) { $learnKp%25 } else { $learnKp%250 -and $learnKp -ne 100 }
                if ($learnKp -lt $minKp -or $learnKp -gt 22000 -or $offGrid) {
                    throw 'Learn-Kp ausserhalb des Einstellrasters.'
                }
                $learnKd=[int]$Matches[2]
                if ($longTest -or $summary[0] -like 'Bala-V3.4[123] *') {
                    $minKd=if ($v372) { 0 } elseif ($v351) { 500 } else { 800 }
                    $stepKd=if ($v372) { 5 } else { 50 }
                    if ($learnKd -lt $minKd -or $learnKd -gt $maxKd -or $learnKd%$stepKd) {
                        throw 'Learn-Kd ausserhalb des Einstellrasters.'
                    }
                } elseif ($learnKd -ne 1536) { throw 'V3.40 erwartet Kd 1536.' }
                "$learnKp KD $learnKd"
            }
            elseif ($gyroTest -and $summary[0] -like 'Bala-V3.39 *') { '17000 KD 1536' }
                elseif ($gyroTest -or $variant -eq 'A') { '21330 KD 1536' } else { '17810 KD 1760' }
            $outerLabel=if ($longTest -and $reverse25) { "Kaskade -$distance88 mm" } else { 'aeussere Regler aus' }
            if ($caughtMs -gt $catchLimit -or $summary -cnotcontains "$testLabel Pitch-PD KP $gains | a/v/Vorlauf max 1500 mm/s2 / 60 mm/s / 16 Schritte | $outerLabel") {
                throw 'Abfangzeit oder PD-Werte passen nicht zur Variante.'
            }
        }
        Read-BaliAcceleration $csv $summary $expected $trials $culture $variant $caughtMs $gyroTest $testLabel $profile $profileMs
    } else {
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
        $zeroHeader = 'ms;Phase;Pitch_mdeg;Zero_mdeg;Delta_1e5;Sigma_mdeg;Drift_cmm_s;Achse_dmm_s;Weg_cmm;TOF_mm;Soll_mdeg;Status'
        $zeroCsv = 'ms;Phase;Pitch_Grad;PitchStart_Grad;PitchBalanceZero_Grad;PitchControl_Grad;PitchSigma_Grad;VDrift_mm_s;DeltaBias_Grad;AdaptAktiv;AdaptStatus;VAchse_mm_s;WegAchse_mm;TOF_AchseX_mm;PitchSoll_Grad'
        $phaseNames = 'Beruhigen|Plus|Minus|Adaption|Pruefen'
        if ($phaseTest) { $phaseNames += '|RampePlus|RueckPlus|Pause|RampeMinus|RueckMinus' }
        $zeroPattern = '^\d+;(' + $phaseNames + ')(;-?\d+){9};[A-Za-z]+'
        if ($rampTest) {
            $zeroHeader += ';Acc100;Gz100'
            $zeroCsv += ';PitchAcc_Grad;GyroZ_korr_Grad_s'
            $zeroPattern += '(;-?\d+){2}'
        }
        if ($cascade) {
            $zeroHeader += ';vWin10;I_mdeg'
            $zeroPattern += '(;-?\d+){2}'
        }
        $zeroPattern += '$'
        if ($nz -gt ([Math]::Floor($zeroMs/49)+3) -or (Read-BaliLine) -cne $zeroHeader) { throw 'Nullkopf fehlerhaft.' }
        $zeros = [Collections.Generic.List[string]]::new()
        if ($wheelTest) {
            $testLine = $summary | Where-Object { $_ -like 'Richtungstest:*' }
            if ($testLine -notmatch 'Start (\d+) ms \| Auslassen 300 ms$') { throw 'Testbeginn fehlt.' }
            $probeStart = [int]$Matches[1]
            $zeroCsv += ';Regression'
        }
        if ($cascade) { $zeroCsv += ';VFenster_mm_s;PI_I_Grad' }
        $zeros.Add($zeroCsv)
        $lastMs = -1
        $updates = 0
        $status = 'kein Motorstart'
        $sigma = $drift = ''
        for ($i=0; $i -lt $nz; $i++) {
            $line = Read-BaliLine
            if ($line -cnotmatch $zeroPattern) { throw "Ungueltige Nullprobe $i." }
            $f = $line.Split(';')
            $dt = [int]$f[0] - $lastMs
            $lastMs = [int]$f[0]
            $status = $f[11]
            $on = [int]($status -eq 'Aktiv')
            if ($dt -le 0 -or $lastMs -ge $zeroMs -or [Math]::Abs([int]$f[3]) -gt 500 -or
                (![bool]$on -and [int]$f[4] -ne 0) -or [math]::Abs([int]$f[4]) -gt ($dt*20+1)) {
                throw "Zeit oder Trimmschritt ungueltig bei $i."
            }
            $updates += $on
            $pitch = [int]$f[2]/1000
            $before = [int]$f[3]/1000
            $sigma = if ($f[5] -eq '65535') { '' } else { ([int]$f[5]/1000).ToString('F3',$culture) }
            $drift = if ($f[6] -eq '-32768') { '' } else { ([int]$f[6]/100).ToString('F2',$culture) }
            if ($f[9] -eq '-1') { $f[9] = '' }
            $zeroValues = @($f[0],$f[1],$pitch.ToString('F3',$culture),$refDeg,$before.ToString('F3',$culture),
                ($pitch-$before).ToString('F3',$culture),$sigma,$drift,([int]$f[4]/100000).ToString('F5',$culture),
                $on,$status,([int]$f[7]/10).ToString('F1',$culture),([int]$f[8]/100).ToString('F2',$culture),
                $f[9],([int]$f[10]/1000).ToString('F3',$culture))
            if ($rampTest) {
                $zeroValues += @(([int]$f[12]/100).ToString('F2',$culture),([int]$f[13]/100).ToString('F2',$culture))
            }
            if ($wheelTest) {
                $zeroValues += [int](Test-BaliHold $f[1] $lastMs $probeStart $rolling)
            }
            if ($cascade) {
                if ([Math]::Abs([int]$f[15]) -gt 200 -or [Math]::Abs([int]$f[10]) -gt 350) { throw 'PI-Grenze im Nullblock.' }
                $zeroValues += @(([int]$f[14]/10).ToString('F1',$culture),([int]$f[15]/1000).ToString('F3',$culture))
            }
            $zeros.Add(($zeroValues -join ';'))
        }
        if ((Read-BaliLine) -cne "END ZERO $nz" -or ($result -eq 'OK' -and $status -ne 'Bestaetigt')) { throw 'Nullblock unvollstaendig.' }
        $summary.Add("Nullabgleich $result | Schritte $updates | letzter Status $status | Trim $($trim.ToString('F3',$culture)) Grad")
        if ($drift) { $summary.Add("Letztes Fenster: Drift $drift mm/s | Pitch-Sigma $sigma Grad") }
    }
    # V3.27: Den schnellen Nullabgleich separat von der 49-ms-Bewertung
    # speichern. Die Referenz startet bei der letzten Handprobe. Ab hier
    # nur noch korrigierte Gyrodrehrate und echte dt, ohne ACC-Nachfuehrung.
    if ($fastZero) {
        if ((Read-BaliLine) -cnotmatch '^FAST (\d+) (-?\d+)$') { throw 'FAST-Block fehlt.' }
        $nf = [int]$Matches[1]
        $gyroAngle = [int]$Matches[2]/1000
        $fastHeader = 'ms;dt_ms;Pitch_mdeg;Acc100;Gz100;Soll_mdeg;Rad;P100;D100'
        $fastPattern = '^\d+;\d+(;-?\d+){4};[012](;-?\d+){2}'
        if ($phaseTest) {
            if ($compact) {
                # Reihenfolge aus enum ZeroPhase. Fahrt ist keine Nullphase.
                $phaseIDs='Beruhigen','Plus','Minus','Adaption','Pruefen','Fahrt','RampePlus','RueckPlus','Pause','RampeMinus','RueckMinus'
                $fastHeader += ';PhaseID'
                $fastPattern += ';(?:[0-46-9]|10)'
            } else {
                $fastHeader += ';Phase'
                $fastPattern += ';(' + $phaseNames + ')'
            }
        }
        if ($wheelTest) {
            $fastHeader += ';Pos;Lag_ms'
            $fastPattern += ';-?\d+;[0-3]'

        }
        if ($probeFeed) {
            if ($cascade) {
                $fastHeader += ';Ref_um_s;Ziel'
                $fastPattern += ';-?\d+'
            } else { $fastHeader += ';Vor_um_s' }
            $fastPattern += ';-?\d+'
        }
        $fastPattern += '$'
        if ($nf -gt ([Math]::Floor($zeroMs/7)+4) -or ($expected -and !$nf) -or
            (Read-BaliLine) -cne $fastHeader) {
            throw 'FAST-Kopf ungueltig.'
        }
        $fastRows = [Collections.Generic.List[string]]::new()
        $fastRows.Add('ms;dt_ms;Pitch_Grad;PitchAcc_Grad;GyroZ_korr_Grad_s;GyroInt_Grad;PitchMinusGyro_Grad;PitchSoll_Grad;Rad;P_L;P_R;D_L;D_R')
        if ($phaseTest) { $fastRows[0] += ';Phase' }
        if ($wheelTest) { $fastRows[0] += ';Pos_Schritte;Lag_ms;Regression' }
        if ($cascade) { $fastRows[0] += ';VSoll_mm_s;Ziel_Schritte' }
        elseif ($probeFeed) { $fastRows[0] += ';VVor_mm_s' }
        $fastLast = -1
        $fastMaxDt = $deviations = 0
        $maxDiff = 0.0
        for ($i=0; $i -lt $nf; $i++) {
            $line = Read-BaliLine
            if ($line -cnotmatch $fastPattern) { throw "Ungueltige FAST-Probe $i." }
            $f = $line.Split(';')
            if ($compact) { $f[9]=$phaseIDs[[int]$f[9]] }
            $ms = [int]$f[0]
            $dt = [int]$f[1]
            if ($ms -ge $zeroMs -or ($i -and ($dt -le 0 -or $ms-$fastLast -ne $dt))) {
                throw "FAST-Zeitfehler bei Probe $i."
            }
            $fastLast = $ms
            # Erste Probe kann direkt auf die letzte Freigabeprobe folgen.
            if ($i -and $dt -ne 7) { $deviations++ }
            if ($i) { $fastMaxDt = [Math]::Max($fastMaxDt,$dt) }
            $pitch = [int]$f[2]/1000
            $rate = [int]$f[4]/100
            $gyroAngle += $rate*$dt/1000
            $diff = $pitch-$gyroAngle
            $maxDiff = [Math]::Max($maxDiff,[Math]::Abs($diff))
            $side = [int]$f[6]
            $pd = @('','','','')
            if ($side) {
                $pd[$side-1] = ([int]$f[7]/100).ToString('F2',$culture)
                $pd[$side+1] = ([int]$f[8]/100).ToString('F2',$culture)
            }
            $values = @($ms,$dt,$pitch.ToString('F3',$culture),([int]$f[3]/100).ToString('F2',$culture),
                $rate.ToString('F2',$culture),$gyroAngle.ToString('F3',$culture),$diff.ToString('F3',$culture),
                ([int]$f[5]/1000).ToString('F3',$culture),@('-','L','R')[$side])
            if ($phaseTest) { $pd += $f[9] }
            if ($wheelTest) {
                if ([int]$f[10] -lt -32768 -or [int]$f[10] -gt 32767) { throw 'Radposition ausserhalb int16.' }
                $use = Test-BaliHold $f[9] ($ms-[int]$f[11]) $probeStart $rolling
                $pos = if ($side) { $f[10] } else { '' }
                $pd += @($pos,$f[11],[int]$use)
            }
            if ($probeFeed) {
                # Vorzeichen und Geschwindigkeitsgrenze schon beim Import pruefen.
                $vProbe=[int]$f[12]
                if ($rolling) {
                    $age=$ms-[int]$f[11]-$probeStart
                    $sign=1
                    if ($age -ge 3600) { $age-=3600; $sign=-1 }
                    $want=0
                    if ($probeStart -gt 0 -and $age -ge 0 -and $age -lt 3100) {
                        $want=$sign*8*[Math]::Min(500,[Math]::Min($age,3100-$age))
                    }
                    if ($vProbe -ne $want -or [Math]::Abs([int]$f[5]) -gt (350*[int]$cascade)) { throw "Rollprofil ungueltig bei $ms ms." }
                } elseif ([Math]::Abs($vProbe) -gt 8000 -or ($vProbe -gt 0 -and $f[9] -ne 'Plus') -or
                    ($vProbe -lt 0 -and $f[9] -ne 'Minus')) { throw "Ungueltige Vorsteuerung bei $ms ms." }
                $pd += ($vProbe/1000).ToString('F3',$culture)
            }
            if ($cascade) { $pd += [int][int16]$f[13] }
            $fastRows.Add((($values + $pd) -join ';'))
        }
        if ((Read-BaliLine) -cne "END FAST $nf") { throw 'FAST-Block unvollstaendig.' }
        if ($nf) {
            $summary.Add("Null 7 ms: $nf Proben | Folge-dt max $fastMaxDt ms | Abweichungen $deviations | max. Pitch-Gyro $($maxDiff.ToString('F3',$culture)) Grad")
        }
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
        $radiusMm = [double]$Matches[1] / (2000*[Math]::PI)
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
        $speed = if ($rampTest) { 25 } elseif ($zeroTest) { 10 } else { 15 }
        $percent = [int]($feed*100)
        if ($profile -ne "Profil: 143 Takte/Phase | Weganteil $percent Prozent | Schwerpunkt 80 mm" -or
            $expected -gt 715) { throw 'Fahrprofil ungueltig.' }
        $wireHeader += ';vA10;vS10;eV10'
        $pattern = $pattern.TrimEnd('$') + '(;-?\d+){3}$'
        $csvHeader += ';Fahrphase;Pitch_KP;VAchse_mm_s;VSchwerpunkt_mm_s;VFehler_mm_s;WegAchse_mm;WegTOF_mm;WegModell_mm;WegAuf_mm;Auf_L;Auf_R'
        if ($zeroTest) {
            $csvHeader += ';PitchStart_Grad;PitchBalanceZero_Grad;PitchControl_Grad;PitchSigma_Grad;VDrift_mm_s;DeltaBias_Grad;AdaptAktiv;AdaptStatus'
        }
        if ($rampTest) {
            # V3.24: Geplante Inkremente je Rad bis zum naechsten Befehl
            # summieren. Der separat protokollierte Modellweg bleibt aus.
            $wireHeader += ';vR100;aR'
            $pattern = $pattern.TrimEnd('$') + '(;-?\d+){2}$'
            $csvHeader += ';VRampe_mm_s;AVor_mm_s2;PitchVor_Grad'
            if ($cascade) {
                $wireHeader += ';I_mdeg'
                $pattern = $pattern.TrimEnd('$') + ';-?\d+$'
                $csvHeader += ';VFenster_mm_s;PI_I_Grad;Sollweg_mm'
                $referencePath=0.0
            }
            $pending = @(0.0,0.0)
            $sentPath = 0.0
        }
        $driveKp = if ($fastZero) { '0,35' } else { '0,45' }
        if ($fastZero) { $csvHeader += ';GyroInt_Grad;PitchMinusGyro_Grad' }
        $phases = @('Halten','Vor','Bremsen','Zurueck','Ausregeln')
        $targets = @(0,$speed,0,(-$speed),0)
        if ($reverseTest) {
            $phases = @('Halten','Rueckwaerts 1','Bremsen','Rueckwaerts 2','Ausregeln')
            $targets[1] = -$speed
        }
        if ($staged) {
            $stages = $summary | Where-Object { $_ -like 'Fahrstufen mm/s: *' }
            if ($stages -notmatch '^Fahrstufen mm/s: (-25|-8|-4)/(-25|0)$') { throw 'Fahrstufen fehlen.' }
            $targets[1]=[int]$Matches[1]
            $targets[3]=[int]$Matches[2]
            if ($targets[3] -eq 0 -and $expected -gt 429) { throw 'Zweite Stufe nicht freigegeben.' }
            if ($targets[1] -in -8,-4) {
                $phases[1]='Kurztest'
                $trial = $summary | Where-Object { $_ -like 'Kurztest: *' }
                if ($targets[3] -eq -25 -and $trial -notlike 'Kurztest: bestaetigt *') {
                    throw 'Bestaetigung der Rueckwaertsprobe fehlt.'
                }
                if ($trial -match 'Achse/TOF \[0.01 mm\] ([+-]\d+)/([+-]\d+)') {
                    $a=([int]$Matches[1]/100).ToString('F2',$culture)
                    $t=([int]$Matches[2]/100).ToString('F2',$culture)
                    $summary.Add("Kurztest nach Bremsen: Achse $a mm | TOF $t mm")
                }
            }
        }
        $axlePath = $modelPath = 0.0
        $reference = $null
        $phaseData = foreach ($phase in $phases) {
            @{Count=0; SumSq=0.0; Axle=0.0; Model=0.0; Applied=0.0; ToF=@()}
        }
    }
    if ($compact) {
        $wireHeader='ms;Pitch;Soll;VSoll;Bias;Modell;PI;Rad;Int;P;D;Pos;Ziel;AX;AY;AZ;Gz;Acc;Alpha;AYtan;PitchK;Boden;dt;eV10;vR100;aR;I_mdeg;RadDt[;TOF;VL;VR;Kipp;dL;dR;RestL;RestR;ObjX;AchseX;vA10;vS10]'
    }
    if ((Read-BaliLine) -cne "CSV $expected" -or (Read-BaliLine) -cne $wireHeader) {
        throw 'CSV-Kopf unvollstaendig oder falsches Format.'
    }
    # Ganzzahlen vom STM32 in mm und Grad fuer deutsches Excel umrechnen.
    $csv.Add($csvHeader)
    for ($i = 0; $i -lt $expected; $i++) {
        $line = Read-BaliLine
        if ($compact) {
            # V3.35: Nur das aktive Rad und frische Radpaare stehen auf
            # der Leitung. Vor der gemeinsamen Plausibilitaetspruefung
            # feste, abgeleitete und ungueltige Felder wieder ergaenzen.
            if ($line -cnotmatch '^\d+(;-?\d+){6};[012](;-?\d+){19};(?:-1|\d+(;-?\d+){12})$') {
                throw "Ungueltige Kurzzeile $i."
            }
            $q=$line.Split(';')
            if ($q.Count -eq 28) { $q+=@('0','0','0','0','0','0','0','0','-1','-1','0','0') }
            $dt=if ($i) { $q[22] } else { '0' }
            $full=@($q[0],1,$q[28],0,$q[1],$q[2],$q[29],$q[30],$q[3],$q[4],$dt,$q[5],$q[31],$q[6],
                0,0,0,0,$q[32],$q[33],$q[34],$q[35],0,0) + $q[13..17] + @(0,0,0,0,0,0,$q[27],$q[11],$q[12]) +
                $q[18..21] + @($q[36],$q[37],$q[22],$q[38],$q[39]) + $q[23..26]
            if ([int]$q[7]) {
                $s=[int]$q[7]-1
                $full[22+$s]=1
                $full[14+$s]=[int]$q[9]+[int]$q[10]
                $full[16+$s]=$q[8]
                $full[29+$s]=$q[9]
                $full[33+$s]=$q[10]
            }
            $line=$full -join ';'
        }
        if ($line -notmatch $pattern) { throw "Fehler in Messzeile $($i+1)." }
        $fields = $line.Split(';')
        if ($driveTest) {
            $idx = [int][Math]::Floor($i / 143)
            if ([int]$fields[8] -ne $targets[$idx]) { throw "Falsches Fahrprofil bei Probe $i." }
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
            if ($rampTest) {
                $vr = [double]$fields[48]/100
                $ar = [int]$fields[49]
                if (($reverseTest -and $vr -gt 0) -or [Math]::Abs($vr) -gt 25 -or [Math]::Abs($ar) -gt 40) { throw "Rampengrenze bei Probe $i." }
                $sent = @(0.0,0.0)
                foreach ($side in 0,1) {
                    if (!$cascade) { $pending[$side] += $vr*0.007/$mmPerStep }
                    if ([int]$fields[22+$side]) {
                        $sent[$side] = $pending[$side]
                        $pending[$side] = 0.0
                    }
                }
                $ds = ($sent[0]+$sent[1])*$mmPerStep/2
                $part.Applied += $ds
                $sentPath += $ds
                $applied = $sentPath.ToString('F2',$culture)
                $leftFeed = $sent[0].ToString('F4',$culture)
                $rightFeed = $sent[1].ToString('F4',$culture)
            }
            $motion = @($phases[$idx],$driveKp,$va,$vs,$err.ToString('F1',$culture),$sa,$st,
                $modelPath.ToString('F2',$culture),$applied,$leftFeed,$rightFeed)
        }
        # In der Fahrt ist der Trimmwert eingefroren. Drift und Sigma
        # werden nur im eigenen 49-ms-Nullblock ermittelt.
        if ($zeroTest) {
            $motion += @($refDeg,$trim.ToString('F3',$culture),([int]$fields[4]/100-$trim).ToString('F3',$culture),'','','0,00000',0,'Fest')
        }
        if ($rampTest) {
            $pitchFeed=$ar*57.29578/9810
            if ($rolling -and $targets[1] -eq -4 -and $idx -lt 3) {
                if ([Math]::Abs($vr) -gt 4 -or [Math]::Abs($ar) -gt 8 -or (!$cascade -and [int]$fields[5] -ne 0)) { throw 'Kurztest ausserhalb Rollprofil.' }
                $pitchFeed=0.0
            }
            if ($cascade) {
                if ([Math]::Abs([int]$fields[50]) -gt 200 -or [Math]::Abs([int]$fields[5]) -gt 35 -or [Math]::Abs([int]$fields[13]) -gt 35) { throw 'PI-Grenze in Fahrt.' }
                $pitchFeed=0.0
                $referencePath+=$vr*0.007
            }
            $motion += @($vr.ToString('F2',$culture),$ar,$pitchFeed.ToString('F3',$culture))
            if ($cascade) {
                $motion += @(($vr-$err).ToString('F1',$culture),([int]$fields[50]/1000).ToString('F3',$culture),$referencePath.ToString('F3',$culture))
            }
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
                if ($fastZero) {
                    # Durchgehend ab Freigabe integrieren, auch beim Wechsel
                    # vom Nullabgleich in die Fahrt kein neuer Winkelursprung.
                    $gyroAngle += $gyro[$i]*$mpuInterval/1000
                    $motion += @($gyroAngle.ToString('F3',$culture),
                        ([int]$fields[4]/100-$gyroAngle).ToString('F3',$culture))
                }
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
    }
    if ((Read-BaliLine) -cne "END BALi $expected") { throw 'Abschluss oder Zeilenzahl fehlt.' }
} finally {
    if ($reader) { $reader.Dispose() }
}

if ($accelTest -and $expected) {
    $rows=@($csv | ConvertFrom-Csv -Delimiter ';')
    if ($sync88) {
        $windows88=@($rows | Where-Object { $_.SyncTreffer -in '0','1','2' })
        $confirmed88=@($windows88 | Where-Object { $_.SyncTreffer -eq '2' })
        $summary.Add("V388 SYNC Fenster $($windows88.Count) | davon mit Doppelbeleg $($confirmed88.Count) | Modus $mode88")
    }
    foreach ($line in (Measure-BaliCentering $rows)) { $summary.Add($line) }
    if ($summary[0] -like 'Bala-V3.6[89] *' -or ($summary[0] -like 'Bala-V3.7[0123456789] *' -or ($summary[0] -like 'Bala-V3.8[0123456789] *' -or ($summary[0] -like 'Bala-V3.9[0123456789] *' -or ($summary[0] -like 'Bala-V3.100 *' -or $summary[0] -like 'Bala-V4.0[12345] *'))))) {
        foreach ($line in (Measure-BaliBias68 $rows $culture ([int]$refBias+$deltaBias))) { $summary.Add($line) }
        if ($tipMs) {
            $kickRows=@($rows | Where-Object { [int]$_.ms -ge $tipMs })
            $minimum=$kickRows | Sort-Object { [double]::Parse($_.Pitch_Grad,$culture) } | Select-Object -First 1
            $firstCatch=$kickRows | Where-Object { $_.KippPhase -eq 'Abfangen' } | Select-Object -First 1
            if ($v387 -and $profileMs) { $summary.Add("Fahrfreigabe bei -6 Grad nach $($profileMs-$tipMs) ms | Fanggrenze -10 Grad") }
            if ($firstCatch) { $summary.Add("Fangzeit $([int]$firstCatch.ms-$tipMs) ms nach Impulsstart") }
            if ($minimum) { $summary.Add("Pitchminimum gesamt $($minimum.Pitch_Grad) Grad nach $([int]$minimum.ms-$tipMs) ms") }
            $proof=@($kickRows | Where-Object { $_.Treffer -ne '' })
            if ($translationMs) {
                $r=$proof[-1]
                $summary.Add("Translation bestaetigt nach $($translationMs-$profileMs) ms | Achse/TOF $($r.VAchseFenster_mm_s)/$($r.VTOFFenster_mm_s) mm/s | Weg $($r.Istweg_mm) mm | a $($r.AAchse_mm_s2) mm/s2")
            } else { $summary.Add("Keine Aufrichtfreigabe | $($proof.Count) auswertbare Fenster") }
        }
    }
    if ($profile -eq 'Mechanik') {
        # Rohdaten auch bei fehlender Anregung oder einer Auswertestoerung sichern.
        try {
            . (Join-Path $PSScriptRoot 'Mechanik.ps1')
            if ($v377) {
                $mechanicsTrace=@(Get-BaliMechanicsTrace $rows $mechanicsMs)
                foreach ($line in (Measure-BaliTrace $mechanicsTrace)) { $summary.Add($line) }
            }
            if ($mech75) {
                $summary.Add('Mechanik: Radkreis aus IC-Positionen und Reglerparametern rekonstruiert. VBalance ist die Abweichung vom Profil.')
            }
            # V3.76: Belastete Hoehe aus der Firmware, Rollradius separat aus TOF.
            $axleHeightMm=0
            if (($summary[0] -like 'Bala-V3.7[6789] *' -or ($summary[0] -like 'Bala-V3.8[0123456789] *' -or ($summary[0] -like 'Bala-V3.9[0123456789] *' -or ($summary[0] -like 'Bala-V3.100 *' -or $summary[0] -like 'Bala-V4.0[12345] *'))))) {
                $tire=$summary | Where-Object { $_ -like 'Reifen | *' } | Select-Object -First 1
                if (!$tire -or $tire -notmatch '^Reifen \| Eindruck um (\d+) \| Kontakt um (\d+) \| Achshoehe um ([1-9]\d*)$') { throw 'Reifengeometrie fehlt.' }
                $axleHeightMm=[int]$Matches[3]/1000.0
                $summary.Add("Kontaktlaenge $([int]$Matches[2]/1000.0) mm, Achshoehe $axleHeightMm mm. 3-mm-Nachweis im 49-ms-Raster, einschliesslich Sensorverzug.")
            }
            foreach ($line in (Measure-BaliMechanics $rows $mechanicsMs $WheelInertia $holds $rampsM $peakSpeedM $axleHeightMm $pairName)) { $summary.Add($line) }
        } catch { $summary.Add("Mechanikauswertung fehlgeschlagen: $_") }
    }
    foreach ($line in (Measure-BaliPitch $rows)) { $summary.Add($line) }
    if ($abTest -and $caughtMs -and $profile -eq 'Stand') {
        # Gleiche Frequenzanalyse auch ohne den Abfangvorgang.
        $steady=@($rows | Where-Object { $_.Phase -eq 'Balance' })
        foreach ($line in (Measure-BaliPitch $steady 0)) { $summary.Add("Balance $line") }
    }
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
                $direction = [Math]::Sign($targets[$k])
                # Kurztest wird erst nach dem Bremsen durch die Firmware bewertet.
                if ($targets[$k] -in -8,-4) { $tofText += ' (inkl. Bremsweg siehe Kurztest)' }
                else { $tofText += if ($dx*$direction -ge 8 -and $part.Axle*$direction -gt 0) { ' (Weg OK)' } else { ' (Weg/Richtung pruefen)' } }
            }
        }
        if (!$rampTest) { $part.Applied = $part.Model*$feed }
        $rms = [Math]::Sqrt($part.SumSq/$part.Count)
        $summary.Add(('{0} ({1}/143): Achse {2:F1} mm | TOF {3} | Modell {4:F1} mm, aufgeschaltet {5:F1} mm | RMS v-Fehler {6:F1} mm/s' -f
            $phases[$k],$part.Count,$part.Axle,$tofText,$part.Model,$part.Applied,$rms))
    }
}

# V3.28: Vergleich mit V3.27 auch bei Abbruch vor der Fahrt.
if ($fastZero -and $nf) {
    $nullRows = $fastRows | ConvertFrom-Csv -Delimiter ';'
    foreach ($line in (Measure-BaliVibration $nullRows 'Null' 400 1700)) { $summary.Add($line) }
    if ($phaseTest) {
        $slowRows = $zeros | ConvertFrom-Csv -Delimiter ';'
        if ($wheelTest) {
            $wheelLines = @(Get-BaliWheels $nullRows $mmPerStep $radiusMm)
            $wheelData = $wheelLines | ConvertFrom-Csv -Delimiter ';'
            foreach ($line in (Measure-BaliWheels $wheelData $slowRows)) { $summary.Add($line) }
        }
        foreach ($line in (Measure-BaliPhases $nullRows $slowRows 'Phase')) { $summary.Add($line) }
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
    if ($fastZero) {
        # Ab V3.27 einheitliche Spektren fuer Fahrt und Nullabgleich.
        $driveRows = $csv | ConvertFrom-Csv -Delimiter ';'
        foreach ($line in (Measure-BaliVibration $driveRows 'Fahrt' 1 0)) { $summary.Add($line) }
        if ($phaseTest) {
            foreach ($line in (Measure-BaliPhases $driveRows $null 'Fahrphase')) { $summary.Add($line) }
        }
    } elseif ($uniform -and $n -ge 286) {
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
if ($v377) {
    $base+="_$vehicle"
    if ($pairName) { $base+="_Paar$pairName" }
}
if ($longTest) { $base+="_${profile}" }
if ($abTest) { $base+="_$variant" }
$text = $summary -join [Environment]::NewLine
$report = @($summary) + @('', 'Parametersaetze') + @($parameters)
if ($hasTft) { $report += @('', 'TFT-Laufzeiten') + @($tft) }
[IO.File]::WriteAllLines("$base.txt", [string[]]$report, [Text.Encoding]::UTF8)
# Ohne Motorfahrt ist die MPU-Reihe die Hauptdatei. Dadurch bekommt
# auch ein fehlgeschlagener Vorzeichentest eine auswertbare CSV.
if ($hasMpu -and $expected -eq 0) { $csv = $mpu }
$saveMain=(!$compact -or $expected -or $hasMpu)
if ($saveMain) { [IO.File]::WriteAllLines("$base.csv", $csv.ToArray(), [Text.Encoding]::UTF8) }
if ($v378 -and $pairName -and $mechanicsTrace) {
    $mechanicsTrace | Export-Csv -LiteralPath ($base+'_Mechanik49ms.csv') -NoTypeInformation -Encoding UTF8 -Delimiter ';'
}
if ($fastZero -and $nf) {
    [IO.File]::WriteAllLines("${base}_Null7ms.csv", $fastRows.ToArray(), [Text.Encoding]::UTF8)
    if ($wheelTest) {
        [IO.File]::WriteAllLines("${base}_Rad14ms.csv", [string[]]$wheelLines, [Text.Encoding]::UTF8)
        if (!$Compact) { Write-Host "Radpositionen und Kippkorrektur: ${base}_Rad14ms.csv" }
    }
    if (!$Compact) { Write-Host "Pitch und PD: ${base}_Null7ms.csv" }
}
if ($zeroTest) {
    [IO.File]::WriteAllLines("${base}_Null.csv", $zeros.ToArray(), [Text.Encoding]::UTF8)
    if (!$Compact) { Write-Host "Nulllage: ${base}_Null.csv" }
}
if ($hasStart) {
    [IO.File]::WriteAllLines("${base}_Start.csv", $startRows.ToArray(), [Text.Encoding]::UTF8)
    if (!$Compact) { Write-Host "Startphase: ${base}_Start.csv" }
}
if ($hasMpu -and $expected -gt 0) {
    [IO.File]::WriteAllLines("${base}_MPU.csv", $mpu.ToArray(), [Text.Encoding]::UTF8)
    if (!$Compact) { Write-Host "MPU-Vorpruefung: ${base}_MPU.csv" }
}
if ($hasTft) {
    [IO.File]::WriteAllLines("${base}_TFT.csv", $tft.ToArray(), [Text.Encoding]::UTF8)
    if (!$Compact) { Write-Host "TFT-Laufzeiten: ${base}_TFT.csv" }
}
# Vergleich erst nach dem Sichern der Rohdaten. Eine in Excel geoeffnete
# Tabelle darf den naechsten seriellen Empfang nicht blockieren.
if ($gyroTest -and $expected) {
    try {
        $comparison=(Update-BaliComparison $folder.FullName) -join [Environment]::NewLine
        $text+=[Environment]::NewLine+$comparison
    } catch { if ($Compact) { Write-BaliCompact "Parametervergleich nicht aktualisiert." } else { Write-Warning "Parametervergleich nicht aktualisiert: $_" } }
}
Show-BaliTest $text $base
if (!$Compact) {
    if ($saveMain) { Write-Host "Gespeichert: $base.txt und $base.csv" }
    else { Write-Host "Gespeichert: $base.txt" }
}
if (!$NoClipboard) {
    try {
        Set-Clipboard -Value $text
        if ($Compact) { Write-BaliCompact "Diagnose kopiert." } else { Write-Host 'Kurzdiagnose kopiert. Mit Strg+V in den Chat einfuegen.' }
    } catch {
        if ($Compact) { Write-BaliCompact "Zwischenablage nicht verfuegbar." } else { Write-Warning 'Zwischenablage nicht verfuegbar. Kurzdiagnose bitte aus der TXT-Datei kopieren.' }
    }
}
}

# V3.41: Ein fester Ausschnitt je Lauf vermeidet einen Vorteil fuer
# fruehe Abbrueche. Die Positionsdifferenzen liegen ganz im Fenster.
function Get-BaliRunStats($data) {
    $de=[Globalization.CultureInfo]::GetCultureInfo('de-DE')
    $first=$data[0]
    # Stand und Fahrt sowie alte 5-s-Referenzen streng trennen.
    $long=$null -ne $first.PSObject.Properties['Profil']
    $duration=Get-BaliDuration $first
    $kind=if ($first.Dauer_ms -and $first.Profil -eq 'Fahrt') { 'Rueck25' }
          elseif ($long) { $first.Profil+($duration/1000)+'s' } else { 'Stand5s' }
    # V3.45 getrennt von den alten Messungen mit 200 mA auswerten.
    if ($first.PSObject.Properties['Strom_erwartet']) {
        $version=if ($first.Firmware) { $first.Firmware } else { 'V3.45' }
        $kind+=" $version $($first.Motor_LR)"
        if ($first.PSObject.Properties['Paar']) {
            if ($first.Paar) { $kind="Mechanik $($first.Paar) $version $($first.Fahrzeug)" }
            if ($first.Paar -and $first.Firmware -in 'V3.87','V3.88','V3.89','V3.90','V3.91','V3.92','V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') { $kind+=" Anlauf $($first.AnlaufKd_pct)%" }
            $kind+=" MPU $($first.Montage_cGrad) cGrad"
        }
    }
    $done=if ($long -and $first.Profil -eq 'Kippgrenze') { $first.Ergebnis -eq 'Kipptest beendet' }
          elseif ($long) { [int]$data[-1].ms -ge $duration -and $first.Ergebnis -in 'Standtest beendet','Fahrtest beendet','Mechanik beendet','Impulse beendet' }
          else { $first.Ergebnis -eq 'Standtest beendet' -and $data.Count -eq 715 }
    $stats=[ordered]@{
        Lambda1bis6=$null; R2_1bis6=$null; RMS_D_Eff=$null; RMS_Reduktion_pct=$null
        Sperre_pct=$first.Sperre_pct; Kv_1_s=$first.Kv_1_s; FF_Prozent=$first.FF_Prozent; Kompensation_pct=$null; Wegwirkungsgrad_pct=$null
        Profil=$kind; Achse_mm=$null; TOF_mm=$null; Wegfehler_mm=$null; Hysterese=1; Ziel_pro_s=$null; IC_pro_s=$null; Sperrfolgen_pro_s=$null; Sperrtakte_pro_s=$null
        Spaet=$null; Trend=$null
        Kp=[int]$first.Kp; Kd=[int]$first.Kd; Alpha=$first.Alpha
        Start=[double]::Parse($first.Pitch_Grad,$de)
        Ende=[int]$done
        Fenster=0; Sigma=$null; Wachstum=$null; Faktor=$null; DP=$null
        Rad=$null; LimitV=$null
        Lambda_1_s=$null; Verdopplung_s=$null; Halbwert_s=$null
        DP_Ende=$null; PitchSS_Grad=$null
    }
    if ($first.Firmware -in 'V3.56','V3.57','V3.58','V3.59','V3.60','V3.61','V3.62','V3.63','V3.64','V3.65','V3.66','V3.67','V3.68','V3.69','V3.70','V3.71','V3.72','V3.73','V3.74','V3.75','V3.76','V3.77','V3.78','V3.79','V3.80','V3.81','V3.82','V3.83','V3.84','V3.85','V3.86','V3.87','V3.88','V3.89','V3.90','V3.91','V3.92','V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') {
        # V3.77: Nur vollstaendige Richtungen vergleichen. Das Zeitfenster
        # fuer die Strecken entspricht der Auswertung in Mechanik.ps1.
        if ($first.Firmware -in 'V3.77','V3.78','V3.79','V3.80','V3.81','V3.82','V3.83','V3.84','V3.85','V3.86','V3.87','V3.88','V3.89','V3.90','V3.91','V3.92','V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05' -and $first.Paar) {
            $stats.FF_Prozent='100'
            foreach ($slot in 1,2) {
                $part=@($data | Where-Object { $_.Fahrphase -eq "M$slot" })
                if (!$part.Count) { continue }
                $period=if ($first.Firmware -eq 'V3.86') {4800} elseif ($first.Firmware -in 'V3.83','V3.84','V3.85') {2800} else {1400}
                if ($first.Firmware -in 'V3.87','V3.88','V3.89','V3.90','V3.91','V3.92','V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') { $period=[int]$first.M1Dauer_ms }
                $tail=if ($first.Firmware -in 'V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') {2500} elseif ($first.Firmware -in 'V3.87','V3.88','V3.89','V3.90','V3.91','V3.92','V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') {1100} elseif ($first.Firmware -eq 'V3.86') {1400} else {$period}
                $t0=$duration-$period-$tail+$period*($slot-1)
                if ($first.Firmware -in 'V3.86','V3.87','V3.88','V3.89','V3.90','V3.91','V3.92','V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') { $period=700 }
                if ($first.Firmware -in 'V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') { $period=2500 }
                if ([int]$part[-1].ms -lt $t0+$period-20) { continue }
                $ff=$pd=0.0
                foreach ($r in $part) {
                    if (!$r.VRadSoll_mm_s) { continue }
                    $dt=[int]$r.Regler_dt_ms/1000.0
                    $ff+=$dt*[double]::Parse($r.VFF_mm_s,$de)
                    $pd+=$dt*[double]::Parse($r.VPD_mm_s,$de)
                }
                $stats["PD$($slot)_mm"]=$pd
                $stats["RadSoll$($slot)_mm"]=$ff+$pd
                $pre=@($data | Where-Object { $_.TOFAchse_mm -and [int]$_.ms -ge $t0-200 -and [int]$_.ms -le $t0 })
                $post=@($data | Where-Object { $_.TOFAchse_mm -and [int]$_.ms -ge $t0+$period-200 -and [int]$_.ms -le $t0+$period })
                if ($pre.Count -lt 3 -or $post.Count -lt 3) { continue }
                foreach ($col in 'Radweg_mm','WegAchse_mm','TOFAchse_mm') {
                    $d=0.0
                    foreach ($r in $post) { $d+=[double]::Parse($r.$col,$de)/$post.Count }
                    foreach ($r in $pre) { $d-=[double]::Parse($r.$col,$de)/$pre.Count }
                    if ($col -eq 'TOFAchse_mm') { $d=-$d }
                    $stats["M$($slot)_$col"]=$d
                }
            }
        }
        $notchStats=Get-BaliNotchStats $data $de
        if ($notchStats) {
            $stats.Lambda1bis6=$notchStats.Rate; $stats.R2_1bis6=$notchStats.R2
            $stats.RMS_D_Eff=$notchStats.RMS[3]; $stats.RMS_Reduktion_pct=$notchStats.Reduction
        }
    }
    if ($done -and $first.Dauer_ms -and $first.Profil -eq 'Fahrt') {
        $rev=Get-BaliReverseResult $data $de
        if ($rev) {
            $stats.Kompensation_pct=$rev.Kompensation; $stats.Wegwirkungsgrad_pct=$rev.Wirkungsgrad
            $stats.Achse_mm=$rev.Achse; $stats.TOF_mm=$rev.TOF; $stats.Wegfehler_mm=$rev.Fehler
        }
    }
    if ($long) {
        $turns=Get-BaliTurns $data
        $stats.Hysterese=$turns.H
        $stats.Ziel_pro_s=$turns.Goals; $stats.IC_pro_s=$turns.Positions
        $stats.Sperrfolgen_pro_s=$turns.Blocks; $stats.Sperrtakte_pro_s=$turns.Held
    }
    # Auch abgebrochene Laeufe auswerten, bevor die 2-s-Grenze greift.
    if ($long) {
        $fit=Get-BaliAmplitudeGrowth $data $de
        if ($fit) {
            $stats.Lambda_1_s=$fit.Rate
            $stats.Verdopplung_s=$fit.DoubleTime
            $stats.Halbwert_s=$fit.HalfTime
        }
        $window=Get-BaliEndWindow $data $de
        if ($window) {
            $stats.DP_Ende=$window.DP
            $stats.PitchSS_Grad=$window.Max-$window.Min
        }
    }
    if ($done -and $long) {
        if ($first.Profil -eq 'Stand' -and $first.Firmware -in 'V3.77','V3.78','V3.79','V3.80','V3.81','V3.82','V3.83','V3.84','V3.85','V3.86','V3.87','V3.88','V3.89','V3.90','V3.91','V3.92','V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') {
            $final=Get-BaliStandEnd $data
            if ($final) { $stats.Sigma3s_Grad=$final.Sigma; $stats.Drift3s_Grad_s=$final.Slope; $stats.StandOK=[int]$final.OK }
        }
        $tail=Get-BaliTail $data
        if ($tail) { $stats.Spaet=$tail.Sigma; $stats.Trend=$tail.Trend }
    }
    if ([int]$data[-1].ms -lt 1993) { return [pscustomobject]$stats }
    $prev=@{}; $sigma=@()
    $sum=$sq=$p2=$d2=$path=$hits=$n=0.0
    foreach ($t in 500,1000,1500) {
        $sx=$xx=$cnt=0.0
        foreach ($r in $data) {
            if ([int]$r.ms -lt $t -or [int]$r.ms -ge $t+500) { continue }
            $x=[double]::Parse($r.Pitch_Grad,$de)
            $sx+=$x; $xx+=$x*$x; $cnt++
            $p2+=[Math]::Pow([double]$r.P_mm_s2,2)
            $d2+=[Math]::Pow([double]$r.D_mm_s2,2)
            $hits+=[int]$r.LimitV
            if ($prev.ContainsKey($r.Rad)) { $path+=[Math]::Abs([int]$r.Pos_Schritte-$prev[$r.Rad]) }
            $prev[$r.Rad]=[int]$r.Pos_Schritte
        }
        if (!$cnt) { return [pscustomobject]$stats }
        $sigma+=[Math]::Sqrt([Math]::Max(0.0,$xx/$cnt-[Math]::Pow($sx/$cnt,2)))
        $sum+=$sx; $sq+=$xx; $n+=$cnt
    }
    $stats.Fenster=1
    $stats.Sigma=[Math]::Sqrt([Math]::Max(0.0,$sq/$n-[Math]::Pow($sum/$n,2)))
    $stats.Wachstum=$sigma[2]-$sigma[0]
    if ($sigma[0] -ge 0.001) { $stats.Faktor=$sigma[2]/$sigma[0] }
    if ($p2 -gt 0) { $stats.DP=[Math]::Sqrt($d2/$p2) }
    $stats.Rad=$path*345.575/3200/2
    $stats.LimitV=100*$hits/$n
    [pscustomobject]$stats
}

# Dateien mit identischem Inhalt (B1-Wiederholung) nur einmal zaehlen.
# Bei Dauerempfang nur neue oder geaenderte Messungen erneut einlesen.
$script:learnCache=@{}
function Update-BaliComparison($directory) {
    $de=[Globalization.CultureInfo]::GetCultureInfo('de-DE')
    $seen=@{}
    $runs=foreach ($file in Get-ChildItem -LiteralPath $directory -Filter 'LearnDist_*_B.csv' -File) {
        $key="$($file.FullName)|$($file.LastWriteTimeUtc.Ticks)|$($file.Length)"
        if (!$script:learnCache.ContainsKey($key)) {
            $header=Get-Content -LiteralPath $file.FullName -TotalCount 1
            if ($header -notlike 'ms;Regler_dt_ms;*;Kp;Kd;Alpha;Ergebnis*') { continue }
            $data=@(Import-Csv -LiteralPath $file.FullName -Delimiter ';')
            if (!$data.Count) { continue }
            $sha=[Security.Cryptography.SHA256]::Create()
            try { $digest=[BitConverter]::ToString($sha.ComputeHash([IO.File]::ReadAllBytes($file.FullName))) }
            finally { $sha.Dispose() }
            $script:learnCache[$key]=@{
                Hash=$digest
                Stat=Get-BaliRunStats $data
            }
        }
        $item=$script:learnCache[$key]
        if (!$seen.ContainsKey($item.Hash)) {
            $seen[$item.Hash]=$true
            $item.Stat
        }
    }
    if (!$runs) { return 'Noch keine Standtests mit Kp und Kd im Ordner.' }
    $table=foreach ($group in ($runs | Group-Object Profil,Kp,Kd,Alpha,Hysterese,Kv_1_s,Sperre_pct,FF_Prozent)) {
        $g=$group.Group
        $result=[ordered]@{
            Profil=$g[0].Profil; Kp=$g[0].Kp; Kd=$g[0].Kd; Alpha=$g[0].Alpha; Hysterese=$g[0].Hysterese; Kv_1_s=$g[0].Kv_1_s; Sperre_pct=$g[0].Sperre_pct; FF_Prozent=$g[0].FF_Prozent; Laeufe=$g.Count
            Beendet=[int]($g | Measure-Object Ende -Sum).Sum
            Fenster=[int]($g | Measure-Object Fenster -Sum).Sum
        }
        foreach ($field in 'Sigma3s_Grad','Drift3s_Grad_s','StandOK','PD1_mm','RadSoll1_mm','M1_Radweg_mm','M1_WegAchse_mm','M1_TOFAchse_mm','PD2_mm','RadSoll2_mm','M2_Radweg_mm','M2_WegAchse_mm','M2_TOFAchse_mm','Lambda1bis6','R2_1bis6','RMS_D_Eff','RMS_Reduktion_pct','Kompensation_pct','Wegwirkungsgrad_pct','Achse_mm','TOF_mm','Wegfehler_mm','Ziel_pro_s','IC_pro_s','Sperrfolgen_pro_s','Sperrtakte_pro_s','Start','Sigma','Wachstum','Faktor','DP','Rad','LimitV','Spaet','Trend','Lambda_1_s','Verdopplung_s','Halbwert_s','DP_Ende','PitchSS_Grad') {
            $values=@($g | Where-Object { $_.PSObject.Properties[$field] -and $null -ne $_.$field })
            $result[$field]=if ($values.Count) {
                ($values | Measure-Object $field -Average).Average.ToString('F3',$de)
            } else { '-' }
        }
        $result.N_Lambda=@($g | Where-Object { $null -ne $_.Lambda_1_s }).Count
        $result.N_Halbwert=@($g | Where-Object { $null -ne $_.Halbwert_s }).Count
        $result.N_Verdopplung=@($g | Where-Object { $null -ne $_.Verdopplung_s }).Count
        # Stichprobenstreuung zwischen Wiederholungen, einzeln nicht schaetzbar.
        $late=@($g | Where-Object { $null -ne $_.Spaet })
        $result.Streuung=if ($late.Count -gt 1) {
            $avg=($late | Measure-Object Spaet -Average).Average
            $ss=0.0
            foreach ($trial in $late) { $ss+=[Math]::Pow($trial.Spaet-$avg,2) }
            [Math]::Sqrt($ss/($late.Count-1)).ToString('F3',$de)
        } else { '-' }
        $result.AbbruchProzent=(100*(1-$result.Beendet/$g.Count)).ToString('F1',$de)
        [pscustomobject]$result
    }
    $table=@($table | Sort-Object Profil,Kp,Kd,Hysterese,Kv_1_s,{[int]$_.Sperre_pct},{[int]$_.FF_Prozent})
    $lines=if ($PSVersionTable.PSVersion.Major -lt 6) {
        @($table | ConvertTo-Csv -NoTypeInformation -Delimiter ';')
    } else { @($table | ConvertTo-Csv -Delimiter ';') }
    [IO.File]::WriteAllLines((Join-Path $directory 'Parametervergleich.csv'),[string[]]$lines,[Text.Encoding]::UTF8)
    'Parametervergleich | Mittelwerte 500-2000 ms | Start in Grad ueber alle Laeufe'
    'Spaet/Trend: letzte 2 s vollstaendiger 10/15-s-Laeufe | Streuung: Sigma zwischen Wiederholungen'
    'Sigma [Grad], Wachstum [Grad/s], Faktor, DP = RMS D/P, Rad abs. je Rad [mm], LimitV [%]'
    'Letzte 1,5 s: Lambda [1/s], Verdopplung oder Halbwert [s] bei R2 >= 0,80, D/P und Pitch Spitze-Spitze [Grad]. N = Anzahl je Mittelwert.'
    # Alle Spalten auch in einer schmalen Konsole und der Zwischenablage.
    foreach ($line in $lines) { $line.Replace('"','').Replace(';',' | ') }
}


if ($Compare) {
    $comparison=(Update-BaliComparison $OutputDirectory) -join [Environment]::NewLine
    Write-Host $comparison
    if (!$NoClipboard) { Set-Clipboard -Value $comparison }
    return
}

# Offline-Mitschnitte auch bei Aufruf ueber die CMD genau einmal verarbeiten.
if ($InputFile) {
    # Serien-CSV mit ihren echten, gegebenenfalls verspaeteten M2-Zeiten.
    if ($InputFile -like '*.csv' -and (Get-Content -LiteralPath $InputFile -TotalCount 1) -like '*SerieNr*StartM2_ms*') {
        . (Join-Path $PSScriptRoot 'Mechanik.ps1')
        $data=@(Import-Csv -LiteralPath $InputFile -Delimiter ';')
        if (!$data.Count) { throw 'Keine Serienwerte.' }
        $text=(Measure-BaliSeries $data) -join [Environment]::NewLine
        Write-Host $text
        if (!$NoClipboard) { Set-Clipboard -Value $text }
        return
    }
    # V3.36: Auch eine bereits gespeicherte Standtest-CSV auswerten.
    if ($InputFile -like '*.csv' -and (Get-Content -LiteralPath $InputFile -TotalCount 1) -like 'ms;Regler_dt_ms;*') {
        $data=@(Import-Csv -LiteralPath $InputFile -Delimiter ';')
        if ($data.Count -and $data[0].Firmware -in 'V3.77','V3.78','V3.79','V3.80','V3.81','V3.82','V3.83','V3.84','V3.85','V3.86','V3.87','V3.88','V3.89','V3.90','V3.91','V3.92','V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05' -and $data[0].Paar) {
            . (Join-Path $PSScriptRoot 'Mechanik.ps1')
            $pair=$data[0].Paar
            $ramp=if ($pair -eq 'C') { 360 } else { 180 }
            $hold=@{A=280;B=540;C=360}[$pair]
            $peak=26
            if ($data[0].Firmware -in 'V3.82','V3.83','V3.84','V3.85','V3.86','V3.87','V3.88','V3.89','V3.90','V3.91','V3.92','V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05' -or ($data[0].Firmware -in 'V3.79','V3.80','V3.81' -and $data[0].Fahrzeug -eq 'AMIS30624')) {
                $peak=12
                $ramp=if ($pair -in 'C','D','E') { 160 } else { 100 }
                $hold=@{A=0;B=60;C=0;D=80;E=160}[$pair]
                if ($data[0].Firmware -in 'V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') { $ramp*=7; $hold*=7 }
            }
            $start=if ($data | Where-Object { $_.Fahrphase -eq 'M1' } | Select-Object -First 1) { [int]$data[0].Dauer_ms-2800 } else { 0 }
            if ($data[0].Firmware -in 'V3.78','V3.79','V3.80','V3.81','V3.82','V3.83','V3.84','V3.85','V3.86','V3.87','V3.88','V3.89','V3.90','V3.91','V3.92','V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') { $start=[int]$data[0].MechanikStart_ms }
            $trace=@(Get-BaliMechanicsTrace $data $start)
            $analysis=(@(Measure-BaliTrace $trace)+@(Measure-BaliMechanics $data $start $WheelInertia @($hold) @($ramp) $peak 53 $pair)) -join [Environment]::NewLine
        } else { $analysis=(Measure-BaliPitch $data) -join [Environment]::NewLine }
        $analysis=(@($analysis)+@(Measure-BaliCentering $data)) -join [Environment]::NewLine
        Write-Host $analysis
        if (!$NoClipboard) { Set-Clipboard -Value $analysis }
        return
    }
    # Gespeicherte 7-ms-CSV ohne COM-Port auswerten, Messdatei unangetastet lassen.
    if ($InputFile -like '*_Rad14ms.csv') {
        $data = Import-Csv -LiteralPath $InputFile -Delimiter ';'
        $slowFile = $InputFile -replace '_Rad14ms\.csv$','_Null.csv'
        $slowRows = if (Test-Path -LiteralPath $slowFile) { Import-Csv -LiteralPath $slowFile -Delimiter ';' }
        $analysis = (Measure-BaliWheels $data $slowRows) -join [Environment]::NewLine
        Write-Host $analysis
        if (!$NoClipboard) { Set-Clipboard -Value $analysis }
        return
    }
    if ($InputFile -like '*_Null7ms.csv') {
        $rows = Import-Csv -LiteralPath $InputFile -Delimiter ';'
        $analysis = (Measure-BaliVibration $rows 'Null' 400 1700) -join [Environment]::NewLine
        if ($rows[0].Phase) {
            $slowFile = $InputFile -replace '_Null7ms\.csv$','_Null.csv'
            $slowRows = if (Test-Path -LiteralPath $slowFile) { Import-Csv -LiteralPath $slowFile -Delimiter ';' }
            $wheelFile = $InputFile -replace '_Null7ms\.csv$','_Rad14ms.csv'
            if (($null -ne $rows[0].VVor_mm_s -or $null -ne $rows[0].Ziel_Schritte) -and (Test-Path -LiteralPath $wheelFile)) {
                $wheelData=Import-Csv -LiteralPath $wheelFile -Delimiter ';'
                $analysis += [Environment]::NewLine + ((Measure-BaliTravel $wheelData $slowRows) -join [Environment]::NewLine)
            }
            $analysis += [Environment]::NewLine + ((Measure-BaliPhases $rows $slowRows 'Phase') -join [Environment]::NewLine)
        }
        Write-Host $analysis
        if (!$NoClipboard) { Set-Clipboard -Value $analysis }
        return
    }
    Save-BaliBlock ([IO.File]::OpenText((Resolve-Path -LiteralPath $InputFile).ProviderPath))
    return
}
if (!$Port) { $Port = Find-BaliPort }
$serial = [IO.Ports.SerialPort]::new($Port, 460800, 'None', 8, 'One')
try {
    $serial.ReadTimeout = 250
    # V3.51: Reserve fuer einen kompletten 15-s-Block bei langsamem PC.
    $serial.ReadBufferSize = 2097152 # V3.87: Reserve fuer Folgepaare waehrend der Auswertung
    $serial.Open()
    $session = @{Tail=''}
    do {
        $script:screenLines=0
        if ($Compact) { Write-BaliCompact "Warte auf $Port | Q beendet nach dem Test" } else { Write-Host "Warte auf $Port. Lernfahrt starten, im Lernmenue USB erneut waehlen oder am Ergebnisbildschirm B1 druecken." }
        if (!$Compact -and $Continuous) { Write-Host 'Q beendet die Aufzeichnung nach der laufenden Messung.' }
        $data = Receive-BaliBlock $serial $session
        if (!$data) { break }
        # V3.82: Ein defekter Block darf die naechste Messung nicht kosten.
        # Auch die originale BEGIN/END-Folge fuer eine Offline-Diagnose sichern.
        try { Save-BaliBlock ([IO.StringReader]::new($data)) }
        catch {
            $problem=$_.Exception.Message
            $folder=New-Item -ItemType Directory -Force -Path $OutputDirectory
            $rawFile=Join-Path $folder.FullName ("Empfang_$(Get-Date -Format 'yyyyMMdd_HHmmss_fff').raw")
            [IO.File]::WriteAllText($rawFile,$data,[Text.Encoding]::ASCII)
            if ($Compact) {
                Write-BaliCompact $problem
                Write-BaliCompact ("Empfang gesichert in "+[IO.Path]::GetFileName($rawFile))
            } else { Write-Warning "$problem Block gespeichert in $rawFile" }
            if (!$Continuous) { throw }
            if ($Compact) { Write-BaliCompact "Bei Bedarf USB erneut waehlen." } else { Write-Warning 'Warte auf den naechsten Block. Bei Bedarf USB erneut am Fahrzeug waehlen.' }
        }
    } while ($Continuous -and !(Test-BaliQuit))
} finally {
    $serial.Dispose()
}
