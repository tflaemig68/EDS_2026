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
                    Write-Warning "$($Connection.PortName) - 10 s ohne Daten. Abschnitt $section, $lines Zeilen, $($block.Length) Zeichen. Am Ergebnisbildschirm B1 erneut druecken. Warte auf neuen Beginn."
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
            if ($row -cmatch 'BEGIN BALi (?:[1-9]|1[0-9]|2[0-9])$') {
                $row = $Matches[0]
                [void]$block.Clear()
                $lines = 0
                $section = 'Diagnose'
                Write-Host "Empfange $row ..."
            } elseif (!$lines) { continue }
            if ($row -cmatch '^(PARAMETERS|TFT|MPU|START|ZERO|FAST|CSV)( \d+)?$') {
                $section = $row
                Write-Host "Empfang $section"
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
            }
        }
        $previousV=$maxDv=$maxCorrection=$maxRaw=$catchCount=$catchHits=0
        $catchSq=$balanceSq=0.0
    }
    $pattern+='(?:;\d+;-?\d+;-?\d+)?$'
    $capacity=if ($profile) { 1450 } else { 715 }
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
    for ($i=0;$i -lt $expected;$i++) {
        $line=Read-BaliLine
        if ($line -cnotmatch $pattern) { throw "Standtest: Zeile $i defekt." }
        $f=$line.Split(';')
        $ms=[int]$f[0]; $dt=[int]$f[1]; $side=$f[4]
        $pos=[int][int16]$f[5]; $goal=[int][int16]$f[6]
        $lead=$goal-$pos
        if ($dt -lt 1 -or $dt -gt 21 -or ($i -and ($ms-$lastMs -ne $dt -or $side -eq $lastSide)) -or
            [Math]::Abs($lead) -gt $leadMax -or [Math]::Abs([int]$f[9]) -gt 1500 -or
            [Math]::Abs([int]$f[10]) -gt 6000 -or [Math]::Abs([int]$f[11]-100*$goal) -gt 50) {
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
                    $extra+=@($profile,$part,($ref/100).ToString('F2',$de),$f[18])
                    if ($f.Length -eq 22) { $f=$f[0..16]+$f[19..21] }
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
        $csv.Add((@($ms,$dt,([int]$f[2]/1000).ToString('F3',$de),([int]$f[3]/100).ToString('F2',$de),
            $side,$pos,$goal,$lead,$rest,$wheelDt,$speed,$f[7],$f[8],$f[9],
            ([int]$f[10]/100).ToString('F2',$de),([int]$f[11]/100).ToString('F2',$de),
            $flags[0],$flags[1],$flags[2],$tof,$axle,$path)+$extra) -join ';')
    }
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
# Nur komplette 10-s-Laeufe gehen in die Langzeitmittel ein.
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

function Measure-BaliProfile($data,$de) {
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
    foreach ($part in $parts.Keys) {
        $q=$parts[$part]
        $ax=if ($q.X.Count -gt 1) { ($q.X[-1]-$q.X[0]).ToString('F2',$de) } else { '-' }
        $tof=if ($q.Tof.Count -ge 8) {
            (($q.Tof[0..3] | Measure-Object -Average).Average-($q.Tof[-4..-1] | Measure-Object -Average).Average).ToString('F2',$de)
        } else { '-' }
        "$part $($q.Dauer) ms | Weg mm Soll $($q.Soll.ToString('F2',$de)) / Rad $($q.Rad.ToString('F2',$de)) / Achse $ax / TOF $tof"
    }
}

function Measure-BaliGrowth($rows,$de) {
    $end=[int]$rows[-1].ms
    $first=$rows[0]
    $long=$null -ne $first.PSObject.Properties['Profil']
    if ($long) { Measure-BaliProfile $rows $de }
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
        "Pitch $i-$($i+1500) ms (Schaetzung): $peak"
    }
    if (!$first.PSObject.Properties['Phase']) { return }
    if (!$nB) { 'Keine Balancephase erreicht'; return }
    $sdB=[Math]::Sqrt([Math]::Max(0.0,$sqB/$nB-[Math]::Pow($sumB/$nB,2)))
    $pct=100*$vB/$nB
    if ($long) {
        $tail=Get-BaliTail $rows
        $status=if ($end -lt 10000 -or $first.Ergebnis -notin 'Standtest beendet','Fahrtest beendet') { 'abgebrochen' }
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

function Measure-BaliPitch($rows, $skip=500, [switch]$PeakOnly) {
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
    if (!$PeakOnly) {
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
function Save-BaliBlock($reader) {
try {
    do { $line = Read-BaliLine } until ($line -cmatch '^BEGIN BALi (?:[1-9]|1[0-9]|2[0-9])$')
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
    Write-Host 'Pruefe Lernprotokoll ...'
    $summary = [Collections.Generic.List[string]]::new()
    $parameters = [Collections.Generic.List[string]]::new()
    $csv = [Collections.Generic.List[string]]::new()
    while (($line = Read-BaliLine) -cne 'PARAMETERS') {
        if ($summary.Count -ge 46 -or !$line) { throw 'Ungueltige Zusammenfassung.' }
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
    if ($accelTest) {
        # Eigener Standtest ohne Nullfahrt und Geschwindigkeitsprofil.
        $driveTest=$geometry=$zeroTest=$fastZero=$false
        $variant=''
        $caughtMs=0
        # V3.43: Format 29 nennt den Profilstart auf der MPU-Zeitachse.
        $testLabel='Standtest:'
        $profile=''; $profileMs=0
        if ($longTest) {
            $testLabel='Lerntest:'
            $meta=@($summary | Where-Object { $_ -like 'Profil *' })
            if ($summary[0] -notlike 'Bala-V3.43 *' -or $meta.Count -ne 1 -or
                $meta[0] -cnotmatch '^Profil (Stand|Fahrt) \| Dauer 10000 ms \| Ruhig ab (\d+) ms \| Fahrt ab (\d+) ms$') {
                throw 'Profilangabe fehlt oder ist ungueltig.'
            }
            $profile=$Matches[1]; $quietMs=[int]$Matches[2]; $profileMs=[int]$Matches[3]
            if ($profileMs -and ($profile -ne 'Fahrt' -or !$quietMs -or $quietMs -gt $profileMs -or
                $profileMs -lt 3000 -or $profileMs -gt 4000)) { throw 'Fahrfreigabe unplausibel.' }
        }
        if ($abTest) {
            $info=@($summary | Where-Object { $_ -like 'Variante *' })
            if ($info.Count -ne 1 -or $info[0] -cnotmatch '^Variante ([AB]) \| Abfangen bis 3500 ms \| Balance ab (\d+) ms \| Rueckfuehrung 28 ms$') {
                throw 'Variantenkennung fehlt oder ist ungueltig.'
            }
            $variant=$Matches[1]; $caughtMs=[int]$Matches[2]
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
            $gains=if ($gyroTest -and $summary[0] -like 'Bala-V3.4[0123] *') {
                $minKp=if ($summary[0] -like 'Bala-V3.4[23] *') { 4000 } else { 14000 }
                $pdLine=@($summary | Where-Object { $_ -like "$testLabel Pitch-PD *" })
                if ($pdLine.Count -ne 1 -or $pdLine[0] -cnotmatch '^(?:Standtest|Lerntest): Pitch-PD KP (\d{4,5}) KD (\d{3,4}) ') {
                    throw 'Learn-Parametersatz fehlt oder ist ungueltig.'
                }
                $learnKp=[int]$Matches[1]
                if ($learnKp -lt $minKp -or $learnKp -gt 22000 -or $learnKp%250) {
                    throw 'Learn-Kp ausserhalb des Einstellrasters.'
                }
                $learnKd=[int]$Matches[2]
                if ($summary[0] -like 'Bala-V3.4[123] *') {
                    if ($learnKd -lt 800 -or $learnKd -gt 1800 -or $learnKd%50) {
                        throw 'Learn-Kd ausserhalb des Einstellrasters.'
                    }
                } elseif ($learnKd -ne 1536) { throw 'V3.40 erwartet Kd 1536.' }
                "$learnKp KD $learnKd"
            }
            elseif ($gyroTest -and $summary[0] -like 'Bala-V3.39 *') { '17000 KD 1536' }
                elseif ($gyroTest -or $variant -eq 'A') { '21330 KD 1536' } else { '17810 KD 1760' }
            if ($caughtMs -gt 3500 -or $summary -cnotcontains "$testLabel Pitch-PD KP $gains | a/v/Vorlauf max 1500 mm/s2 / 60 mm/s / 16 Schritte | aeussere Regler aus") {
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
    foreach ($line in (Measure-BaliPitch $rows)) { $summary.Add($line) }
    if ($abTest -and $caughtMs -and $profile -ne 'Fahrt') {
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
if ($fastZero -and $nf) {
    [IO.File]::WriteAllLines("${base}_Null7ms.csv", $fastRows.ToArray(), [Text.Encoding]::UTF8)
    if ($wheelTest) {
        [IO.File]::WriteAllLines("${base}_Rad14ms.csv", [string[]]$wheelLines, [Text.Encoding]::UTF8)
        Write-Host "Radpositionen und Kippkorrektur: ${base}_Rad14ms.csv"
    }
    Write-Host "Pitch und PD: ${base}_Null7ms.csv"
}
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
# Vergleich erst nach dem Sichern der Rohdaten. Eine in Excel geoeffnete
# Tabelle darf den naechsten seriellen Empfang nicht blockieren.
if ($gyroTest -and $expected) {
    try {
        $comparison=(Update-BaliComparison $folder.FullName) -join [Environment]::NewLine
        $text+=[Environment]::NewLine+$comparison
    } catch { Write-Warning "Parametervergleich nicht aktualisiert: $_" }
}
Write-Host $text
if ($saveMain) { Write-Host "Gespeichert: $base.txt und $base.csv" }
else { Write-Host "Gespeichert: $base.txt" }
if (!$NoClipboard) {
    try {
        Set-Clipboard -Value $text
        Write-Host 'Kurzdiagnose kopiert. Mit Strg+V in den Chat einfuegen.'
    } catch {
        Write-Warning 'Zwischenablage nicht verfuegbar. Kurzdiagnose bitte aus der TXT-Datei kopieren.'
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
    $kind=if ($long) { $first.Profil+'10s' } else { 'Stand5s' }
    $done=if ($long) { [int]$data[-1].ms -ge 10000 -and $first.Ergebnis -in 'Standtest beendet','Fahrtest beendet' }
          else { $first.Ergebnis -eq 'Standtest beendet' -and $data.Count -eq 715 }
    $stats=[ordered]@{
        Profil=$kind; Spaet=$null; Trend=$null
        Kp=[int]$first.Kp; Kd=[int]$first.Kd; Alpha=$first.Alpha
        Start=[double]::Parse($first.Pitch_Grad,$de)
        Ende=[int]$done
        Fenster=0; Sigma=$null; Wachstum=$null; Faktor=$null; DP=$null
        Rad=$null; LimitV=$null
    }
    if ($done -and $long) {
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
    $table=foreach ($group in ($runs | Group-Object Profil,Kp,Kd,Alpha)) {
        $g=$group.Group
        $result=[ordered]@{
            Profil=$g[0].Profil; Kp=$g[0].Kp; Kd=$g[0].Kd; Alpha=$g[0].Alpha; Laeufe=$g.Count
            Beendet=[int]($g | Measure-Object Ende -Sum).Sum
            Fenster=[int]($g | Measure-Object Fenster -Sum).Sum
        }
        foreach ($field in 'Start','Sigma','Wachstum','Faktor','DP','Rad','LimitV','Spaet','Trend') {
            $values=@($g | Where-Object { $null -ne $_.$field })
            $result[$field]=if ($values.Count) {
                ($values | Measure-Object $field -Average).Average.ToString('F3',$de)
            } else { '-' }
        }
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
    $table=@($table | Sort-Object Profil,Kp,Kd)
    $lines=if ($PSVersionTable.PSVersion.Major -lt 6) {
        @($table | ConvertTo-Csv -NoTypeInformation -Delimiter ';')
    } else { @($table | ConvertTo-Csv -Delimiter ';') }
    [IO.File]::WriteAllLines((Join-Path $directory 'Parametervergleich.csv'),[string[]]$lines,[Text.Encoding]::UTF8)
    'Parametervergleich | Mittelwerte 500-2000 ms | Start in Grad ueber alle Laeufe'
    'Spaet/Trend: letzte 2 s vollstaendiger 10-s-Laeufe | Streuung: Sigma zwischen Wiederholungen'
    'Sigma [Grad], Wachstum [Grad/s], Faktor, DP = RMS D/P, Rad abs. je Rad [mm], LimitV [%]'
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
    # V3.36: Auch eine bereits gespeicherte Standtest-CSV auswerten.
    if ($InputFile -like '*.csv' -and (Get-Content -LiteralPath $InputFile -TotalCount 1) -like 'ms;Regler_dt_ms;*') {
        $analysis=(Measure-BaliPitch @(Import-Csv -LiteralPath $InputFile -Delimiter ';')) -join [Environment]::NewLine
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
$serial = [IO.Ports.SerialPort]::new($Port, 115200, 'None', 8, 'One')
try {
    $serial.ReadTimeout = 250
    # V3.43: Reserve fuer einen kompletten 10-s-Block bei langsamem PC.
    $serial.ReadBufferSize = 262144
    $serial.Open()
    $session = @{Tail=''}
    do {
        Write-Host "Warte auf $Port. Lernfahrt starten oder am Ergebnisbildschirm B1 druecken."
        if ($Continuous) { Write-Host 'Q beendet die Aufzeichnung nach der laufenden Messung.' }
        $data = Receive-BaliBlock $serial $session
        if (!$data) { break }
        Save-BaliBlock ([IO.StringReader]::new($data))
    } while ($Continuous -and !(Test-BaliQuit))
} finally {
    $serial.Dispose()
}
