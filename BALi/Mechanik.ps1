# V3.69: Auswertung nach Motorstopp. Keine Aenderung von Fahrparametern.
# Alle Wege relativ zur Achse. Fester Reflektor, ebener Boden, kein Schlupf.
function Measure-BaliMechanics($rows,[int]$start,[double]$wheelJ=0,$holds=@(100,300,400,100),$ramps=@(400,200,100,200),[int]$peakSpeed=16,[double]$axleHeightMm=0,[string]$pairName='') {
    if (!$start) { 'Mechanik: kein stabiler Start, keine Identifikation.'; return }
    $de=[Globalization.CultureInfo]::GetCultureInfo('de-DE')
    $rad=[Math]::PI/180
    $points=@(foreach ($r in $rows) {
        if (!$r.WegAchse_mm) { continue }
        $tof=if ($r.TOFAchse_mm) { [double]::Parse($r.TOFAchse_mm,$de) } else { $null }
        [pscustomobject]@{T=[int]$r.ms-$start; X=[double]::Parse($r.WegAchse_mm,$de)
            F=$tof; R=[double]::Parse($r.Radweg_mm,$de); P=[double]::Parse($r.Pitch_Grad,$de); W=[double]::Parse($r.GyroZ_korr_Grad_s,$de)}
    })
    $tests=@(); $num=$den=$yy=0.0; $valid=0
    # V3.77: Nur das ausgewaehlte Paar. Aeltere Sammelversuche beibehalten.
    $period=if ($rows[0].Firmware -in 'V3.87','V3.88','V3.89','V3.90','V3.91','V3.92','V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') {[int]$rows[0].M1Dauer_ms} elseif ($rows[0].Firmware -eq 'V3.86') {4800} elseif ($pairName -and $rows[0].Firmware -in 'V3.83','V3.84','V3.85','V3.86','V3.87','V3.88','V3.89','V3.90','V3.91','V3.92','V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') {2800} elseif ($pairName) { 1400 } else { 1150 }
    $slots=if ($pairName) { 2 } else { 8 }
    for ($i=0;$i -lt $slots;$i++) {
        $t0=$i*$period; $ramp=$ramps[[int][Math]::Floor($i/2)]
        $hold=$holds[[int][Math]::Floor($i/2)]
        $brake=$ramp+$hold; $stop=$brake+$ramp
        $sign=if ($i%2) { 1 } else { -1 }
        $goal=$sign*$peakSpeed*$brake/1000.0
        $chunk=@($rows | Where-Object { $_.Fahrphase -eq "M$($i+1)" })
        if (!$chunk.Count) { break }
        # V3.86: Nur die freie Antwort vor der erneuten Ausrichtung bewerten.
        $span=if ($rows[0].Firmware -in 'V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') {2500} elseif ($rows[0].Firmware -in 'V3.86','V3.87','V3.88','V3.89','V3.90','V3.91','V3.92','V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') {700} else {$period}
        $complete=[int]$chunk[-1].ms-$start-$t0 -ge $span-20
        if ($pairName) {
            # Gemeinsame Zeitbasis fuer Profil, begrenzten Pitch-PD-Anteil
            # und die Vorgabe des Radkreises. Teilfahrten separat kennzeichnen.
            $ff=$pd=$target=0.0
            foreach ($r in $chunk) {
                if (!$r.VRadSoll_mm_s) { continue }
                $dt=[int]$r.Regler_dt_ms/1000.0
                $ff+=$dt*[double]::Parse($r.VFF_mm_s,$de)
                $pd+=$dt*[double]::Parse($r.VPD_mm_s,$de)
                $target+=$dt*[double]::Parse($r.VRadSoll_mm_s,$de)
            }
            $label=if ($complete) { 'vollstaendig' } else { 'Teilfahrt' }
            $pct=if ([Math]::Abs($ff) -ge 1) { (-100*$pd/$ff).ToString('F1',$de)+' %' } else { 'n/a' }
            "$pairName M$($i+1) $label | Profil/PD/Rad-Soll $($ff.ToString('F2',$de))/$($pd.ToString('F2',$de))/$($target.ToString('F2',$de)) mm | Kompensation $pct"
        }
        # V3.79: Auch ein vor der Bremse beendeter Versuch liefert eine
        # Rad-Pitch-Antwort. Die kurzen Pulse sind kein Rollradiusversuch.
        if ($pairName) {
            Measure-BaliPulse $points $chunk $t0 $stop $de $start
            if ($peakSpeed -eq 12) { continue }
        }
        if (!$complete) { break }
        $before=@($points | Where-Object { $_.T -le $t0 -and $_.T -ge $t0-200 -and $null -ne $_.F })
        $after=@($points | Where-Object { $_.T -le $t0+$span -and $_.T -ge $t0+$span-200 -and $null -ne $_.F })
        if ($before.Count -lt 3 -or $after.Count -lt 3) { "M$($i+1): zu wenige frische TOF-Werte"; continue }
        $dx=($after | Measure-Object X -Average).Average-($before | Measure-Object X -Average).Average
        $df=($before | Measure-Object F -Average).Average-($after | Measure-Object F -Average).Average
        $p0=($before | Measure-Object P -Average).Average
        # V3.76: Gleiche 3-mm-Schwelle fuer Rad und Translation. Die
        # erste von zwei passenden 49-ms-Proben datiert den Nachweis.
        if ($axleHeightMm -gt 0) {
            $r0=($before | Measure-Object R -Average).Average
            $x0=($before | Measure-Object X -Average).Average
            $f0=($before | Measure-Object F -Average).Average
            $wheelTime=$proofTime=$candidate=$null
            foreach ($pt in $points) {
                $u=$pt.T-$t0
                if ($u -le 0 -or $u -gt $span) { continue }
                $dr=$sign*($pt.R-$r0)
                if ($null -eq $wheelTime -and $dr -ge 3) { $wheelTime=$u }
                $ax=$sign*($pt.X-$x0)
                if ($null -eq $pt.F) { $candidate=$null; continue }
                $tf=$sign*($f0-$pt.F)
                if ($dr -lt 3 -or $ax -lt 3 -or $tf -lt 3 -or [Math]::Abs($ax-$tf) -gt [Math]::Max(2.0,0.3*$ax)) {
                    $candidate=$null
                    continue
                }
                if ($null -ne $candidate -and $u-$candidate -le 70) { $proofTime=$candidate; break }
                $candidate=$u
            }
            # Sollzeit aus der Flaeche unter der Rampe inkl. Plateau.
            $ideal=if ($peakSpeed*$ramp/2000.0 -ge 3) { [Math]::Sqrt(6000.0*$ramp/$peakSpeed) } else { $ramp/2.0+3000.0/$peakSpeed }
            $status=if ($null -eq $wheelTime) { 'Rad unter 3 mm' }
                elseif ($null -eq $proofTime) { "Rad $wheelTime ms, Translation unbestaetigt" }
                else { "Rad $wheelTime ms, Translation $proofTime ms, Differenz $($proofTime-$wheelTime) ms, Abweichung vom Soll $([Math]::Round($proofTime-$ideal)) ms" }
            "M$($i+1) | 3-mm-Nachweis | $status"
        }
        $peak=$ring=$n=$angle=$brakeAngle=$limits=$vl=$vr=$nl=$nr=0
        foreach ($r in $chunk) {
            # Getrennte IC-Geschwindigkeiten zur Plausibilisierung des Geradeauslaufs.
            if ($r.VRad_mm_s -and $r.Rad_dt_ms) {
                $step=[double]::Parse($r.VRad_mm_s,$de)*[int]$r.Rad_dt_ms/1000
                if ($r.Rad -eq 'L') { $vl+=$step; $nl++ } else { $vr+=$step; $nr++ }
            }
            $p=[double]::Parse($r.Pitch_Grad,$de)-$p0
            $peak=[Math]::Max([double]$peak,[Math]::Abs($p))
            $u=[int]$r.ms-$start-$t0
            if ($u -lt $ramp -and [Math]::Abs($p) -gt [Math]::Abs($angle)) { $angle=$p }
            if ($u -ge $brake -and $u -lt $stop -and [Math]::Abs($p) -gt [Math]::Abs($brakeAngle)) { $brakeAngle=$p }
            if ($u -ge $stop -and $u -lt $stop+240) { $ring+=[Math]::Pow([double]::Parse($r.GyroZ_korr_Grad_s,$de),2); $n++ }
            if ([int]$r.LimitA -or [int]$r.LimitV -or [int]$r.LimitPos) { $limits++ }
        }
        if (!$n) { continue }
        $ring=[Math]::Sqrt($ring/$n)
        $rim=($after | Measure-Object R -Average).Average-($before | Measure-Object R -Average).Average
        $ok=[Math]::Abs(0.5*($vl+$vr)-$rim) -le 2 -and $rim*$sign -gt 0 -and $dx*$sign -ge 3 -and $df*$sign -ge 3 -and [Math]::Abs($dx-$df) -le [Math]::Max(2.0,0.3*[Math]::Abs($dx)) -and !$limits -and $nl -and $nr -and [Math]::Abs($vl-$vr) -le 2
        if ($ok) { $num+=$dx*$df; $den+=$dx*$dx; $yy+=$df*$df; $valid++ }
        # Dimensionslos, Wegfehler relativ zum jeweiligen Sollweg. Gleiche
        # 240 ms Nachlauf fuer alle Rampen. Keine Empfehlung aus Einzelrichtung.
        $cost=([Math]::Abs($dx-$goal)+[Math]::Abs($df-$goal))/(2*[Math]::Abs($goal))+$peak/10+$ring/20
        $tests+=[pscustomobject]@{Pair=[Math]::Floor($i/2);Ramp=$ramp;Hold=$hold;OK=$ok;Cost=$cost}
        $flag=if ($ok) { 'OK' } else { 'nicht bestaetigt' }
        "M$($i+1) | a/b $([Math]::Round(1000*$peakSpeed/$ramp,1)) mm/s2 | Plateau $hold ms | Soll/Achse/TOF $goal/$($dx.ToString('F2',$de))/$($df.ToString('F2',$de)) mm | Rad L/R $($vl.ToString('F2',$de))/$($vr.ToString('F2',$de)) mm | dPitch Start/Bremse $($angle.ToString('F2',$de))/$($brakeAngle.ToString('F2',$de)) Grad | Nachlauf $($ring.ToString('F2',$de)) Grad/s RMS | $flag"
    }
    # V3.75: Nennt auch bei fehlender Translation die Zahl der gueltigen
    # Teilfahrten. Diese Qualitaetspruefung ist strenger als der TFT-Nachweis.
    if ($pairName -and $peakSpeed -eq 12) {
        'Kurzimpulse: keine Freigabe fuer Rolldurchmesser, Schwerpunkt oder Traegheit.'
        return
    }
    "Modellgeeignete Teilfahrten $valid von $slots | Spitze $peakSpeed mm/s"
    if ($pairName) {
        if ($valid -eq 2) { "Paar $pairName beidseitig bestaetigt. Weitere Profile separat vergleichen." }
        else { "Paar $pairName nicht beidseitig bestaetigt." }
        return
    }
    $pairs=@($tests | Where-Object OK | Group-Object Pair | Where-Object Count -eq 2 |
        Sort-Object { ($_.Group | Measure-Object Cost -Average).Average })
    if ($pairs.Count -ge 2) {
        $best=$pairs[0].Group[0]
        "Bester Versuch aus $($pairs.Count) Paaren: Anfahren/Bremsen $($best.Ramp) ms, Plateau $($best.Hold) ms bei $peakSpeed mm/s. Durch Wiederholung pruefen."
    } else { 'Keine Rampenempfehlung: weniger als zwei beidseitig bestaetigte Paare.' }
    if ($pairs.Count -lt 2 -or $valid -lt 4) { 'Durchmesser, Schwerpunkt und Traegheit: zu wenig bestaetigter Fahrweg.'; return }
    # X wurde mit R0=55 mm aus Radwinkel plus Pitch berechnet. Deshalb
    # liefert die Steigung TOF/X den Massstab des effektiven Rollradius.
    $scale=$num/$den
    $rms=[Math]::Sqrt([Math]::Max(0.0,($yy-$num*$scale)/$valid))
    if ($scale -lt 0.8 -or $scale -gt 1.2 -or $rms -gt 1.5) { 'Rollradius nicht plausibel: Schlupf, Ziel oder TOF-Projektion pruefen.'; return }
    $radius=0.055*$scale
    "Effektiver Rolldurchmesser ca. $([Math]::Round(2000*$radius,1)) mm | Restfehler $($rms.ToString('F2',$de)) mm RMS | $valid Teilfahrten"
    # Linearisierte Momentenbilanz nach Elimination des Motormoments.
    # Gleicher Dreieckskern fuer Pitch, Gyroableitung und zweite Wegableitung.
    # Integration ueber +/-98 ms reduziert die Schrittquantisierung.
    if ($rows[0].Ergebnis -ne 'Mechanik beendet' -or $valid -lt 6) {
        'Dynamikmodell: vollstaendiger Lauf mit mindestens sechs bestaetigten Teilfahrten erforderlich.'; return
    }
    $fit=@(foreach ($k in 2..($points.Count-3)) {
        $a=$points[$k-2]; $b=$points[$k]; $c=$points[$k+2]
        $l=($b.T-$a.T)*0.001; $h=($c.T-$b.T)*0.001
        if ($b.T -lt 0 -or $b.T -gt 9200 -or [Math]::Abs($l-0.098) -gt 0.01 -or [Math]::Abs($h-0.098) -gt 0.01) { continue }
        $acc=0.002*$scale*(($c.X-$b.X)/$h-($b.X-$a.X)/$l)/($l+$h)
        # Simpson-Integration der Dreiecksgewichtung. Fuer alpha entspricht
        # das der Differenz der mittleren Gyro-Raten beider Halbfenster.
        $alpha=(($c.W+4*$points[$k+1].W+$b.W)-($b.W+4*$points[$k-1].W+$a.W))*$rad/(3*($l+$h))
        $theta=($points[$k-1].P+$b.P+$points[$k+1].P)*$rad/3
        [pscustomobject]@{A=$acc; B=$alpha; Y=9.81*$theta}
    })
    if ($fit.Count -lt 100) { 'Dynamik: Zeitreihe zu kurz.'; return }
    $ma=($fit | Measure-Object A -Average).Average
    $mb=($fit | Measure-Object B -Average).Average
    $my=($fit | Measure-Object Y -Average).Average
    $aa=$bb=$ab=$ay=$by=$yy=0.0
    foreach ($r in $fit) {
        $a=$r.A-$ma; $b=$r.B-$mb; $y=$r.Y-$my
        $aa+=$a*$a; $bb+=$b*$b; $ab+=$a*$b; $ay+=$a*$y; $by+=$b*$y; $yy+=$y*$y
    }
    $det=$aa*$bb-$ab*$ab
    if ($aa -lt 0.0004*$fit.Count -or $bb -lt 0.01*$fit.Count -or $det -lt 0.1*$aa*$bb -or $yy -lt 0.001) {
        'Schwerpunkt und Traegheit nicht trennbar: Anregung zu klein oder korreliert.'; return
    }
    $gain=($ay*$bb-$by*$ab)/$det; $length=($by*$aa-$ay*$ab)/$det
    $quality=($gain*$ay+$length*$by)/$yy
    $mass=1.489
    if ($gain -le 1.0 -or $quality -lt 0.75) { "Dynamikmodell verworfen, R2=$($quality.ToString('F2',$de)), Faktor=$($gain.ToString('F2',$de))"; return }
    # V3.76: Statischer Hebel der Bodenkraft und dynamischer Rollradius
    # sind verschieden. Verformungsverluste sind im Modell unbekannt.
    $lever=if ($axleHeightMm -gt 0) { $axleHeightMm/1000.0 } else { $radius }
    if ($axleHeightMm -gt 0) { 'Modell ohne Reifenverluste. Schwerpunkt und Traegheit nur als Naeherung werten.' }
    $height=($lever+$wheelJ/($mass*$radius))/($gain-1)
    $offset=($gain*$ma+$length*$mb-$my)*$height/9.81
    $inertia=$mass*($height*($length-$lever)-$height*$height-$offset*$offset)
    if ($height -lt 0.02 -or $height -gt 0.25 -or [Math]::Abs($offset) -gt 0.06 -or $inertia -le 0 -or $inertia -gt 0.15) {
        'Schwerpunkt oder Traegheit ausserhalb des Modellbereichs. Keine Uebernahme.'; return
    }
    "Modellschaetzung ab Achse X/Y $([Math]::Round($offset*1000,1))/$([Math]::Round($height*1000,1)) mm | J Schwerpunkt ohne Radeigendrehung $($inertia.ToString('F5',$de)) kg m2 | R2 $($quality.ToString('F2',$de))"
    "Annahme 1,489 kg, Radtraegheit gesamt $wheelJ kg m2 (0 = vernachlaessigt), ebener Boden, Pitch-Nullpunkt korrekt. Keine automatische Uebernahme."
}

# V3.78: Auch Teilfahrten auf das synchrone Freigabepaar beziehen.
# Keine Interpolation bei fehlendem TOF. Vor Freigabe nur Rohwerte zeigen.
function Get-BaliMechanicsTrace($rows,[int]$start) {
    $de=[Globalization.CultureInfo]::GetCultureInfo('de-DE')
    $zero=$null
    foreach ($r in $rows) {
        if (!$r.WegAchse_mm) { continue }
        $t=[int]$r.ms
        $dt=$rad=$axis=$corr=$tof=$diff=$dp=''
        if ($start -and $t -eq $start) { $zero=$r }
        if ($zero) {
            $dt=$t-$start
            $x=[double]::Parse($r.WegAchse_mm,$de)-[double]::Parse($zero.WegAchse_mm,$de)
            $w=[double]::Parse($r.Radweg_mm,$de)-[double]::Parse($zero.Radweg_mm,$de)
            $dp=([double]::Parse($r.Pitch_Grad,$de)-[double]::Parse($zero.Pitch_Grad,$de)).ToString('F3',$de)
            $rad=$w.ToString('F2',$de)
            $axis=$x.ToString('F2',$de)
            $corr=($x-$w).ToString('F2',$de)
            if ($zero.TOFAchse_mm -and $r.TOFAchse_mm) {
                $d=[double]::Parse($zero.TOFAchse_mm,$de)-[double]::Parse($r.TOFAchse_mm,$de)
                $tof=$d.ToString('F2',$de)
                $diff=($x-$d).ToString('F2',$de)
            }
        }
        [pscustomobject]@{ms=$t;Profil_ms=$dt;Phase=$r.Fahrphase;Startpruefung=$r.Startpruefung
            Pitch_Grad=$r.Pitch_Grad;DeltaPitch_Grad=$dp;RadAbMotor_mm=$r.Radweg_mm;AchseAbMotor_mm=$r.WegAchse_mm
            Rad_mm=$rad;Kippkorrektur_mm=$corr;Achse_mm=$axis;TOF_mm=$tof;AchseMinusTOF_mm=$diff}
    }
}
function Measure-BaliTrace($trace) {
    $de=[Globalization.CultureInfo]::GetCultureInfo('de-DE')
    $blocks=@(foreach ($r in $trace) { if ($r.Startpruefung) { $r.Startpruefung -split ',' } })
    if ($blocks.Count) {
        'Startpruefung (Mehrfachnennung moeglich) | '+(@($blocks | Group-Object | ForEach-Object { "$($_.Name) $($_.Count)" }) -join ' | ')
    }
    foreach ($phase in 'M1','M2') {
        $part=@($trace | Where-Object { $_.Phase -eq $phase -and $_.Achse_mm })
        if (!$part.Count) { continue }
        $sign=if ($phase -eq 'M1') { -1 } else { 1 }
        $best=$null
        foreach ($r in $part) {
            $u=$sign*[double]::Parse($r.Achse_mm,$de)
            if (!$best -or $u -gt $peak) { $best=$r; $peak=$u }
        }
        $last=$part[-1]
        $range=if ($last.TOF_mm) { $last.TOF_mm } else { 'n/a' }
        "$phase 49 ms ab Paarstart | bei $($last.Profil_ms) ms Rad/Kipp/Achse/TOF $($last.Rad_mm)/$($last.Kippkorrektur_mm)/$($last.Achse_mm)/$range mm | Achse Extrem $($best.Achse_mm) mm bei $($best.Profil_ms) ms | Ruecklauf $(($peak-$u).ToString('F2',$de)) mm"
    }
}

# V3.81: Beide IC-Positionen auf den Zeitstempel der Gyroprobe bringen.
# Keine Interpolation ueber Phasengrenzen oder Luecken im schnellen Raster.
function Measure-BaliPulsePhases($chunk,$origin,$stop,$de) {
    $id=$chunk[0].Fahrphase
    $ramp=if ($stop -eq 2240) {1120} elseif ($stop -in 1400,1820) {700} elseif ($stop -in 320,400,480) {160} else {100}
    $until=[Math]::Max(421,($stop+101))
    $edges=0,$ramp,($stop-$ramp),$stop,$until
    $labels='Anfahren','Plateau','Bremsen','Nachlauf'
    for ($k=0;$k -lt 4;$k++) {
        $lo=$origin+$edges[$k]; $hi=$origin+$edges[$k+1]
        if ($lo -eq $hi -or $lo -gt [int]$chunk[-1].ms) { continue }
        $label="$id $($labels[$k])"
        $obs=@(for ($i=1;$i -lt $chunk.Count-1;$i++) {
            $l=$chunk[$i-1]; $m=$chunk[$i]; $r=$chunk[$i+1]
            $a=[int]$l.ms; $b=[int]$m.ms; $c=[int]$r.ms
            if ($a -lt $lo -or $c -ge $hi -or $c-$a -gt 21 -or $c -le $a -or
                $l.Rad -ne $r.Rad -or $m.Rad -eq $l.Rad) { continue }
            $other=[double]$l.Pos_Schritte+($b-$a)*([double]$r.Pos_Schritte-[double]$l.Pos_Schritte)/($c-$a)
            [pscustomobject]@{T=($b-$lo)/1000.0; W=[double]::Parse($m.GyroZ_korr_Grad_s,$de)
                X=($other+[double]$m.Pos_Schritte)*55*[Math]::PI/3200}
        })
        $n=$obs.Count
        if ($n -lt 5) { "$label zu wenige synchrone Proben n=$n"; continue }
        # Lineare Gyrosteigung und quadratischer Wegfit bei realen Abtastzeiten.
        $mean=($obs | Measure-Object T -Average).Average
        $span=$obs | Measure-Object X -Minimum -Maximum
        $tt=$ttt=$tw=$qx=$qq=0.0
        foreach ($o in $obs) {
            $t=$o.T-$mean; $tt+=$t*$t; $ttt+=$t*$t*$t; $tw+=$t*$o.W
        }
        foreach ($o in $obs) {
            $t=$o.T-$mean; $q=$t*$t-$tt/$n-$ttt*$t/$tt
            $qx+=$q*($o.X-$obs[0].X); $qq+=$q*$q
        }
        $alpha=$tw/$tt
        $info="$label n=$n | Alpha $($alpha.ToString('F1',$de)) Grad/s2"
        if ($span.Maximum-$span.Minimum -lt 110*[Math]::PI/3200) {
            "$info | Radspanne unter einem Mikroschritt"; continue
        }
        $ar=2*$qx/$qq; $ax=$ar+55*[Math]::PI*$alpha/180
        "$info | aRad IC $($ar.ToString('F1',$de)) | aAchse Modell $($ax.ToString('F1',$de)) mm/s2"
    }
}

# V3.79: Lokale Antwort des geregelten Fahrzeugs, keine freie Starrkoerperdynamik.
# Pro Richtung ein eigener Nullpunkt. Nur die erste Auslenkung bis zum
# Radextrem auswerten, damit der Ruecklauf die Steigung nicht verfaelscht.
function Measure-BaliPulse($points,$chunk,$t0,$stop,$de,$start) {
    $id=$chunk[0].Fahrphase
    $phases=$stop -in 200,260,320,400,480,1400,1820,2240 -and $chunk[0].PSObject.Properties['Rad']
    if ($chunk[0].Firmware -in 'V3.87','V3.88','V3.89','V3.90','V3.91','V3.92','V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') {
        Measure-BaliResponse87 $points $chunk $t0 $stop $de $start
    }
    if ($phases) { Measure-BaliPulsePhases $chunk ($start+$t0) $stop $de }
    $pre=@($points | Where-Object { $_.T -ge $t0-500 -and $_.T -le $t0 })
    if (!$pre.Count -or $pre[-1].T -lt $t0-60) { "$id Bezug fehlt"; return }
    $base=$pre[-1]
    $fresh=@($pre | Where-Object { $null -ne $_.F })
    if ($fresh.Count -ge 5) {
        $mean=($fresh | Measure-Object F -Average).Average
        $ss=0.0
        foreach ($p in $fresh) { $ss+=($p.F-$mean)*($p.F-$mean) }
        $sigma=[Math]::Sqrt($ss/$fresh.Count)
        "$id TOF vor Start | Sigma $($sigma.ToString('F2',$de)) mm | n=$($fresh.Count)"
    }
    # Mittlere Winkelbeschleunigung aus einer Geraden an den korrigierten
    # 7-ms-Gyrowerten. Fester Zeitraum, auch bei spaeterem Winkelstopp.
    # Bei kurzen Impulsen kann das Fenster bereits die Bremsphase enthalten.
    $n=$st=$sw=$stt=$stw=0.0
    foreach ($r in $chunk) {
        $ms=[int]$r.ms-$start-$t0
        if ($ms -gt 175) { break }
        if ($ms -lt 70) { continue }
        $w=[double]::Parse($r.GyroZ_korr_Grad_s,$de)
        $n++; $st+=$ms; $sw+=$w; $stt+=$ms*$ms; $stw+=$ms*$w
    }
    if (!$phases -and $n -ge 13 -and ($n*$stt-$st*$st) -gt 0) {
        $alpha=1000*($n*$stw-$st*$sw)/($n*$stt-$st*$st)
        "$id Gyro 70..175 ms | Winkelbeschleunigung $($alpha.ToString('F1',$de)) Grad/s2 | n=$n"
    }
    $end=[Math]::Min([int]$chunk[-1].ms-$start-$t0,$stop+100)
    $response=@($points | Where-Object { $_.T -gt $t0 -and $_.T -le $t0+$end })
    $dir=if ($id -eq 'M1') { -1 } else { 1 }
    $max=0.0; $best=$null; $lag=$null
    foreach ($p in $response) {
        $w=$dir*($p.R-$base.R)
        if ($w -gt $max) { $max=$w; $best=$p }
        if ($null -eq $lag -and $w -ge 0.30) { $lag=$p.T-$t0 }
    }
    if ($max -lt 0.50) { "$id Radantwort unter 0,50 mm, keine Kopplung bestimmbar"; return }
    # Ausgleichsgerade durch die lokale Ruhelage. Unter drei bewegten
    # Radpaaren keine Schaetzung. Positive Steigung = Gegenneigung.
    $xx=$xy=$yy=0.0; $n=0
    foreach ($p in $response) {
        if ($p.T -gt $best.T) { break }
        $x=$p.R-$base.R; $y=$base.P-$p.P
        if ($dir*$x -lt 0.20) { continue }
        $xx+=$x*$x; $xy+=$x*$y; $yy+=$y*$y; $n++
    }
    $axis=$best.X-$base.X
    "$id Rad ab 0,30 mm bei $lag ms (49-ms-Raster) | Radextrem $(( $dir*$max ).ToString('F2',$de)) mm bei $($best.T-$t0) ms | Achse $($axis.ToString('F2',$de)) mm"
    if ($n -lt 3) { "$id Zu wenige bewegte Radpaare"; return }
    $k=$xy/$xx
    $err=[Math]::Sqrt([Math]::Max(0.0,($yy-$k*$xy)/$n))
    "$id Gegenneigung $($k.ToString('F3',$de)) Grad/mm | Rest RMS $($err.ToString('F3',$de)) Grad | n=$n | Kippanteil am Radextrem $((100*(1-$dir*$axis/$max)).ToString('F1',$de)) %"
}

# V3.80: Format 32. Vollstaendige Paare und Abbrueche getrennt sichern.
# Kein fiktives 7-ms-Raster im Nachlauf, kein M2 ohne reale Freigabe.
function Measure-BaliSeries($data) {
    $de=[Globalization.CultureInfo]::GetCultureInfo('de-DE')
    $first=$data[0]
    $m1=[int]$first.MechanikStart_ms
    $m2=[int]$first.StartM2_ms
    $new=$first.Firmware -in 'V3.87','V3.88','V3.89','V3.90','V3.91','V3.92','V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05'
    $count=if ($new) { [int]$first.SerienLaenge } else {9}
    $quietTime=if ($new) {500} else {300}
    "$($first.Fahrzeug) Serie $($first.Serie) | $($first.SerieNr)/$count | Paar $($first.Paar) | $($first.Ergebnis)"
    $mask=[int]$first.M2Sperre
    $why=@(if ($mask -band 1) {'Pitch'}; if ($mask -band 2) {'Gyro'}; if ($mask -band 4) {'Tempo'}; if ($mask -band 8) {'Spitze'}; if ($mask -band 16) {'Zentrierung'})
    if ($why.Count) { 'M2 zeitweise gesperrt durch '+($why -join ', ') }
    $slot=if ($first.Firmware -eq 'V3.86') {4800} elseif ($first.Firmware -in 'V3.83','V3.84','V3.85') {2800} else {1400}
    if ($first.Firmware -in 'V3.81','V3.82','V3.83','V3.84','V3.85','V3.86','V3.87','V3.88','V3.89','V3.90','V3.91','V3.92','V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') {
        "MPU max $($first.MaxDt_ms) ms | Takte >7 ms $($first.Spaet7ms)"
        foreach ($idx in 1,2) {
            $values=foreach ($name in 'Pitch','Gyro','Rad','Spitze') {
                $key="M$($idx)_$name"
                "$name $($first.($key+'_ms'))/$($first.($key+'_Abbrueche'))"
            }
            "M$idx Sperrzeit ms/Unterbrechungen | "+($values -join ' | ')
        }
    }
    if ($first.Firmware -in 'V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') {
        "Profil $($first.Versuch) | Anlauf Kd $($first.AnlaufKd_pct) %"
        $back=@($data | Where-Object { [int]$_.Rueckstellung })
        foreach ($group in ($back | Group-Object { if ([int]$_.ms -lt $m1 -or !$m1) {'vor M1'} else {'vor M2'} })) {
            $r=$group.Group
            "Rueckstellung $($group.Name) | $($r[0].Pitch_Grad) bis $($r[-1].Pitch_Grad) Grad | $([int]$r[-1].ms-[int]$r[0].ms) ms"
        }
        foreach ($phase in 'M1','M2') {
            $diagRows=@($data | Where-Object { $_.Fahrphase -eq $phase -and $_.ADiagnose_mm_s2 -ne '0,00' })
            if ($diagRows.Count) {
                $values=@($diagRows | ForEach-Object { [double]::Parse($_.ADiagnose_mm_s2,$de) })
                $avg=($values | Measure-Object -Average).Average
                "Diagnose $phase | $($values.Count) Takte | Mittel $($avg.ToString('F2',$de)) mm/s2 | ohne Motorwirkung"
            } else { "Diagnose $phase | kein aktiver Kandidat" }
        }
    }
    Measure-BaliCentering $data
    if (!$m1) { 'Keine Profilfreigabe'; return }
    # V3.94: Die engere Zielabweichung bleibt im Bericht sichtbar.
    $maxStart=if ($first.Firmware -in 'V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') {800} elseif ($first.Firmware -in 'V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') {600} else {200}
    foreach ($idx in 1,2) {
        if ($idx -eq 2 -and !$m2) { continue }
        $p=[int]$first."MaxPitch$($idx)_mGrad"
        "M$idx Nullfenster $quietTime ms | max. Betrag $p mGrad"
        if ($p -lt 0 -or $p -gt $maxStart) { "WARNUNG M$idx ausserhalb der Starttoleranz" }
        elseif ($p -gt 200) { "M$idx erweiterte Starttoleranz genutzt" }
    }
    if ($new -and $m2) { "M2 Abstand $($m2-$m1) ms" } elseif ($m2) { "M2 Wartezeit zusaetzlich $($m2-$m1-$slot) ms" }
    $points=@(foreach ($r in $data) {
        if (!$r.WegAchse_mm) { continue }
        $tof=if ($r.TOFAchse_mm) { [double]::Parse($r.TOFAchse_mm,$de) } else { $null }
        [pscustomobject]@{T=[int]$r.ms; X=[double]::Parse($r.WegAchse_mm,$de); F=$tof
            R=[double]::Parse($r.Radweg_mm,$de); P=[double]::Parse($r.Pitch_Grad,$de)}
    })
    # V3.82: Dieselben Phasen und Messfenster fuer TMC und AMIS.
    $stop=@{A=200;B=260;C=320;D=400;E=480}[$first.Paar]
    if ($first.Firmware -in 'V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') { $stop*=7 }
    foreach ($t0 in $m1,$m2) {
        if (!$t0) { continue }
        $chunk=@($data | Where-Object { [int]$_.ms -ge $t0 -and [int]$_.ms -le $t0+$(if ($first.Firmware -in 'V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') {2499} elseif ($new) {699} else {420}) })
        if ($chunk.Count) {
            "$($chunk[0].Fahrphase) Startpitch $($chunk[0].Pitch_Grad) Grad"
            if ([int]$chunk[0].ms -ne $t0 -or [Math]::Abs([double]::Parse($chunk[0].Pitch_Grad,$de)) -gt ($maxStart/1000.0)) {
                "WARNUNG Startprobe fehlt oder ausserhalb +/-$maxStart mGrad"
            }
            Measure-BaliPulse $points $chunk $t0 $stop $de 0
        }
    }
}

function Save-BaliSeries([bool]$stream=$false) {
    # V3.81: Die Kopfdaten stehen erst nach M2 fest. Den Serienblock
    # anhand der END-Zeile abgrenzen und die Reihenfolge normalisieren.
    $diag=@{}
    if ($stream) {
        $raw=[Collections.Generic.List[string]]::new()
        $line=Read-BaliLine
        while ($line -notlike 'Bala-*') {
            if ($raw.Count -ge 6400) { throw 'Zu viele Serienproben.' }
            $raw.Add($line)
            $line=Read-BaliLine
        }
        $meta=$line
        $result=Read-BaliLine
        $zero=Read-BaliLine
        $nullTag=if (($meta -like 'Bala-V3.8[789] *' -or ($meta -like 'Bala-V3.9[0123456789] *' -or ($meta -like 'Bala-V3.100 *' -or $meta -like 'Bala-V4.0[12345] *')))) {'Null500'} else {'Null300'}
        if ($zero -notmatch ('^'+$nullTag+' (-?\d+) (-?\d+) (\d+) (\d+)$')) { throw 'MPU-Takt fehlt.' }
        $nullLine="Null300 $($Matches[1]) $($Matches[2])"
        $diag.MaxDt_ms=$Matches[3]; $diag.Spaet7ms=$Matches[4]
        # V3.83: Auch beim Abbruch vor dem ersten 49-ms-Paar erhalten.
        if (($meta -like 'Bala-V3.8[456789] *' -or ($meta -like 'Bala-V3.9[0123456789] *' -or ($meta -like 'Bala-V3.100 *' -or $meta -like 'Bala-V4.0[12345] *')))) {
            # V3.84: USART2 ohne DMA. Nur die beiden Zeitwerte folgen.
            if ((Read-BaliLine) -notmatch '^Takt (\d+) (\d+)$') { throw 'USART-Taktangaben fehlen.' }
            $diag.MinDt_ms=$Matches[1]; $diag.Frueh7ms=$Matches[2]
        } elseif ($meta -like 'Bala-V3.83 *') {
            if ((Read-BaliLine) -notmatch '^Takt (\d+) (\d+) (\d+) (\d+) (\d+)$') { throw 'DMA-Diagnose fehlt.' }
            $diag.MinDt_ms=$Matches[1]; $diag.Frueh7ms=$Matches[2]; $diag.FIFO=$Matches[3]
            $diag.DMA_Code=$Matches[4]; $diag.NDTR=$Matches[5]
        }
        if (($meta -like 'Bala-V3.8[789] *' -or ($meta -like 'Bala-V3.9[0123456789] *' -or ($meta -like 'Bala-V3.100 *' -or $meta -like 'Bala-V4.0[12345] *')))) {
            if ((Read-BaliLine) -notmatch '^DMA (\d+) Serie (1|3|6|9|15) Kd (100|75|50)$') { throw 'DMA/Kd-Diagnose fehlt.' }
            $diag.DMA_MaxBytes=[int]$Matches[1]; $diag.SerienLaenge=[int]$Matches[2]; $diag.AnlaufKd_pct=[int]$Matches[3]
        }
        if (($meta -like 'Bala-V3.8[6789] *' -or ($meta -like 'Bala-V3.9[0123456789] *' -or ($meta -like 'Bala-V3.100 *' -or $meta -like 'Bala-V4.0[12345] *')))) {
            $diag.Zentrierstop=Read-BaliLine
            $null=Format-BaliStop $diag.Zentrierstop
        }
        foreach ($idx in 1,2) {
            $gate=Read-BaliLine
            if ($gate -notmatch ("^Gate"+$idx+'( \d+){8}$')) { throw 'Freigabezaehler fehlen.' }
            $cols=$gate.Split(' ')
            $i=1
            foreach ($name in 'Pitch','Gyro','Rad','Spitze') {
                $diag["M$($idx)_$($name)_ms"]=$cols[$i]
                $diag["M$($idx)_$($name)_Abbrueche"]=$cols[$i+4]
                $i++
            }
        }
        $end=Read-BaliLine
        if ($end -cne "END BALi $($raw.Count)") { throw 'Serienblock unvollstaendig.' }
        $reader=[IO.StringReader]::new((@($meta,$result,'ms;Pitch1000;Gyro100;V100;Trim100;Rad_um;Achse100;TOF1000;Startmaske',$nullLine)+$raw.ToArray()+@($end)) -join [Environment]::NewLine)
    }
    $de=[Globalization.CultureInfo]::GetCultureInfo('de-DE')
    $meta=Read-BaliLine
    if ($meta -cnotmatch '^Bala-V(?:3\.(?:8[0123456789]|9[0123456789]|100)|4\.0[12345]) (?:AMIS30624|TMC222) (\d+) ([1-9]|1[0-5]) ([ABCDE]) (\d+) (\d+) (\d+) (\d+) (\d+) (-?\d+) (\d+) (\d+) (\d+)$') { throw 'Serienkopf ungueltig.' }
    $v396=($meta -like 'Bala-V3.9[6789] *' -or ($meta -like 'Bala-V3.100 *' -or $meta -like 'Bala-V4.0[12345] *'))
    $v394=($meta -like 'Bala-V3.9[456789] *' -or ($meta -like 'Bala-V3.100 *' -or $meta -like 'Bala-V4.0[12345] *'))
    $v393=($meta -like 'Bala-V3.9[3456789] *' -or ($meta -like 'Bala-V3.100 *' -or $meta -like 'Bala-V4.0[12345] *'))
    $v387=($meta -like 'Bala-V3.8[789] *' -or ($meta -like 'Bala-V3.9[0123456789] *' -or ($meta -like 'Bala-V3.100 *' -or $meta -like 'Bala-V4.0[12345] *')))
    $v386=($meta -like 'Bala-V3.8[6789] *' -or ($meta -like 'Bala-V3.9[0123456789] *' -or ($meta -like 'Bala-V3.100 *' -or $meta -like 'Bala-V4.0[12345] *')))
    $v383=($meta -like 'Bala-V3.8[3456789] *' -or ($meta -like 'Bala-V3.9[0123456789] *' -or ($meta -like 'Bala-V3.100 *' -or $meta -like 'Bala-V4.0[12345] *')))
    $slot=if ($v393) {3000} elseif ($v387) {1200} elseif ($v386) {4800} elseif ($v383) {2800} else {1400}
    $tail=if ($v393) {2500} elseif ($v387) {1100} elseif ($v386) {1400} else {$slot}
    $latest=if ($v396) {19201} elseif ($v394) {9201} elseif ($v393) {8601} elseif ($v387) {6822} elseif ($v386) {5500} elseif ($v383) {3500} else {4400}
    $motor=$meta.Split(' ')[1]
    if ($motor -eq 'TMC222' -and (!$stream -or ($meta -notlike 'Bala-V3.8[23456789] *' -and ($meta -notlike 'Bala-V3.9[0123456789] *' -and ($meta -notlike 'Bala-V3.100 *' -and $meta -notlike 'Bala-V4.0[12345] *'))))) { throw 'TMC-Serie erfordert V3.82.' }
    $id=$Matches[1]; $nr=[int]$Matches[2]; $pair=$Matches[3]; $m1=[int]$Matches[4]; $m2=[int]$Matches[5]
    $flags=[int]$Matches[6]; $angleStop=$Matches[7]; $total=[int]$Matches[8]
    $bias=$Matches[9]; $kp=$Matches[10]; $kd=$Matches[11]; $limit=$Matches[12]
    if (($meta -like 'Bala-V3.9[56789] *' -or ($meta -like 'Bala-V3.100 *' -or $meta -like 'Bala-V4.0[12345] *')) -and [int]$limit -ne 12000) { throw 'Mechanikgrenze unplausibel.' }
    $sequence='ABC'; $length=9
    if ($v396) {
        # Ein Einzelpaar nutzt denselben DMA-Datenstrom wie die Automatik.
        $length=[int]$diag.SerienLaenge
        $sequence=if ($length -eq 6) {'ABCCCB'} else {[string]$pair}
        $percent=if ($length -eq 6) { @(100,100,100,75,50,50)[$nr-1] } else { [int]$diag.AnlaufKd_pct }
        if ($length -notin 1,6 -or $nr -gt $length -or $pair -notin 'A','B','C' -or
            $diag.AnlaufKd_pct -ne $percent -or $m1 -gt 16900 -or $m2 -gt 36100) { throw 'Mechanikfolge unplausibel.' }
    } elseif ($v387) {
        if ($diag.SerienLaenge -in 1,6) { throw 'Serienlaenge unplausibel.' }
        $length=$diag.SerienLaenge
        if (($v393 -ne ($length -eq 3)) -or ($v393 -and $m2 -gt 12400)) { throw 'Serienlaenge oder M2 unplausibel.' }
        if ($length -eq 15) { $sequence='ABCDE' }
        $percent=if ($length -eq 15) { 100-25*[Math]::Floor(($nr-1)/5) } else {100}
        if ($diag.AnlaufKd_pct -ne $percent -or $m1 -gt $(if ($v394) {8900} else {6921})) { throw 'Kd-Serie unplausibel.' }
    }
    if ($nr -gt $length -or $pair -ne $sequence[($nr-1)%$sequence.Length] -or $total -gt $(if ($v396) {6400} else {2160}) -or ($m1 -and ($m1 -lt 3000 -or (!$v394 -and ($m1 -gt 8500 -or ($v386 -and $m1 -gt 7900))))) -or
        ($m2 -and (!$m1 -or $m2-$m1 -lt $slot -or $m2-$m1 -ge $latest))) { throw 'Serienablauf unplausibel.' }
    $result=Read-BaliLine
    if ($result -notmatch '^Ergebnis: ([^;]+)$') { throw 'Serienergebnis fehlt.' }
    $status=$Matches[1]
    if ((Read-BaliLine) -cne 'ms;Pitch1000;Gyro100;V100;Trim100;Rad_um;Achse100;TOF1000;Startmaske') { throw 'Serienspalten fehlen.' }
    if ((Read-BaliLine) -notmatch '^Null300 (-?\d+) (-?\d+)$') { throw 'Nullfenster fehlt.' }
    $p1=[int]$Matches[1]; $p2=[int]$Matches[2]
    $last=-1
    $rows=[Collections.Generic.List[object]]::new()
    while ($true) {
        $line=Read-BaliLine
        if ($line -cmatch '^END BALi (\d+)$') {
            if ([int]$Matches[1] -ne $rows.Count -or $rows.Count -gt $total -or
                ($status -eq 'Impulse beendet' -and (!$m2 -or $last -lt $m2+$tail))) { throw 'Serienblock unvollstaendig.' }
            break
        }
        if ($stream) {
            $parts=$line.Split(';')
            if ($v387 -and (($parts[10..12] -join ';') -notmatch '^-?\d+;-?\d+;(100|75|50)$')) { throw 'PD-Daten fehlen.' }
            if ($parts.Length -ne (13+[int]$v386+3*[int]$v387+2*[int]$v396) -or ($v386 -and $parts[9] -notmatch '^-?\d+$') -or $parts[5] -cnotmatch '^[LR]$' -or ($parts[6..8] -join ';') -notmatch '^-?\d+;-?\d+;-?\d+$') { throw 'IC-Probe defekt.' }
            $line=($parts[0..4]+$parts[-4..-1]) -join ';'
        }
        if ($line -notmatch '^\d+;-?\d+;-?\d+;-?\d+;-?\d+;(;;;|-?\d+;-?\d+;-?\d+;-?\d+)$' -or $rows.Count -ge $total) { throw 'Serienprobe ungueltig.' }
        $f=$line.Split(';'); $ms=[int]$f[0]
        if ($ms -le $last) { throw 'Serienzeit unplausibel.' }
        $last=$ms
        if ([Math]::Abs([int]$f[4]) -gt 200) { throw 'Zentrierbefehl unplausibel.' }
        $phase=if ($m2 -and $ms -ge $m2) {'M2'} elseif ($m1 -and $ms -ge $m1) {'M1'} else {'Stand'}
        $wheel=$axis=$tof=$gate=''
        if ($f[5] -ne '') {
            $wheel=([int]$f[5]/1000.0).ToString('F3',$de)
            $axis=([int]$f[6]/100.0).ToString('F2',$de)
            if ([int]$f[7] -ge 0) { $tof=([int]$f[7]/1000.0).ToString('F3',$de) }
            if ([int]$f[8] -ge 0) { $gate=$f[8] }
        }
        $row=[ordered]@{ms=$ms;Zentrierung_mm_s=([int]$f[4]/100.0).ToString('F2',$de);Serie=$id;SerieNr=$nr;Paar=$pair;MechanikStart_ms=$m1;StartM2_ms=$m2
            M2Sperre=$flags;MaxPitch1_mGrad=$p1;MaxPitch2_mGrad=$p2;Ergebnis=$status;Fahrphase=$phase;Pitch_Grad=([int]$f[1]/1000.0).ToString('F3',$de)
            GyroZ_korr_Grad_s=([int]$f[2]/100.0).ToString('F2',$de);VIntegriert_mm_s=([int]$f[3]/100.0).ToString('F2',$de)
            Radweg_mm=$wheel;WegAchse_mm=$axis;TOFAchse_mm=$tof;Startmaske=$gate;Kp=$kp;Kd=$kd;GyroBias_mGrad_s=$bias
            PitchKipp_mGrad=$limit;Winkelstopp_ms=$angleStop;Firmware=$meta.Split(' ')[0].Substring(5);Fahrzeug=$motor}
        if ($v383) {
            if ($f[4] -notin '0','2','3','4') { throw 'Zentrierschritt ungueltig.' }
            $row.Zentrierung_mm_s=''
            $row.Zentrierschritt=if ([int]$f[4]) { [int]$f[4]-3 }
        }
        if ($stream) {
            if ($v387) {
                $row.VP_mm_s=([int]$parts[10]/1000.0).ToString('F3',$de)
                $row.VD_mm_s=([int]$parts[11]/100.0).ToString('F2',$de)
                $row.D_pct=[int]$parts[12]
                $onset=if ($phase -eq 'M2') {$m2} else {$m1}
                $brake=@{A=100;B=160;C=160;D=240;E=320}[$pair]
                if ($v393) { $brake*=7 }
                $expectedKd=if ($onset -and $ms -gt $onset -and $ms-$onset -lt $brake) { $percent } else {100}
                if ($row.D_pct -ne $expectedKd) { throw "Kd-Phase bei $ms ms inkonsistent." }
            }
            if ($v396) {
                if ($parts[13] -notin '0','1' -or $parts[14] -notmatch '^-?\d+$' -or [Math]::Abs([int]$parts[14]) -gt 5000) { throw 'Rueckstellung/Diagnose ungueltig.' }
                $row.Rueckstellung=[int]$parts[13]
                $row.ADiagnose_mm_s2=([int]$parts[14]/100.0).ToString('F2',$de)
                $row.Versuch=if ($length -eq 6) { @('A1','B1','C1','C2','C3','B2')[$nr-1] } else { 'Einzel'+$pair }
                if ($row.Rueckstellung) { $row.Fahrphase='Rueckstellung' }
                elseif ($row.Zentrierschritt -ne $null -and $ms -ne $m1 -and $ms -ne $m2) { $row.Fahrphase='Zentrierung' }
            }
            if ($v386) { $row.GyroZ_Eff_Grad_s=([int]$parts[9]/100.0).ToString('F2',$de) }
            $row.Rad=$parts[5]; $row.Pos_Schritte=[int]$parts[6]
            $row.Gyro98_Grad_s=if ($parts[7] -ne '-32768') { ([int]$parts[7]/100.0).ToString('F2',$de) }
            $row.Rad98_mm_s=if ($parts[8] -ne '-32768') { ([int]$parts[8]/100.0).ToString('F2',$de) }
            foreach ($key in $diag.Keys) { $row[$key]=$diag[$key] }
        }
        $rows.Add([pscustomobject]$row)
    }
    $folder=New-Item -ItemType Directory -Force -Path $OutputDirectory
    $base=Join-Path $folder.FullName ("LearnDist_$(Get-Date -Format 'yyyyMMdd_HHmmss_fff')_$($motor)_Serie$($id)_$($nr)_$pair")
    $report=@($meta,$result,"USB $($rows.Count) von $total Proben")
    if ($v383) {
        $report+="MPU Intervalle $([Math]::Max(0,$total-1)) | min/max $($diag.MinDt_ms)/$($diag.MaxDt_ms) ms | <7 $($diag.Frueh7ms) >7 $($diag.Spaet7ms)"
        if ($meta -like 'Bala-V3.83 *') {
            $report+="DMA Code $($diag.DMA_Code) NDTR $($diag.NDTR) | FIFO kumuliert $($diag.FIFO)"
        }
    }
    if ($v387) { $report+="DMA USART2 Ring max $($diag.DMA_MaxBytes)/1023 Byte | Anlauf Kd $percent %" }
    if ($v386) { $report+=@(Format-BaliStop $diag.Zentrierstop) }
    if ($rows.Count) {
        $rows | Export-Csv -LiteralPath "$base.csv" -NoTypeInformation -Encoding UTF8 -Delimiter ';'
        $report+=@(Measure-BaliSeries ($rows.ToArray()))
        # V3.87: Gleiche Profile und beide Richtungen getrennt vergleichen.
        # B1 ersetzt genau dieselbe Seriennummer. Keine Vermischung von ICs.
        if ($v387) {
            $compare=Join-Path $folder.FullName "Mechanik_$($motor)_$($id).csv"
            $records=@(if (Test-Path -LiteralPath $compare) {
                Import-Csv -LiteralPath $compare -Delimiter ';' | Where-Object { [int]$_.Nr -ne $nr }
            })
            foreach ($direction in 'M1','M2') {
                $part=@($report | Where-Object { $_ -like "$direction *" })
                $metrics=[ordered]@{Nr=$nr;Profil=$pair;Richtung=$direction;Kp=$kp;Kd=$kd;Anlauf_pct=$percent;Kd_Anlauf=([double]$kd*$percent/100).ToString('F2',$de);Ergebnis=$status
                    Rad_mm='';Achse_mm='';TOF_mm='';Translation='';Gegenneigung_Grad_mm='';Spitze_Grad='';Ueberschwingen_Grad='';Abklingen_ms=''
                    P_RMS_mm_s='';D_RMS_mm_s='';D_Integral_mm='';D_Bremse_RMS_mm_s=''}
                foreach ($line in $part) {
                    if ($line -match 'Mittel Rad/Achse/TOF (.+?)/(.+?)/(.+?) mm .*Translation (.+)$') {
                        $metrics.Rad_mm=$Matches[1];$metrics.Achse_mm=$Matches[2];$metrics.TOF_mm=$Matches[3];$metrics.Translation=$Matches[4]
                    } elseif ($line -match 'Gegenneigung max (.+?) Grad .*Ueberschwingen (.+?) Grad .*Bremsende (.+?) ms') {
                        $metrics.Spitze_Grad=$Matches[1];$metrics.Ueberschwingen_Grad=$Matches[2];$metrics.Abklingen_ms=$Matches[3]
                    } elseif ($line -match 'Gegenneigung (.+?) Grad/mm') { $metrics.Gegenneigung_Grad_mm=$Matches[1] }
                    elseif ($line -match 'Anfahren Kd .*P/D RMS (.+?)/(.+?) mm/s .*D-Integral (.+?) mm') {
                        $metrics.P_RMS_mm_s=$Matches[1];$metrics.D_RMS_mm_s=$Matches[2];$metrics.D_Integral_mm=$Matches[3]
                    } elseif ($line -match 'Bremsen Kd .*P/D RMS .+?/(.+?) mm/s') { $metrics.D_Bremse_RMS_mm_s=$Matches[1] }
                }
                if ($part.Count -and ($direction -eq 'M1' -and $m1 -or $direction -eq 'M2' -and $m2)) { $records+=[pscustomobject]$metrics }
            }
            if ($records.Count) {
                try { $records | Sort-Object Profil,Richtung,{[int]$_.Nr} | Export-Csv -LiteralPath $compare -Delimiter ';' -Encoding UTF8 -NoTypeInformation }
                catch { $report+="WARNUNG Vergleichsdatei nicht schreibbar. Einzelwerte gespeichert." }
            }
        }
    }
    [IO.File]::WriteAllLines("$base.txt",[string[]]$report,[Text.Encoding]::UTF8)
    $text=$report -join [Environment]::NewLine
    Show-BaliTest $text $base
    if (!$NoClipboard) { try { Set-Clipboard -Value $text } catch { Write-Warning 'Zwischenablage nicht verfuegbar.' } }
}

# V3.87: Lokale Nullpunkte fuer beide Richtungen. Nur Messwerte vor der
# naechsten Zentrierung verwenden. Keine Masse aus Radzaehlern ableiten.
function Measure-BaliResponse87($points,$chunk,$t0,$stop,$de,$start) {
    $id=$chunk[0].Fahrphase
    $on=$start+$t0
    $ramp=if ($stop -eq 2240) {1120} elseif ($stop -in 1400,1820) {700} elseif ($stop -ge 320) {160} else {100}
    $pre=@($points | Where-Object { $_.T -ge $t0-300 -and $_.T -le $t0 -and $null -ne $_.F })
    # V3.93: Nur das letzte ruhige Zeitfenster vor der Zentrierung auswerten.
    $span=if ($chunk[0].Firmware -in 'V3.93','V3.94','V3.95','V3.96','V3.97','V3.98','V3.99','V3.100','V4.01','V4.02','V4.03','V4.04','V4.05') {2500} else {700}
    $post=@($points | Where-Object { $_.T -gt $t0+([Math]::Max(($span-210),$stop)) -and $_.T -lt $t0+$span -and $null -ne $_.F })
    if ($pre.Count -ge 3 -and $post.Count -ge 3) {
        $p0=($pre | Measure-Object F -Average).Average
        $p1=($post | Measure-Object F -Average).Average
        $dx=($post | Measure-Object X -Average).Average-($pre | Measure-Object X -Average).Average
        $dr=($post | Measure-Object R -Average).Average-($pre | Measure-Object R -Average).Average
        $noise=0.0
        foreach ($q in $pre) { $noise+=($q.F-$p0)*($q.F-$p0) }
        $sigma=[Math]::Sqrt($noise/($pre.Count-1))
        $sign=if ($id -eq 'M1') {-1} else {1}
        $result=if ($sign*$dr -gt 0 -and $sign*$dx -gt 0 -and ($p0-$p1)*$dx -gt 0 -and [Math]::Abs($dx) -ge 3 -and [Math]::Abs($p0-$p1) -ge [Math]::Max(3,2*$sigma) -and [Math]::Abs($dx-$p0+$p1) -le 2) {'kongruent'} else {'offen'}
        "$id Mittel Rad/Achse/TOF $($dr.ToString('F2',$de))/$($dx.ToString('F2',$de))/$(( $p0-$p1 ).ToString('F2',$de)) mm | n $($pre.Count)/$($post.Count) | Translation $result"
    } else { "$id TOF-Mittel nicht vollstaendig" }
    $origin=[double]::Parse($chunk[0].Pitch_Grad,$de)
    $direction=if ($id -eq 'M1') {1} else {-1}
    $peak=$over=0.0; $quiet=$settled=$null
    $last=$on
    $values=@(foreach ($q in $chunk) {
        $age=[int]$q.ms-$on
        if ($age -lt 0 -or $age -ge $span) { continue }
        $diff=$direction*([double]::Parse($q.Pitch_Grad,$de)-$origin)
        $peak=[Math]::Max($peak,$diff)
        if ($age -ge $stop) {
            $over=[Math]::Max($over,-$diff)
            if ([Math]::Abs([double]::Parse($q.GyroZ_Eff_Grad_s,$de)) -gt 3 -or [int]$q.ms-$last -gt 21) { $quiet=$null }
            elseif ($null -eq $quiet) { $quiet=$age }
            elseif ($null -eq $settled -and $age-$quiet -ge 98) { $settled=$quiet-$stop }
        }
        $dt=[int]$q.ms-$last; $last=[int]$q.ms
        if ($age -le 0 -or $age -ge $stop -or $dt -gt 21) { continue }
        $phase=if ($age -lt $ramp) {'Anfahren'} elseif ($age -lt $stop-$ramp) {'Plateau'} else {'Bremsen'}
        $p=[double]::Parse($q.VP_mm_s,$de); $d=[double]::Parse($q.VD_mm_s,$de)
        [pscustomobject]@{Phase=$phase;Pct=$q.D_pct;P2=$p*$p;D2=$d*$d;Weg=$d*$dt/1000}
    })
    if ($null -eq $settled) { $settled='offen' }
    "$id Gegenneigung max $($peak.ToString('F3',$de)) Grad | Ueberschwingen $($over.ToString('F3',$de)) Grad | Abklingen nach Bremsende $settled ms"
    foreach ($phase in ($values | Group-Object Phase)) {
        $pr=[Math]::Sqrt(($phase.Group | Measure-Object P2 -Average).Average)
        $dr=[Math]::Sqrt(($phase.Group | Measure-Object D2 -Average).Average)
        $area=($phase.Group | Measure-Object Weg -Sum).Sum
        "$id $($phase.Name) Kd $($phase.Group[0].Pct) % | P/D RMS $($pr.ToString('F3',$de))/$($dr.ToString('F3',$de)) mm/s | D-Integral $($area.ToString('F3',$de)) mm"
    }
}
