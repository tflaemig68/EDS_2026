# V3.96: Eigenes Protokoll ohne Motorfreigabe. Rohdaten bleiben auch
# bei Abbruch erhalten. Nur abgeschlossene Reihen auswerten.
function Measure-BaliPendulum($t,$g) {
    # Positive Nulldurchgaenge mit Hysterese und linearer Interpolation.
    $peaks=@(); $cross=@(); $peak=0.0; $armed=$false
    for ($i=1;$i -lt $g.Count;$i++) {
        $v=$g[$i]; $prev=$g[$i-1]
        if ($v -lt -2) { $armed=$true }
        if ($armed -and $prev -lt 0 -and $v -ge 0) {
            $when=($t[$i-1]+($t[$i]-$t[$i-1])*(-$prev)/($v-$prev))/1000.0
            if ($cross.Count) { $peaks+=$peak }
            $cross+=$when; $armed=$false; $peak=0.0
        }
        $peak=[Math]::Max($peak,[Math]::Abs($v))
    }
    if ($peaks.Count -lt 4) { 'WARNUNG Weniger als vier volle Perioden. Keine Identifikation.'; return }
    $n=$peaks.Count
    $period=($cross[-1]-$cross[0])/$n
    if ($period -lt 0.1) { 'WARNUNG Periode zu kurz.'; return }
    $sq=$sx=$sy=$sxx=$sxy=0.0
    for ($i=0;$i -lt $n;$i++) {
        $dt=$cross[$i+1]-$cross[$i]
        $sq+=($dt-$period)*($dt-$period)
        $y=[Math]::Log($peaks[$i])
        $sx+=$i; $sy+=$y; $sxx+=$i*$i; $sxy+=$i*$y
    }
    $cv=[Math]::Sqrt($sq/$n)/$period
    $delta=($sx*$sy-$n*$sxy)/($n*$sxx-$sx*$sx)
    "Pendel $n Perioden | T $([Math]::Round($period,4)) s | f $([Math]::Round(1/$period,3)) Hz | Streuung $([Math]::Round(100*$cv,2)) %"
    if ($cv -gt 0.05 -or $delta -lt 0) { 'WARNUNG Unregelmaessige oder wachsende Schwingung. Kein J.'; return }
    $omega2=([Math]::Pow(2*[Math]::PI,2)+$delta*$delta)/($period*$period)
    $damping=$delta/($period*[Math]::Sqrt($omega2))
    "Pendel logarithmisches Dekrement $([Math]::Round($delta,5)) | Daempfungsgrad $([Math]::Round($damping,5))"
    if (!$Mass_kg -or !$Pivot_mm) { 'Pendel J offen. -Mass_kg und -Pivot_mm fuer die pendelnde Baugruppe angeben.'; return }
    $d=$Pivot_mm/1000.0
    $jp=$Mass_kg*9.81*$d/$omega2
    $js=$jp-$Mass_kg*$d*$d
    if ($js -le 0) { 'WARNUNG J unplausibel. Aufhaengung und Massendaten pruefen.'; return }
    "Pendel m $Mass_kg kg | Abstand $Pivot_mm mm | J_P $([Math]::Round($jp,7)) | J_S $([Math]::Round($js,7)) kg m^2"
}

# Diagnosefelder fuer ruhige TOF-Punkte und die separate MPU-Zeitreihe.
function Add-BaliAngle($row,$values,$de) {
    $names=@('MPU_ms','GyroPitch_Grad','AccPitch_Grad','Alpha_Grad_s2','Tangential_mm_s2',
             'AccKorr_Grad','BetaS_Grad','Schwerpunkt_mm','LatschReserve_mm','Warnzeit_ms')
    $scale=@(1,100,100,100,1,100,100,1000,1000,1)
    for ($j=0;$j -lt $names.Count;$j++) {
        $v=[double]$values[$j]/$scale[$j]
        $row | Add-Member -NotePropertyName $names[$j] -NotePropertyValue ($v.ToString('0.###',$de))
    }
    $delta=[double]::Parse($row.Pitch_Grad,$de)-[double]::Parse($row.IC_Pitch_Grad,$de)
    $row | Add-Member -NotePropertyName MPU_IC_Grad -NotePropertyValue ($delta.ToString('F2',$de))
}

# V4.05 meldet alle gleichzeitig verletzten Bedingungen vor der Rundung.
function Get-BaliQuietReason([int]$mask) {
    if (!$mask) { return 'ruhig' }
    $reason=@()
    if ($mask -band 1) { $reason+='Fenster kurz' }
    if ($mask -band 2) { $reason+='Motorpaar unbestaetigt' }
    if ($mask -band 4) { $reason+='Pitchhub' }
    if ($mask -band 8) { $reason+='Gyromittel' }
    if ($mask -band 16) { $reason+='Gyrospitze' }
    return ($reason -join ', ')
}

function Save-BaliBench {
    $meta=Read-BaliLine
    if ($meta -cnotmatch '^Bala-V(?:3\.(?:9[6789]|100)|4\.0[12345]) (TMC222|AMIS30624) (TOF|Pendel) (\d+)$') { throw 'Pruefstandskopf fehlt.' }
    $motor=$Matches[1]; $kind=$Matches[2]; $n=[int]$Matches[3]
    $status=Read-BaliLine
    if ($status -notlike 'Ergebnis: *' -or $n -gt 2400 -or ($kind -eq 'TOF' -and ($n%20 -or $n -gt 180))) { throw 'Pruefstandsdaten unplausibel.' }
    $de=[Globalization.CultureInfo]::GetCultureInfo('de-DE')
    $t=[int[]]::new($n); $g=[double[]]::new($n); $x=[double[]]::new($n)
    # Eigene Zeitbasis fuer den letzten frischen TOF-Wert. Bei Abbruch
    # niemals den Abstand mit einem spaeter gemessenen Pitch kombinieren.
    # Ab V3.100 erst positive Winkel, Motorwinkel als siebtes Feld.
    $withIC=$kind -eq 'TOF' -and ($meta -like 'Bala-V3.100 *' -or $meta -like 'Bala-V4.0[12345] *')
    # V4.02 erweitert nur TOF. Alte Daten behalten das engere Winkelband.
    $paired=$kind -eq 'TOF' -and $meta -like 'Bala-V4.0[2345] *'
    $band=if ($paired) {0.25} else {0.18}
    $order=if ($withIC) { @(0,250,500,750,1000,-250,-500,-750,-1000) } else { @(-1000,-750,-500,-250,0,250,500,750,1000) }
    $pattern='^(\d+);(-?\d+);(-?\d+);(-?\d+);(\d+);(-?\d+)'
    if ($withIC) { $pattern+=';(-?\d+)' }
    $angles=$kind -eq 'TOF' -and $meta -like 'Bala-V4.0[12345] *'
    if ($angles) { $pattern+=';\d+(?:;-?\d+){8};\d+' }
    if ($paired) { $pattern+=';1' } # Nur vollstaendige L/R-Paare als Stuetzstelle
    $pattern+='$'
    $diag=@()
    if ($kind -eq 'TOF' -and ($withIC -or $meta -like 'Bala-V3.99 *')) {
        $line=Read-BaliLine
        if ($line -cnotmatch '^Ausrichtung [01] \d+(?: -?\d+){5} \d+ -?\d+ \d+ -?\d+$') {throw 'TOF Ausrichtung fehlt.'}
        [int[]]$a=($line -split ' ')[1..11]
        if ($a[0]) {
            $diag+="Kalibrierung Ende $($a[1]) ms | Soll/Ist $($a[2]/100.0)/$($a[3]/100.0) Grad | Spitze $($a[4]/100.0) Grad | L/R $($a[5])/$($a[6]) Schritte"
            $diag+="Kalibrierung Pitch aus IC $($a[10]/100.0) Grad | MPU minus IC $(($a[3]-$a[10])/100.0) Grad"
            if ($a[7]) {
                $diag+="Kalibrierung letzter TOF $($a[7]) ms | Pitch $($a[8]/100.0) Grad | Achse $($a[9]/1000.0) mm"
            } else { $diag+='Kalibrierung ohne gueltige TOF-Probe im Motorlauf' }
        } else { $diag+='Kalibrierung ohne Motorfreigabe' }
    }
    $traceN=0
    if ($angles) {
        $header=Read-BaliLine
        if ($header -cnotmatch '^Winkel (\d+) (\d+) (\d+)$') { throw 'Winkeldiagnose fehlt.' }
        $traceN=[int]$Matches[1]; $warn=[int]$Matches[2]; $quiet=[int]$Matches[3]
        if ($traceN -gt 180 -or $quiet -lt 1) {throw 'Winkelkopf ungueltig.'}
        $diag+="Diagnose Ruhe ab $quiet ms | laengste Zeit ueber 1,20 Grad $warn ms | MPU-Verlauf $traceN Takte"
    }
    if ($paired) {
        $gate=Read-BaliLine
        if ($gate -cnotmatch '^Pruefung -?\d+ -?\d+ -?\d+(?: \d+){8}$') {throw 'Start- oder Fixierungsdiagnose fehlt.'}
        [int[]]$q=$gate.Split(' ')[1..11]
        if ($q[8] -gt $q[7] -or $q[7]-$q[8] -gt 1) {throw 'Sperrzaehler unplausibel.'}
        $axis=if ($q[2] -lt 0) {'fehlt'} else {"$($q[2]/1000.0) mm"}
        $diag+="Diagnose Start Pitch $($q[0]/100.0) Grad | Gyro $($q[1]/100.0) Grad/s | letzte gueltige Achse $axis | Ziel 140..170 mm"
        $diag+="Diagnose Start gesperrt: MPU-Takte Pitch/Gyro $($q[3])/$($q[4]) | TOF-Abfragen fehlend/Abstand $($q[5])/$($q[6])"
        $diag+="Diagnose Fixierung Sperren/Fortsetzungen $($q[7])/$($q[8]) | letzte Pruefung $($q[9]) ms | Differenz abs $($q[10]/1000.0) Grad"
    }
    $quiet405=$kind -eq 'TOF' -and $meta -like 'Bala-V4.05 *'
    if ($quiet405) {
        $line=Read-BaliLine
        if ($line -cnotmatch '^Ruhe \d+ \d+ -?\d+ \d+ \d+ \d+$') {throw 'Ruhefenster fehlt.'}
        [int[]]$w=$line.Split(' ')[1..6]
        if ($w[4] -gt 31 -or $w[5] -ne 4000) {throw 'Ruhefenster unplausibel.'}
        if ($q[7]) {
            $diag+="Diagnose Ruhefenster $($w[0]) ms | Pitchhub $($w[1]/1000.0) Grad | Gyro Mittel/Spitze $($w[2]/1000.0)/$($w[3]/1000.0) Grad/s | $(Get-BaliQuietReason $w[4]) | Zeitlimit $($w[5]) ms"
        } else { $diag+='Diagnose Ruhefenster nicht angefordert' }
    }
    $last=-1; $maxDt=0; $inside=0; $sumError=0.0; $maxError=0.0
    $data=@(for ($i=0;$i -lt $n;$i++) {
        $line=Read-BaliLine
        if ($line -cnotmatch $pattern) { throw "Probe $i defekt." }
        $t[$i]=[int]$Matches[1]; $target=[int]$Matches[2]; $pitch=[int]$Matches[3]
        $g[$i]=[int]$Matches[4]/100.0; $raw=[int]$Matches[5]; $x[$i]=[int]$Matches[6]/1000.0
        if ($t[$i] -le $last) { throw 'Zeitstempel ungueltig.' }
        if ($i) { $maxDt=[Math]::Max($maxDt,($t[$i]-$last)) }
        $last=$t[$i]
        if ($kind -eq 'TOF' -and ($target -ne $order[[Math]::Floor($i/20)] -or [Math]::Abs($pitch-$target) -gt 40 -or
            [Math]::Abs($g[$i]) -gt 2 -or !$raw -or $raw -ge 8190 -or $x[$i] -lt 0)) { throw 'TOF-Punkt ungueltig.' }
        if ($kind -eq 'TOF') {
            # Fahrzeit zwischen den Winkeln getrennt vom Probenabstand ausgeben.
            if ($i%20) { $inside=[math]::Max($inside,($t[$i]-$t[$i-1])) }
            $err=[math]::Abs($pitch-$target)/100.0
            $sumError+=$err
            $maxError=[math]::Max($maxError,$err)
            if (($withIC -or $meta -like 'Bala-V3.9[89] *') -and $err -gt $band) { throw 'TOF Winkel ausserhalb des Messbandes.' }
        }
        if ($kind -eq 'Pendel' -and ($target -or $raw -or $maxDt -gt 21)) { throw 'Pendelprobe ungueltig.' }
        $row=[pscustomobject]@{ms=$last;Soll_Grad=($target/100.0).ToString('F2',$de);Pitch_Grad=($pitch/100.0).ToString('F2',$de)
            IC_Pitch_Grad=if ($withIC) { ([int]$Matches[7]/100.0).ToString('F2',$de) };
            GyroZ_korr_Grad_s=$g[$i].ToString('F2',$de);TOF_mm=if ($raw) {$raw};TOFAchse_mm=if ($raw) {$x[$i].ToString('F3',$de)}}
        if ($angles) {
            Add-BaliAngle $row ($line.Split(';')[7..16]) $de
            if ($paired) {
                $row | Add-Member -NotePropertyName Paarstatus -NotePropertyValue 1
                $row | Add-Member -NotePropertyName Faktor_MPU_IC -NotePropertyValue ''
            }
            $lag=$last-[int]$row.MPU_ms
            if ($lag -lt 0 -or $lag -gt 7) { throw 'TOF/MPU-Zeitversatz ungueltig.' }
        }
        $row
    })
    # Nur MPU-Daten, keine vervielfachten TOF-Abstaende. Auch bei n=0 sichern.
    $tracePattern='^D(?:;-?\d+){4};\d+(?:;-?\d+){8};\d+'
    if ($paired) { $tracePattern+=';[012]' }
    if ($quiet405) { $tracePattern+=';(?:[0-9]|[12][0-9]|3[01])' }
    $tracePattern+='$'
    $prev=-1
    $trace=@(for ($j=0;$j -lt $traceN;$j++) {
        $line=Read-BaliLine
        if ($line -cnotmatch $tracePattern) {throw "Winkelverlauf $j defekt."}
        $v=$line.Split(';')
        if ([int]$v[5] -le $prev) {throw 'MPU-Zeitfolge ungueltig.'}
        $prev=[int]$v[5]
        $row=[pscustomobject]@{Soll_Grad=([int]$v[1]/100.0).ToString('F2',$de);Pitch_Grad=([int]$v[2]/100.0).ToString('F2',$de)
            IC_Pitch_Grad=([int]$v[3]/100.0).ToString('F2',$de);GyroZ_korr_Grad_s=([int]$v[4]/100.0).ToString('F2',$de)}
        Add-BaliAngle $row $v[5..14] $de
        if ($quiet405) {
            # Null ausserhalb einer Nachpruefung ist keine Ruhefreigabe.
            $reason=if ($v[15] -eq '2' -or [int]$v[16]) { Get-BaliQuietReason $v[16] } else { '' }
            $row | Add-Member -NotePropertyName RuheMaske -NotePropertyValue ([int]$v[16])
            $row | Add-Member -NotePropertyName RuheStatus -NotePropertyValue $reason
        }
        if ($paired) {
            $row | Add-Member -NotePropertyName Paarstatus -NotePropertyValue ([int]$v[15])
            # Kein aussagekraeftiger Winkelfehler bei halbem Radpaar.
            if ($v[15] -eq '0') { $row.MPU_IC_Grad='' }
        }
        $row
    })
    if ((Read-BaliLine) -cne "END BALi $n") { throw 'Pruefstand unvollstaendig.' }
    $folder=New-Item -ItemType Directory -Force -Path $OutputDirectory
    $base=Join-Path $folder.FullName ("LearnDist_$(Get-Date -Format 'yyyyMMdd_HHmmss_fff')_$($motor)_$kind")

    if ($traceN) {
        $trace | Export-Csv "$($base)_Winkel.csv" -NoTypeInformation -Encoding UTF8 -Delimiter ';'
        $sumA=$sumK=$peak=0.0
        foreach ($r in $trace) {
            $p=[double]::Parse($r.GyroPitch_Grad,$de)
            $sumA+=[Math]::Pow([double]::Parse($r.AccPitch_Grad,$de)-$p,2)
            $sumK+=[Math]::Pow([double]::Parse($r.AccKorr_Grad,$de)-$p,2)
            $peak=[Math]::Max($peak,[Math]::Abs([double]::Parse($r.Alpha_Grad_s2,$de)))
        }
        $diag+="Diagnose Verlauf | max abs Alpha $peak Grad/s^2 | RMS Acc/Gyro vor/nach $([Math]::Round([Math]::Sqrt($sumA/$traceN),3))/$([Math]::Round([Math]::Sqrt($sumK/$traceN),3)) Grad"
        $r=$trace[-1]
        $diag+="Diagnose letzter MPU-Takt $($r.MPU_ms) ms | Gyro/Acc/korr $($r.GyroPitch_Grad)/$($r.AccPitch_Grad)/$($r.AccKorr_Grad) Grad | BetaS $($r.BetaS_Grad) Grad | xS/Reserve $($r.Schwerpunkt_mm)/$($r.LatschReserve_mm) mm"
    }
    $report=@($meta,$status,"Proben $n | groesster Abstand $maxDt ms")
    $report+=$diag
    if ($kind -eq 'TOF' -and $n) {
        $report+="Kalibrierung $($n/20)/9 | Fehler abs. Mittel $([math]::Round($sumError/$n,3)) max $maxError Grad | im Punkt max $inside ms"
    }
    if ($status -eq 'Ergebnis: Pendel beendet' -and $last -ge 15000) {
        $report+=@(Measure-BaliPendulum $t $g)
    } elseif ($kind -eq 'TOF' -and $n) {
        $valid=$status -eq 'Ergebnis: TOF beendet' -and $n -eq 180
        # Nullpunkt als Bezug. Nur vollstaendige und freigegebene Tabellen auswerten.
        $zero=if ($withIC) { ($x[0..19] | Measure-Object -Average).Average } elseif ($n -ge 100) { ($x[80..99] | Measure-Object -Average).Average }
        $worst=0.0
        for ($i=0;$i -lt $n;$i+=20) {
            $mean=($x[$i..($i+19)] | Measure-Object -Average).Average
            $sq=0.0
            for ($k=$i;$k -lt $i+20;$k++) { $sq+=($x[$k]-$mean)*($x[$k]-$mean) }
            $actual=0.0
            for ($k=$i;$k -lt $i+20;$k++) { $actual+=[double]::Parse($data[$k].Pitch_Grad,$de)/20 }
            $icText=''
            if ($withIC) {
                $ic=0.0
                for ($k=$i;$k -lt $i+20;$k++) { $ic+=[double]::Parse($data[$k].IC_Pitch_Grad,$de)/20 }
                $icText=" | IC $($ic.ToString('F3',$de)) Grad | MPU-IC $(($actual-$ic).ToString('F3',$de)) Grad"
            }
            if ($paired) {
                # Mittelwerte relativ zur gemessenen Nullstellung desselben Laufs.
                # Kleine Nenner unter einem nominalen Mikroschritt auslassen.
                if (!$i) { $zeroPitch=$actual; $zeroIC=$ic }
                $ratio='offen'
                if ([Math]::Abs($ic-$zeroIC) -ge 0.1125) {
                    $ratio=(($actual-$zeroPitch)/($ic-$zeroIC)).ToString('F4',$de)
                    for ($k=$i;$k -lt $i+20;$k++) { $data[$k].Faktor_MPU_IC=$ratio }
                }
                $icText+=" | Faktor dMPU/dIC $ratio"
            }
            if ($angles) {
                $means=foreach ($field in 'GyroPitch_Grad','AccPitch_Grad','AccKorr_Grad','BetaS_Grad','Schwerpunkt_mm','LatschReserve_mm') {
                    $sum=0.0
                    for ($k=$i;$k -lt $i+20;$k++) { $sum+=[double]::Parse($data[$k].$field,$de) }
                    ($sum/20).ToString('F3',$de)
                }
                $icText+=" | Gyro/Acc/korr $($means[0])/$($means[1])/$($means[2]) Grad | BetaS $($means[3]) Grad | xS/Reserve $($means[4])/$($means[5]) mm"
            }
            $errorText='offen'
            if ($null -ne $zero) {
                $err=$mean-$zero
                $worst=[Math]::Max($worst,[Math]::Abs($err))
                $errorText=$err.ToString('F2',$de)
            }
            $report+="Kalibrierung Soll/Ist $($data[$i].Soll_Grad)/$($actual.ToString('F3',$de)) Grad$icText | Achse $($mean.ToString('F2',$de)) mm | Delta 0 Grad $errorText mm | Sigma $([Math]::Round([Math]::Sqrt($sq/19),2)) mm"
        }
        if (!$valid) { $report+='WARNUNG Keine Freigabe. Referenzabstand, Streuung und Fixierung pruefen.' }
        if ($worst -ge 1) { $report+='WARNUNG Abweichung mindestens 1 mm. Geometrie pruefen.' }
    } else { $report+='WARNUNG Teilmessung ohne Freigabe zur Identifikation.' }
    if ($n) { $data | Export-Csv "$base.csv" -NoTypeInformation -Encoding UTF8 -Delimiter ';' }
    $text=$report -join [Environment]::NewLine
    Set-Content "$base.txt" $text -Encoding UTF8
    Show-BaliTest $text $base
    if (!$NoClipboard) { try { Set-Clipboard -Value $text } catch { Write-Warning 'Zwischenablage nicht verfuegbar.' } }
}
