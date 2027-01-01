# V3.97, Format 35. Nur synchrone Proben. Alle Wege vorwaerts positiv.
function Write-TireGraph($rows,$base) {
    $scale=4.0
    foreach($r in $rows) {
        $scale=[math]::Max($scale,[math]::Max([math]::Abs($r.TOF_mm),[math]::Abs($r.Achse_mm)))
    }
    $scale=[math]::Ceiling($scale)
    $v=[Text.StringBuilder]::new()
    [void]$v.AppendLine('<svg xmlns="http://www.w3.org/2000/svg" width="960" height="580" viewBox="0 0 960 580"><rect width="100%" height="100%" fill="white"/><g font-family="Arial" fill="#163751"><text x="54" y="35" font-size="24">BALi   /   ReifenHyst   |   Weg gegen gemessenen Pitch</text>')
    [void]$v.AppendLine('<text x="54" y="66" fill="#007878">Pitch steigt</text><text x="216" y="66" fill="#cc5026">Pitch sinkt</text><text x="375" y="66" fill="#657489">Achse kinematisch</text><text x="610" y="66">5-Punkt-Mittel je Zweig</text>')
    foreach($i in -8,-6,-4,-2,0,2,4,6,8) {
        $x=480+45*$i
        [void]$v.AppendLine("<path d='M$x 90 V500' stroke='#dde4ea'/><text x='$x' y='525' text-anchor='middle'>$i</text>")
    }
    foreach($i in -1,0,1) {
        $y=295-200*$i
        [void]$v.AppendLine("<path d='M75 $y H885' stroke='#9bb0c2'/><text x='63' y='$y' text-anchor='end'>$($scale*$i)</text>")
    }
    foreach($field in 'Achse_mm','TOF_mm') {
        # Zentriert mitteln. Ein nachlaufender Filter wuerde selbst
        # einen scheinbaren Abstand der beiden Zweige erzeugen.
        $prev=$null
        for ($k=0;$k -lt $rows.Count;$k++) {
            $r=$rows[$k]
            if (!$prev -or $r.ms-$prev.ms -gt 70 -or $r.Ast -ne $prev.Ast -or $r.Zyklus -ne $prev.Zyklus) {
                if ($prev) { [void]$v.AppendLine("'/>") }
                $color=if ($field -eq 'Achse_mm') {'#657489'} elseif ($r.Richtung -gt 0) {'#007878'} else {'#cc5026'}
                [void]$v.Append("<polyline fill='none' stroke='$color' stroke-width='1.5' points='")
            }
            $sum=$r.$field; $count=1
            for ($offset=1;$offset -le 2 -and $k -ge $offset -and $k+$offset -lt $rows.Count;$offset++) {
                $left=$rows[$k-$offset]; $right=$rows[$k+$offset]
                if ($left.Ast -ne $r.Ast -or $right.Ast -ne $r.Ast -or
                    $left.Zyklus -ne $right.Zyklus -or $r.ms-$rows[$k-1].ms -gt 70 -or
                    $rows[$k-$offset+1].ms-$left.ms -gt 70 -or $right.ms-$rows[$k+$offset-1].ms -gt 70) {break}
                $sum+=$left.$field+$right.$field; $count+=2
            }
            $x=[int](480+45*$r.Pitch_Grad)
            $y=[int](295-200*$sum/$count/$scale)
            [void]$v.Append("$x,$y ")
            $prev=$r
        }
        if ($prev) { [void]$v.AppendLine("'/>") }
    }
    [void]$v.AppendLine('<text x="430" y="556">Pitch [Grad]</text><text x="22" y="320" transform="rotate(-90 22 320)">Weg [mm]</text></g></svg>')
    Set-Content "$base.svg" $v.ToString() -Encoding UTF8
}

function Save-BaliTire {
    $meta=Read-BaliLine
    if ($meta -cnotmatch '^Bala-V(?:3\.(?:9[789]|100)|4\.0[12345]) (TMC222|AMIS30624) ReifenHyst ([1-8])$') { throw 'Reifenkopf fehlt.' }
    $motor=$Matches[1]; $mode=[int]$Matches[2]
    $cal=@(for ($j=0;$j -lt 9;$j++) {
        if ((Read-BaliLine) -cnotmatch "^K $j (-?\d+)$" -or [math]::Abs([int]$Matches[1]) -gt 5000) {throw 'Kalibrierung defekt.'}
        [int]$Matches[1]
    })
    $last=0; $miss=0; $n=0
    $rows=@(while ($true) {
        $line=Read-BaliLine
        if ($line -cmatch '^Ergebnis: .+$') { $status=$line; break }
        if ($line -cnotmatch '^\d+(?:;-?\d+){14}$' -or ++$n -gt 12000) {throw "Reifenprobe defekt bei $last ms."}
        [int[]]$a=$line.Split(';')
        $t=$a[0]; $p=$a[7]/1000.0
        if ($t -le $last -or $t -gt 481000 -or ($last -and $t-$last -lt 30) -or
            $a[1] -notin (0..7) -or $a[2] -notin (0..7) -or $a[3] -notin (0..3) -or $a[4] -notin (0..4) -or
            $a[5] -notin 0,1 -or [math]::Abs($p) -gt 10 -or [math]::Abs($a[6]) -gt 8000 -or
            $a[10] -le 0 -or $a[10] -gt 120 -or $a[11] -lt 0) { throw "Reifenprobe unplausibel bei $t ms." }
        $u=($p+10)/2.5; $j=[Math]::Min(7,[int][Math]::Floor($u))
        if ([math]::Abs($cal[$j]+($u-$j)*($cal[$j+1]-$cal[$j])-$a[12]) -gt 3) {throw 'TOF-Korrektur inkonsistent.'}
        if ($last -and $t-$last -gt 70) { $miss++ }
        $last=$t
        $dir=if ($a[4] -lt 2) {0} elseif ($a[4] -eq 3) {-1} else {1}
        if ($mode -le 3 -and $a[3] -eq 2) { $dir=-$dir }
        [pscustomobject]@{ms=$t;MPU_Lag_ms=$a[1];Rad_Lag_ms=$a[2];Zyklus=$a[3];Ast=$a[4];Richtung=$dir;Halt=$a[5]
            Soll_Grad=$a[6]/1000.0;Pitch_Grad=$p;Gyro_Grad_s=$a[8]/100.0;Rad_mm=$a[9]/1000.0;Roh_mm=$a[10]
            Distanz_mm=$a[11]/1000.0;Korrektur_mm=$a[12]/1000.0;Ziel_mm=($a[11]-$a[12])/1000.0;Links=$a[13];Rechts=$a[14]
            Achse_mm=$null;TOF_mm=$null;Rest_mm=$null;Play_Grad=$null;Schwelle_mm=$null}
    })
    if ((Read-BaliLine) -cne "END BALi $n") {throw 'Reifenblock unvollstaendig.'}
    $folder=New-Item -ItemType Directory -Force -Path $OutputDirectory
    $base=Join-Path $folder.FullName ("LearnDist_$(Get-Date -Format 'yyyyMMdd_HHmmss_fff')_$($motor)_ReifenHyst$mode")
    $report=@($meta,$status,"Reifen $n frische Proben | Luecken >70 ms $miss","Kalibrierung -10..10 Grad in um | $cal")
    if ($status -ne 'Ergebnis: Reifen beendet') {$report+='WARNUNG Teilversuch. Keine Parameterfreigabe.'}
    $plot=[Collections.Generic.List[object]]::new()
    $events=[Collections.Generic.List[object]]::new()
    foreach ($cycle in 1,2,3) {
        $part=@($rows | Where-Object Zyklus -eq $cycle)
        if (!$part.Count) {continue}
        $ref=@($part | Where-Object Ast -eq 1 | Select-Object -Last 20)
        if ($ref.Count -lt 10) { $report+="WARNUNG Zyklus $cycle ohne Nullfenster";continue }
        $z=($ref.Ziel_mm|Measure-Object -Average).Average
        $p0=($ref.Pitch_Grad|Measure-Object -Average).Average
        $w0=($ref.Rad_mm|Measure-Object -Average).Average
        $ss=0.0;foreach($r in $ref){$ss+=($r.Ziel_mm-$z)*($r.Ziel_mm-$z)}
        $limit=[Math]::Max(3.0,3*[Math]::Sqrt(2*$ss/($ref.Count-1)))
        $play=0.0
        foreach ($r in $part) {
            # Play mit 1 Grad Test-Halbbreite. Kein identifizierter Reifenparameter.
            $phi=$r.Pitch_Grad-$p0
            $play=[Math]::Max($phi-1.0,[Math]::Min($phi+1.0,$play))
            $r.Play_Grad=[math]::Round($play,3)
            $r.Achse_mm=[math]::Round($r.Rad_mm-$w0+55*[math]::PI/180*$phi,4)
            $r.TOF_mm=[math]::Round($z-$r.Ziel_mm,4)
            $r.Rest_mm=[math]::Round($r.Achse_mm-$r.TOF_mm,4)
            $r.Schwelle_mm=[math]::Round($limit,3)
            if ($r.Ast -ge 2) {$plot.Add($r)}
        }
        $report+="Reifen Zyklus $cycle | Schwelle $([math]::Round($limit,2)) mm"
        $origin=$ref
        $ratePeak=0.0
        # Reale mittlere Rate fuer jedes Rampensegment getrennt ermitteln.
        $rampStart=$null
        foreach ($r in $part) {
            if ($r.Halt) { $rampStart=$null; continue }
            if (!$rampStart) { $rampStart=$r;continue }
            if ($r.ms-$rampStart.ms -ge 500) {
                $speed=1000*($r.Pitch_Grad-$rampStart.Pitch_Grad)/($r.ms-$rampStart.ms)
                $ratePeak=[math]::Max($ratePeak,[math]::Abs($speed))
                $rampStart=$r
            }
        }
        $report+="Reifen Rate | Maximum ueber 0,5 s $([math]::Round($ratePeak,2)) Grad/s"
        foreach ($leg in 2,3,4) {
            $b=@($part|Where-Object Ast -eq $leg)
            if (!$b.Count) {break}
            $x0=($origin.TOF_mm|Measure-Object -Average).Average
            $a0=($origin.Achse_mm|Measure-Object -Average).Average
            $first=$ok=$null; $hits=0; $sign=0; $prev=0
            foreach($r in $b) {
                $dx=$r.TOF_mm-$x0; $da=$r.Achse_mm-$a0
                $sg=[math]::Sign($dx)
                if ($sg -ne $sign -or $r.ms-$prev -gt 70 -or [math]::Abs($dx) -lt $limit) {$hits=0}
                $prev=$r.ms; $sign=$sg
                if ([math]::Abs($dx) -lt $limit) {continue}
                if (!$first) {$first=$r}
                if (!$hits) {$start=$r}
                $hits++
                if ($hits -ge 5 -and $r.ms-$start.ms -ge 180 -and $sg*$da -ge 1) {
                    $ok=$start;break
                }
            }
            $hint=if ($first) {$first.Pitch_Grad} else {'offen'}
            $angle=if ($ok) {$ok.Pitch_Grad} else {'offen'}
            $report+="Reifen $cycle/$leg | TOF zuerst $hint | bestaetigter Beginn $angle Grad"
            $events.Add([pscustomobject]@{Zyklus=$cycle;Ast=$leg;Richtung=$b[0].Richtung;Hinweis_ms=$first.ms;Hinweis_Grad=$hint;Beginn_ms=$ok.ms;Beginn_Grad=$angle;Bewegung=if($ok){$sign};Schwelle_mm=[math]::Round($limit,3)})
            $origin=@($b|Select-Object -Last 8)
            if ($mode -eq 4 -and $leg -lt 4) {
                $hold=@($b|Where-Object Halt -eq 1)
                if ($hold.Count -gt 5 -and $hold[-1].ms-$hold[0].ms -ge 2900) {
                    $early=($hold[0..4].TOF_mm|Measure-Object -Average).Average
                    $late=($hold[-5..-1].TOF_mm|Measure-Object -Average).Average
                    $report+="Reifen Halt $($hold[0].Soll_Grad) Grad | Drift $([math]::Round($late-$early,2)) mm"
                }
            }
        }
        # Gleiches Istwinkelband auf beiden Aesten, keine Zeitintegration.
        $bins=@{}
        foreach ($r in $part) {
            if (!$r.Richtung) {continue}
            $k=[int][math]::Round(2*$r.Pitch_Grad)
            if (!$bins.ContainsKey($k)) {$bins[$k]=@(0.0,0,0.0,0)}
            $i=if($r.Richtung -gt 0){0}else{2}
            $bins[$k][$i]+=$r.TOF_mm; $bins[$k][$i+1]++
        }
        $width=@(foreach($v in $bins.Values){if($v[1] -ge 3 -and $v[3] -ge 3){[math]::Abs($v[0]/$v[1]-$v[2]/$v[3])}})
        if ($width.Count) { $report+="Reifen Zweigabstand | Mittel $([math]::Round(($width|Measure-Object -Average).Average,2)) mm | $($width.Count) Winkelklassen" }
    }
    if ($rows.Count) {$rows|Export-Csv "$base.csv" -NoTypeInformation -Encoding UTF8 -Delimiter ';'}
    if ($events.Count) {$events|Export-Csv "$($base)_Beginn.csv" -NoTypeInformation -Encoding UTF8 -Delimiter ';'}
    if ($plot.Count) {Write-TireGraph $plot $base}
    $text=$report -join [Environment]::NewLine
    Set-Content "$base.txt" $text -Encoding UTF8
    Show-BaliTest $text $base
    if (!$NoClipboard){try{Set-Clipboard -Value $text}catch{Write-Warning 'Zwischenablage nicht verfuegbar.'}}
}
