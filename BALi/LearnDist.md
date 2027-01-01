# Messdaten aus M_LearnDistCtrl ab V3.6

1. Firmware auf das NUCLEO-F401RE laden. Das ST-LINK-USB-Kabel mit dem PC verbinden und den COM-Port in anderen Terminalprogrammen schließen.
2. `LearnDist.cmd` doppelt anklicken. Das Fenster zeigt den erkannten ST-LINK-Port an. Bei mehreren Boards im Ordner BALi beispielsweise `.\LearnDist.cmd -Port COM11` starten.
3. Das Fahrzeug sichern, ein festes Ziel ausrichten und M_LearnDistCtrl starten. Während der Fahrt bricht B1 die Messung ab. Das Fahrzeug sendet auch bei Abbruch die bis dahin erfassten Werte.
4. Nach dem Motorstopp die Übertragung abwarten. Die Meldung im PC-Fenster bestätigt das Speichern. Mit **Strg+V** die Kurzdiagnose in den Chat einfügen. Für die komplette Zeitreihe zusätzlich die CSV-Datei anhängen.
5. Bei ReifenHyst gibt es keinen Wiederholversand. Bei einer Unterbrechung anderer Tests das Fenster offen lassen und die Messung erneut senden. Ab V3.52 im Lernmenue **USB erneut** waehlen. Am Ergebnisbildschirm sendet **B1** erneut.
6. Die CMD wartet nach dem Speichern auf die naechste Messung. **Q** im Konsolenfenster beendet die Aufzeichnung.

Die Daten liegen unter `BALi\Messdaten\LearnDist_Datum_Uhrzeit_Millisekunden`. Die TXT-Datei enthält Diagnose und Parametersätze, die CSV-Datei enthält die Zeitreihe mit Semikolon und Dezimalkomma. Die Versuchsnummer verbindet beide Dateien. Die automatische Zwischenablage lässt sich mit `-NoClipboard` abschalten.

## Kurzchronik ab V3.87

Die Einträge beschreiben Änderungen der Firmware. Für die aktuellen Mechaniktests gelten die Profile aus V3.93, die Freigabe aus V3.94 und die Winkelgrenzen aus V3.95 mit den unten beschriebenen Anpassungen aus V3.96. Die ausführlichen Abschnitte darunter dokumentieren den jeweiligen früheren Stand.

| Version | Änderung und Bedeutung für den Versuch |
|---|---|
| V3.87 | **dyn.MassVert** erhält getrennte Freigaben für M1 und M2. Der Kd-Anteil ist beim Anfahren und im Plateau wählbar. Ab Bremsbeginn gilt der volle Kd. Die Serie sendet über USART2 per DMA. |
| V3.88 | Referenz, Diagnose, gesicherter Kippversuch und aktive Fahrt sind beim Kompilieren wählbar. Der Translationsnachweis berücksichtigt frische TOF-Zeitstempel sowie den zeitlichen Bezug zu Radposition und Pitch. Die Rotationskompensation lässt sich zunächst ohne Motoreingriff auswerten. |
| V3.89 | Das Rückwärtsprofil über 25 mm erhält 225 ms je Rampe und 2.000 ms Konstantfahrt. Die Spitze beträgt 11,24 mm/s. Ab Fahrfreigabe bleiben insgesamt 5 s für Fahrt und Nachlauf. |
| V3.90 | Zeitregister des VL53L0X korrigiert. Messzeitbudget 30 ms, Sensorperiode 40 ms, Abfrage alle 49 ms. In der aktiven Fahrt entfällt der separate Abbruch nach 850 ms ohne Translationsnachweis. Die Gesamtzeit bleibt begrenzt. |
| V3.91 | Die zulässige Standardabweichung des Pitchfehlers steigt nach Kippstart in der aktiven Fahrt von 3,60° auf 5,48°. Die absoluten Abschaltwinkel bleiben unverändert. |
| V3.92 | Für die aktive Rückwärtsfahrt über 25 mm gelten 160 ms je Rampe, 3.000 ms Konstantfahrt und 7,91 mm/s Spitze. Beim Aufrichten fällt der Fahranteil während der Konstantfahrt bis +3° auf null. Der Nachweis nutzt neun frische Proben. |
| V3.93 | **dyn.MassVert** fährt automatisch A, B und C je einmal in beide Richtungen mit 100 % Kd. Rampen und Plateau dauern siebenmal so lang bei weiterhin 12 mm/s. Die Beobachtungszeit beträgt 2.500 ms je Richtung. |
| V3.94 | Die Mechanikzentrierung zielt auf ±0,2°. Nach 6 s darf sie ±0,6° akzeptieren. Vor M1 sind bis zu 8 s Korrekturzeit und 8,9 s bis zur Freigabe möglich. Bei spätem M1 kann das Zeitfenster vor M2 kürzer sein. 500 ms Ruhe bleiben erforderlich. |
| V3.95 | Die automatische Ausrichtung darf bei bis zu ±8° beginnen. Der motorlose InitTest bleibt bei ±5°. Im aktiven Mechanikprofil schaltet `pitchKipp` bei ±12° ab. Die gesonderte Fahrgrenze von +10° und −10° bzw. −12° ab Kippstart bleibt erhalten. Alle Regleroptionen melden dieselbe Firmwareversion. |
| V3.96 | **dyn.MassVert** erhält bis zu 16 s Zentrierzeit, drei Schrittintervalle, eine späte Toleranz von ±0,8° und eine überwachte Rückstellung. Die Serie vergleicht sechs Profilpaare. Neu sind zwei motorlose Prüfstandstests und die Berechnung einer möglichen Anschlussbeschleunigung ohne Motoreingriff. |
| V3.97 | **ReifenHyst** ergänzt die TOF-Korrekturtabelle, langsame Winkelstufen, geschlossene Zyklen, Halteversuche und vier Rampen. Format 35 liefert synchrone Messwerte für die Auswertung von Restweg, Bewegungsbeginn und Zweigabstand. Das Play-Modell ist rein diagnostisch. |
| V3.98 | **TOF Geometrie** richtet das Chassis mit beiden Steppern automatisch aus. Beide Räder vor dem Start fixieren. Die MPU bestätigt jeden Winkel. Die Rückkehr auf 0° gehört zur Freigabe. **MPU Pendel** bleibt motorlos. |
| V3.99 | **TOF Geometrie** schaltet bei ±15° ab. Die neun Sollwinkel bleiben bei −10° bis +10°. Die Wache für die Radfixierung bleibt bei 1,5° Abweichung. Bei Abbruch meldet die Firmware auch ohne vollständigen Messpunkt die letzten Zustandswerte. |
| V3.100 | **TOF Geometrie** bestimmt den Bezug unter Haltestrom und misst zuerst 0° und positive Winkel. MPU, IC-Pitch und TOF-Achsabstand stehen je Probe in der CSV. USB und Zurueck haben feste Menüzeilen. |
| V4.01 | **TOF Geometrie** vergleicht IC, Gyro, Beschleunigungswinkel und fusionierten Pitch. Tangentialkorrektur, Schwerpunktwinkel, Latschreserve und Warnzeit dienen nur der Diagnose. Die letzten 180 MPU-Takte werden separat exportiert. |
| V4.02 | **TOF Geometrie** stellt ab einer Abweichung über 0,20° nach und misst innerhalb ±0,25° nach 500 ms Ruhe. Nur bestätigte Radpaare zählen. Bei mehr als 1,50° Differenz zwischen MPU und IC folgt eine Nachprüfung im Stand. Startdiagnose und Winkelverhältnis ergänzen den Export. |
| V4.03 | **Fahrstrecke** ersetzt die V3.88-Buildvarianten. Vor jeder aktiven Rückwärtsfahrt werden 5, 10 oder 25 mm am Drehknopf gewählt. Regler, Translationsnachweis und USB-Auswertung verwenden das bestätigte Profil. |
| V4.04 | **TOF Geometrie** zeigt vor dem Knopfdruck unten den aktuellen horizontalen Abstand X und den Achsabstand A in mm. Die Bewertung gilt nur für das Abstandsfenster. |
| V4.05 | **TOF Geometrie** prüft bei gesperrter Bewegung den Stillstand über ein gleitendes Fenster. PowerShell zeigt die Ruhebedingungen getrennt vom Fixierungsfehler. |

### V4.05 im Versuch

Wenn MPU-Pitch und Motorwinkel bei bestätigtem Motorpaar um mehr als 1,5° voneinander abweichen, bleiben die Motoren am aktuellen Ziel. In maximal 4 s muss mindestens ein zusammenhängendes Fenster von 500 ms vorliegen (bei 7 ms typischerweise 73 Werte über 504 ms). Beide Motorpositionen müssen unverändert bestätigt sein. Zulässig sind höchstens 0,35° Pitch-Spannweite, 0,5°/s Betrag des zeitgewichteten vorzeichenbehafteten Gyromittels und 8°/s absolute Gyrospitze. Die bisherigen Zeitgrenzen für Messpunkt und Gesamttest gelten weiterhin.

Bei Ruhe und höchstens 1,5° Differenz setzt die Ausrichtung automatisch fort. **TOF Fixierung** bedeutet weiterhin mehr als 1,5° Differenz trotz Ruhe. Die IC-Zähler messen keine Bewegung der Räder relativ zum Prüfstand. **TOF Ruhe fehlt** bedeutet, dass die Nachprüfung kein gültiges Ruhefenster rechtzeitig gefunden hat. Die Startbedingungen, die Annahme der TOF-Messpunkte und die ±15°-Abschaltung bleiben unverändert.

Der Bericht enthält das letzte Ruhefenster. In der Winkel-CSV nennt `RuheStatus` die Ursachen. `RuheMaske` kombiniert 1 für ein unvollständiges Fenster, 2 für fehlende Motorbestätigung, 4 für Pitchhub, 8 für Gyromittel und 16 für Gyrospitze. Null bedeutet nur bei Paarstatus 2 eine bestandene Ruheprüfung.

### V4.04 im Versuch

Bei ungefähr aufrechtem Chassis das feste, senkrechte Ziel auf etwa `X75 A155 OK` ausrichten. X ist der horizontale Abstand ab TOF wie beim Standtest, A der Abstand ab Radachse. Für `OK`, `zu nah` oder `zu weit` zählt der ungerundete Achsabstand (140–170 mm). R steht für den Rohwert bei einem rechnerischen Bodentreffer. Fehlende oder ungültige Werte werden gekennzeichnet. Die Anzeige ersetzt keine mechanische Sicherung.

Die Vorschau fragt den TOF alle 49 ms ab und aktualisiert die unterste Zeile alle 490 ms. Mit dem Knopfdruck endet die Vorschau. Die Startprüfung erfasst eigene Messwerte. Während der motorischen Ausrichtung bleibt die Vorschau aus. Die Ruheprüfung und Schutzgrenzen sind unverändert.

### V4.03 im Versuch

Nach erfolgreichem **InitTest** im Lernmenü **Fahrstrecke** wählen. Mit dem Drehknopf die gewünschte Rückwärtsfahrt markieren und per Druck bestätigen. Erst dann beginnt die Startprüfung. **Zurueck** verwirft die Auswahl und erhält die letzte Messung für **USB erneut**. Beim Einschalten sind 25 mm vorausgewählt, danach bleibt die letzte bestätigte Strecke bis zum Neustart im RAM.

| Sollweg | Rampe je Richtung | Konstantfahrt | Spitzengeschwindigkeit | Profil mit Nachlauf | Frische TOF-Proben je Fenster |
|---:|---:|---:|---:|---:|---:|
| −5 mm | 250 ms | 150 ms | 12,50 mm/s | 4.150 ms | 7 |
| −10 mm | 400 ms | 100 ms | 20,00 mm/s | 4.400 ms | 7 |
| −25 mm | 160 ms | 3.000 ms | 7,91 mm/s | 5.000 ms | 9 |

Die Tabelle `learnDrives` in `BALO/Src/balancer_t.c` enthält die drei Profile. Die Angabe „Modus 3“ im Protokoll kennzeichnet den aktiven Fahrregler für die bisherige Auswertung. Ältere Dateien bleiben lesbar. Die aufgezeichnete Strecke ist ein Sollwert, der tatsächliche Weg wird weiterhin getrennt geprüft.

### V4.02 im Versuch

- Beide Räder sichern und das Chassis unabhängig vom Haltestrom gegen Umfallen sichern. Für **TOF Geometrie** gelten beim Start und bei der Nullpunktprüfung 155 ±15 mm Achsabstand. Das entspricht in Nulllage 75 ±15 mm horizontal ab TOF. Die übrigen Lernversuche behalten ihre bisherigen Grenzen.
- Bei fehlender Freigabe nach fünf Sekunden nennt der Bericht die zuletzt fehlende Startbedingung. Die Zähler für Pitch und Gyro beziehen sich auf MPU-Takte, die für fehlende oder ungültige Daten und Abstand auf TOF-Abfragen. Die letzte gültige Achsdistanz kann älter als der letzte Pitch sein.
- Erst nach bestätigten Soll- und Istpositionen beider Räder wird die Fixierung bewertet. Über 1,50° Differenz sperrt die Steuerung neue Schritte sofort. Nach 500 ms Ruhe mit bestätigtem Paar prüft sie erneut. Bis einschließlich 1,50° setzt sie die Messung fort, darüber meldet sie `TOF Fixierung`. Ohne ausreichende Ruhe innerhalb von zwei Sekunden endet der Versuch mit `TOF Ruhe fehlt`. Haltestrom bleibt in beiden Fällen aktiv. B1 und die sofortige ±15°-Abschaltung bleiben wirksam.
- `Paarstatus` in der Winkel-CSV bedeutet 0 für ausstehende Bestätigung, 1 für ein vollständiges Paar und 2 für die Nachprüfung. Bei Status 0 bleibt `MPU_IC_Grad` leer. Der Bericht enthält Anzahl der Sperren und Fortsetzungen sowie Dauer und absoluten Fehler der letzten Nachprüfung.
- `Faktor_MPU_IC` ist die Änderung des mittleren MPU-Pitch geteilt durch die Änderung des mittleren IC-Winkels gegenüber dem gemessenen Nullpunkt desselben Laufs. Je Punkt werden 20 Proben gemittelt. Bei weniger als einem Mikroschritt IC-Differenz bleibt das Feld leer. Der Faktor dient nur der Diagnose. Für den erweiterten Export die aktualisierten PowerShell-Skripte zusammen verwenden.

### V4.01 im Versuch

Die Läufe vom 01.01.2027 um 16:05:37 und 16:06:55 erreichten je vier vollständige Punkte. Bei +7,5° blieb die Differenz MPU minus IC über 931 ms jeweils über 1,2°. Bei +10° stoppte die Fixierungswache beide Läufe. Der Versuch um 16:06:12 erreichte keine Motorfreigabe. Die Ursache ist offen.

- Das aktualisierte `LearnDist.cmd`-Paket mit den neuen PowerShell-Dateien verwenden. Das Protokoll 34 erkennt die Erweiterung an V4.01. Die TOF-CSV enthält je frischer Probe den MPU-Zeitstempel sowie die neuen Diagnosefelder. Die Datei `*_TOF_Winkel.csv` enthält nach Referenzbildung bis zu 180 MPU-Takte vor Ende oder Abbruch (nominal 1,26 s). Sie enthält keine wiederholten Entfernungen. Ohne Referenz bleibt nur der Textbericht.
- `GyroPitch_Grad` integriert ab Motorfreigabe. `AccPitch_Grad` ist der vorhandene Beschleunigungswinkel. `Alpha_Grad_s2` nutzt die tatsächliche Abtastzeit und 35 ms Filterzeitkonstante. Bei Lücken über 21 ms startet die Ableitung neu. `Tangential_mm_s2` folgt zusätzlich dem Beschleunigungsfilter. `AccKorr_Grad` berücksichtigt den Montageoffset und setzt eine feste Achse voraus. Die RMS-Differenzen zum Gyro sind ein Vergleich, kein unabhängiger Genauigkeitsnachweis.
- `BetaS_Grad`, `Schwerpunkt_mm` und `LatschReserve_mm` beziehen sich auf die angenommene Mitte der Aufstandsfläche. Positive Reserve bedeutet Schwerpunktprojektion innerhalb der Kontaktfläche. Die Druckverteilung wird nicht gemessen.
- `Warnzeit_ms` erfasst zusammenhängende Intervalle über 1,20° absoluter MPU-IC-Abweichung. Der Bericht nennt die längste Dauer im gesamten Lauf. Die Auswertung der Messpunkte beginnt wie bisher nach mindestens 300 ms Ruhe. Die sofortige Fixierungswache über 1,50°, die Winkelabschaltung und der Haltestrom bleiben unverändert.
- Für den nächsten Lauf Rad und Chassis getrennt markieren und filmen. Bei einer bleibenden Abweichung die Radfixierung und die tatsächliche Drehung pro Schritt unabhängig prüfen. Siehe [Erläuterungsskript](BALi_V4.01_Winkelbetrachtung.pdf).

### V3.100 im Versuch

Beide Räder fixieren und das Chassis unabhängig vom Motorstrom gegen Umfallen sichern. Nach **InitTest** und der Startfreigabe wartet die Steuerung mindestens 500 ms mit Haltestrom und genullten Motorzählern. Erst danach setzt sie den Bezug für den IC-Pitch. Bei 3 200 Mikroschritten pro Umdrehung gilt θ_IC = θ_Start − 0,1125° × (L + R)/2. Die IC-Zähler liefern keine unabhängige Messung des mechanischen Winkels.

Messfolge 0°, +2,5°, +5°, +7,5°, +10°, zurück auf 0°, −2,5°, −5°, −7,5°, −10°, zurück auf 0°. Je Messpunkt 20 frische Proben, beide Rückfahrten ohne zusätzlichen Messpunkt. Nur die vollständige Reihe mit erfolgreicher Rückkehr und bestandener Plausibilitätsprüfung gibt die Tabelle frei. Die 1,5°-Überwachung und die ±15°-Abschaltung bleiben aktiv.

Nach Messende, bei `TOF Fixierung`, `TOF Signal` oder `TOF Zeitgrenze` bleiben die Motoren nach Freigabe mit dem konfigurierten Haltestrom (Index 7) im Stillstand, auch während USB und im Lernmenü. Dort läuft keine aktive Lageregelung. Vor dem Lösen der Fixierung Chassis abstützen und B1 drücken oder Zurueck wählen. Schutzfehler können den Haltestrom absenken. **MPU Pendel** bleibt motorlos.

### V3.99 im Versuch

Nur auf dem gesicherten Prüfstand mit beiden fixierten Rädern verwenden. Chassis und Leitungen müssen bis zur neuen Abschaltgrenze mit zusätzlicher Reserve für den Nachlauf frei bleiben. Die Radfixierung vor dem Start selbst prüfen. Die Software überwacht nur die Plausibilität der Bewegung.

Bei `TOF L/R` liegen die Motoren mehr als zwei Schritte auseinander. `TOF Fixierung` bedeutet mehr als 1,5 Grad Differenz zwischen MPU und erwartetem Pitch.

Die Startgrenze ±8°, die Mechanikgrenze ±12° sowie die Grenzen für ReifenHyst und Fahrt bleiben erhalten. Für die aktive TOF-Kalibrierung greift eine eigene Winkelwache. `TOF Winkel`, `TOF Modus` und `TOF Sollwinkel` unterscheiden die gemessene Neigung von fehlerhaften Betriebszuständen und ungültigen Sollwerten.

Für das erweiterte Format 34 die mitgelieferten PowerShell-Dateien zusammen aktualisieren. Die TXT-Datei nennt Sollwinkel, letzten MPU-Wert, betragsgrößten Pitch mit Vorzeichen und den aus den Motorschritten erwarteten Pitch sowie L/R-Zähler. Der letzte gültige TOF-Achsabstand hat einen eigenen Zeitstempel und Pitch. Die Auswertung vergleicht jeden vollständigen 20er-Block auch bei Teilmessungen. Die Korrekturtabelle wird weiterhin erst nach neun Punkten, Rückkehr und erfolgreicher Prüfung freigegeben.

### V3.98 im Versuch

1. `LearnDist.cmd` starten und **InitTest** abschließen. Für **TOF Geometrie** beide Räder gegen Drehung und Verschiebung sichern. Das Chassis muss sich um die feststehende Achse frei neigen können. Den Aufbau auch bei abgeschalteten Motoren gegen Umfallen sichern. Ziel senkrecht bei etwa 75 mm horizontal ab TOF in Nulllage aufstellen.
2. **TOF Geometrie** wählen, Chassis ungefähr aufrecht (±8°) und ruhig positionieren. Mit dem Drehknopf die Fixierung bestätigen. Nach 500 ms Ruhe und drei gültigen Zielmessungen werden die Motoren automatisch freigegeben. B1 bricht ab und stoppt die Motoren. Bei einem Abbruch gibt es keine automatische Rückfahrt.
3. Das Chassis fährt −10° bis +10° in 2,5°-Stufen und danach zurück auf 0°. Die Motoren erhalten paarweise einzelne Mikroschritte mit mindestens 49 ms Abstand zwischen den Paaren. Der Pitch wird alle 7 ms geprüft. Während der Bewegung bleibt die TFT-Anzeige statisch. Je Winkel sind 300 ms Ruhe und 20 frische TOF-Proben im Band ±0,18° erforderlich.
4. Eine Differenz über 1,5° zwischen MPU und aus den IC-Zählern erwarteter Neigung deutet auf Bewegung der Räder, Schrittverlust oder ein Vorzeichenproblem hin. Weitere Stopps erfolgen bei 11° Neigung, mehr als zwei Schritten L/R-Differenz, über 200 ms ohne gültige TOF-Probe, 18 s je Position oder 90 s insgesamt. Die bestehende Treiber-, Weg-, MPU- und Gyroüberwachung bleibt aktiv. `LEARN_TOF_AUTO=0` sperrt die motorische Kalibrierung.
5. Nur **TOF beendet** nach Rückkehr und Tabellenprüfung gibt die Kalibrierung für **ReifenHyst** frei. Erst nach Motorstopp die Fixierung lösen. Die Tabelle gilt bis zum Reset, bis zum nächsten InitTest oder erneuten Kalibrieren. PowerShell zeigt die Winkelabweichung und die größte Probenlücke innerhalb eines Messpunkts getrennt von den Verfahrzeiten an. Das Protokoll bleibt Format 34 bei 115200 Baud.

### V3.97 im Versuch

[Vorlesungsskript zur Reifenhysterese](BALi_V3.97_Reifenhysterese.pdf) mit Zeichnung Rev. 1.6 und Messdaten der Profile B und C.

1. `LearnDist.cmd` vor dem Versuch öffnen. `ReifenHyst.ps1` muss neben `LearnDist.ps1`, `Mechanik.ps1` und `Pruefstand.ps1` liegen. USART2 bleibt bei 115200 Baud, 8N1. Für Format 35 ist kein USB-Replay möglich.
2. **InitTest**, dann **Stand 15s** prüfen. Das Fahrzeug gegen Umfallen sichern. Die Sicherung darf während eines gültigen Laufs keine Kraft einleiten. B1 beendet den Versuch.
3. **TOF Geometrie** mit ortsfester Radachse und senkrechtem Ziel bei 75 ±10 mm horizontal ab TOF bei 0° durchführen. Die neun Punkte von −10° bis +10° liefern die Abweichung zur mittleren Achsdistanz bei 0°. Die Firmware verwirft die Tabelle bei mehr als 3 mm Stichprobenstreuung je Punkt oder mehr als 5 mm Abweichung. Der Nullpunkt muss im Referenzfenster liegen. Ein neuer InitTest, Neustart oder neue Kalibrierung verwerfen die bisherige Tabelle. Nach Montageänderung oder Fahrzeugwechsel neu kalibrieren.
4. Achse freigeben, Sicherung und Ziel beibehalten. **ReifenHyst** mit **Stufen ±4°** beginnen. Erst nach Prüfung des Verlaufs auf ±6° und ±8° steigern. Jede Auswahl fährt dreimal 0 → +A → −A → 0, im zweiten Zyklus mit umgekehrten Vorzeichen. Stufenabstand 0,5°, Sollrate 0,5°/s, Ruhe 500 ms. **Halt 3/5/7** durchläuft je einmal ±3°, ±5°, ±7° mit 3 s Ruhe. **H1 bis H4** fahren je einen Zyklus ±4° mit 0,5 / 1 / 2 / 4°/s. Die erreichbare Istgeschwindigkeit hängt von den Reifen und vom Treiber ab.
5. Die Mechanikfreigabe verlangt anfangs ±0,2°, ab 6 s höchstens ±0,3°. Jede Haltezeit setzt höchstens 0,3° Sollabweichung und 0,3°/s gefilterte Drehrate voraus. Nach 4 s zusätzlicher Wartezeit bricht der Versuch ab. Im aktiven Test gelten zusätzlich 9° absolut, 1,5° Folgefehler, 150 ms ohne synchrones Messpaar und 480 s Gesamtdauer. Weg-, Treiber-, Gyro- und Taktwachen bleiben aktiv. `LEARN_TIRE=0` sperrt den Test. Fahr- und Standregler verwenden keine Reifenkompensation.
6. Nur neue quittierte TOF-Werte werden mit MPU und Radpaar auf das TOF-Leseende bezogen. Beide Zeitabstände dürfen jeweils höchstens 7 ms betragen. Die optische Messzeit bleibt unbekannt. Die Korrektur ist linear interpoliert und gilt nur für die Reifenanalyse.
7. Die CSV enthält die 49-ms-Proben, die TXT die Auswertung, `_Beginn.csv` die Ereignisse und die SVG die Kennlinie mit zentrierter Glättung. Ast 1 ist die Nullreferenz, 2 bis 4 sind die drei Teilbewegungen. Jede Richtung bezieht sich auf den Sollwinkelverlauf. Die Schwelle je Zyklus beträgt max(3 mm, 3·√2·σ) aus der Nullreferenz. Pro Ast werden der erste TOF-Hinweis und der erste mindestens fünf Proben und 180 ms lang bestätigte Ausschlag mit mindestens 1 mm gleichgerichtetem Achsweg getrennt ausgewiesen. Lücken über 70 ms unterbrechen die Bestätigung.
8. `Rest_mm` ist Achsweg minus korrigiertem TOF-Weg. Auch Schrittverluste, Schlupf und Geometriefehler können dazu beitragen. `Play_Grad` ist ein Vergleichsmodell mit 1° angenommener Halbbreite. Der mittlere Zweigabstand in mm vergleicht die TOF-Wege in 0,5°-Klassen des Istwinkels. Kein Wert ändert die Reglerparameter. Die Drift der Haltephasen ist noch keine identifizierte Zeitkonstante.

### V3.96 im Versuch

Vor dem Start `LearnDist.cmd` öffnen und den **InitTest** abschließen. Für die Aufzeichnung gehören `LearnDist.ps1`, `Mechanik.ps1` und `Pruefstand.ps1` in denselben Ordner. Den Aufbau gegen Umfallen sichern.

1. **Zentrierzeit**. Die Mechanik erhält je Ausrichtung bis zu 16 s Korrekturzeit. Einzelprofil und Serie senden während des Tests per DMA im Format 33. Der RAM hält nur die letzten Proben. Nach einem Ringumlauf ist ein erneuter Versand des ganzen Paars nicht mehr möglich. Die Bewegungsphasen werden im 7-ms-Raster gesendet, ruhige Abschnitte ausgedünnt.
2. **Schrittfolge**. Oberhalb von 3° beträgt der Mindestabstand 70 ms, sonst 98 ms und unter 0,5° 147 ms. Beide Räder müssen ihr letztes Ziel erreicht haben.
3. **Start**. Das Ziel bleibt ±0,2°. Ab 6 s darf das Freigabefenster ±0,8° betragen. Es sind weiterhin 500 ms Ruhe und gültige Freigabesignale erforderlich.
4. **Rückstellung**. Nach dem Impuls sind bis zum Eintritt in ±3° mindestens 0,2° Fortschritt je 2 s erforderlich. Stillstand, Zeitüberschreitung und zu schnelle Bewegung beenden den Versuch. Während der Rückstellung gilt die Abschaltung bei ±12°. Danach gilt beim Zentrieren wieder die ±8°-Wache.
5. **TOF Geometrie**. Radachse ortsfest lagern und eine feste senkrechte Fläche anvisieren. Drehknopf drücken und innerhalb von 60 s neun Winkel von −10° bis +10° in 2,5°-Schritten anfahren. Das TFT zeigt Soll und Ist in Hundertstelgrad. Je Punkt nach 200 ms Ruhe 20 frische Werte innerhalb ±0,4° und höchstens 2°/s halten. Die Auswertung vergleicht die Achsabstände mit dem Wert bei 0°. Es wird keine Korrektur gespeichert.
6. **Serie A1 bis B2**. A1, B1, C1, C2, C3 und B2 fahren jeweils in beide Richtungen. Beim Anfahren und im Plateau gelten der Reihe nach 100, 100, 100, 75, 50 und 50 % Kd. Ab Bremsbeginn gelten 100 %. Vor der Serie die Einzelprofile am gesicherten Aufbau prüfen.
7. **MPU Pendel**. Die Baugruppe um eine horizontale Achse oberhalb des Schwerpunkts frei aufhängen. Klein auslenken, mit dem Drehknopf starten und für 15 s frei schwingen lassen. Beide Prüfstandstests lassen die Motoren aus und senden anschließend Format 34. B1 bricht die Aufnahme ab. PowerShell schätzt Periode und Dämpfung aus dem Gyro. Für die Trägheitsmomente zusätzlich die tatsächlich pendelnde Masse mit `-Mass_kg` und den gemessenen Abstand der Aufhängung zum Schwerpunkt mit `-Pivot_mm` an `LearnDist.cmd` übergeben. Erforderlich sind mindestens vier Perioden mit höchstens 5 % relativer Streuung und ohne Amplitudenwachstum. Die Schätzung setzt ein starres, schwach ausgelenktes Pendel voraus.
8. **Anschlussbeschleunigung**. Ab 3° Gegenneigung nach Bremsende wird bis 2.500 ms nach Impulsbeginn eine Beschleunigung für ±5 mm/s mit einer Verstärkung von 12/s und einer Begrenzung auf ±50 mm/s² protokolliert. Der Wert geht ausschließlich in die Diagnose ein. Das Protokoll enthält außerdem den Rückstellstatus.

Ab V4.03 ist nur eine Firmware erforderlich. Die Strecke wird im Lernmenü vor dem Fahrtest gewählt.

### Aktuelle Mechanikprofile ab V3.93

| Profil | Anfahren und Bremsen jeweils | Plateau | Sollweg je Richtung |
|---|---:|---:|---:|
| A | 700 ms | 0 ms | 8,40 mm |
| B | 700 ms | 420 ms | 13,44 mm |
| C | 1.120 ms | 0 ms | 13,44 mm |

**Start und Abschaltung unterscheiden.** Die ±8° gelten beim Eintritt in die automatische Ausrichtung. Erst nach der Zentrierung und der Ruheprüfung darf ein Impuls beginnen. Nach der kontrollierten Rückstellung vor M2 gilt wieder die 8°-Wache. Die 12° sind eine Abschaltschwelle im Mechanikversuch, kein Sollwinkel und keine nachgewiesene mechanische Kippgrenze. Das Fahrzeug für die Versuche gegen Umfallen sichern.

Der Fahrversuch meldet seine Regleroption als `Fahrprofil Modus`. Die Auswertung liest auch ältere Protokolle mit `V388 Modus`.

## V3.87 - dyn.MassVert, Zentrierung und DMA

Vor der ersten Serie das Fahrzeug sichern und die Aufzeichnung starten. Zuerst Stand 15 s und ein Einzelpaar mit 100 % testen. Die automatische Zentrierung korrigiert bis zu 6 s lang. Der Mindestabstand beträgt 98 ms, unter 0,5° sind es 147 ms. Die Prognose über 98 ms unterdrückt Schritte, wenn die laufende Bewegung bereits zum Ziel führt. Die Freigabe erfordert 500 ms innerhalb ±0,20°, mit höchstens 3°/s und 2 mm/s im 98-ms-Mittel und maximal 24°/s am gefilterten Gyro. Beide Räder müssen ihr Ziel erreicht haben.

Im Menü **dyn.MassVert** lässt sich nach dem Einzelprofil der Kd-Anteil für den Anlauf wählen. **Serie ABC x3** wiederholt A bis C dreimal bei vollem Kd. **A-E Kd 100/75/50** fährt zuerst A bis E mit 100 %, danach mit 75 % und schließlich mit 50 %. Jedes Profil umfasst zwei entgegengesetzte Impulse. Der Faktor gilt für Beschleunigung und Plateau. Ab Bremsbeginn gilt wieder der eingestellte Kd. Die gespeicherten Werte bleiben unverändert.

| Profil | Anfahr- und Bremszeit jeweils | Plateau | Sollweg je Impuls bei 12 mm/s |
|---|---:|---:|---:|
| A | 100 ms | 0 ms | 1,20 mm |
| B | 100 ms | 60 ms | 1,92 mm |
| C | 160 ms | 0 ms | 1,92 mm |
| D | 160 ms | 80 ms | 2,88 mm |
| E | 160 ms | 160 ms | 3,84 mm |

Die Sollwege sind die Flächen unter den Geschwindigkeitsprofilen. Für die tatsächliche Bewegung Radweg, pitchkorrigierten Achsweg und TOF gemeinsam prüfen. Die ersten 700 ms ab M1 bleiben ohne erneute Zentrierschritte. M2 erhält eine eigene Freigabe nach frühestens 1,2 s und spätestens 6,8 s ab M1. Der Nachlauf beträgt 1,1 s. Fehlende Freigaben als solche auswerten.

Die Serie sendet über USART2 mit 115200 Baud, 8N1 und DMA. Einzeltests senden nach Motorstopp. Bei Serien die maximale Ringbelegung und die Anzahl der MPU-Intervalle über 7 ms prüfen. Die Datei `Mechanik_<IC>_<Serie>.csv` vergleicht M1 und M2 getrennt. Sie enthält unter anderem P- und D-Effektivwerte vor Begrenzung, D-Integral, Gegenneigung, Überschwingen und Abklingzeit. Leere Felder bedeuten fehlende Auswertbarkeit. Eine Wiederholung der Übertragung ersetzt die Einträge desselben Paars.

Beim separaten Rückwärtsfahrtest können zwei aufeinanderfolgende Proben bei höchstens −6° und negativer Drehrate mit aktueller Objekterkennung die Fahrt freigeben. Bis zur bestätigten Translation bleibt die Rückwärtsneigung vorgegeben. Bei −10° wird die Profilanregung gesperrt. Die rückwärtige Abschaltgrenze bleibt bei −12°.

## V3.86 - Stand 15 s und automatische Ausrichtung

Nach der Anlauframpe gelten 4 s aktive Zentrierung. Ein gemeinsamer Mikroschritt ist fruehestens nach 98 ms erlaubt, wenn beide ICs ihr Ziel melden und der effektive Gyrowert mindestens 14 ms innerhalb +/-3 Grad/s liegt. Die zweite Seite folgt nach einem Regeltakt. Das Ziel bleibt anschliessend fest. Fuer die Freigabe gelten weiterhin +/-0,20 Grad und 300 ms Ruhe. Die Standprobe dauert inklusive Ausrichtung 15 s, das Abfangfenster endet nach 6,2 s.

Eine Einzelspitze ueber 24 Grad/s sperrt neue Zielschritte und setzt die Spitzenpruefung zurueck. Erst 35 ms ununterbrochen oberhalb der Grenze stoppen die Zentrierung. Die Winkelwache greift weiterhin sofort. Die TXT-Datei nennt die ausloesende MPU-Probe mit Zeitpunkt, Pitch, Gyro roh, offsetkorrigiert und effektiv. Sie zaehlt nicht als Motorbefehl.

PowerShell gruppiert L/R-Schrittpaare. Die Auswertung vergleicht den Gyro-Effektivwert der ersten und letzten drei Proben und mittelt die Zeit bis zur Betragsspitze. Die richtungsnormierte Antwort umfasst 14 Proben ab dem ersten Befehl. Unvollstaendige Fenster werden nicht gemittelt.

Bei der Mechanikserie liefert USART2 ohne DMA auch waehrend der Zentrierung Proben im Regeltakt. M1 startet spaetestens nach 7,9 s. M2 folgt nach 4,8 s mit bis zu 700 ms zusaetzlicher Wartezeit in der Serie. Nach M2 werden 1,4 s aufgezeichnet. Im Einzeltest verwenden beide Richtungen fuer den Wegvergleich die ersten 700 ms, bevor die erneute Zentrierung eingreifen kann.

## V3.84 - Serielle Ausgabe ohne DMA

Alle Tests senden wieder ueber USART2 auf PA2 mit 115200 Baud, 8N1. In der Automatikserie prueft die Hauptschleife das freie Senderegister und sendet hoechstens ein Zeichen je Aufruf. So bleibt das Balancieren aktiv. Erst nach Motorstopp wartet die Firmware auf das letzte Stopbit. Bei einem Fehler kann das letzte Paar erneut ueber USB gesendet werden. Die Taktstatistik bleibt erhalten. Das Skript liest auch aeltere DMA-Protokolle.

## V3.83 - Zentrierung und DMA-Diagnose

Nach der Anlauframpe stehen 2000 ms zur aktiven Ausrichtung bereit. Ausserhalb +/-0,20 Grad aendert sich das gemeinsame Ziel um maximal einen Mikroschritt je 49 ms, sobald beide ICs die bisherige Position melden. Die Raeder erhalten die Vorgabe um einen Regeltakt versetzt. Der normale Radregler und die Umkehrhysterese pausieren waehrend der Positionierung. Anschliessend bleibt das Ziel bis zur Ruhefreigabe fest. Ein fehlender Nachweis gibt keinen Fahrimpuls frei. Oberhalb 12 Grad/s gefilterter Drehgeschwindigkeit oder 5 Grad Neigung bricht die langsame Positionierung ab. Das Fahrzeug sichern.

Die beiden Mechanikrichtungen dauern jeweils 2800 ms. Vor der Gegenrichtung beginnt nach 700 ms erneut die Ausrichtung. In der Serie sind 700 ms zusaetzliche Wartezeit moeglich. Zentrierschritt in der CSV enthaelt -1, 0 oder +1 je Rad, ausserhalb der Positionierung ist das Feld leer.

LearnDist.cmd zeigt maximal 20 Zeilen pro Test. Dateien und Zwischenablage bleiben vollstaendig. Die Serie zaehlt die MPU-Intervalle unter und ueber 7 ms vor der Datenreduktion. Bei nur einer Probe ist keine Taktbewertung moeglich. DMA-Code 0 bedeutet kein erkannter Fehler, 1 Transfer- oder Direktmodusfehler, 2 Zeitlimit, 3 Restdaten, 4 Adress- oder Laengenfehler, 5 Startfehler, 6 Formatfehler, 7 Ring voll, 8 Zeitlimit beim Abschluss. FIFO-Ereignisse werden ueber die Serie gezaehlt.

## V3.82 - Gemeinsame Tests fuer TMC222 und AMIS30624

Nach InitTest unter **dyn.MassVert** den vierten Eintrag **Serie ABC x3** waehlen. Fuer beide Fahrzeuge gelten Kp 30, Kd 450, Kv 1,5 als Startwerte und dieselben Motorindizes (IRun 15, IHold 7, Vmin 1, Vmax 0, Acc 4, Step 3). PWM und Sensorabgleich bleiben hardwareabhaengig. Der Editor aendert die Reglerwerte gemeinsam, die Montagekorrektur je Fahrzeug.

| Profil | Rampe je Richtung | Plateau | Spitze | Sollweg je Impuls |
|---|---|---|---|---|
| A | 100 ms | 0 ms | 12 mm/s | 1,20 mm |
| B | 100 ms | 60 ms | 12 mm/s | 1,92 mm |
| C | 160 ms | 0 ms | 12 mm/s | 1,92 mm |

Stand, Fahrt und beide Mechanikrichtungen beginnen mit aktiver Zentrierung. Die Motoren korrigieren den Pitch bis +/-0,20 Grad fuer mindestens 300 ms. Der InitTest bleibt motorlos. Nach der einmaligen Zentrierung im Stand wird der Trim abgeschaltet, um die Drift beobachten zu koennen. Die 15 s umfassen die Ausrichtung. Ohne Freigabe endet die Standprobe mit Nullage fehlt.

Bei einem fehlerhaften Datenblock speichert LearnDist.cmd den Empfang als Empfang_*.raw, meldet die auffaellige Probe und wartet weiter. Bei Bedarf USB erneut am Fahrzeug waehlen. Der fehlerhafte Block wird nicht als gueltige Messung ausgewertet.

## V3.81 - AMIS-Serie mit aktivem Balancieren und DMA

Vor dem Versuch LearnDist.cmd starten, Fahrzeug sichern und InitTest sowie Einzelprofil A pruefen. Bei **dyn.MassVert / Serie ABC x3** bleibt die Regelung zwischen den neun Paaren aktiv. Auf die Serie trifft die Motorpause aus V3.80 nicht mehr zu. B1 beendet die Serie am Fahrzeug. Q beendet nur die PC-Aufzeichnung. USB erneut kann nur das zuletzt im RAM gehaltene Paar wiederholen.

Die Lernvorgaben sind Kp 30 und Kd 450. Beide Richtungen verlangen 300 ms mit Pitch innerhalb +/-0,20 Grad, gefiltertem Gyromittel ueber 98 ms innerhalb +/-3 Grad/s, Einzelwert innerhalb +/-12 Grad/s und Radtempo aus IC-Positionen ueber 98 ms innerhalb +/-2 mm/s. Beim Start muss die Zentrierung abgeklungen sein. Eine fehlende Ruhelage kann ein Profil ueberspringen. Das naechste Paar braucht erneut eine Freigabe. Schutzabschaltungen beenden die Serie.

Format 33 uebertraegt laufend per USART2 mit 115200 Baud, 8N1. Der PC speichert pro Paar einen Block. In den ersten 420 ms je Richtung werden die alternierenden Radpositionen und Gyrowerte im Regeltakt gesendet, sonst vorwiegend Radpaare alle 49 ms. MaxDt_ms und Spaet7ms beziehen sich auf alle aufgezeichneten MPU-Intervalle. Die Diagnose nennt je Kriterium die gesperrte Zeit und die Zahl der unterbrochenen Ruhefenster.

Der PC interpoliert L/R auf gemeinsame Zeitpunkte. Er bestimmt die Winkelbeschleunigung aus der Gyrosteigung und die Radbeschleunigung aus einem quadratischen Wegfit pro Profilphase. Besonders kurze Plateaus reagieren empfindlich auf die Schrittaufloesung. Die Achsbeschleunigung beruht auf dem Modell mit 55 mm Radius. IC-Schritte sind keine unabhaengige Messung des Rollwegs. Schlupf, Schwerpunktlage und Massentraegheit lassen sich daraus allein nicht eindeutig bestimmen.

## V3.80 - AMIS-Serie und automatische Ausrichtung

1. LearnDist.cmd starten, Fahrzeug sichern und InitTest durchlaufen.
2. Unter dyn.MassVert zuerst A einzeln testen. Nur bei erfolgreicher Ausrichtung und sicherem Stand Serie ABC x3 auswaehlen. Die Serie startet neun Paare in der Reihenfolge ABC ABC ABC.
3. Das Fahrzeug bleibt beaufsichtigt. Zwischen den Paaren werden die Motoren gestoppt und der Haltestrom deaktiviert. Danach startet die Freigabe mit Abstandsvorschau automatisch neu. B1 beendet die Serie am Fahrzeug. Q beendet nur das PC-Programm.
4. Bei einem Abbruch gibt es keinen automatischen Neustart. USB erneut wiederholt nur das letzte Paar. Die Verbindung hat keinen Rueckkanal fuer eine Speicherquittung.

Vor beiden AMIS-Mechanikimpulsen korrigiert der Radkreis die Lage mit maximal 2 mm/s Zusatztempo und 12 mm/s2 Aenderungsrate. Die Freigabe erfordert 300 ms durchgehend innerhalb von +/-0,20 Grad, gefilterte Drehrate maximal 3 Grad/s, internes Tempo maximal 2 mm/s und abgeklungene Korrektur. Keine Aenderung des MPU-Offsets. Die Grenze pitchKipp bleibt bei +/-5 Grad. Serienstart bis 8,5 s nach Motorfreigabe. M2 fruehestens nach 1,4 s, maximal 3 s Zusatzwartezeit. Bei Einzeltests bleibt das Zeitraster fest.

Pro Serienpaar ein Block im Format 32. Die CSV enthaelt die ersten 420 ms je Impuls im 7-ms-Takt, ausserdem alle synchronen Radpaare und den letzten Messpunkt. Die Maxima der 300-ms-Startfenster stammen aus dem vollstaendigen RAM-Protokoll. Die M2-Sperrmaske sammelt Pitch (1), Gyro (2) und Tempo (4). Der Dateiname enthaelt Serienkennung, laufende Nummer und Profil. Auswertung einer Serien-CSV mit LearnDist.ps1 -InputFile <Datei>. Einzelmessungen verwenden weiter Format 29.

## V3.79 - Kurzimpulse zur Mechanikmessung am AMIS30624

Die V3.78-Messungen vom 30.12.2026 um 15:22 liefen bereits mit pitchKipp = 5 Grad. Der aktuelle Wert bleibt erhalten. Der historische Eintrag zu 8 Grad beschreibt den urspruenglichen Stand. Kp 26, Kd 425 und die TMC-Profile bleiben gleich.

| AMIS | Rampe je Richtung in ms | Plateau in ms | Spitze in mm/s | Sollweg je Impuls in mm |
|---|---:|---:|---:|---:|
| A | 100 | 0 | 12 | 1,20 |
| B | 100 | 60 | 12 | 1,92 |
| C | 160 | 0 | 12 | 1,92 |

Zuerst A am gesicherten Fahrzeug messen. M1 beginnt rueckwaerts, M2 nach 1400 ms vorwaerts. Fuer beide Impulsstarts zusaetzlich hoechstens 2 Grad Pitchbetrag und 3 Grad/s im gefilterten Gyro. Bei zu hoher Bewegung vor M2 endet die Messung. Impulse beendet meldet nur das Ende des Zeitprogramms. Erst bei wiederholbar kleinen Ausschlaegen und vollstaendigem Paar C und B vergleichen.

LearnDist.ps1 wertet auch gespeicherte V3.78-CSV mit -InputFile aus. Je Richtung wird der letzte synchrone Punkt vor oder am Start als Bezug gewaehlt. Der TOF streut bereits im Stand, seine Standardabweichung wird ueber 500 ms angegeben. Die Steigung der korrigierten Gyro-Rate von 70 bis 175 ms beschreibt die fruehe Winkelbeschleunigung einschliesslich einer eventuell schon eingeleiteten Bremsung. Die Gegenneigung ist die Ausgleichssteigung von minus Delta-Pitch ueber Radweg bis zum Radextrem im Zeitfenster bis 100 ms nach Rampenende. Mindestens drei ausgelenkte Paare sind erforderlich. Die Schaetzung beschreibt das geregelte Fahrzeug. Schwerpunkt, Traegheit und Rollradius koennen aus diesen kurzen Wegen nicht eindeutig berechnet werden.

## V3.78 - Feste Kippgrenze und Mechanikmessung

- Beide Fahrzeuge beginnen mit Kp 26 und Kd 425. Die getrennten Einstellungen und der automatische Gyro-Abgleich bleiben erhalten. Nach erfolgreicher Kalibrierung zeigt TOF-MPU-Werte unter GOff den aktiven Offset in Grad/s an (RAM).
- Der manuelle Falltest entfaellt. Fuer dyn.MassVert gilt pitchKipp = 8 Grad in beiden Richtungen, bezogen auf den Pitch vor Abzug der Profilstartlage. Stand und separate Fahrt behalten ihre Schutzgrenzen.
- Beim Start von A, B oder C werden linke und rechte Radposition sowie Achsweg als Bezug gespeichert. Die Treiberzaehler laufen weiter. Maximal 25 mm ab Paarstart und 35 mm ab Motorfreigabe. Der Start erfordert damit an jedem Rad und an der Achse hoechstens 10 mm Versatz.
- Startmaske im 49-ms-Raster ab 3 s. Leer bedeutet keine Pruefung, 0 bedeutet Freigabe. Bits 1/2/4/8/16/32/64/128 stehen fuer Ruhe, Rad links, Rad rechts, Achse, Tempo, fehlenden aktuellen TOF-Wert, Abstand und Pitch. Mehrere Sperren koennen gleichzeitig wirken.
- Die Datei *_Mechanik49ms.csv zeigt auch abgebrochene Fahrten. Rad, Kippkorrektur (Achse minus Rad), Achse und TOF beziehen sich fuer M1 und M2 auf denselben Paarstart. Positive Werte zeigen nach vorn. Fehlende TOF-Werte bleiben leer. Ruecklauf ist die Strecke vom Achsextrem in Sollrichtung bis zum letzten Messpunkt der Phase.
- Standziel in der PC-Auswertung fuer V3.77 und V3.78 bei vollstaendigem Standtest. In den letzten 3 Sekunden muss die Streuung nach linearem Trendabzug unter 0,5 Grad liegen, der Betrag der Drift bei maximal 0,10 Grad/s und der Betrag des Pitch bei maximal 5 Grad. Weniger als 5 Prozent der Takte duerfen das Tempolimit erreichen. Am Ende muss das Ruheflag gesetzt sein.

## V3.77 - Zwei Fahrzeuge, Gyro-Abgleich und einzelne Fahrpaare

Eine Firmware fuer beide Fahrzeuge. Zwei TMC222 waehlen den TMC-Satz,
zwei AMIS30624 den AMIS-Satz. Beide starten mit Kp 50, Kd 500, Kv 1,5/s,
FF 50 % fuer Fahrt, Hysterese 2 und 110 mm Luftreifen. Die 2 mm Eindruck
und 30 mm Kontaktlaenge sind fuer das zweite Profil vorerst Annahmen.
Die Treiber behalten Vmax 0 (TMC) bzw. 5 (AMIS). Beide Treiberzeilen
enthalten die konfigurierten Indizes und den Haltestromcode bei Freigabe.
Sie sind keine Messung des Stroms oder der tatsaechlichen Raddrehung.

1. Im Learn-Menue zeigt Parameter den Fahrzeugtyp. Der letzte Wert
   MPU cGrad korrigiert nur die Montage im Lernmodus. Schritt 5 cGrad
   entspricht 0,05 Grad. Positiver Wert wird vom angezeigten Pitch
   abgezogen. Nur anhand einer bekannten mechanischen Referenz aendern.
   Nach Montageaenderung und nach Reset ist der InitTest erforderlich.
   Alle Editorwerte und Kalibrierungen gelten im RAM bis zum Reset.
2. InitTest ohne Antrieb. Bei Blau etwa eine Sekunde ruhig innerhalb
   +/-5 Grad halten, bis Gelb erscheint. Dann ca. 12 Grad vor und bei
   Cyan zurueck neigen. Der Abgleich benoetigt mindestens 100 Proben
   ueber 1 s, maximal 0,60 Grad/s Gyrostreuung, maximal 0,30 Grad
   Winkelstreuung und maximal 0,15 Grad Differenz zwischen den
   Halbfenstern bei gleichmaessigem Takt. Der Rohmittelwert darf bis
   +/-8 Grad/s betragen. Erst die bestandene Bewegungspruefung gibt
   diesen Wert frei. Im TFT erscheint der Bias in Milligrad/s.
3. Kippgrenze bei Blau ebenfalls ruhig halten. Erst bei Gelb neigen.
   Bei mehr als 0,50 Grad/s Restfehler sperrt die Firmware den Test
   und fordert einen neuen InitTest an. Das Fahrzeug gegen Sturz sichern.
4. Stand 15s pruefen. Beide Fahrzeuge mit gleichen Reglerwerten und
   gleichem Untergrund vergleichen. Reifendruck und Profil festhalten.
5. dyn.MassVert startet nach Auswahl eines Paares mit eigener Standprobe.
   Referenzobjekt horizontal 75 +/-10 mm ab Sensor, Fahrzeug sichern.
   M1 faehrt rueckwaerts, M2 vorwaerts. Jede Richtung dauert einschliesslich
   Nachlauf 1400 ms. B1 bricht ab. Die Fang- und Winkelgrenzen bleiben aktiv.

| Paar | Rampe und Bremse | Plateau | Spitze | Sollweg je Richtung |
| --- | ---: | ---: | ---: | ---: |
| A kurz | 180 ms | 280 ms | 26 mm/s | 11,96 mm |
| B lang | 180 ms | 540 ms | 26 mm/s | 18,72 mm |
| C sanft | 360 ms | 360 ms | 26 mm/s | 18,72 mm |

A/B prueft die Plateaudauer, B/C die Beschleunigung bei gleichem Weg.
Die Dateinamen enthalten Fahrzeug und gegebenenfalls Paar. LearnDist.ps1
und Mechanik.ps1 zusammen aktualisieren. Parametervergleich.csv gruppiert
nach Fahrzeug, Montage, Paar und Reglerwerten. PD1/2 und RadSoll1/2 sind
integrierte Geschwindigkeitsvorgaben in mm. Positive Kompensation bedeutet,
dass der Pitchregler die Vorgabe reduziert. Die Wegspalten vergleichen
200-ms-Mittelwerte vor und am Ende jeder vollstaendigen Richtung.
TOF ist auf Vorwaerts positiv umgerechnet. Fehlende Werte sind keine Nullen.
Teilfahrten bleiben im Einzelbericht. Ein Einzelpaar reicht nicht zur
Bestimmung der Massentraegheit. Die Protokolle bis V3.76 bleiben lesbar.

## V3.76 - Luftreifen unter Last

Bei 1489 g und 2 mm Eindrueckung liegt die Achse 53 mm ueber dem Boden.
Die statischen Hoehen von MPU und TOF betragen damit 118 und 113 mm.
Die Sehne des abgeflachten Kreises ist 2*sqrt(55^2-53^2) = 29,4 mm lang.
Die geschaetzten 30 mm Kontaktlaenge sind weder Totweg noch Kippgrenze.
Fuer Radweg und Pitchkorrektur gilt bis zur Kalibrierung der Nenndurchmesser
110 mm. Die TOF-Bodengrenze verwendet dagegen die belastete Achshoehe.

Standprobe zuerst. Zum Abfangen sind mindestens 250 ms innerhalb +/-5 Grad
mit maximal 1 Grad Spitze-Spitze erforderlich. Fuer das Ruhemerkmal gelten
0,50 Grad Standardabweichung in 1,5 s, fuer den Pendelabbruch weiter 0,65 Grad.
Fahrfreigaben und Winkelabschaltungen bleiben unveraendert.

dyn.MassVert wie unten gesichert mit demselben Ziel und Boden wiederholen.
Nur im aktiven Profil gilt die Weggrenze 25 mm statt 20 mm. M3 mit M7
(rueckwaerts), M4 mit M8 (vorwaerts) vergleichen. Gleiche 180-ms-Rampen
auf 26 mm/s, Plateau 280 bzw. 540 ms, Sollweg 11,96 bzw. 18,72 mm.
Beide Befehle beginnen identisch. Erst nach 460 ms unterscheiden sie sich.

PowerShell vergleicht den ersten Radzaehlerweg von 3 mm mit der ersten
von zwei aufeinanderfolgenden Bestaetigungen durch Rad, Achse und TOF
(je >=3 mm in Sollrichtung, Achse und TOF innerhalb 2 mm oder 30 %).
Das 49-ms-Raster, Sensorlaufzeiten, Schlupf und Chassisrotation beeinflussen
die Differenz. Der IC-Zaehler misst keine unabhaengige Reifenbewegung.
Ein fehlender Nachweis belegt keine bestimmte Losbrechkraft. Bei
geaenderter Last oder Reifendruck Eindrueckung und Kippversuche wiederholen.

## V3.75 - Mechanik und Fahrnachweis

Die V3.74-Handversuche vom 30.12. ergaben relativ zum Start hinten
3,012 und 3,704 Grad, vorne 10,793 und 11,793 Grad. Das sind
Ereigniswinkel bei manueller Anregung, keine garantierten Umfallwinkel.
Bei der Rueckrechnung des Fallbeginns stoppt V3.75 vor einer Drehrate
mit entgegengesetztem Vorzeichen. Fuer dyn.MassVert gelten ab Profilstart
80 % des kleineren Betrags je Seite (-2,410 und +8,634 Grad).
Wiederholte Handtests koennen jede Seite unabhaengig weiter begrenzen.
Die absolute Abschaltung bei +/-10 Grad und die Wegwache bleiben aktiv.

Vor dem Test Fahrzeug mechanisch gegen Sturz sichern, Raeder frei rollen
lassen und ein festes Ziel bei 75 +/-10 mm horizontal aufstellen.
Das erste Profil ist rueckwaerts. Jeweils zwei gegenlaeufige Fahrten mit
26 mm/s. Rampen 250/180/120/180 ms, Plateaus 210/280/340/380 ms.
Der Radkreis bekommt die Profilbeschleunigung zu 100 Prozent und den
begrenzten Pitch-PD-Anteil als Geschwindigkeitskorrektur. Kv bleibt
in der Standphase aktiv. Die Fahrt-Einstellung FF bleibt unveraendert.
PowerShell rekonstruiert den Radkreis aus Zeit, IC-Positionen und MPU.

Nach Motorstopp vergleicht die Firmware die letzten 200 ms vor und am
Ende jeder Teilfahrt. Pro Fenster mindestens drei frische Rad-/TOF-Paare.
Radweg in Sollrichtung, Achs- und TOF-Weg je mindestens 3 mm in
Sollrichtung, Differenz hoechstens 2 mm oder 30 Prozent des Achswegs,
je nachdem, welcher Wert groesser ist. Bit 0 bis 7 der Fahrmaske
bezeichnet M1 bis M8. Ohne mindestens ein zusammengehoeriges Paar
erscheint Fahrpaar fehlt. Fuer die Modellbildung prueft Mechanik.ps1
zusaetzlich die Einzelraeder und die Stellgrenzen.

Stand 15s prueft weiterhin zuerst 250 ms innerhalb +/-2 Grad in den
ersten 4,2 s. Nicht abgefangen bedeutet, dass dieses Fenster fehlte.
Eine ruhige Schraeglage ausserhalb des Fensters kann das ausloesen.

## V3.74 - Freigabe und Fallbeginn

Nach InitTest den motorlosen Test Kippgrenze waehlen. Vorher gegen
Sturz sichern. Bei Blau ruhig und aufrecht halten, bei Gelb langsam
in eine Richtung neigen. Alternativ die geneigte Lage kurz halten.
Die Stuetzkraft sanft reduzieren, bei beginnendem Kippen sofort auffangen.
Pro Richtung mindestens zweimal mit gleicher Ausgangslage wiederholen.

Freigabe durch Neigen mit 0,3 bis 15 Grad/s fuer 100 ms bei weniger
als 60 Grad/s2 oder durch Halten fuer 100 ms mit maximal 2 Grad/s und
0,3 Grad Abweichung. Halten und Fallnachweis setzen mindestens 1 Grad
Auslenkung und gleiche Vorzeichen von Pitch und Auslenkung voraus.
Die Freigabe bleibt auf derselben Seite 1500 ms erhalten.
Ab 60 Grad/s2 nach aussen fuer mindestens 35 ms und 5 Grad/s Zuwachs
wird der Beginn bis maximal 100 ms zurueckverfolgt, solange die
Beschleunigung mindestens 15 Grad/s2 betraegt und die Seite freigegeben ist.
Die Abbruchgrenzen +/-10 Grad und 30 s bleiben unveraendert.

Format 31 speichert die letzten maximal 5 s. Richtung ist das Vorzeichen
der Auslenkung ab Start. Quelle 0/1/2 bedeutet gesperrt/Neigen/Halten.
Alter_ms misst die Zeit seit der letzten Erneuerung. Neigen_ms, Halten_ms
und Pruefung_ms zeigen die Dauer des laufenden Abschnitts. Freigabe und
Phase enthalten die Klartexte. Beginn, Schwelle und Bestaetigt markieren
die drei Zeitpunkte eines bestaetigten Ereignisses. Ohne Bestaetigung
bleiben die Marker null. Die MPU allein kann einen Handstoss nicht ausschliessen.
Die Regeln zur beidseitigen Uebernahme in dyn.MassVert aus V3.71 gelten weiter.

## V3.73 - Reihenfolge im Lernmenue

Bei vollstaendiger Hardware steht **Learn ...** an erster Stelle.
Empfohlene Reihenfolge nach dem Einschalten ist InitTest, Kippgrenze,
Parameter, Stand 15s, dyn.MassVert und Fahrstrecke. USB erneut steht
nach einer Uebertragung direkt vor Zurueck. Nur der erfolgreiche InitTest
ist Voraussetzung fuer die weiteren Tests. Parameter bleiben frei zugaenglich.

## V3.72 - Lernparameter

Kp 0 bis 22000 in Einerschritten, Kd 0 bis 2400 in Fuenferschritten.
Startwerte bleiben 50 und 500. Null deaktiviert den jeweiligen Anteil.
Bei 0/0 fehlt die Pitch-PD-Stabilisierung. Kv und Profilbefehle koennen
weiterhin die Raeder bewegen. Fahrzeug mechanisch sichern.
Der manuelle Kipptest bleibt motorlos und unabhaengig von Kp und Kd.
Die Plausibilitaetspruefung wertet auch Bewegungen unter einem Mikroschritt
aus. Die Grenzpruefung arbeitet unabhaengig von den eingestellten Gewinnen.

## V3.71 - manuelle Kippgrenze und Parameter

Nach InitTest im Lernmenue **Parameter** waehlen, um Kp, Kd, Kv und FF
zu bearbeiten. Letzter Druck uebernimmt alle vier Werte bis zum Reset,
B1 verwirft den Entwurf. FF wirkt nur in Fahrt. Die Versuche starten
direkt mit ihrer Vorpruefung. Nach USB geht es zurueck ins Lernmenue.

**Kippgrenze** ersetzt den Impulstest aus V3.70. Keine Motorfreigabe,
kein Referenzobjekt erforderlich. Fahrzeug vorher mechanisch gegen Sturz
sichern. Nicht auf eine LED als Fallsicherung verlassen. Bei Blau etwa
eine halbe Sekunde ruhig und aufrecht halten (innerhalb +/-5 Grad).
Ab Gelb mit ca. 1 bis 3 Grad/s in eine Richtung bewegen, den stuetzenden
Druck sanft verringern, ohne zu schubsen. Sofort auffangen, sobald
das Chassis von selbst wegkippt. Rot meldet das Messende. B1 bricht ab.
Je Richtung mindestens zwei Durchgaenge mit gleicher Ausgangslage.

Der Gyro wird nach Offsetabzug mit 18 ms Zeitkonstante geglaettet.
Die Differenz ueber sechs Intervalle nutzt reale Zeitstempel. Nach
mindestens 250 ms langsamem Neigen und 1 Grad Auslenkung muss die
Beschleunigung nach aussen mindestens 35 Grad/s2 fuer 42 ms erreichen
und das Tempo um mindestens 3 Grad/s zunehmen. Gemeldet wird der
Anfang dieses Abschnitts. Filter und Schwellen verursachen Verzug.
Handkraefte sind nicht messbar, ein Stoss kann die Erkennung ausloesen.
Ohne Nachweis endet der Test spaetestens nach 30 s oder bei +/-10 Grad.

USB-Format 30 speichert nur die letzten maximal 5 s bis zur Bestaetigung
oder zum Abbruch. Die Spalte Beginn markiert den erkannten Zeitpunkt.
Winkel in Milligrad, Raten in Milligrad/s, Beschleunigung in Milligrad/s2.
TXT und Zwischenablage enthalten auch die Werte in Grad und Grad/s2.

Eine passive Fallmessung beschreibt keine aktive Abfangfaehigkeit.
Nur dyn.MassVert erhaelt eine zusaetzliche Abbruchgrenze, sobald je
Richtung zwei aufeinanderfolgende bestaetigte Auslenkungen auf 20 %
des kleineren Betrags uebereinstimmen. Verwendet werden 80 % des
kleineren Betrags ab der jeweiligen Ruhelage. Bei widerspruechlichen
Ergebnissen bleibt die Zusatzgrenze inaktiv. Reset und neuer InitTest
loeschen die Werte. Die bisherigen absoluten Grenzen bleiben erhalten.

## V3.70 - dyn.MassVert und Kippgrenze

Nach InitTest mit mechanischer Fallsicherung und frei rollenden Raedern
Kippgrenze starten. Ziel wie unten. Abbruch mit B1. Nach der Standprobe
folgen drei Impulspaare mit 24 mm/s, je 80 ms Rampe und 40/120/200 ms
Plateau. Der Test bestimmt die beobachtete Abfangfaehigkeit des geregelten
Fahrzeugs. Ein statischer Umfallwinkel oder eine Sturzgarantie laesst
sich daraus nicht ableiten. Alle sechs Stufen bestanden bedeutet nur,
dass die Grenze im geprueften Bereich nicht erreicht wurde.

Bei 1470 ms muss der letzte Abschnitt von 200 ms innerhalb von +/-1 Grad
um die Startlage liegen, mit maximal 5 Grad/s und 4 mm/s Reglertempo.
Bei fehlender Rueckkehr oder ab 8,5 Grad absolut mit weiter nach aussen
gerichteter Drehrate endet der Versuch. Absolute Abschaltung bei +/-10 Grad.
Fangtest im TXT nennt die Startlage, die Spitzen der abgefangenen Stufen und
die Ausschlaege der abgebrochenen Stufe in Milligrad.

Nach mindestens zwei erfolgreichen Stufen und mindestens 0,5 Grad
Ausschlag je Richtung setzt die Firmware fuer dyn.MassVert zwei Grenzen
relativ zur jeweiligen Startlage. Sie verwendet 80 % des groessten jeweils
abgefangenen Ausschlags, vorab begrenzt auf den Ausschlag einer erfolglosen
Stufe, wenn dieser mindestens 0,5 Grad betrug. Bei Erreichen stoppt der
Versuch mit Fangreserve. Die Grenzen gelten im RAM bei gleichen Kp, Kd
und Kv bis Reset oder neuem Kipptest. Bei fehlender Kalibrierung gelten
nur die bisherigen Schutzgrenzen. Nach dem USB-Versand mit B1 zur Auswahl.

MECH_HOLD_1_MS bis MECH_HOLD_4_MS in BALO/Inc/balancer_t.h gelten
paarweise fuer M1/M2 bis M7/M8. Maximal 110/510/710/510 ms lassen
mindestens 240 ms Nachlauf. Die Vorgaben bleiben 100/300/400/100 ms.
Der PC liest die Zeiten aus der Profilzeile. Ein laengeres Plateau
veraendert den Sollweg und den Zeitpunkt der Bremsung, nicht die
Rampensteigung.

## V3.69 - dyn. Massenverteilung

Nach InitTest im Lernmenue direkt unter Stand 15s separat auswaehlen.
Der Test startet nach der Parametereingabe mit einer eigenen Standphase.
Ein frei rollendes Fahrzeug gegen Sturz sichern, ohne die Bewegung durch
Handkraefte zu beeinflussen. Ebener Boden und festes, senkrechtes Ziel
bei 75 +/-10 mm horizontal. B1 beendet den Versuch. Keine Flash-Aenderung.

Der 15-s-Lauf gibt nach 3 bis 5,8 s bei ruhiger Lage acht Geschwindigkeits-
vorgaben zur Standregelung hinzu. 16 mm/s Spitze, je 1150 ms einschliesslich
Pause. Je Paar erst rueckwaerts, dann vorwaerts. Die Sollwege beziehen sich
auf die Einspeisung vor PD, Kv und Begrenzungen. Das normale Fahrprofil mit
Kippimpuls bleibt separat. Der Mechaniktest nutzt die 10-Grad-Abschaltung
in beiden Richtungen und 20 mm Weggrenze.

| Paar | a und b in mm/s2 | Rampen je ms | Plateau ms | Weg je Richtung mm |
|---|---:|---:|---:|---:|
| M1/M2 | 40 | 400 | 100 | 8 |
| M3/M4 | 80 | 200 | 300 | 8 |
| M5/M6 | 160 | 100 | 400 | 8 |
| M7/M8 | 80 | 200 | 100 | 4,8 |

LearnDist.cmd wie gewohnt starten. LearnDist.ps1 laedt Mechanik.ps1 aus
demselben Ordner. In der CSV stehen M1 bis M8 in Fahrphase und die Abschnitte
in FF_Phase. VFF_mm_s und WegFF_mm zeigen die Testvorgabe. VSoll_mm_s und
Sollweg_mm bleiben null, da der -25-mm-Wegregler aus ist. TXT und Zwischenablage
enthalten die Einzelvergleiche. Die Stepperzaehler sind keine externen Encoder.

Bei mindestens zwei in beiden Richtungen bestaetigten Paaren wird der kleinste
mittlere Vergleichswert gemeldet. Er addiert den mittleren relativen Wegfehler
beider Sensorwege, maximale Pitchaenderung / 10 Grad und Gyro-RMS der ersten
240 ms nach dem Bremsen / 20 Grad/s. Die Pitchwerte sind beobachtete Extrema
relativ zur Ausgangslage. Es sind keine freigegebenen Sollwinkel. Rampen sind
symmetrisch, eine getrennte Optimierung von Anfahren und Bremsen erfordert
weitere Versuche. Den besten Kandidaten mit mehreren Laeufen kontrollieren.

### Grenzen der Parameterschaetzung

Fuer den wirksamen Rolldurchmesser dient die Steigung des TOF-Wegs ueber
dem aus Radwinkel und Pitch berechneten Achsweg. Beide verwenden den Pitch.
Schlupf, Bodenunebenheiten oder eine bewegte Referenz verfaelschen das Ergebnis.
Die Auswertung verwirft zu kurze, widerspruechliche und begrenzte Teilfahrten.

Das Kleinwinkelmodell eliminiert das innere Motormoment. In SI-Einheiten gilt
naeherungsweise g*Pitch = A*a_Achse + B*Pitchbeschleunigung + C.
Mit Gesamtmasse m=1,489 kg, Radius R und Summe der beiden Radtraegheiten Jw
folgen h=(R+Jw/(m*R))/(A-1), x=-C*h/g und J=m*(h*(B-R)-h*h-x*x).
h und x beziehen sich auf die Radachse bei Pitch null. J ist die effektive
Nicktraegheit um den Schwerpunkt ohne Eigendrehung der Raeder. Der seitliche
Versatz ist bei Geradeausfahrt unbeobachtbar. Bei bekannter Radtraegheit
LearnDist.cmd -WheelInertia <Summe in kg m2> verwenden. Standardwert 0
vernachlaessigt sie. Ohne Kenntnis von Jw sind h und J nicht eindeutig.
Ein Pitch-Nullfehler oder Gefaelle erscheint als horizontaler Schwerpunktversatz.
Rollwiderstand, elastische Reifen und Reglerkopplung koennen die Schaetzung
auch bei hohem R2 verzerren. Nur bei ausreichender Anregung, Laufqualitaet
und plausiblen Parametern werden bedingte Modellwerte ausgegeben.

## V3.68 im Lernmodus

Das Fahrzeug gegen Umkippen sichern und ein feststehendes Referenzobjekt
verwenden. Vor dem Versuch bleibt das Startfenster bei 75 +/-10 mm.
Der Kippimpuls hat 80 ms Anstieg, bis zu 300 ms Plateau bei 25 mm/s
und 80 ms Abstieg. Daraus folgen 9,5 mm plus 0,5 mm Reserve, maximal
460 ms Vorsteuerung und 710 ms bis zum Abbruch "Neigung fehlt".
Bei -10 Grad endet der Impuls vorzeitig. Die Abschaltung ab Impuls
bleibt bei -12/+10 Grad, vorher und im Stand bei +/-10 Grad.

Nach der Winkelbestaetigung laeuft das Profil fuer -25 mm. Bis zum
Translationsnachweis bleibt der Sollwinkel bei -10 bis -10,5 Grad.
Die Korrektur nutzt den Geschwindigkeitsfehler und die Profilbeschleunigung.
Die Pendelwache bewertet die Streuung um die geplante Kippbewegung.
Der Istwinkel kann mechanisch vom Sollwert abweichen.

Je sieben frische Radpaare und TOF-Messungen im 49-ms-Raster bilden
ein Fenster. Verglichen werden die Mittel der ersten und letzten drei
Werte (etwa 196 ms Abstand). Beide pitchkorrigierten Wege muessen
mindestens 2 mm rueckwaerts betragen. Die erlaubte Differenz ist das
Maximum aus 2 mm und 35 Prozent des Achsweges. Mindestens zwei der
drei TOF-Differenzen muessen mindestens 1 mm Abstandszunahme zeigen.
Radweg, aktuelle Rad- und Achsgeschwindigkeit muessen negativ sein.
TOF-Aussetzer verwerfen das Fenster. Nach zwei aufeinanderfolgenden
Treffern beginnt im naechsten MPU-Takt die Freigabe mit maximal 18 Grad/s
zum fahrabhaengigen Sollwinkel, nach Profilende zu genau 0 Grad.
Ohne Nachweis nach 850 ms endet der Versuch mit "Translation fehlt".

Die CSV enthaelt VAchseFenster_mm_s, VTOFFenster_mm_s, Treffer (leer
ohne Fenster), Aufrichten (Freigabe) und AAchse_mm_s2 aus aufeinander
folgenden Fensterwerten. Im TXT stehen auch Fangzeit und Pitchminimum.
Die Motorzaehler erfassen keine Reifenhaftung. Beide Wegschaetzungen
verwenden denselben Pitch und sind deshalb nicht vollstaendig unabhaengig.

PowerShell bestimmt nach dem Stopp den Restoffset durch lineare Regression
von PitchGyro minus PitchAcc gegen die MPU-Zeit. Verwendet werden ruhige
1,5-s-Fenster ab 500 ms vor dem Impuls bzw. im Standtest. Die Diagnose
nennt den Restwert, die Spannweite und den zum bisherigen Offset addierten
Schaetzwert. Kein Wert wird automatisch uebernommen. Bei fehlender Ruhe
bleibt die Diagnose offen und sperrt keinen Start.

## V3.67 im Lernmodus

Nur in der Lernfahrt ab Kippstart gilt die Abschaltung bei -12/+10 Grad.
Im Stand und vor Kippstart bleibt es bei +/-10 Grad. Das Fangziel liegt
bei -10 Grad. Die Vorsteuerung endet spaetestens nach 280 ms. Dann wirkt
die volle Daempfung auch dann, wenn das Ziel noch nicht erreicht ist.
Fehlen nach 530 ms die Winkel- und Drehratenbestaetigungen, wird der
Versuch mit "Neigung fehlt" beendet. Der Impulsweg bleibt unveraendert.

## V3.66 im Lernmodus

Die Fahrt erlaubt vor dem Kippstart +/-4 Grad fuer Mittelwert und aktuelle
Lage sowie 1 Grad Standardabweichung im 1,5-s-Fenster. Einzelwerte im
Fenster bleiben auf +/-5 Grad begrenzt. Abschaltung weiterhin bei +/-10 Grad.

Die Kippvorsteuerung steigt in 80 ms auf 25 mm/s, bleibt dort 120 ms und
sinkt in 80 ms auf null. Bei -5 Grad wird sofort abgefangen. Die 5 mm
Impulsweg und 0,5 mm Reserve bleiben erhalten. Die gemeldete Plateauzeit
beschreibt die Vorsteuerung, nicht die gemessene Radgeschwindigkeit.

## V3.65 im Lernmodus

InitTest, Stand und Fahrt bestimmen die Handlage ueber etwa 280 ms.
Die Gyrostreuung wird protokolliert und blockiert den Start nicht.
Beim Halten innerhalb von +/-5 Grad unterbricht die Drehrate den
TOF-Countdown nicht mehr. Die Motoren koennen daher auch bei
Handbewegung nach dem Countdown starten.

Der vorhandene MPU-Offset bleibt erhalten. Wenn das Geraet vor dem
InitTest keinen Abgleich im Menue oder in der Messansicht erreicht hat,
bleibt der Startwert erhalten. PowerShell weist darauf hin. Der dynamische
Vorzeichentest im InitTest und die Pruefungen im Motorlauf bleiben aktiv.

## V3.64 im Lernmodus

Kp 50, Kd 500 und Kv 1,5/s sind die editierbaren Startwerte. Die feste
Gyro-Bandsperre im D-Zweig kommt aus defaultParam (a_learnNotchHz 2,35 Hz,
a_learnNotchPct 50 %, Q 3). Die Pitchfusion und die Freigabe verwenden
weiterhin ihre eigenen Messsignale. Die Sperre wird im Editor uebersprungen.

Die Einleitung hat ein absolutes Ziel von -5 Grad. Der Dreiecksimpuls mit
200 ms je Rampe und 25 mm/s Spitze hat 5 mm Sollweg. Die Wegwache erlaubt
0,5 mm Fangreserve. Solange der Impuls aktiv ist und sowohl die gefilterte
Gyro-Rate als auch die Mischung im D-Zweig negativ sind, wirken 25 % des
D-Anteils. Sonst wirken 100 %. Beim ersten Erreichen des Ziels oder nach
400 ms endet der Impuls dauerhaft fuer diesen Lauf. Zwei aufeinanderfolgende
Proben mit Pitch <= -5 Grad und Gyro D <= -0,5 Grad/s sowie ein frischer
TOF-Wert geben die Fahrt frei. Ohne Freigabe endet der Versuch nach 650 ms
ab Impulsbeginn. Die Winkelabschaltung im Motorlauf erfolgt ab +/-10 Grad.
Die Startbedingungen und die Pendel-, Weg- und Taktwachen bleiben aktiv.
Fahrzeug vor dem Versuch mechanisch gegen Umfallen sichern.

Die CSV trennt ImpulsZiel_mGrad von der tatsaechlichen Winkelbewegung.
KippPhase und D_pct zeigen die Umschaltung. D_voll_mm_s2 und
D_entfallen_mm_s2 sind aus dem gefilterten Gyro rekonstruierte Anteile.
D_mm_s2 und WegD_mm beruecksichtigen die Reduktion. RadAbImpuls_mm
bezieht sich auf das erste gemeinsame Radpaar beim Kippstart.
Sperre_Hz dokumentiert die Filterfrequenz.

## V3.63 im Lernmodus

Stand und Fahrt verwenden vor dem Start denselben horizontalen Abstand
ab TOF-Sensor von 75 +/-10 mm. Das Fenster 65 bis 85 mm gilt auch vor
dem Kippimpuls. Bis 3 mm ausserhalb bleibt nur der Countdown erhalten.
Die laufende Fahrt darf das Startfenster verlassen. Die separate
Rohwertpruefung bleibt bei 60 bis 120 mm. InitTest prueft die MPU.

Die Zusammenfassung trennt die absolute Neigung von der Aenderung ab
Kippstart. LEARN_TIP_DROP_DEG bezieht sich auf die Aenderung. Eine
Vorgabe von 5 Grad bei 5 Grad absoluter Abschaltung hat bei waagerechtem
Start keine Reserve fuer die zweite Bestaetigungsprobe.

## V3.62 im Lernmodus

In BALO/Inc/balancer_t.h bestimmen LEARN_TIP_ACCEL_MS (180 ms) und
LEARN_TIP_VMAX_MM_S (15 mm/s) den symmetrischen Kippimpuls. Gesamtdauer
und Sollweg ergeben sich aus doppelter Rampenzeit und Spitze mal Rampenzeit
in Sekunden. Der Fangregler bleibt aktiv. Bei bestaetigter Neigung endet
der Impuls vorzeitig. LEARN_TIP_DROP_DEG bleibt separat auf 3 Grad.

Die Weggrenze je Rad ist Sollweg plus 0,5 mm, auf ganze Mikroschritte
abgerundet. Ueber 5 mm rechnerischer Grenze sperrt der Vorabtest die Fahrt.
Die Bestaetigungsfrist endet 250 ms nach dem geplanten Impulsende.
PowerShell liest die Impulsparameter aus dem Protokoll und prueft
Dreiecksflaeche, Grenzen und Geschwindigkeitsverlauf.

## V3.61 im Lernmodus

Kp 125 und Kd 650 bleiben die editierbaren Startwerte. Fuer **Fahrt**
den Aufbau gegen Umfallen sichern. Der dreieckige Vorlaufimpuls hat
12 mm/s Spitze, 250 ms Dauer und damit nominal 1,5 mm Weg. Der Fangregler
bleibt aktiv. Die Wegwache erlaubt hoechstens 2 mm Vorlauf je Rad ab
Impulsbeginn. Zwei aufeinanderfolgende Proben mit mindestens 0,8 Grad
Rueckwaertsbewegung ab Impulsbeginn, Pitch <= -0,30 Grad und Gyro D
<= -0,50 Grad/s erlauben den vorzeitigen Wechsel zur Rueckfahrt.
TOF-Freigabe, 500-ms-Frist und 5-Grad-Grenze bleiben aktiv.

Die Rueckwaertsvorgabe einschliesslich Wegkorrektur sinkt zwischen
+0,5 und +1,5 Grad Istpitch linear von 100 auf 0 Prozent. Die gleiche
Freigabe skaliert Beschleunigungsvorsteuerung und Sollpitch. Positive
Rueckstellbewegungen und die PD-Korrektur bis +/-35 mm/s bleiben
verfuegbar. Das zeitliche Sollprofil laeuft weiter, auch bei Sperre.

Die CSV zeigt Fahranteil_pct, VBasisRoh_mm_s vor Drosselung,
VReduktion_mm_s als Betrag der entfallenen Rueckwaertsvorgabe und
PDReserve_mm_s als verbleibenden Abstand zur Betragsgrenze. VFF ist die
gewichtete Profilreferenz. AFF ist die tatsaechliche Vorsteuerung vor
den Stellgrenzen. WegFF ist bei variabler Freigabe kein Integral des
Beschleunigungsanteils. Fuer die Fahrwirkung Achsweg und TOF vergleichen.

VKippGyro_mm_s = 55 mm mal gefilterte Gyro-Rate vor der Sperre in rad/s.
VAchseGyro_mm_s addiert diesen Anteil zum gemittelten IC-Radtempo.
Die beiden Signale haben unterschiedliches Messalter. Diese Schaetzung
dient nur der Diagnose und beeinflusst den Regler nicht.

## V3.60 im Lernmodus

Nur **Fahrt** hat neue Winkelgrenzen. Abfangen erfordert 250 ms innerhalb
von +/-5 Grad. Im 1,5-s-Fenster vor dem Kippimpuls gelten maximal 5 Grad
Spitze, 2 Grad absoluter Mittelwert und 0,50 Grad Standardabweichung.
Beim Start des Impulses gilt auch fuer den Einzelwert +/-2 Grad.
Die Freigabe erfordert weiterhin zwei Proben mit echter Rueckwaertsneigung.

Vom Kippimpuls bis zum Ende des Nachlaufs prueft die Firmware vor jedem
Motorbefehl +/-5 Grad. Ein Stopp erscheint als Kippwinkel oder Fahrt Winkel
mit Zeitpunkt und ausloesendem Pitch in der TXT-Datei. Die Pendelgrenze
im Fahrtest ist 3,60 Grad Standardabweichung. Die allgemeine Sturzgrenze,
Weg-, TOF- und Taktwachen, der Standtest und die Regler bleiben unveraendert.
Die erweiterten Grenzen sind Versuchsparameter und kein Stabilitaetsnachweis.

## V3.59 im Lernmodus

**Stand** und die Einleitung der Rueckfahrt verwenden weiterhin den
bisherigen Fangregler mit Kv. Erst im ersten Motortakt nach bestaetigter
Neigung startet der Radregler. Er bleibt bis zum Ende des Nachlaufs aktiv.
Winkel-, Weg-, Takt- und Vorlaufgrenzen bleiben erhalten.

* Alle 49 ms liefert der Achsweg die Wegkorrektur. Die Abweichung der
  adaptiv gemittelten Achsgeschwindigkeit bestimmt den Pitch-Trim.
* Alle 7 ms kommt aProfil/9810 in rad hinzu. Die Summe ist auf +/-0,5 Grad
  begrenzt. Die Anfahr- und Bremsrampe liefern etwa -0,292 und +0,292 Grad.
* Die Basisgeschwindigkeit ist Profil plus Wegkorrektur, maximal +/-25 mm/s.
  Die Pitchkorrektur (P+D)/12 ist auf +/-8 mm/s begrenzt und wird zur
  Basis addiert. Es gibt keinen gesonderten Pitch-Integrator waehrend der Fahrt.
* Das mittlere Radtempo stammt aus interpolierten IC-Positionen ohne
  Kippweg ueber sechs Intervalle (nominal 42 ms, Messalter ca. 28 ms).
  Schlupf und Schrittverluste sind damit nicht direkt messbar.
* ARad = 12/s mal (VRadSoll - VRadIst). AFF ist die Profilbeschleunigung
  mal FF/100. Beide zusammen bestimmen die Beschleunigung vor den
  Stellgrenzen. **FF 0 % laesst den Fahrbefehl aktiv.** Fuer einen Test
  ohne Fahrprofil den Menuepunkt Stand waehlen.

Das erweiterte Format 29 kennzeichnet aktive Takte mit Radkreis=1.
Die CSV trennt Basis, VPD, Rad-Soll und Rad-Ist, Regelfehler, ARad, AFF
und PitchFF. PD_begrenzt wird aus gerundeten Messwerten rekonstruiert.
Die Zusammenfassung vergleicht pro Phase Mittelwerte, RMS-Fehler und
begrenzte Takte. Verzug_ms gilt fuer den adaptiven Achsschaetzer.
VBalance bleibt die Differenz aus Gesamtvorgabe, nominaler FF und
Kippimpuls. Darin stecken auch das Starttempo und der Radregler.
WegP und WegD sind rechnerische Teilintegrale mit anteiliger Begrenzung,
keine getrennt gemessenen Wege. Fuer den realen Fahrweg Achse und TOF
an einem festen Ziel vergleichen.

## V3.58 im Lernmodus

Nur bei **Fahrt** gelten erweiterte Winkelgrenzen. Die Einleitung erlaubt
jetzt -1 bis +1 Grad (vorher -1 bis +0,6). Von 300 bis unter 500 ms
nach Freigabe endet die Anfahrt bei mehr als 2 Grad in beiden Richtungen
(vorher 1 Grad). Freigabewinkel, 500-ms-Frist, Weggrenzen, Pendelwache
und Sturzschutz bleiben unveraendert. Die Grenzen sind Versuchswerte.
Fahrzeug gegen Umfallen sichern und B1 zum Abbruch bereithalten.

Die TXT-Datei nennt beide Grenzen und bei Winkelstopp die ausloesende
MPU-Probe. Sie kann nach dem letzten protokollierten Motorbefehl liegen.
PowerShell trennt FF-Einstellung, Freigabe und den Geschwindigkeitsbefehl
aus FF und Balance. Bei ausbleibender Freigabe wird kein FF-Weg erzeugt.
VGesamt_mm_s ist die integrierte Vorgabe vor Rundung und Hysterese.
Radweg_mm und Kippweg_mm sind am gemeinsamen Radpaar ab erster Messung
definiert. Fuer den Vergleich mit Istweg_mm beide auf Kippstart beziehen.

## V3.57 im Lernmodus

Der neue Geschwindigkeitsschaetzer ersetzt den bisherigen 49-ms-Beobachter
und die zusaetzliche 150-ms-Glaettung der Kaskade. Der Regler verwendet
den aktuellen Wert fuer Kv alle 7 ms und fuer die Fahrkaskade alle 49 ms.
Die gemeinsame Radmessung und TOF bleiben fuer Wegwache und Vergleich
unveraendert. Keine zusaetzlichen I2C-Zugriffe. Beim ersten Vergleich
Kp 125, Kd 650, Kv 1,0 und H 2 verwenden. Die Sperre startet weiterhin
bei 0 %. Fuer den Vergleich mit dem ruhigen V3.56-Lauf 50 % einstellen.

* Pro Takt kommt ein Radwert, je Seite alle 14 ms. Bei L-R-L wird L
  linear auf den Zeitstempel von R interpoliert, bei R-L-R umgekehrt.
  Die Rechnung benutzt reale Zeitdifferenzen. Zum Mittel der Radwege
  kommt 55 mm mal Istpitch in Radiant zum selben Zeitpunkt.
* Ab dem vierten Takt stehen zwei aufeinanderfolgende Achspositionen
  zur Verfuegung. Vorher ist v null. Die gleitenden Mittelwerte der
  Geschwindigkeit verwenden Wegdifferenz durch Zeitspanne der letzten
  6 bzw. 28 Intervalle, beim Start entsprechend weniger.
* Das Maximum aus Betrag der kurzen Geschwindigkeit und Betrag der
  Differenz beider Schaetzungen bestimmt die Mischung. Bis 3 mm/s gilt
  das lange Fenster, ab 7 mm/s das kurze, dazwischen linear. Die Grenze
  bleibt +/-60 mm/s. Bei 7 ms Takt betraegt das mittlere Messalter
  einschliesslich Interpolation 105 bzw. 28 ms. Es ist kein gemessener
  Phasenverzug des Gesamtsystems.
* VBeobachter_mm_s protokolliert jetzt den im selben Takt verwendeten
  Firmwarewert. VAchse_mm_s bleibt die 49-ms-Vergleichsmessung.
  Vkurz_mm_s, Vlang_mm_s, AnteilKurz_pct und Verzug_ms werden in
  PowerShell aus den Zeitstempeln, IC-Positionen und gerundeten
  Pitchwerten rekonstruiert. Die TXT-Datei nennt Effektivwert,
  Gewichtung und Messalter je Phase.
* 110 mm Raddurchmesser und 3200 Mikroschritte ergeben 0,10799 mm
  je Schritt. Ein Schritt entspricht ueber 7/14/42/196 ms jeweils
  15,43/7,71/2,57/0,55 mm/s. Die Interpolation verbessert die zeitliche
  Zuordnung. Sie liefert keine unabhaengige Subschrittmessung.

## V3.56 im Lernmodus

Nach InitTest zuerst **Stand** mit Kp 125, Kd 650, Kv 1,0 1/s und
**2.35Hz 0 %** bestaetigen. H = 2 bleibt fest. Danach nur den Anteil
der Bandsperre variieren, zunaechst 10 und 20 %. Drehknopf in
10-%-Schritten bis 50 %. Bei Fahrt folgt noch FF. B1 verwirft den
Entwurf. Bestaetigte Werte bleiben bis zum Neustart im RAM. Fahrzeug
gegen Umfallen sichern und bei zunehmendem Pendeln mit B1 stoppen.

Die Bandsperre mit f0 = 2,35 Hz und Q = 3 folgt auf den D-Tiefpass.
Der Mischanteil gibt an, wie viel des Tiefpasssignals durch das
Sperrsignal ersetzt wird. 0 % ergibt die unveraenderte D-Drehrate.
50 % ergibt bei einem eingeschwungenen Sinus mit 2,35 Hz die halbe
Amplitude. Der Filterzustand startet bei jeder Motorfreigabe bei null.
Die Pitchintegration, die Kippfreigabe und der Sturzschutz bleiben
unveraendert. Die Kippfreigabe verwendet weiterhin den D-Tiefpass.

Die CSV protokolliert die offsetkorrigierte Drehrate, GyroZ_D_Grad_s
nach Tiefpass, GyroZ_Notch_Grad_s nach Bandsperre und GyroZ_Eff_Grad_s
als wirksamen Eingang des D-Anteils. Alle Werte haben die Einheit Grad/s.
Der D-Weg wird aus dem wirksamen Signal berechnet.

Die TXT-Auswertung vergleicht ab 500 ms bis zum Ende der Standphase
die Effektivwerte und die gemessenen Amplitudenverhaeltnisse und
Phasen gegen den Tiefpass. Positiver Winkel bedeutet Nachlauf.
Nur ausreichend angeregte Frequenzen werden ausgegeben. Ein einzelner
Versuch zeigt keinen vollstaendigen Frequenzgang des Fahrzeugs.
Parametervergleich.csv trennt die Sperranteile und enthaelt zusaetzlich
das Wachstum Lambda1bis6 in 1/s mit R2_1bis6 aus zehn Halbsekundenfenstern
der Standphase, RMS_D_Eff in Grad/s und RMS_Reduktion_pct gegen Tiefpass.
Bei Abbruch vor 6 s oder zu kleinen Signalen fehlen die Wachstumswerte.

## V3.55 im Lernmodus

Nach InitTest zuerst **Stand** mit Kp 200, Kd 500 und Kv 0,0 1/s
messen. H = 2 in defaultParam sperrt einen einzelnen Gegenschritt.
Kv ist im Stand und bei Fahrt nach Kd von 0,0 bis 2,0 1/s in Schritten
von 0,1 einstellbar. Bei Fahrt folgt danach FF. Kv wirkt ab dem ersten
verwertbaren Geschwindigkeitswert auch in der Einleitung und Fahrt.
Der Wert bleibt bis zum Neustart im RAM. Bei Vergleichen nur Kv aendern.
Fahrzeug gegen Umfallen sichern, B1 fuer den Abbruch bereithalten.

* Pitch_Grad bleibt der Regelwinkel mit Gyrogewicht 0,995 bei 7 ms.
  PitchGyro_Grad startet mit dem ersten Regelwinkel und integriert dann
  nur den offsetkorrigierten Gyro mit dem gemessenen dt. Aufzeichnung
  auf +/-32,767 Grad begrenzt. PitchAcc_Grad ist der Acc-Winkel nach
  Abzug des Montageoffsets. Beide Parallelwinkel dienen der Diagnose.
* Alle 49 ms liefert ein Radpaar den mittleren Radweg ab erster Messung.
  Kippweg_mm = 55 mm mal Aenderung des Regelwinkels in Radiant.
  WegAchse_mm = Radweg_mm + Kippweg_mm. Die IC-Zaehler erfassen keinen
  Schlupf. Der Kippimpuls WegKipp_mm ist ein separater Befehlsanteil.
* Der Alpha-Beta-Beobachter sagt die Position mit konstanter Geschwindigkeit
  voraus und korrigiert sie mit 0,65 mal Positionsfehler. Die Geschwindigkeit
  erhaelt 0,20 mal Fehler durch Messintervall, begrenzt auf +/-60 mm/s.
  VBeobachter_mm_s zeigt den beim Motorbefehl verwendeten Wert, der nach
  dem Radpaar im naechsten Takt aktualisiert ist. AKv_mm_s2 = -Kv mal
  VBeobachter_mm_s. WegKv_mm integriert diesen Anteil ab Kippstart.
  Kv_1_s ist unabhaengig vom bisherigen Kv1000 der Fahrkaskade.
* PowerShell vergleicht die vier Signale Gyro-Pitch, Acc-Pitch, Radweg und
  Achsweg an gemeinsamen Radpaaren ab 500 ms bis Ende Stand bzw. vor
  Kippstart. Nach linearem Trendabzug werden die Maxima von 1 bis unter
  5 Hz, Pearson-r und Phasen am Gyro-Maximum ausgewiesen. Positive Phase
  bedeutet Nachlauf des zweiten Signals. Kurze Fenster und kleine Amplituden
  liefern keine belastbare Phase. Ein Zusammenhang beweist keine Ursache.
  Parametervergleich.csv trennt die Versuche auch nach Kv.

## V3.54 im Lernmodus

Nach dem Einschalten einmal **InitTest**, danach **Fahrt -25mm** mit
Kp 200, Kd 600, H 1 und zunaechst FF 50 %. Festes Objekt horizontal
75 bis 80 mm vor dem Sensor. Fahrzeug gegen Umfallen sichern, Raum
fuer beide Fahrtrichtungen lassen und B1 zum Abbruch bereithalten.
Beim Gyroabgleich ruhig halten. Weder bei der Einleitung noch beim
Fahren von Hand nachhelfen.

* Der Abgleich verlangt maximal 0,25 Grad/s Streuung und ab der zweiten
  Referenz maximal 0,30 Grad/s Abweichung vom letzten gueltigen Offset.
  Nach 10 s ohne ruhiges Fenster bleiben die Motoren aus. Die Referenz
  gilt bis zum Reset. Das Protokoll nennt verworfene Fenster.
* Nach 3 bis 5,8 s ruhigem Stand startet bei maximal 0,25 Grad und
  2 mm/s ein einzelner Dreieckimpuls von 150 ms mit Spitze +10 mm/s.
  Die volle Sollflaeche ist +0,75 mm. Maximal neun Mikroschritte je Rad
  relativ zum Startzaehler sind erlaubt. Das ist eine Befehlsgrenze.
* Zwei MPU-Proben hintereinander muessen Pitch <= -0,30 Grad, Aenderung
  <= -0,20 Grad und gefilterten Gyro <= -0,50 Grad/s zeigen. Mit
  aktuellem TOF endet der Impuls sofort. Ohne Nachweis nach 500 ms
  stoppt der Versuch. Kein automatischer zweiter Impuls.
* Erst dann startet die Rampe der V3.53. Ab -15 bis -25 mm/s gilt
  in der Beschleunigungsphase ein zusaetzliches Pitchlimit von 1 Grad.
  Ziel -25 mm bezogen auf die Achse **vor** der Einleitung. Die alte
  Driftgrenze gilt weiterhin. Bei zu wenig Rueckweg und maximal 1 mm
  Vorwaertsweg im Fenster lautet die Meldung **Kein Fortschritt**.

PowerShell trennt Einleitung, Anfahren, Konstantfahrt, Bremsen und
Nachlauf. WegGesamt = WegKipp + WegFF + WegBalance. WegP und WegD
sind ab Impulsbeginn aus Pitchfehler und gefiltertem Gyro mit dem
gemessenen dt doppelt integrierte Modellanteile. WegRest enthaelt
Anfangsgeschwindigkeit, Stellbegrenzungen und Rundung. Der
Kompensationsgrad bezieht sich nur auf die Zeit ab Fahrfreigabe.
Die letzte 7-ms-Probe und das letzte gueltige 49-ms-Radpaar koennen
verschiedene Zeitstempel haben. Der TOF-Weg nutzt gemittelte Werte.

## V3.53 im Lernmodus

Nach InitTest im Lernmenue **Fahrt -25mm** auswaehlen. Fahrzeug gegen
Umfallen sichern, hinter dem Fahrzeug Platz lassen und B1 zum Abbruch
bereithalten. Kp 200, Kd 600 und FF 50 % bestaetigen. Fuer den Standtest
werden nur Kp und Kd abgefragt. H = 1 steht als a_learnHyst in
defaultParam in BALO/Src/balancer_t.c. Die automatische Rueckkehr zum
Parametereditor und die Wiederholung ueber USB bleiben wie in V3.52.

FF steuert 0 bis 100 % der Profilgeschwindigkeit in 5-%-Schritten direkt
auf die Radgeschwindigkeit auf. Die bestaetigte Einstellung gilt bis zum
Neustart. Bei FF 0 bleibt der aeussere Regler aktiv. Das Ziel bleibt bei
allen Einstellungen -25 mm. Bei 50 % betraegt der direkte Anteil maximal
-12,5 mm/s. Die Geschwindigkeit des Fahrzeugs kann davon abweichen.

Horizontalen Abstand ab Sensor auf 75 bis 80 mm einstellen. Nach 3 bis
5,8 s Stabilisieren folgen je 0,5 s Anfahren, Konstantfahrt und Bremsen
mit 25 mm/s Spitzengeschwindigkeit und 50 mm/s^2 Rampensteigung. Der
Nachlauf dauert 3,5 s. Das ergibt 8 bis 10,8 s ab Motorfreigabe.
Die Driftpruefung vergleicht den gemessenen Achsweg mit dem geplanten
Weg im selben 1,5-s-Fenster. Bei fehlender Bewegung kann sie auch bei
kleinem FF den Versuch vorzeitig beenden. Die absolute Weggrenze bleibt
bei 35 mm ab Motorfreigabe, im Stand bei 20 mm.

Im CSV stehen VFF_mm_s, VBalance_mm_s und VGesamt_mm_s mit ihren ab
Fahrfreigabe integrierten Wegen. Der Balanceanteil enthaelt auch Eingriffe
der Stellgrenzen. WegGesamt_mm ist ein berechneter Stellweg. Radweg,
Achsweg und pitchkorrigierter TOF-Weg dienen zum unabhaengigen Vergleich.
Die TXT-Auswertung trennt Anfahren, Konstantfahrt, Bremsen und Nachlauf.
Parametervergleich.csv gruppiert auch nach FF_Prozent.

- Kompensation = -100 * WegBalance / WegFF. Bei 100 % hebt die Korrektur
  den direkten Anteil auf. Bei FF 0 ist die Kennzahl nicht definiert.
- Wegwirkungsgrad = 100 * Achsweg / (-25 mm). Bei Abbruch entfaellt die
  Kennzahl. Negative Werte bedeuten Bewegung in Gegenrichtung.

## V3.52 im Lernmodus

**Fahrt -25mm** faehrt vom festen Ziel weg. Fahrzeug gegen Umfallen
sichern, Platz hinter dem Fahrzeug lassen und B1 zum Abbruch bereithalten.
Nach dem Einschalten einmal InitTest durchfuehren. Kp 200, Kd 600 und
Hyst 1 bestaetigen. Hyst 1 laesst einzelne Gegenschritte zu.
Die Vorschau zeigt den horizontalen Abstand X ab Sensor. Fuer die Fahrt
75 bis 80 mm einstellen, fuer Stand 15s bleiben 90 bis 100 mm gueltig.
Nach zwei Sekunden stabiler Vorschau beginnt das Balancieren. Erst bei
erneut passendem X und ruhiger Lage nach 3,0 bis 5,8 s startet die Fahrt.

Der Achsweg wird bei dieser Freigabe auf null bezogen. In 1 s auf
-10 mm/s beschleunigen, 1,5 s halten, in 1 s auf null abbremsen.
Dann 3,5 s auf -25 mm nachregeln, ohne geplante Rueckkehr zum Start.
Die Gesamtdauer ab Motorfreigabe liegt bei 10 bis 12,8 s. Die Wegwache
bezieht sich auf die Motorfreigabe und liegt in Fahrt bei +/-35 mm,
im Stand bei +/-20 mm. Die TOF-Rohgrenze bleibt 120 mm.

Die experimentellen Startwerte sind Kx = 1/s und Kv = 0,05 Grad je
mm/s. Die Geschwindigkeit der Achse wird mit 150 ms Zeitkonstante
gefiltert. Alle 49 ms berechnet die Kaskade aus Sollweg minus Achsweg
die Korrektur zur Profilgeschwindigkeit und daraus einen Sollpitch bis
+/-0,5 Grad. Der Pitch-PD verwendet ihn ab dem naechsten 7-ms-Takt.

- Sollweg_mm, VSoll_mm_s und Sollpitch_Grad sind die Profilwerte und
  der im jeweiligen inneren Takt angewandte Sollpitch.
- Istweg_mm und Wegfehler_mm sind auf die Fahrfreigabe bezogen.
  WegAchse_mm bleibt der Achsweg ab Beginn des Balancierens.
- VReg_mm_s, VIstFilter_mm_s und VFehler_mm_s zeigen das begrenzte
  Geschwindigkeitsziel, den gefilterten Istwert und Soll minus Ist.
  Leere Felder bedeuten keine neue Messung oder keine aktive Kaskade.
- TOFAchse_mm ist der horizontale Objektabstand ab Achse. Bei ruhendem
  Objekt ergibt Anfang minus Ende den Vergleichsweg. Der IC-Zaehler
  kann Schlupf und Schrittverluste nicht erkennen.
- Im TXT stehen der Achsweg nach der Rampe und die Endwerte nach dem
  Nachlauf. Fahrtest beendet bestaetigt nur den zeitlichen Ablauf.
  Parametervergleich.csv mittelt die Wege abgeschlossener Rueck25-Laeufe.

Nach dem Versand erscheint bei Stand und Fahrt wieder der Kp-Editor des
gleichen Profils. Das letzte Ergebnis steht unten. Die Motoren bleiben
aus, bis Kp, Kd und Hyst erneut bestaetigt und die Startpruefungen
bestanden sind. Nach InitTest erscheint direkt das Lernmenue.
Der Controller erkennt das Ende der UART-Ausgabe. Nur das PC-Fenster
bestaetigt das Speichern. Bei Bedarf vor der naechsten Messung mit
**B1** aus dem wieder geoeffneten Editor ins Lernmenue wechseln und
**USB erneut** waehlen. Bei lokalem Sendefehler bleibt der Ergebnisbildschirm
mit B1 zum Wiederholen und Drehknopf zum Verlassen erhalten.

## V3.51 im Lernmodus

Nach jedem Einschalten einmal **Learn ... / InitTest** wie unten beschrieben ausfuehren.
Dann **Stand 15s** oder **Fahrt +/-5** (10 s) waehlen. Mit dem Drehknopf
nacheinander Kp, Kd und Hyst einstellen und jeweils mit Druck bestaetigen.
B1 verwirft den Entwurf. Nach dem dritten Druck beginnt die Vorpruefung.
Die Werte bleiben bis zum Neustart im RAM. Die Startwerte sind Kp 200,
Kd 600 (500 bis 2400 in 50er-Schritten) und Hyst 2. Der TMC222 behaelt
200 mA Haltestrom. Die bestehenden Abbruchbedingungen bleiben aktiv.

Hyst gilt je Rad in Mikroschritten ab dem letzten bestaetigten Ziel.
H=1 gibt alle Umkehrungen frei. H=2, 3 oder 4 haelt kleinere Gegenschritte
zurueck. Fuer einen direkten Vergleich bei Kp 200 und Kd 600 zuerst H=2,
dann H=1, 3 und 4 bei gleicher Startlage jeweils dreimal messen.

Die TXT-Datei enthaelt alle 500 ms die logarithmische Wachstumsrate Lambda
in 1/s und R2 fuer die letzten 1,5 s. Bei R2 unter 0,80 ist der Trend
unsicher. Positive Werte zeigen Wachstum, negative Werte Abklingen an.
Parametervergleich.csv trennt die Hysteresestufen. Die Raten summieren
beide Raeder pro Sekunde der tatsaechlichen Laufzeit.

- Ziel_pro_s zaehlt Umkehrungen gesendeter Sollpositionen.
- IC_pro_s zaehlt Umkehrungen der gelesenen Treiberpositionen. Die interne
  Schrittzaehlung erfasst weder Schrittverluste noch Reifenschlupf.
- Sperrfolgen_pro_s zaehlt zusammenhaengende Sperren je Rad einmal.
  Eine spaeter freigegebene Umkehr kann zuvor gesperrt gewesen sein.
- Sperrtakte_pro_s zaehlt jeden gesperrten Radtakt. Die CSV-Spalten
  Hysterese und UmkehrGesperrt zeigen Schwelle und Sperrzustand.

## V3.50 im Lernmodus

Nach dem Einschalten im Untermenue **Learn ...** einmal **InitTest** starten. Blau bedeutet ruhig und aufrecht halten, Gelb nach vorn kippen (etwa 12 Grad), Cyan zurueck zur Mitte. Der Test prueft Vorzeichen, Skalierung und Korrelation ohne Fahrbefehl. Ergebnis mit dem Drehknopf quittieren. Nach Neustart, neu gestartetem oder abgebrochenem Test muss InitTest wieder bestanden werden. Bei Aenderung der Sensorbefestigung erneut testen.

Danach **Learn ...** und **Stand 10s** oder **Fahrt +/-5** waehlen. Vor jedem Lauf bleiben der ruhige Gyroabgleich, die Handreferenz, die TOF-Vorschau mit automatischem Start nach zwei Sekunden und die Antriebspruefung aktiv. Kein erneutes Kippen erforderlich. Die Vorpruefung hat keine Motorlaufzeit und wird als Profil InitTest mit eigener MPU-CSV gespeichert.

Das Abfangen verlangt 250 ms innerhalb von +/-2 Grad in den ersten 4,2 s. Die Fahrfreigabe bleibt separat und ist bis 5,8 s moeglich. Der TMC222 nutzt wieder den regulaeren Haltestrom von 200 mA. Bei einer Umkehr wird ein einzelner Gegenschritt gegenueber dem letzten bestaetigten Ziel je Rad unterdrueckt. Zwei oder mehr Gegenschritte werden durchgereicht. Die CSV zeigt die interne Sollposition, das gesendete Ziel und UmkehrGesperrt (1 bei gehaltenem Ziel). Die Zusammenfassung zaehlt gesperrte Takte je Rad.

## V3.49 im Lernmodus

Nach der Motorfreigabe hat das Fahrzeug 3,9 s Zeit, um bei den 49-ms-Pruefungen mindestens 250 ms durchgehend innerhalb von +/-1,25 Grad Pitch zu bleiben. Ein Wert ausserhalb startet die Haltezeit neu. Bleibt die Bedingung unerfuellt, erscheint "Nicht abgefangen". Das Protokoll nennt den Winkel in Hundertstelgrad (125 cdeg).

Anschliessend prueft die Software die Balance separat. Die Fahrfreigabe verlangt weiterhin ein ruhiges Fenster von 1,5 s bis spaetestens 5,5 s nach Motorfreigabe. Fehlt die Freigabe, erscheint "Nicht stabil".

## V3.48 im Lernmodus

Kp ist von 50 bis 22.000 in 25er-Schritten einstellbar. Die Startwerte bleiben Kp = 1.000 und Kd = 1.600. Kleine Kp-Werte sind Versuchswerte. Das Fahrzeug vor dem Start gegen Umfallen sichern.

Bei Learn Fahrt gilt fuer die Freigabe zwischen 3 und 5,5 s ein maximaler Betrag des mittleren Pitch von 0,50 Grad. Das volle Fenster von 1,5 s muss weiterhin eine Streuung bis 0,20 Grad und Spitzen bis 0,65 Grad einhalten. Erst im vier Sekunden langen Fahrprofil wird bei einer Pitch-Standardabweichung ueber 1,00 Grad wegen Pendelns abgebrochen. Im Stand, vor der Fahrt und im Nachlauf gilt weiterhin 0,65 Grad.

Der Versuch endet nach 10 s. Bei spaetem Start koennen die letzten 1,5 s noch Fahranteile enthalten. Fuer den Vergleich reiner Standphasen deshalb die Spalte Fahrphase beachten.

## V3.47 im Lernmodus

Der Lernregler startet mit Kp = 1.000 und Kd = 1.600. Am Drehknopf folgt auf Kp = 100 der Wert 250, danach geht es in 250er-Schritten bis 22.000. Kd reicht von 800 bis 2.400 in 50er-Schritten. Gyrofilter, Motorstrom, Geschwindigkeiten und Schutzgrenzen bleiben wie in V3.46.

Auch bei einem Abbruch betrachtet die Auswertung die letzten 1,5 s. Sie nennt die kleinste und groesste Pitch-Auslenkung mit Zeitstempel, den Spitze-Spitze-Wert sowie das Verhaeltnis der Effektivwerte D/P. Bei P = 0 bleibt der Quotient offen. Die Phase bezieht sich auf die dominante Pitch-Frequenz zwischen 1 und unter 5 Hz. Verglichen werden die beiden Gyrosignale vor und nach dem D-Filter sowie die integrierte Geschwindigkeit und die jeweilige Radzaehlergeschwindigkeit. Positive Zeiten bedeuten Nachlauf. Bei schwachen Signalen oder wenigen Perioden ist der Vergleich eingeschraenkt.

Bei abklingender Schwingung und R2 ab 0,80 ergibt sich die Halbwertszeit der Amplitude aus ln(2) / |Lambda|. In Parametervergleich.csv stehen Halbwert_s, N_Halbwert, DP_Ende und PitchSS_Grad. DP bezieht sich weiterhin auf 500 bis 2.000 ms. Die Phasen je Lauf stehen in der TXT-Datei und der Zwischenablage.

## V3.46 im Lernmodus

Kp startet bei 3000 und ist von 1000 bis 22000 in 250er-Schritten einstellbar. Kd startet bei 1200. Der TMC222 verwendet wie in V3.45 im Lernlauf 400 mA Haltestrom. Die Firmwareversion steht ab V3.46 auch in der Mess-CSV. Der Parametervergleich trennt diese Messungen von V3.45.

PowerShell verwendet die letzten drei vollstaendigen 500-ms-Fenster, auch bei Abbruch. Die Standardabweichung des Pitch je Fenster dient als Mass fuer die Amplitude. Die Steigung der Geraden durch die logarithmierten Streuungen ergibt die Wachstumsrate Lambda in 1/s. Bei positivem Lambda und R2 ab 0,80 wird die Verdopplungszeit ln(2)/Lambda in Sekunden angegeben. Bei weniger als 60 Werten oder unter 0,001 Grad Streuung in einem Fenster entfaellt die Schaetzung.

Die TXT-Datei und die Zwischenablage enthalten die Einzelwerte. Parametervergleich.csv zeigt die Mittelwerte Lambda_1_s und Verdopplung_s mit der jeweils verwendeten Anzahl von Laeufen. Der bisherige lineare Trend in Grad/s bleibt erhalten. Ein Fahrmanoever oder eine stuetzende Hand kann die Streuung veraendern. Deshalb nur unter vergleichbaren Bedingungen interpretieren.

## V3.43 mit zehn Sekunden Stand oder Fahrt (Protokoll 29)

Im Menue **Learn Stand 10s** als Referenz oder separat **Learn Fahrt +/-5** auswaehlen. Beide verwenden den bisherigen Kp/Kd-Editor mit Startwerten 6000 und 1400. Die Werte bleiben bis zum Reset im RAM. Fahrzeug sichern, ein festes Ziel ca. 95 mm horizontal vor dem TOF ausrichten und die Handpruefung durchlaufen. B1 stoppt weiterhin, im Ergebnisbild wiederholt B1 den Export. Kein automatischer Wechsel vom Stand zur Fahrt.

* Der Test dauert ab Motorfreigabe 10 s, nominal 1430 Messpunkte. Zeitstempel statt Anzahl entscheiden. Die MPU-Vorpruefung und die Motoraufzeichnung teilen einen RAM-Puffer. Bei Abbruch vor Motorfreigabe werden weiterhin MPU- und Startdaten ausgegeben.
* Nach dem Abfangen (250 ms im Winkelband, maximal 3500 ms) prueft die Firmware alle 49 ms die letzten 1,5 s. Ruhig bedeutet Betrag des Mittelwerts bis 0,25 Grad und Sigma bis 0,20 Grad in beiden Zeitrastern, maximal 0,65 Grad absolut, keine Stellgrenze und maximal 3 mm Achsversatz im Fenster. Die bisherigen Schutzabschaltungen gelten weiter.
* Nur Fahrt darf zwischen 3 und 4 s bei aktuellem ruhigem Fenster, frischem TOF, Achsweg unter 8 mm und integrierter Sollgeschwindigkeit unter 10 mm/s starten. Andernfalls endet der Versuch ohne Fahrprofil. Das nominale Profil beginnt mit -5 mm/s vom Objekt weg, danach +5 mm/s zurueck. Je Richtung 0,5 s Rampe, 1 s konstant und 0,5 s Bremsen, theoretisch je 7,5 mm. Nachlauf mindestens 2 s. Die Rampenbeschleunigung wird zum PD addiert, der Abstand und die tatsaechliche Geschwindigkeit werden dabei nicht nachgeregelt.
* Neue CSV-Spalten Profil, Fahrphase, VSoll_mm_s und Ruhig. VSoll ist die Vorsteuerung, VIntegriert die gemeinsame Sollgeschwindigkeit einschliesslich PD. Die Auswertung nennt Weg je Richtung aus Sollprofil, Radzaehlern, kippkorrigierter Achse und TOF (erste minus letzte vier gueltige Werte im Mittel). Zaehler allein belegen keine Bodenbewegung. Die ruhigen Radwege umfassen nur zusammenhaengende Stand- und Nachlaufabschnitte mit gesetztem Ruhig-Flag.
* Standziel erreicht verlangt einen beendeten Lauf, Balance-Sigma unter 0,5 Grad, weniger als 5 Prozent v-Limit ausserhalb der Fahrphasen, letzte 2 s Sigma unter 0,5 Grad, Trend bis +0,05 Grad/s und ein ruhiges Schlussfenster. Das Standziel bewertet keine Fahrwegguete. Die vier letzten 500-ms-Fenster bestimmen die Steigung. Auch bei Abbruch sind die letzten 2 s, sofern vorhanden, im Einzelbericht enthalten.
* Parametervergleich.csv trennt Stand5s, Stand10s und Fahrt10s. Spaet und Trend sind Mittelwerte der letzten 2 s vollstaendiger Zehnsekundenversuche. Streuung ist die Stichprobenstandardabweichung der spaeten Sigma-Werte zwischen Wiederholungen. AbbruchProzent zaehlt vorzeitig beendete Motorlaeufe. Die fruehen Kennwerte bleiben bei 500 bis 2000 ms. Bisherige Daten lassen sich mit `.\LearnDist.cmd -Compare` neu gruppieren.

## V3.42 mit erweitertem Kp-Bereich (Protokoll 28)

Kp 4000 bis 22000 in 250er-Schritten, Startwert 10000. Kd bleibt bei 800 bis 1800 in 50er-Schritten, Startwert 1200. Der Editor zeigt die Grenzen aus balancer_t.h an. LearnDist.ps1 akzeptiert ab V3.42 auch vierstellige Kp-Werte.

Der lokale Selbsttest verwendet fuer die Richtungsprobe 0,20 mal a_max/Kp und fuer den Begrenzungstest 1,10 mal a_max/Kp in rad. Diese Winkel werden ausschliesslich simuliert. Der Test prueft die Stellrichtung und die Begrenzungen, keine mechanische Stabilitaet. Bei Kp <= 9810 fehlt im vereinfachten Pendelmodell die positive Rueckstellwirkung. Fahrzeug bei Versuchen gegen Umkippen sichern.

## V3.41 mit Kp und Kd (Protokoll 28)

**Learn Kp / Kd** zeigt beide Werte an. Der gelbe Wert ist aktiv. Kp durch Drehen einstellen (14000 bis 22000 in 250er-Schritten), dann druecken. Kd einstellen (800 bis 1800 in 50er-Schritten). Fahrzeug sichern. Erst der zweite Druck uebernimmt das Paar und startet die Vorpruefung mit anschliessender automatischer Motorfreigabe. B1 verwirft im Editor beide Aenderungen. Nach Reset gelten Kp 15000, Kd 1200 und Alpha 0,70. Die Einstellungen bleiben bis zum Reset im RAM.

Die Kurzdiagnose enthaelt D/P als Quotient der Effektivwerte je 500 ms vor der Stellbegrenzung. Bei P = 0 ist er undefiniert. Relatives Wachstum ist der Quotient der Pitch-Streuungen aus 1500 bis unter 2000 ms und 500 bis unter 1000 ms, zusaetzlich als prozentuale Aenderung. Unter 0,001 Grad Anfangsstreuung oder bei zu kurzer Messung entfaellt der Quotient.

Nach jeder Motorfahrt aktualisiert das Skript Parametervergleich.csv im Ausgabeordner. Die Tabelle erscheint auch auf der Konsole und bei aktivierter Zwischenablage zusammen mit der Kurzdiagnose. Offline neu aufbauen mit `.\LearnDist.cmd -Compare`. Fuer getrennte Versuchsreihen kann -OutputDirectory einen anderen Messordner festlegen. Bei geoeffneter Tabelle in Excel ggf. schliessen und -Compare wiederholen.

* Grundlage sind LearnDist_*_B.csv mit Kp, Kd, Alpha und Ergebnis. Identische Dateien (B1) zaehlen einmal. Vorpruefungen ohne Motorfahrt bleiben ausser Betracht.
* Gruppierung nach Kp, Kd und Alpha. Laeufe umfasst auch fruehe Abbrueche. Beendet zaehlt vollstaendige Standtests, unabhaengig vom strengeren PC-Ziel. Start ist der mittlere vorzeichenbehaftete Startwinkel aller Laeufe in Grad.
* Fenster zaehlt Laeufe, die das gemeinsame Intervall 500 bis unter 2000 ms abdecken. Die weiteren Spalten mitteln nur definierte Kennzahlen dieser Laeufe. Ein Strich bedeutet fehlende Daten.
* Sigma in Grad, Wachstum in Grad/s zwischen erster und dritter Fenstermitte (Abstand 1 s), Faktor wie oben, DP als RMS(D)/RMS(P) ueber das gesamte Vergleichsintervall. Rad ist der mittlere absolute Zaehlerweg je Rad in mm, LimitV der Anteil geschwindigkeitsbegrenzter Takte in Prozent. Anders als der Trend im Einzelbericht verwendet Wachstum immer genau drei Fenster.
* Fuer die Bewertung auch die Abbruchquote und die einzelnen Startwinkel pruefen. Bei wenigen Wiederholungen oder abweichenden Startbedingungen ist eine Rangfolge nur vorlaeufig.

## V3.40 mit manueller Kp-Wahl (Protokoll 28)

Im Menue **Learn Kp einstellen** waehlen. Vor jedem Standtest bleibt der Antrieb aus. Drehen aendert den Entwurf in 250er-Schritten von 14000 bis 22000. B1 verwirft den Entwurf und kehrt ohne Messung zum Menue zurueck. Ein weiterer Druck auf den Drehknopf bestaetigt Kp und startet die bekannte MPU-Vorpruefung mit anschliessender automatischer Motorfreigabe. Das Fahrzeug vor der Bestaetigung sichern.

Der eigene Learn-Parametersatz startet nach Reset mit Kp 17000, Kd 1536 und Alpha 0,70. Nur Kp ist einstellbar. Der bestaetigte Wert bleibt im RAM bis zum Reset erhalten, getrennt von Bala und DistCtrl. Im laufenden Versuch ist der Editor gesperrt. Am Ergebnisbildschirm sendet B1 erneut, ein Druck auf den Drehknopf fuehrt zurueck zum Menue. Fuer die naechste Messreihe Learn erneut auswaehlen.

Die Kennung B bleibt erhalten. Das aktualisierte LearnDist.ps1 prueft den empfangenen Kp gegen das Einstellraster und gibt ihn in TXT und Fahr-CSV aus. Bei Abbruch vor Motorfreigabe steht Kp im TXT-Kopf.

## V3.39 mit Kp 17000 (Protokoll 28)

**Learn Kp 17000** startet einen Standtest. Die Kennung B bleibt fuer das Empfangsformat erhalten. Der Kopf nennt Version und Verstaerkungen. Neu gespeicherte CSV-Dateien aus Protokoll 28 enthalten Kp, Kd, Alpha und Ergebnis auch fuer die Offline-Auswertung. Alte Dateien bleiben lesbar.

Die TXT-Auswertung zeigt pro vollem 500-ms-Fenster Pitch-Sigma, Effektivwert von P und D vor Begrenzung, Anteil der Takte am Beschleunigungs- und Geschwindigkeitslimit und je Rad die Summe der absoluten bzw. vorzeichenbehafteten Zaehlerdifferenzen. Ein Intervall wird am Ende verbucht. Die Umrechnung gilt fuer 345,575 mm Radumfang und 3200 Schritte. Ein Restfenster unter 500 ms geht nur in die Gesamtauswertung ein.

Aus den vollen Fenstern nach den ersten 500 ms wird die Steigung von Sigma in Grad/s per linearer Regression bestimmt. Die Frequenzschaetzung im Bereich 1 bis unter 5 Hz verwendet 1,5 s mit 0,5 s Versatz. Das erste Fenster enthaelt den Start. Aufloesung etwa 0,67 Hz.

Messziele fuer den etwa 5 s langen Standtest mit 715 Proben sind Balance-Sigma unter 0,5 Grad, weniger als 5 Prozent Limit v in der Balancephase und Trend bis +0,05 Grad/s. Letzteres ist eine Auswertetoleranz. Die Gesamtbewertung beschreibt den Versuch und liefert keinen mathematischen Stabilitaetsnachweis. Der hochfrequente Peak wird getrennt ausgewiesen. Firmware-Abschaltungen bleiben unveraendert. Bei alten CSV-Dateien ohne Ergebnisfeld ist der Abbruchgrund nur aus der TXT ersichtlich.

## V3.38 B mit schnellerem Gyrofilter (Protokoll 28)

Im Menue gibt es nur **Learn B  Gyro**. Der Standtest verwendet Kp 21330 und Kd 1536 aus V3.37 A. Der Tiefpass im D-Zweig hat jetzt Alpha 0,70. Die Geschwindigkeits-, Beschleunigungs- und Weggrenzen bleiben erhalten. Abstandsregelung und Parameteradaption bleiben aus.

Die Datei endet wie bei V3.37 B auf _B. Die TXT nennt die Firmwareversion. Die neue CSV enthaelt neben GyroZ_korr_Grad_s (nach Offsetabzug) auch GyroZ_D_Grad_s (nach Tiefpass), beide im selben 7-ms-Takt. Die Kurzdiagnose enthaelt

- Pitch-Streuung je 500 ms und deren Aenderung vom ersten vollstaendigen Fenster nach 500 ms bis zum letzten. Positive Werte zeigen eine Zunahme.
- Hann-Spektrum des Pitch ab 500 ms sowie separat ab Balancebeginn. Ab 1,4 s nutzbarer Dauer werden die Spitzen bei 1 bis unter 5 und 5 bis unter 60 Hz geschaetzt. Unter 2 s ist die Frequenzzuordnung besonders unsicher.
- Bei der dominanten tiefen Pitch-Frequenz den Phasenverzug zwischen Gyro-Eingang und D-Filterausgang sowie zwischen integrierter Sollgeschwindigkeit und Zaehlergeschwindigkeit je Rad. Positive Zeiten bedeuten Nachlauf. Die Geschwindigkeit aus zwei Zaehlerstaenden gilt fuer die Intervallmitte und erfasst keinen Schlupf. Bei zu kleiner Anregung entfaellt die jeweilige Schaetzung.

Eine gespeicherte Standtest-CSV laesst sich mit `.\LearnDist.cmd -InputFile <CSV-Pfad> -NoClipboard` erneut auswerten. Als Referenz dienen die vorhandenen V3.37-A-Messungen.

## V3.37 mit getrennten Standtests A und B (Protokoll 27)

Im Hauptmenue **Learn A  PD alt** oder **Learn B  PD neu** mit dem Drehknopf auswaehlen und druecken. Jeder Start umfasst genau einen Versuch. Es erfolgt kein automatischer Wechsel. Nach der Messung kehrt der Drehknopf zum Menue zurueck. B1 wiederholt am Ergebnisbildschirm die letzte Uebertragung.

| Parameter | A | B |
| --- | ---: | ---: |
| Auslegungs-Kreisfrequenz in 1/s | 12 | 10 |
| Daempfungsgrad | 0,8 | 1,1 |
| KP in mm/s2/rad | 21330 | 17810 |
| KD in mm/s/rad | 1536 | 1760 |

A verwendet die PD-Werte von V3.36. Beide Varianten verwenden dieselbe neue Vorlaufbegrenzung und dieselben Schutzgrenzen. Fuer den Vergleich das Fahrzeug sichern und bei gleichem Zielabstand (90 bis 100 mm) mit moeglichst gleicher Anfangsneigung starten. Je drei Versuche abwechselnd A und B sind ein erster Vergleich. Die Start- und Kipppruefung entspricht V3.36.

### Vorlauf und Abfangen

Die Grenze betraegt 16 Mikroschritte je Motor. Die Ueberschreitung des rechnerischen Vorlaufs wird ueber eine Rueckfuehrzeit von 28 ms in eine Geschwindigkeitskorrektur umgerechnet. Die Korrektur bremst nur nach aussen gerichtete Bewegung. Der integrierte Sollwert bleibt innerhalb von 60 mm/s und aendert sich bei 7 ms um maximal 10,5 mm/s (1500 mm/s2). Der an den IC gesendete Positionsbefehl bleibt unabhaengig davon begrenzt. Drei aufeinanderfolgende Vorlaufbegrenzungen derselben Seite beenden den Lauf.

Das Abfangen hat maximal 3500 ms Zeit. Der erste bestaetigte Zeitpunkt nach mindestens 250 ms im Winkelfenster markiert den Beginn der Balancephase. Der Eintrag "Balance ab 0 ms" bedeutet, dass diese Phase nicht erreicht wurde. Die Gesamtlaenge bleibt bei 715 Takten. Ohne vollstaendiges 1,5-s-Prueffenster wird kein regulaeres Ende gemeldet. Die aeusseren Regler bleiben aus.

### Auswertung

Dateinamen enden auf _A oder _B vor der Erweiterung. Das Skript liest auch aeltere Protokolle. Die neuen Spalten ergaenzen die V3.36-Daten.

* Variante und Phase kennzeichnen jede Probe. Die TXT nennt den Pitch-Effektivwert je Phase und die Zahl der Vorlaufeingriffe. Die Frequenzanalyse wird ab 500 ms und separat fuer die Balancephase berechnet, sofern jeweils mindestens zwei Sekunden vorliegen.
* VorlaufRoh_Schritte ist der ungerundete Vorlauf vor der Korrektur. Vorlauf_Schritte bleibt der gesendete Zielwert minus gelesene Position.
* KorrekturV_mm_s ist der Eingriff der Vorlaufrueckfuehrung gegenueber der bereits geschwindigkeitsbegrenzten Vorgabe. DeltaV_mm_s ist die gesamte Aenderung der integrierten Geschwindigkeit im Takt.
* AEff_mm_s2 ist DeltaV_mm_s geteilt durch die Taktzeit, mit Rundung auf Basis der uebertragenen Hundertstel mm/s. Dieser Wert beschreibt die Aenderung des internen Sollwerts. Er ist keine Messung der Fahrzeugbeschleunigung.

## V3.36 mit beschleunigungsbasiertem Standtest (Protokoll 26)

Ziel ist die Messung des inneren Pitch-Regelkreises. Das Fahrzeug kann sich beim Abfangen in beide Richtungen bewegen. Gegen Umkippen sichern, ein festes Ziel ca. 95 mm horizontal vor dem Sensor ausrichten und die Handpruefung wie bisher durchlaufen. B1 beendet den Versuch. Nach Freigabe laufen maximal 715 Takte (ca. 5 Sekunden). Die Meldung "Standtest beendet" bezeichnet das Ende der Aufzeichnung, keine bestaetigte Stabilitaet.

### Regler

* Sollpitch 0 Grad. Automatischer Trim, Richtungsfahrt, Geschwindigkeits-PI und Abstandsregler bleiben aus. Die TOF- und Radpaarmessung dient alle 49 ms zur Ueberwachung. Die Treiberparameter bleiben unveraendert.
* Startmodell fuer kleine Winkel in rad mit idealer Achsbeschleunigung a und Schwerpunkthoehe h = 80 mm ueber der Achse. Aus h mal Winkelbeschleunigung = g mal Pitch minus a folgen mit Kreisfrequenz 12/s und Daempfungsgrad 0,8 die Startwerte KP = 21330 mm/s2/rad und KD = 1536 mm/s/rad. Das Modell vernachlaessigt u.a. Traegheitsverteilung, Reifenelastizitaet und Verzoegerung des Antriebs. Den D-Anteil liefert die gefilterte Gyro-Z-Rate.
* Der Regler begrenzt die Sollbeschleunigung auf +/-1500 mm/s2 und integriert sie zur Sollgeschwindigkeit (maximal +/-60 mm/s). Die mittlere Geschwindigkeit des Takts liefert den Wegzuwachs. Der erste Takt rechnet mit 7 ms, danach gilt die gemessene MPU-Zeit. Beide Raeder folgen ab dem Startreset demselben fortlaufenden Sollweg. Alle 7 ms wird abwechselnd ein Rad gelesen und neu gesetzt.
* Maximal 10 Mikroschritte Vorlauf zum IC-Zaehler. Bei Begrenzung wird die Sollposition nachgefuehrt und eine weiter nach aussen gerichtete Geschwindigkeit geloescht. Drei aufeinanderfolgende Vorlaufbegrenzungen derselben Seite beenden den Lauf. Die Weggrenze betraegt 20 mm. Die Begrenzungen beziehen sich auf das Sollprofil und die IC-Zaehler. Sie garantieren keine entsprechende Bodenbewegung.
* Nach dem Abfangen (250 ms innerhalb ca. 0,65 Grad, maximal 2,5 s Wartezeit) werden gleitend 1,5 s auf Pendeln und Drift geprueft. Der Test stoppt bei einer Pitch-Streuung ueber 0,65 Grad oder Drift ueber 15 mm/s. Die Sturz-, Takt-, I2C-, TOF- und Resetpruefungen sind aktiv.

### Messdaten

Nach Motorfreigabe entstehen eine TXT und bei vorhandenen Proben eine gemeinsame CSV. Bei fehlender Freigabe bleiben die bisherigen MPU- und Startdiagnosen erhalten. Das neue PowerShell-Programm liest auch die alten Protokolle.

| Spalten | Bedeutung |
| --- | --- |
| P_mm_s2, D_mm_s2, ASoll_mm_s2 | P und D einzeln gerundet sowie begrenzte Summe vor Geschwindigkeitsintegration |
| VIntegriert_mm_s, Sollposition_Schritte | Zustandswerte nach Begrenzung, keine Sensormessungen |
| Pos_Schritte, Ziel_Schritte, Vorlauf_Schritte | IC-Zaehler vor dem Befehl, neues Ziel, neues Ziel minus Zaehler |
| RestAlt_Schritte, Rad_dt_ms, VRad_mm_s | Vorheriges Ziel derselben Seite minus Zaehler, Zeit und Geschwindigkeit seit dem letzten Lesen dieser Seite |
| LimitA, LimitV, LimitPos | Eingriffe in die jeweilige Integration oder Stellgroesse |
| TOF_mm, VAchse_mm_s, WegAchse_mm | Frische Schraegentfernung, aus Radpaar und Kippkorrektur geschaetzte Achsgeschwindigkeit und Weg |

Die TXT fasst Maxima und Begrenzungen zusammen. Aus den Pitch-Werten ab 500 ms berechnet PowerShell Mittelwert und Standardabweichung. Ab zwei weiteren Sekunden werden die staerksten Pitch-Amplituden in den Baendern 1 bis unter 5 und 5 bis unter 60 Hz mit Hann-Fenster und realen Zeitstempeln geschaetzt. Die Analyse kann mit LearnDist.cmd -InputFile <CSV-Datei> wiederholt werden.

## V3.35 mit kompakter Datenuebertragung (Protokoll 25)

Die Regelung und die Freigabegrenzen entsprechen V3.34. Fuer die neue Firmware das mitgelieferte LearnDist.ps1 verwenden. Es liest auch die bisherigen Formate.

* Nach Motorfreigabe bleiben die Kennwerte der MPU- und Startpruefung in der TXT erhalten. Die zugehoerigen Rohdaten werden nur bei fehlender Motorfreigabe gesendet. TFT-Einzelzeiten und der alte Endpunktvergleich entfallen.
* Das 7-ms-Nullprotokoll verwendet Phasennummern. Die Fahrdaten enthalten nur das jeweils aktive Rad und die neuen Radpaarmessungen. PowerShell stellt die gewohnten CSV-Spalten wieder her. Der Pitch-PD ist die Summe aus P und D, der Pitch-I-Anteil ist null.
* Bei einem Abbruch nach Motorfreigabe ohne Fahrproben entstehen die TXT und die vorhandenen Null- und Raddateien. Eine leere Haupt-CSV wird vermieden. Bei Abbruch vor Motorfreigabe bleibt die MPU-Pruefung wie bisher in der Haupt-CSV.

## V3.34 mit Kaskadenregelung und Protokoll 24

Im Lernmodus gibt die Geschwindigkeitsrampe den Sollwert des PI-Reglers vor. Der PI stellt den Sollpitch des inneren PD ein. Beide laufen im 7-ms-Takt. Die direkte Radwegaufschaltung bleibt in allen Phasen bei null. Das Richtungsprofil fordert zum Test je 10,4 mm mit maximal 4 mm/s in beide Richtungen. Die kleine Rueckwaertsprobe und die Freigabe der zweiten Fahrstufe bleiben erhalten.

Die Startwerte sind KP = 0,00025 rad/(mm/s) und KI = 0,0004 rad/mm. Bei einer Saettigung von 0,35 Grad darf das Integral nur noch in Gegenrichtung wirken. Es ist auf 0,20 Grad begrenzt und wird in der Richtungspause und beim Phasenwechsel zum Trimmen geloescht. Die Parameter werden nicht ins Flash geschrieben.

* **TXT** zeigt die Aufrufe von StepperResetPosition je Seite seit Motorfreigabe. Erwartet werden Init 1/1, Lauf 0/0 und I2C-Fehler 0/0. Ein weiterer Aufruf beendet den Versuch. Ein autonomer Reset des IC ohne Softwareaufruf wird damit nicht erkannt.
* **_Null7ms.csv** zeigt Sollgeschwindigkeit, aktiven Sollpitch, Istposition vor dem Befehl und das neu bestaetigte Ziel. **_Rad14ms.csv** vergleicht je Motor das vorherige Ziel mit dem aktuellen Istwert, einschliesslich 16-Bit-Ueberlauf. Der erste Restwert bleibt leer. Die TXT nennt Effektivwert, Maximum und Haeufigkeit. Eine Restabweichung allein beweist weder einen Reset noch einen Schrittverlust.
* **_Null.csv** zeigt alle 49 ms VFenster_mm_s und PI_I_Grad. Die Geschwindigkeit stammt aus den Steigungen der letzten 15 Messungen je Rad (nominal 196 ms), mit Kippkorrektur +R mal Winkelaenderung in rad. Der Mittelwert beider Steigungen geht in den naechsten PI-Takt ein. Vor dem ersten vollen Fenster steht hier null.
* **Nullfenster** nennt Mittelwert, Streuung dreier Abschnittsmittel und Effektivwert der Schwingung innerhalb der Abschnitte im letzten vollstaendigen Prueffenster. Die Freigabegrenze von 0,35 Grad gilt fuer die langsame Streuung und die Abweichung vom Trimmwert. Die Gesamtstreuung darf weder bei 7 noch bei 49 ms mehr als 0,65 Grad betragen.
* **Fahr-CSV** ergaenzt VFenster_mm_s aus Rampe minus gerundetem Geschwindigkeitsfehler, PI_I_Grad und Sollweg_mm. WegAuf_mm, Auf_L, Auf_R und PitchVor_Grad bleiben null. AVor_mm_s2 bezeichnet die Steigung der Sollrampe. Die Treiberpositionen sind keine unabhaengigen Radsensoren. Den Weg weiterhin mit dem festen TOF-Ziel vergleichen.

## V3.33 mit langsamer Richtungsprüfung und Protokoll 23

Während der Richtungsprüfung bleibt der Sollpitch bei 0° relativ zur Nulllage. Die Balanceregelung bleibt aktiv. Der tatsächliche Pitch kann beim Beschleunigen, Bremsen oder Abfangen abweichen. Das Fahrzeug gegen Umfallen sichern und die Räder frei rollen lassen.

| Phase | Geschwindigkeitsvorgabe | Dauer |
|---|---|---:|
| RampePlus, Plus, RueckPlus | 0 → +4 → 0 mm/s | 500 + 2100 + 500 ms |
| Pause | 0 mm/s | 500 ms |
| RampeMinus, Minus, RueckMinus | 0 → −4 → 0 mm/s | 500 + 2100 + 500 ms |

Die Beschleunigung beträgt im Betrag 8 mm/s². Der geplante Weg einschließlich der Rampen beträgt 10,4 mm je Richtung. Die Phasennamen bezeichnen jetzt die Geschwindigkeit. Die Wegbilanz umfasst Anfahren, Rollen und Bremsen. Für die Richtungsregression zählen nur die letzten 1800 ms der jeweiligen Konstantfahrt.

Bei geringer Nettobewegung und plausiblen Treiberzählern folgt nach dem Nullabgleich die begrenzte Rückwärtsprobe aus V3.32, jetzt ebenfalls mit 0° Sollpitch, −4 mm/s und 8 mm/s². Einschließlich Bremsen ergeben sich etwa 4 mm Sollweg. Die Bestätigung erfordert weiterhin mindestens 3 mm Rückweg sowohl am Rad als auch am TOF. Die anschließende reguläre Fahrstufe mit −25 mm/s bleibt unverändert.

## V3.32 mit begrenzter Rückwärtsprobe und Protokoll 22

Bei geringer Nettobewegung in den beiden Haltephasen prüft die Firmware zusätzlich, ob die Treiberzähler den zuletzt gesendeten Zielen folgen. Jeder Motor muss mindestens fünf passende Änderungen in jeder Richtung liefern. Fehlende Radantwort, deutliche Gegenbewegung, ungültige Sensordaten und die bisherigen Schutzgrenzen stoppen den Test weiterhin. Die Zähler allein belegen keine Bewegung gegenüber dem Boden.

Bei plausiblen Zählerwerten und schwachem Wegsignal läuft der Nullabgleich weiter. Nach erfolgreicher Kontrolle ersetzt eine Rückwärtsprobe mit −8 mm/s die erste Fahrt mit −25 mm/s. Die Probe nutzt die normale Geschwindigkeitsrampe mit 40 mm/s² ohne festen Testwinkel. Die Balance bleibt aktiv. Der geplante Weg einschließlich Bremsen beträgt rund 8 mm. Bei klar bestätigter Richtung im ersten Test bleibt das Profil mit zweimal −25 mm/s erhalten.

Für die begrenzte Probe vergleicht die Firmware die mittleren Positionen vor dem Anfahren und nach dem Bremsen. Beide Fenster benötigen mindestens drei gültige TOF-Proben. Bei gleicher Zeitbasis müssen Radachse und TOF jeweils mindestens 3 mm Rückweg zeigen und dürfen höchstens 5 mm voneinander abweichen. Erst dann beginnt die zweite Fahrt mit −25 mm/s. Bei fehlender Bestätigung endet die Messung mit den bereits erfassten Daten. Die automatische Aufzeichnung am PC wartet anschließend auf den nächsten Versuch.

Im Bericht beschreibt „Richtung Regression“ nur die erste Prüfung. „Kurztest nach Bremsen“ nennt die beiden gemessenen Wege in Millimetern. Negative Werte bedeuten Bewegung vom festen Ziel weg. Für den nächsten Versuch das Fahrzeug gegen Umfallen sichern, die Räder frei lassen und Platz für die Rückwärtsbewegung vorsehen. B1 beendet den Versuch.

## V3.31 mit Geschwindigkeitsvorsteuerung und Protokoll 21

Das Fahrzeug fährt bereits während der Richtungsprüfung zuerst auf das Ziel zu und dann zurück. Das Fahrzeug gegen Umfallen sichern, die Räder frei rollen lassen und ein festes Ziel verwenden. B1 bricht die Messung ab.

Die Pitch-Rampen von 1°/s bleiben ohne Vorsteuerung. Beim Halten von +0,8° steigt die Vorgabe in 200 ms auf +8 mm/s, bleibt 1100 ms konstant und sinkt in 200 ms auf null. Bei −0,8° gilt das gleiche Profil mit −8 mm/s. Die Beschleunigung beträgt im Betrag 40 mm/s². Der Sollweg je vollständiger Haltephase beträgt damit ±10,4 mm. Die 20-mm-Grenze des Nullabgleichs und die Freigabekriterien bleiben erhalten.

Die Richtungsprüfung bewertet jetzt die gemeinsame Wirkung von Vorsteuerung und Pitchregler. Die TXT-Datei und die Zwischenablage enthalten je Haltephase zwei Auswertungen.

- **Befehl** summiert die Vorsteuerung und den PD-Anteil der Radbefehle vor Rundung und mittelt beide Räder. Die Kompensation ist −100 × PD-Weg / Vorsteuerweg. 100 % bedeutet vollständige rechnerische Aufhebung, negative Werte bedeuten Verstärkung. Der Wert beschreibt Stellbefehle und ist kein Nachweis der mechanischen Bewegung.
- **Weg** vergleicht Sollweg, Istweg aus den Treiberzählern mit positiver Pitch-Korrektur und horizontalen TOF-Weg. Für die ersten und letzten vier TOF-Proben der Haltephase werden jeweils mindestens zwei gültige Werte benötigt. PowerShell interpoliert die beiden Radreihen auf diese Zeitpunkte und bildet die Differenz der Randmittel. Deshalb ist der Sollweg hier meist kleiner als 10,4 mm. Ist/Soll und TOF/Soll sind vorzeichenbehaftet. Die bestehende Richtungsregression überspringt separat die ersten 300 ms.

`_Null7ms.csv` enthält die Geschwindigkeit `VVor_mm_s` und die getrennten P- und D-Anteile. In `_Rad14ms.csv` stehen `Vorsteuerung_mm` und `PD_mm` für den aktuellen Befehl. Die kumulierten Werte `SollVor_mm` und `PDVor_mm` reichen bis zum vorherigen Befehl des Rads, da die Position vor dem neuen Befehl gelesen wird. Für eine erneute Auswertung die drei Dateien `_Null.csv`, `_Null7ms.csv` und `_Rad14ms.csv` zusammen aufbewahren.

## V3.30 mit Radpositionen je 14 ms und Protokoll 20

Für das Abfangen nach dem Loslassen stehen 2,5 s zur Verfügung. Die Firmware verlangt weiterhin mindestens 250 ms nahe der Senkrechten. Das Fahrzeug gegen Umfallen sichern, die Räder frei rollen lassen und das Ziel während des gesamten Tests fest stehen lassen.

| Phase | Sollpitch | Dauer |
|---|---|---:|
| RampePlus → Plus → RueckPlus | 0° → +0,80° → 0° | 800 + 1500 + 800 ms |
| Pause | 0° | 500 ms |
| RampeMinus → Minus → RueckMinus | 0° → −0,80° → 0° | 800 + 1500 + 800 ms |

Die Rampen bleiben bei 1°/s. Der Test dauert 6,7 s, für den gesamten Nullabgleich stehen 14,6 s zur Verfügung. Die ersten 300 ms jeder Haltephase bleiben im Protokoll, gehen aber nicht in die Richtungsprüfung ein. Die Spalte `Regression` markiert das jeweilige 1200-ms-Fenster mit 1.

- `_Null7ms.csv` enthält zusätzlich die Position des aktiven Rads vor dem neuen Befehl und während des Profils den Zeitversatz zwischen Taskbeginn und MPU-Abfrage.
- `_Rad14ms.csv` enthält die abwechselnd gelesenen Treiberzähler mit Zeitstempel des MPU-Takts. Jede Seite hat ihren eigenen Ursprung und normalerweise 14 ms zwischen zwei Messungen. Der erste Wert pro Seite hat noch keine Geschwindigkeit. Die Zähler beschreiben Motorschritte. Schlupf und Schrittverluste lassen sich daraus allein nicht erkennen.
- `_Null.csv` enthält weiterhin die Radpaar- und TOF-Messungen im 49-ms-Takt. Die 49-ms-Daten dienen auch der Driftprüfung und dem Vergleich mit dem bisherigen Endpunktverfahren.

Für jedes Rad berechnet PowerShell den Rohweg aus der Positionsänderung und den Kippanteil aus dem Radradius von 55 mm mal der Pitch-Änderung in Radiant. `WegPlus_mm` addiert diesen Anteil, `WegMinus_mm` zieht ihn ab. Die Auswertung bestimmt die Steigungen für jedes Rad getrennt und mittelt sie anschließend. Dadurch werden die um 7 ms versetzten Zähler zeitlich korrekt berücksichtigt.

Die TXT-Datei vergleicht beide Vorzeichen mit der TOF-Geschwindigkeit. Ein kleinerer absoluter Fehler bedeutet eine bessere Übereinstimmung mit dem festen Ziel im jeweiligen Zeitfenster. Für die Fahrtfreigabe bleibt ausschließlich die Pluskorrektur aktiv. Die Differenz zwischen Plus- und Minusphase muss weiterhin mindestens 2 mm/s beim korrigierten Radwert und 1 mm beim TOF-Weg erreichen. Es gibt keine automatische Vorzeichenumschaltung.

Zur erneuten Auswertung `LearnDist.cmd -InputFile <Pfad_zur_Rad14ms.csv> -NoClipboard` verwenden. Für den TOF-Vergleich muss die zugehörige `_Null.csv` daneben liegen.

## V3.29 mit langsamer Richtungsprüfung und Protokoll 19

Nach dem Beruhigen verändert die Firmware den Sollpitch automatisch mit 1°/s, also 0,007° je regulärem 7-ms-Takt. Das Fahrzeug während der Prüfung frei rollen lassen und gegen Umfallen sichern. Das Ziel bleibt fest. Die schnelle Balanceregelung und die manuelle Kippprüfung bleiben unverändert.

| Phase | Sollpitch relativ zur Referenz | Dauer |
|---|---|---:|
| RampePlus → Plus → RueckPlus | 0° → +0,40° → 0° | 400 + 1000 + 400 ms |
| Pause | 0° | 500 ms |
| RampeMinus → Minus → RueckMinus | 0° → −0,40° → 0° | 400 + 1000 + 400 ms |

Die Richtungsprüfung dauert 4,1 s. Für den gesamten Nullabgleich stehen 11 s zur Verfügung. Nur die beiden Haltephasen zählen zur Freigabe. Die Firmware legt je eine Ausgleichsgerade durch den Radweg und den negativen horizontalen TOF-Abstand über der Zeit. Positiver Weg bedeutet Annäherung. Die Differenz Plus minus Minus muss mindestens 2 mm/s für die Radgeschwindigkeit und 1 mm für den aus der Geraden berechneten TOF-Weg erreichen. Die bisherige Rechnung mit Endwerten und TOF-Mittelwerten steht zum Vergleich unter `Alt`. Nach erfolgreichem Nullabgleich folgen wie bisher zwei Rückwärtsfahrten zu je 25 mm.

`_Null7ms.csv` und `_Null.csv` verwenden dieselben Phasennamen. Die TXT-Datei zeigt je Phase die Effektivwerte von P und D sowie die Gyro-Frequenzanalyse. Für 5–60 Hz sind mindestens 50 gleichmäßig verteilte Proben erforderlich, für 1 bis unter 5 Hz mindestens 286. Bei 400 ms beträgt das Frequenzraster etwa 2,5 Hz. Kurze Rampen liefern daher nur eine grobe Frequenzschätzung.

Die Wegangaben pro Phase stammen aus den 49-ms-Proben. Bei den Rampen dient die letzte Probe vor der Rampe als Bezug. Der maximale Gegenweg zeigt, wie weit die Achse zunächst entgegen der erwarteten Richtung ausweicht. Diese Bewegung beeinflusst die Freigabe nicht. Die fünf Fahrphasen werden separat auf P, D und Schwingungen untersucht.

## V3.28 mit Schwingungsanalyse und Protokoll 18

Für den Lernmodus gelten KP = 0,35, KI = 0 und KD = 0,0035 s. Ein gemeinsamer Tiefpass erster Ordnung für beide Räder filtert die korrigierte Gyrodrehrate im D-Zweig mit 12 Hz Grenzfrequenz bei 7 ms Takt. Der Komplementärfilter behält 99,5 % Gyrogewicht während der Motorphase. Die zusätzliche Filterung verändert weder die protokollierte Gyrodrehrate noch die unabhängige Gyrointegration.

Der Richtungstest fordert zuerst +0,40° und anschließend −0,40° für je 1.225 ms an. Die Anstiegsbegrenzung bleibt aktiv. Die Auswertung nutzt die letzten 980 ms jeder Phase. Der Nullabgleich hat insgesamt neun Sekunden Zeit. Die anschließenden zwei Rückwärtsfahrten bleiben bei −25 mm/s und maximal ±0,35° Sollneigung.

### Messergebnisse lesen

PowerShell ergänzt die TXT-Datei und die Kurzdiagnose in der Zwischenablage. Bei einem Abbruch vor der Fahrt wird der vorhandene Nullabgleich ausgewertet.

* **Gyro Z** zeigt je Frequenzband das Maximum in Hz und die geschätzte Sinusamplitude in °/s. Die Bänder umfassen 1 bis unter 5 Hz und 5 bis 60 Hz. Für den Nullabgleich beginnt die Analyse bei 400 ms, für die Fahrt ab der zweiten Probe. Erforderlich sind mindestens 286 gleichmäßig im 7-ms-Takt erfasste Werte. Die Berechnung entfernt den Mittelwert, verwendet ein Hann-Fenster und interpoliert die Spitze zwischen benachbarten Frequenzen. Das angegebene Raster beschreibt die Frequenzauflösung. Ein Maximum allein beweist keine mechanische Resonanz.
* **RMS P/D** nennt die Effektivwerte der Stellanteile in Mikroschritten vor Rundung, zusammen und je Rad. Berechnet wird jeweils die Wurzel aus dem Mittel der Quadrate aller tatsächlich gesendeten Anteile. Leere Felder zählen nicht mit. Für den Vergleich mit V3.27 beginnt die RMS-Auswertung beim Nullabgleich bei 1.700 ms, bei der Fahrt mit dem ersten Befehl.
* Gespeicherte `_Null7ms.csv` lassen sich auch ohne angeschlossenes Board erneut auswerten. Dazu im Ordner BALi zum Beispiel `.\LearnDist.cmd -InputFile .\Messdaten\LearnDist_20261227_141035_827_Null7ms.csv` aufrufen. Dieser Aufruf gibt die Kennwerte aus und lässt die Messdateien unverändert.

## V3.27 mit Pitchdiagnose im 7-ms-Takt und Protokoll 17

Im Lernmodus gelten ab Motorfreigabe KP = 0,35, KI = 0 und KD = 0,005 s. Der Komplementärfilter gewichtet den Gyrozweig bei 7 ms mit 99,5 %. Handtest und andere Modi behalten die reguläre Filtereinstellung. Nach Motorstopp wird sie wiederhergestellt.

Bei unruhiger Hand oder einem Abstand außerhalb der Vorschautoleranz beginnt die Stabilisierung erneut. Sobald drei gültige TOF-Werte vorliegen, startet ein neuer Countdown von zwei Sekunden. Kleine Randabweichungen zwischen 87 und 103 mm und eine einzelne fehlende TOF-Probe setzen weiterhin nur den Zähler gültiger Proben zurück. Freigabe erfordert 90 bis 100 mm und mindestens 500 ms ruhige Haltung. Nach insgesamt 30 Sekunden endet die Startphase. B1 und I²C-Fehler brechen weiterhin ab. Nach Motorfreigabe gibt es keinen automatischen Neustart der Motoren.

### Auswertung

* **`_Null7ms.csv`** enthält jeden aufgezeichneten Pitch-Takt vom Motorstart bis zum Ende des Nullabgleichs. Die Datei entsteht auch bei vorzeitigem Abbruch, sofern mindestens ein solcher Takt vorliegt. `ms` zählt ab Freigabe, `dt_ms` ist der tatsächliche MPU-Abstand zur vorigen Probe. Der erste Wert kann 0 ms betragen.
* `Pitch_Grad` ist der gefilterte Winkel, `PitchAcc_Grad` der Winkel aus den tiefpassgefilterten Beschleunigungsachsen. `GyroZ_korr_Grad_s` enthält die um den Offset korrigierte Drehrate. `PitchSoll_Grad` gibt die zusätzliche Sollneigung an. Den Trimmwert liefert die gleichzeitige 49-ms-Reihe.
* `Rad` kennzeichnet den bestätigten Stellbefehl. `P_L`, `P_R`, `D_L`, `D_R` enthalten Mikroschritte vor Rundung, je Takt nur für das angesteuerte Rad. Bei `-` gab es keinen Stellbefehl.
* **`_Null.csv`** enthält weiterhin die Auswertung von Drift, Pitchstreuung, TOF und Nulllagenadaption im 49-ms-Takt. Die Zeit beider Nullreihen bezieht sich auf dieselbe Motorfreigabe.
* PowerShell integriert ab dem letzten gefilterten Winkel vor der Freigabe die korrigierte Gyrodrehrate mit den tatsächlichen Zeitabständen. `GyroInt_Grad` wird ohne ACC-Korrektur in der Fahrdatei fortgeschrieben, obwohl deren eigene Zeitachse bei 0 ms beginnt. `PitchMinusGyro_Grad` zeigt die Differenz zum gefilterten Winkel. Die Vergleichsrechnung beeinflusst keine Motorbefehle und kann mit der Zeit driften.
* Für die Vorprüfung rekonstruiert die Firmware den exportierten Gyrowinkel nach dem Stopp aus der auf 0,01 °/s gerundeten Drehrate. Die Vorzeichenprüfung verwendet weiterhin die direkt integrierten Werte.

Die TXT-Zusammenfassung nennt die Anzahl schneller Proben, das längste Folgeintervall, die Anzahl der Abweichungen von 7 ms und die maximale absolute Winkeldifferenz. Für die Analyse eines abgebrochenen Nullabgleichs sind besonders die TXT-Datei und beide Nullreihen hilfreich. Das Rückwärtsprofil aus V3.26 bleibt unverändert.

## V3.26 mit Rückwärtsfahrt und Protokoll 16

`LearnDist.cmd` hält den COM-Port offen und wartet nach jedem Speichern auf die nächste Messung. **Q im Konsolenfenster** beendet die Aufzeichnung im Leerlauf sofort oder nach dem Speichern des bereits begonnenen Datenblocks. Während das Fahrzeug noch fährt, hat der PC noch keinen Block empfangen. Deshalb erst nach dem Empfang der letzten Fahrt Q drücken. Q steuert keine Motoren. Zum Abbruch am Fahrzeug B1 verwenden. Am Ergebnisbildschirm sendet B1 denselben Datensatz erneut. Jede Übertragung erhält eigene Dateien.

Für einen neuen Versuch am Fahrzeug über den Drehknopf zum Menü zurückkehren, neu ausrichten und den Lernmodus starten. Der direkte Aufruf von `LearnDist.ps1` bleibt ohne `-Continuous` einmalig. Die Option `-InputFile` liest immer nur eine Messung.

Das feste Ziel etwa 95 mm horizontal vor dem TOF aufstellen. Hinter dem Fahrzeug Platz lassen. Der Nullabgleich prüft weiterhin beide Richtungen. Nach erfolgreicher Prüfung folgen Halten, Rückwärtsfahrt 1, Bremsen, Rückwärtsfahrt 2 und Ausregeln. Je Abschnitt sind 143 Takte vorgesehen. Der Sollweg inklusive Bremsen beträgt zweimal 25,025 mm vom Ziel weg. Die Sollgeschwindigkeit wechselt zwischen 0 und −25 mm/s. Bei festem Ziel sollte die Entfernung um rund 50 mm zunehmen und `WegTOF_mm` entsprechend negativ werden.

Die obere TOF-Grenze für die Schrägstrecke wächst nur beim Rückwärtstest mit dem geplanten Weg von 120 auf höchstens 175 mm. Die untere Grenze bleibt bei 60 mm. Start, Nullabgleich und DistCtrl behalten ihre bisherigen Grenzen. Der nach vorn gerichtete TOF erkennt keine Hindernisse hinter dem Fahrzeug.

## V3.24 mit Vorsteuerung und Protokoll 15

Der Start folgt weiterhin der Anleitung für V3.23. Erst nach bestätigter Nulllage beginnt das Profil mit fünf Abschnitten zu je 143 Takten. Die Zielwerte sind 0, +25, 0, −25 und 0 mm/s. Die Rampe ändert die Geschwindigkeit alle 7 ms um maximal 0,28 mm/s. Bei voller Freigabe ergeben sich einschließlich Bremsen rechnerisch 25,025 mm hin und 25,025 mm zurück. Der reale Weg kann abweichen. Die Grenzen für Neigung und TOF bleiben aktiv.

Die Rampe gibt jedem Rad einen Weg vor. Der Regler addiert zur Sollneigung aus der Beschleunigung (a/g) eine Korrektur aus dem Geschwindigkeitsfehler. Zusammen sind sie auf ±0,35° begrenzt. Der Pitch-PD korrigiert die Radposition. Der geschätzte Weg aus der Integration von g × Pitch bleibt zu 0 % aufgeschaltet.

* In `_Null.csv` stehen alle 49 ms auch `PitchAcc_Grad` und `GyroZ_korr_Grad_s`. Letzteres ist eine Winkelgeschwindigkeit.
* In der Fahrt beschreibt `VSoll_mm_s` die Stufe und `VRampe_mm_s` den aktuellen Sollwert für den Geschwindigkeitsfehler. `AVor_mm_s2` und `PitchVor_Grad` beschreiben die Vorsteuerung vor der Begrenzung.
* `Auf_L` und `Auf_R` sind aus der Rampe rekonstruierte Mikroschritte vor Rundung und Pitchkorrektur. `WegAuf_mm` ist der daraus berechnete mittlere Sollweg. Zum Vergleich dienen `WegAchse_mm` aus den Treiberpositionen und `WegTOF_mm` bei festem Ziel. Die Treiberposition allein belegt keine Fahrzeugbewegung.

## Vereinfachter Start ab V3.23

Das Ziel etwa 95 mm horizontal vor dem Sensor aufstellen. Das Fahrzeug gegen Umfallen sichern, die Räder frei lassen. Der Countdown startet automatisch. B1 bricht ab.

1. Blau – etwa eine Sekunde ruhig und ungefähr aufrecht halten. Die mittlere Handlage darf um ±5° von der Senkrechten abweichen.
2. Gelb – ungefähr 12° aus der Startlage nach vorne kippen. Ab 8° relativer Neigung wechselt die LED auf Cyan. Ein exakter Endwinkel ist nicht erforderlich.
3. Cyan – direkt zur Senkrechten zurückkehren, mindestens 4° vom erreichten Maximum zurückkippen und innerhalb ±5° kurz ruhig halten. Kein Kippen nach hinten erforderlich. Die letzten 280 ms liefern gleichzeitig die Referenz. Die separate Magenta-Phase entfällt.
4. Grün – weiter ruhig halten. Die Vorschau toleriert einzelne Randwerte zwischen 87 und 103 mm. Die Motoren starten frühestens nach zwei Sekunden, mindestens 500 ms innerhalb ±5° und ±4°/s und drei frischen Messungen in Folge bei 90 bis 100 mm. Dann frei balancieren lassen.

Die 30°-Abbruchgrenze für den Beschleunigungswinkel und die 12 s je Kippbewegung bleiben erhalten. In der Rückkehrphase verlangt das gleitende Fenster mindestens 35 Proben, maximal 0,65° Winkelstreuung, maximal 1,6°/s Gyrostreuung und höchstens 1,5°/s mittlere korrigierte Drehrate im Betrag. PitchStart_Grad ist nun der montagekorrigierte Mittelwert des Beschleunigungswinkels in diesem Fenster. Protokoll 14 bleibt kompatibel.

Beim Start wird der P-Anteil zunächst auf eine Winkelabweichung von 0,5° begrenzt. Die Begrenzung öffnet sich über 20 Regleraufrufe. Die Gyrodämpfung bleibt aktiv. Vor dem Driftfenster muss das Fahrzeug innerhalb von etwa 1,5 s für mindestens 250 ms auf ±0,65° zurückkehren. Andernfalls meldet es „Nicht abgefangen“. Die Handlage wird nie zum Trimmwert. Die automatische Korrektur bleibt auf ±0,5° beschränkt, der Fahrweganteil bei 0 %.

## Automatische Pitch-Korrektur in V3.22

Die folgenden Angaben zum manuellen Start beschreiben den früheren Ablauf. Für V3.23 gilt die Anleitung oben.

[Vorlesungsskript zur automatischen Pitch-Korrektur](BALi_V3.22_Pitch_Nulllage.pdf)

Fahrzeug gegen Umfallen sichern, freie Bewegung in beiden Richtungen ermöglichen und ein festes Ziel etwa 95 mm horizontal vor dem Sensor aufstellen. B1 beendet den Versuch. Nach dem Countdown laufen die Motoren automatisch an. Beim freien Balancieren den Rahmen nicht mit der Hand fixieren.

| LED | Funktion |
|---|---|
| Blau, Gelb, Cyan | Gyro kalibrieren, einmal vorkippen und zurückkehren |
| Magenta | Mindestens 1 s ruhig halten. Die Handlage wird nur als Referenz protokolliert. |
| Grün vor dem Start | Auf ±0,5° und höchstens 1,5°/s ausrichten. Mindestens 500 ms ruhig bleiben. Die Anzeige P verwendet Hundertstelgrad. |
| Blau blinkend | Frei balancieren und Reaktion auf +0,15° und −0,15° prüfen |
| Cyan blinkend | Drift schätzen und Trimmwert begrenzt anpassen |
| Grün blinkend | Neues Kontrollfenster mit festem Kandidaten |
| Grün während der Fahrt | Fünf Phasen mit 0, +10, 0, −10 und 0 mm/s, je 143 Takte |
| Rot | Abbruchgrund am TFT und im Protokoll prüfen |

Die Referenz erfordert mindestens 130 Proben in mindestens 1 s, maximal ±3° Pitch, Winkelstreuung ≤0,15°, korrigierte Gyrostreuung ≤0,5°/s und mittlere Drehrate im Betrag ≤0,3°/s. Der Referenzwert ersetzt weder den Montageoffset noch die tatsächliche Fahrzeugneigung.

Das motorisierte Lernen dauert höchstens 8 s einschließlich Richtungstest und Kontrolle. Beide Testwinkel gelten je etwa 735 ms. Die Differenz der Achsgeschwindigkeiten muss mindestens 2 mm/s, die Differenz der TOF-Wege mindestens 1 mm betragen. „Richtung unklar“ sperrt die Fahrt. Ein festgehaltenes Fahrzeug lässt sich damit nicht in allen Situationen sicher erkennen.

Die Firmware vergleicht den Achsweg über mindestens 1,5 s mit der Entfernungsänderung ab Achse. Mehr als 4 mm Widerspruch oder ein unpassendes Vorzeichen oberhalb des Totbands sperren die Nachführung. Bei einer Winkelstreuung über 0,65° oder mehr als 15 mm/s mittlerer Drift bricht der Versuch ab. Im Totband von ±2 mm/s verlangt die Bestätigung zusätzlich höchstens 0,35° Streuung, maximal 0,35° mittleren Winkelfehler, maximal 3 mm TOF-Weg und ein unabhängiges Kontrollfenster. Der Trimmwert startet bei 0°, bleibt innerhalb ±0,5° und ändert sich um höchstens 0,2°/s bei einer Verstärkung von 0,01°/mm. Für die Fahrt muss das Ziel erneut im horizontalen Fenster 90 bis 100 mm liegen.

Der Lernmodus verwendet nur RAM. Mit der Rückkehr ins Menü verliert der Trimmwert seine Wirkung. Der Pitch-PD und das Beschleunigungsmodell verwenden den korrigierten Winkel. Sturzerkennung und TOF-Projektion verwenden weiterhin die geometrische Neigung. Während der Identifikation bleibt die Geschwindigkeitsregelung aus. Nach Bestätigung gelten 100 ms Filterzeit, 0,00012 rad je mm/s und höchstens ±0,35° Sollneigung. Die direkte Fahrwegaufschaltung bleibt in allen Lernphasen bei 0 %.

### Messdaten ab Protokoll 14

Die Datei mit der Endung _Null.csv enthält den motorisierten Abgleich ab Motorstart im Radpaartakt von etwa 49 ms. Die Zeit der Fahrdatei beginnt danach neu. Bei einem Abbruch ohne Fahrt enthält die Haupt-CSV weiterhin die MPU-Vorprüfung. Der Nullblock bleibt auch bei einem Teilversuch erhalten.

| Spalte | Bedeutung |
|---|---|
| PitchStart_Grad | Mittelwert der statischen Referenz |
| PitchBalanceZero_Grad | Trimmwinkel vor der jeweiligen Änderung |
| PitchControl_Grad | Geometrischer Pitch abzüglich Trimmwinkel |
| PitchSigma_Grad, VDrift_mm_s | Streuung und Achsdrift des ausgewerteten Fensters, sonst leer |
| DeltaBias_Grad | Trimmänderung für den nächsten Regeltakt |
| AdaptAktiv, AdaptStatus | Änderungsflag und Zustand oder Sperrgrund |

Die 7-ms-Fahrdatei hat 76 Spalten. Nach der Freigabe steht AdaptStatus auf Fest. VFehler_mm_s bezieht sich auf die gefilterte Geschwindigkeit. Der Modellweg wird berechnet, während WegAuf_mm, Auf_L und Auf_R null bleiben. Der Richtungstest ist eine Plausibilitätsprüfung und kein Nachweis der mechanischen Gleichgewichtslage.

## Historischer Fahrversuch V3.21

[Vorlesungsskript mit der Auswertung von V3.20](BALi_V3.20_Vorlesung.pdf)

Das Fahrzeug gegen Umfallen sichern und die Fahrstrecke freihalten. Ein festes, senkrechtes Ziel mit etwa 95 mm horizontalem Abstand ab Sensor aufstellen. Die Motoren starten nach der Vorschau automatisch. B1 bricht ab. Die normale Abstandsregelung bleibt im Lernversuch aus.

| Phase | Takte ab 0 | Sollgeschwindigkeit |
|---|---|---|
| Halten | 0–142 | 0 mm/s |
| Vor | 143–285 | +15 mm/s |
| Bremsen | 286–428 | 0 mm/s |
| Zurueck | 429–571 | −15 mm/s |
| Ausregeln | 572–714 | 0 mm/s |

Der Lernmodus verwendet fest KP = 0,45, KI = 0 und KD = 0,003 s. Er schreibt keine Parameter ins Flash. Die fünf Phasen dauern nominal je 1,001 s. Nach spätestens 5,655 s prüft der laufende Task die Zeitgrenze. Die Abschaltbedingungen für Pitch, Sensorverlust und Rohabstand bleiben bestehen. Beide Fahrmodi verwenden 345,575 mm Radumfang und 80 mm Schwerpunkthöhe über der Achse. Nur der Lernmodus prüft zusätzlich die Rahmendrehung mit dem Vorzeichen +Rω.

### Fahrdaten ab Protokoll 13

| Spalten | Bedeutung |
|---|---|
| Fahrphase, Pitch_KP, VSoll_mm_s | Zeitprofil statt Lernblock, fester KP und Sollgeschwindigkeit |
| VAchse_mm_s, VSchwerpunkt_mm_s | Radmittel plus 55 mm × Winkelgeschwindigkeit und darauf zusätzlich 80 mm × Winkelgeschwindigkeit. Nur bei neuer Radpaardifferenz. |
| VFehler_mm_s | Sollgeschwindigkeit minus modellgestützte Geschwindigkeit am Ende des Takts. Der Regler aktualisiert die Vorgabe nach jedem äußeren Takt und beim Phasenwechsel. |
| WegAchse_mm, WegTOF_mm | Integrierte Achsgeschwindigkeit und Änderung der Entfernung ab Achse seit dem ersten frischen TOF-Wert. Positiv zum festen Ziel. |
| WegModell_mm, WegAuf_mm | Kumulierte mittlere Modellwege der beiden Räder vor und nach Gewichtung mit 0,25, aus den protokollierten Mikroschritten rekonstruiert. |
| Auf_L, Auf_R | Aufgeschaltete Mikroschritte je Befehl vor gemeinsamer Rundung mit dem PD. Keine gemessenen Wege. |

Die Kurzdiagnose vergleicht pro Phase die Mediane der ersten und letzten drei gültigen TOF-Proben. „Weg OK“ verlangt eine vollständige Fahrphase, mindestens 8 mm in Sollrichtung laut TOF und gleichgerichteten Achsweg. Die 49-ms-Radintervalle werden der Phase ihres Endzeitpunkts zugeordnet. Phasenweg und TOF-Median beziehen sich daher auf leicht unterschiedliche Zeitfenster. Die Schrittmotorzähler erfassen keinen Schlupf. Ein Einzelversuch beweist keine kausale Wirkung der 25 %.

## MPU-Vorprüfung V3.20 bis V3.22

Im Menü und in den beiden Messanzeigen versucht die Firmware, den Gyro-Nullpunkt zu bestimmen. Das Fahrzeug dafür mindestens eine Sekunde ruhig und aufrecht halten. Der Wert bleibt bis zum Neustart im RAM. Der Lernmodus kalibriert vor jeder Fahrt erneut. In „TOF-MPU-Werte“ zeigt `Acc` den ungefilterten Beschleunigungswinkel mit Montagekorrektur und `GOff` den Gyro-Nullpunkt in Grad/s.

Für die Kalibrierung sind mindestens 100 Proben in einem Fenster von mindestens einer Sekunde nötig. Bei Lücken über 60 ms beginnt die Messung erneut. Die Standardabweichung darf beim Winkel höchstens 0,60° und bei der Drehrate höchstens 1,6°/s betragen. Der Winkelmittelwert der ersten Hälfte darf um höchstens 0,25° vom Gesamtmittel abweichen.

Die Firmware zieht den Nullpunkt vor der Integration ab. Der Komplementärfilter passt sein Gewicht an die Zeit zwischen den Starts erfolgreicher MPU-Abfragen an. Die Zeitauflösung beträgt 1 ms. Bei der ersten Probe und nach Pausen über 500 ms startet der Filter mit dem Beschleunigungswinkel.

Ab Protokoll 12 enthalten die Fahrdatei und `_Start.csv` zusätzlich `MPU_dt_ms`, `GyroOffset_Grad_s` und `GyroZ_korr_Grad_s`. Die erste Fahrzeile hat `dt_ms = 0`, während `MPU_dt_ms` auch den Übergang von der Vorschau zur Fahrt erfasst. In `_MPU.csv` stehen Zeitabstand und Nullpunkt in `dt_ms` und `Bias_Grad_s`. Die korrigierte Drehrate steht dort ab der Neigephase zur Verfügung.

Vor der ersten Probe zeichnet die Firmware alle Bedienhinweise als feste Legende. Während der MPU-Prüfung zeigt die LED die aktuelle Phase an. Die Textzeilen bleiben stehen. Nach der Prüfung erscheint die Abstandsanzeige mit dem aktuellen Startstatus.

| LED | Bedeutung |
|---|---|
| Blau | Fahrzeug aufrecht ruhig halten |
| Gelb | Einmal etwa 7° nach vorne kippen. Kein Halt am Umkehrpunkt. |
| Hellblau (Cyan) | Zurück in die Ausgangslage und ruhig halten |
| Grün | Gyro-Prüfung bestanden. Fahrzeug vor dem Start aufrecht halten und Ziel ausrichten. |
| Rot | Fehler oder Abbruch. Ursache auf dem TFT und in der TXT-Datei prüfen. |

### TFT-Laufzeiten

Ab V3.13 schreibt das Skript bei jedem Export zusätzlich eine `_TFT.csv` mit Nummer, Ausgabe und Dauer in Millisekunden. Die TXT-Datei enthält dieselben Einzelwerte. Die Kurzdiagnose enthält Anzahl, Summe und Maximum. Die Messung umfasst die synchronen TFT-Aufrufe des Lernmodus vom ersten Bedienhinweis bis zur Ergebnisanzeige. Menüaufbau und USB-Übertragung zählen nicht dazu. Die Auflösung beträgt 1 ms. B1 sendet die ursprünglich gemessenen Zeiten erneut.

Die Aufnahme beginnt mit der ersten MPU-Probe und endet mit der erfolgreichen Rückkehr in die Ausgangslage oder beim Abbruch. Die Abstandsvorschau gehört nicht zur MPU-Aufnahme.

| Ergebnis | Gespeicherte Dateien |
|---|---|
| Keine Fahrdaten | TXT mit Fehlergrund und CSV mit der MPU-Vorprüfung |
| Fahrt mit Messwerten | TXT, CSV mit der Fahrt und zusätzliche `_MPU.csv` mit der Vorprüfung |

Die Angabe „Messwerte“ in der TXT-Datei zählt nur Fahrdaten. „MPU-Test“ nennt die Anzahl der Proben vor der Freigabe. Bei einem I²C-Fehler vor der ersten gültigen Probe gibt es nur die Kopfzeile und den Fehlergrund in der TXT-Datei.

### Startphase ab V3.19

Die zusätzliche Datei `_Start.csv` protokolliert die Wartezeit ab Grün einschließlich der automatischen Startvorschau. Bei Abbruch vor dieser Phase enthält sie nur die Spaltennamen. TXT und Zwischenablage nennen die Häufigkeit der einzelnen Zustände in Proben. Die Anzahl ist keine Zeitangabe.

| Spalte | Bedeutung |
|---|---|
| ms | Zeit seit Abschluss der MPU-Prüfung |
| TOF_mm | Frische Schrägstrecke, leer bei fehlendem oder ungültigem Messwert |
| TOF_ObjektX_mm | Horizontale Entfernung ab Sensorlot, leer ohne Objekt vor dem Boden |
| Pitch_Grad, GyroZ_Grad_s | Gefilterter Pitch und Drehrate bei der TOF-Abfrage |
| Stabil | Anzahl aufeinanderfolgender gültiger Proben, maximal drei |
| Status | Freigabebedingung oder Sperrgrund für das zurückliegende Intervall |

Die erste TOF-Abfrage quittiert ein eventuell noch vom Kippen stammendes Ergebnis. Danach wird der Abstand auch bei unruhiger Lage etwa alle 49 ms geprüft. Das TFT zeigt alle 490 ms X für den horizontalen Objektabstand oder R für die reine Schrägstrecke in mm. Drei Striche bedeuten, dass kein verwendbarer Wert vorliegt. Es gibt eine zusätzliche Ausgabe beim Beginn des Countdowns. Die synchronen TFT-Aufrufe unterbrechen die Abtastung vor der Fahrt. Maßgeblich sind die tatsächlichen Zeitstempel.

„Pitch gross“ (ab V3.22 über ±0,5°, vorher ±2,86°) und „Gyro unruhig“ (ab V3.22 über ±1,5°/s, vorher ±4°/s) können auch kurze Ausschläge zwischen den TOF-Abfragen melden. „Boden“ bedeutet, dass der Strahl laut Modell kein näher gelegenes Objekt trifft. „Zu nah“ und „Zu weit“ beziehen sich auf die ungerundete horizontale Entfernung. „Rohgrenze“ sperrt den Start auch bei passender Projektion, wenn die Schrägstrecke die Fahrgrenzen verletzt. Beispiel bei 0° Pitch und 121 mm Schrägstrecke ergeben sich horizontal 114,4 mm. Die 120-mm-Grenze verhindert den Start.

### MPU-Daten auswerten

Die CSV unterscheidet Ruhe, Neigen und Rückkehr. Zeiten stehen in Millisekunden. In der Ruhephase ermittelt die Firmware zunächst den Gyro-Nullpunkt. Felder ohne gültigen Bezug bleiben leer. Die Winkel sind in Grad angegeben.

| Spalte | Bedeutung |
|---|---|
| `ms`, `dt_ms` | Zeit seit der ersten Probe und tatsächliches Intervall zur vorherigen Probe |
| `Acc_Grad` | Winkel aus AY und −AX vor der Montagekorrektur |
| `GyroZ_Grad_s`, `Bias_Grad_s` | Drehrate um Z und der für diese Phase verwendete Nullpunkt in Grad/s |
| `Start_Grad` | Mittlerer Beschleunigungswinkel der letzten Ruhelage |
| `AccDelta_Grad`, `GyroInt_Grad` | Winkeländerung relativ zur letzten Ruhelage aus Beschleunigung bzw. integrierter, nullpunktkorrigierter Drehrate |
| `GyroAbsolut_Grad` | Startwinkel plus integrierte Winkeländerung zum Vergleich mit `Acc_Grad` |

### Automatischer Start

1. Fahrzeug sichern und ein festes Ziel in etwa 95 mm horizontaler Entfernung aufstellen. Nach Auswahl des Lernmodus startet die Fahrt automatisch, sobald alle Bedingungen erfüllt sind. B1 bricht ab.
2. Bei Blau eine Sekunde ruhig und aufrecht halten. Bei Gelb nach vorne kippen. Ab 5° fordert Cyan zur direkten Rückkehr auf. In der Ausgangslage mindestens 280 ms ruhig halten.
3. Der Test vergleicht den Winkel aus AY und −AX mit dem Gyrointegral. Beide beziehen sich bis zum Ende auf die anfängliche Ruhelage. Die Korrelation muss mindestens 0,80 erreichen. Vorzeichen und Winkel müssen auf beiden Wegen zusammenpassen, zulässig sind bis zu 45 % Abweichung. Pro Bewegung stehen 12 s zur Verfügung.
4. Bei Grün aufrecht halten. Für die Freigabe müssen drei aufeinanderfolgende Messungen horizontal zwischen 90 und 100 mm (bis V3.20 zwischen 65 und 115 mm) liegen. Zusätzlich gelten die Rohwertgrenzen von 60 bis 120 mm und der Blindbereich des Sensors. Nach jeder TFT-Ausgabe werden drei neue gültige Proben verlangt. Frühestens zwei Sekunden nach Beginn der Vorschau startet der Motorlauf ohne Tastendruck. Bei verlorener Startlage oder verlorenem Ziel während der Vorschau wird abgebrochen. Das Startfenster ab Grün beträgt einschließlich Vorschau 30 s.
5. Am Ergebnisbildschirm sendet B1 das Protokoll erneut. Der Drehknopf bestätigt das Ergebnis und führt ins Menü.

### Historischer Ablauf in V3.20

Nur der Pitchregler des Lernmodus wird angepasst. Drei Blöcke mit je 350 Takten vergleichen den bisherigen KP (anfänglich 0,50) mit dem jeweils anderen Wert aus 0,45 und 0,50. Jeder Block fährt 0, −0,5, 0, +0,5 und 0 Grad für je 490 ms. Die ersten 490 ms dienen dem Einschwingen. Die Bewertung mittelt den quadratischen Winkelfehler plus das Quadrat der nullpunktkorrigierten Gyro-Drehung im jeweiligen gemessenen Abtastintervall. Kleinere Werte sind besser.

Bei mehr als 5 % Verbesserung wiederholt der dritte Block den Kandidaten, sonst den bisherigen Wert. Nur bei erneut mehr als 5 % Verbesserung wird der neue KP nach Motorstopp in einem eigenen Flash-Datensatz gespeichert. Bei fehlendem Speicherplatz oder Schreibfehler bleibt er nur im RAM. DistCtrl behält seine eigenen Parameter. Die Geschwindigkeitsintegration wird weiterhin nur protokolliert.

Die Fahrt dauert regulär 7,35 s und endet spätestens nach 8 s im laufenden Task. Bei mehr als 0,14 rad Neigung, außerhalb von 60 bis 120 mm oder nach zwei fehlenden TOF-Messungen in Folge wird abgebrochen. Der I-Anteil ist null, KD beträgt 0,003 s.

### Geometrie und Fahrdaten (V3.20 mit 59, V3.21 mit 68 Spalten)

Ab V3.18 enthalten die Fahrdaten zusätzlich `Lernblock` (1 bis 3) und `Pitch_KP`. Die TXT-Zusammenfassung enthält die Startentfernung, die KP-Werte der drei Blöcke, die Bewertung abgeschlossener Blöcke und den Speicherstatus.

V3.17 verwendet die Seitenansicht der Zeichnung Rev. 1.1. Die MPU sitzt 65 mm und der TOF 60 mm über der Radachse, aufrecht also 120 und 115 mm über dem Boden. Der Schwerpunkt liegt 80 mm über der Achse. Bei den widersprüchlichen MPU-Angaben gilt die Maßlinie der Seitenansicht. Der Raddurchmesser von 110 mm aus der Tabelle stimmt mit der Achshöhe von 55 mm überein. Die Diagnosewerte werden nach dem Motorstopp berechnet und beeinflussen weder die Motorbefehle noch die TOF-Abschaltgrenzen.

| Spalte | Bedeutung |
|---|---|
| Alpha_rad_s2 | Winkelbeschleunigung aus der Differenz der Gyro-Z-Werte der nachfolgenden und vorherigen Probe, geteilt durch deren Zeitabstand |
| AYtan_g | Geschätzter tangentialer Anteil auf Sensorachse Y in g, berechnet als −0,065 × Alpha / 9,80665 |
| PitchK_Grad | Beschleunigungswinkel nach Abzug von AYtan_g von AY, mit demselben Montageoffset wie PitchAcc_Grad |
| TOF_Boden_mm | Theoretischer Abstand zum ebenen Boden entlang der Strahlmitte bei gefiltertem Pitch. Leer, wenn der Strahl den Boden nicht trifft. |
| TOF_ObjektX_mm | Horizontale Entfernung vom Lot des Sensors bis zum Messpunkt am Objekt |
| TOF_AchseX_mm | Horizontale Entfernung von der Radachse bis zum gleichen Messpunkt |

Die drei Werte aus der zentrierten Differenz bleiben in der ersten und letzten Zeile leer. PitchK_Grad berücksichtigt keine translatorische Beschleunigung der Radachse.

Positiver Pitch φ neigt den Sensor nach vorn. Die Schrägstrecke TOF_mm bleibt für die Überwachung unverändert. Nur wenn eine frische Messung kürzer als der ungerundete theoretische Bodenabstand ist, erscheinen beide Objektwerte. Die Projektion setzt einen ebenen Boden voraus. Bei schrägen oder überstehenden Objekten kann der Messpunkt vom Fußpunkt abweichen.

- Bodenstrecke in mm = (55 + 60 cos φ − 80 sin φ) / sin(19° + φ)
- ObjektX = TOF_mm × cos(19° + φ)
- AchseX = ObjektX + 80 cos φ + 60 sin φ

Bei 0° Pitch liegt der Boden entlang des Strahls 353,2 mm entfernt, horizontal 334,0 mm ab Sensorlot. Bei +10° sinkt die Bodenstrecke auf 206,7 mm. Ältere Messungen aus V3.16 verwenden noch 35 mm TOF-Höhe über der Radachse.

Die Kurzdiagnose enthält den Pearson-Korrelationskoeffizienten zwischen AY und Alpha sowie die stärkste Gyro-Z-Frequenz je Band von 1 bis unter 5 Hz und von 5 bis 60 Hz. Das Skript überspringt das erste Startintervall und benötigt danach mindestens 286 gleichmäßig abgetastete Werte im 7-ms-Takt. Ein Maximum allein belegt keine Resonanz.

V3.14 ergänzt die 36 bisherigen Spalten um zwölf Einzelradwerte. Alle 7 ms kommt abwechselnd ein Rad an die Reihe. Die Felder des anderen Rads bleiben leer. Die erste Probe je Rad enthält nur Position und Ziel. Das Skript verarbeitet auch ältere Protokolle mit ihrer bisherigen Spaltenzahl.

| Spalten je Rad | Bedeutung |
|---|---|
| Pos_L, Pos_R | Gelesener Treiberzähler vor dem neuen Befehl in Mikroschritten |
| Ziel_L, Ziel_R | Anschließend bestätigtes Positionsziel in Mikroschritten |
| dt_L_ms, dt_R_ms | Abstand der beiden letzten Taskstarts für dasselbe Rad, normalerweise 14 ms |
| Delta14_L, Delta14_R | Positionsänderung in Mikroschritten mit Korrektur des 16-Bit-Überlaufs |
| V14_L_mm_s, V14_R_mm_s | Geschwindigkeit aus Positionsänderung und Zeitintervall mit der übertragenen Radgeometrie. Alte V3.14-Mitschnitte behalten die ursprünglichen 375 mm Umfang bei 3.200 Mikroschritten pro Umdrehung. |
| Rest14_L, Rest14_R | Voriges Ziel desselben Rads minus aktueller Zähler in Mikroschritten |

Die Kurzdiagnose „Einzelrad L/R“ zeigt Probenzahl, längstes Intervall, Summe der absoluten Positionsänderungen und größten absoluten Restfehler. Die gemeinsame Radmessung im 49-ms-Takt bleibt zum Vergleich erhalten.

Ein voller Lauf hat 715 Zeilen (V3.20 mit 1.050 Zeilen). Die Ausgabe erfolgt nach dem Stopp
und dauert einige Sekunden. Die Messdaten bleiben bis zur Bestätigung
im RAM. B1 am Ergebnisbildschirm sendet sie erneut.

| Spalten | Bedeutung |
|---|---|
| ms, dt_ms | Zeit seit Start und Abstand zum vorigen Pitch-Takt in ms. Erster Wert von dt_ms ist 0. |
| AX_raw, AY_raw, AZ_raw | Rohwerte der MPU in Sensorachsen |
| GyroPitch_Grad_s | Gyro Z in Grad/s vor der Umrechnung in rad/s |
| PitchAcc_Grad, Pitch_Grad | Winkel aus atan2(AY,-AX) mit Nullpunktkorrektur vor Softwarefilter und gefilterter Pitch |
| driveRequest_Grad, PitchSoll_Grad | Profilvorgabe und tatsächlicher Sollwinkel nach Rampe |
| Befehle_L, Befehle_R | 1 beim jeweils angesteuerten Rad, sonst 0. Pro Rad normalerweise alle 14 ms. |
| PID_L/R, P_L/R, I_L/R, D_L/R | Stellwert und Anteile des einzelnen Befehls in Mikroschritten vor Rundung. Das inaktive Rad hat null. |
| Int_L/R | Voller rechnerischer Integrationsweg in Mikroschritten. In V3.21 wirken 25 % auf den Motorbefehl, in V3.22 sind es 0 %. |
| Rad_dt_ms | Intervall der gemeinsamen Radmessung, etwa 49 ms. Leer ohne Abfrage, 0 beim ersten Positionswert. |
| IstDelta_L/R, VL_mm_s, VR_mm_s, tiltSpeed_mm_s | Zählerdifferenz in Mikroschritten, Radgeschwindigkeiten und Kippanteil nur bei zwei verwertbaren Positionswerten |
| Rest_L/R | Letztes Positionsziel minus Treiberzähler in Mikroschritten bei der Radmessung. Keine mechanischen Encoder. |
| TOF_mm | Nur bei frischer Messung. Leere Zwischenzeilen sind bei einem Pitch-Takt von 7 ms normal. |
| Soll_mm, VSoll_mm_s | Abstandssollwert leer. Ab V3.21 gilt das Geschwindigkeitsprofil. |

## Messgrößen und frühere Versionen

Die Zeit in ms läuft ab Motorfreigabe über alle Versuche. Der Sollabstand gilt für den jeweiligen Messzeitpunkt. Pitch und PitchSoll sind in Grad angegeben. VL und VR ergeben sich aus den Positionszählern der Motortreiber. Schlupf und Schrittverluste sind damit allein nicht messbar.

In V3.7 bis V3.10 erfasst der Lernmodus nach der ersten Zielerkennung die Räder alle 49 ms, auch bei einer einzelnen TOF-Lücke. In dieser Zeile bleibt TOF_mm leer und die Sollgeschwindigkeit wird gehalten. Zwei aufeinanderfolgende Lücken beenden die Lernfahrt. Die Bewertung am Ende jeder Phase verwendet die letzten fünf frischen Abstände. Der zusätzliche Pitch-Bias bleibt während der Lernfahrt bei null. Im normalen DistCtrl ist der Abgleich aktiv.

| Neue CSV-Spalte | Bedeutung |
|---|---|
| dt_ms | Zeit seit dem vorigen Radtakt. Beim ersten Messwert steht hier 0. |
| driveSpeed_mm_s | Geschätzte Fahrgeschwindigkeit vor dem zusätzlichen Tiefpass |
| tiltSpeed_mm_s | Geschwindigkeitsanteil aus der Änderung des Pitch |
| driveRequest_Grad | Angeforderte Neigung vor Begrenzung und Rampe zum PitchSoll |

Im normalen DistCtrl hat der Tiefpass für die Geschwindigkeitsrückmeldung 100 ms Zeitkonstante. Das Skript erkennt auch V3.6 und behält für diese Daten das bisherige CSV-Format mit zehn Spalten bei. Dort erscheinen fehlende TOF-Messungen als Zeitlücken.

Bei V3.6 und V3.7 beschreibt die Kurzdiagnose den letzten Versuch. Weg und Maxima beziehen sich auf die Messstrecke von 115 auf 65 mm, die Mittelwerte auf deren letzte bis zu 20 Messungen. B steht für Bias, V für die geschätzte Geschwindigkeit, G für gleich- und gegensinnige Neigung, Lim für die Anzahl der Messungen am Bias-Limit, dV für Modellgeschwindigkeit minus Radmittel und K für den Kippanteil. Winkel in der Kurzdiagnose sind wie auf dem Display in Zehntelgrad angegeben.

Die Firmware puffert die Zeitreihe im RAM. Nach einem Reset ist sie verloren. Die gespeicherten Reglerparameter bleiben im Flash. Die Übertragung erfolgt über USART2 TX auf PA2 mit 115200 Baud, 8N1. Das virtuelle Laufwerk NODE_F401RE wird dafür nicht benutzt.
