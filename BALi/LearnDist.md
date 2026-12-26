# Messdaten aus M_LearnDistCtrl ab V3.6

1. Firmware auf das NUCLEO-F401RE laden. Das ST-LINK-USB-Kabel mit dem PC verbinden und den COM-Port in anderen Terminalprogrammen schließen.
2. `LearnDist.cmd` doppelt anklicken. Das Fenster zeigt den erkannten ST-LINK-Port an. Bei mehreren Boards im Ordner BALi beispielsweise `.\LearnDist.cmd -Port COM11` starten.
3. Das Fahrzeug sichern, ein festes Ziel ausrichten und M_LearnDistCtrl starten. Während der Fahrt bricht B1 die Messung ab. Das Fahrzeug sendet auch bei Abbruch die bis dahin erfassten Werte.
4. Nach dem Motorstopp die Übertragung abwarten. Die Meldung im PC-Fenster bestätigt das Speichern. Mit **Strg+V** die Kurzdiagnose in den Chat einfügen. Für die komplette Zeitreihe zusätzlich die CSV-Datei anhängen.
5. Bei einer Unterbrechung von zehn Sekunden zeigt das Skript den letzten Abschnitt und die empfangene Zeilenzahl an. Das Fenster offen lassen und am Ergebnisbildschirm **B1** drücken. Der neue Empfang ersetzt den unvollständigen Block. Mit Strg+C lässt sich das Warten beenden.
6. Nach erfolgreichem Speichern das Skript für eine weitere Kopie neu starten und am Ergebnisbildschirm **B1** drücken. Der Drehknopf führt zurück ins Menü.

Die Daten liegen unter `BALi\Messdaten\LearnDist_Datum_Uhrzeit_Millisekunden`. Die TXT-Datei enthält Diagnose und Parametersätze, die CSV-Datei enthält die Zeitreihe mit Semikolon und Dezimalkomma. Die Versuchsnummer verbindet beide Dateien. Die automatische Zwischenablage lässt sich mit `-NoClipboard` abschalten.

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
