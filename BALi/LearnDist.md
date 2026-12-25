# Messdaten aus M_LearnDistCtrl ab V3.6

1. Firmware auf das NUCLEO-F401RE laden. Das ST-LINK-USB-Kabel mit dem PC verbinden und den COM-Port in anderen Terminalprogrammen schließen.
2. `LearnDist.cmd` doppelt anklicken. Das Fenster zeigt den erkannten ST-LINK-Port an. Bei mehreren Boards im Ordner BALi beispielsweise `.\LearnDist.cmd -Port COM12` starten.
3. Das Fahrzeug sichern, ein festes Ziel ausrichten und M_LearnDistCtrl starten. Während der Fahrt bricht B1 die Messung ab. Das Fahrzeug sendet auch bei Abbruch die bis dahin erfassten Werte.
4. Nach dem Motorstopp die Übertragung abwarten. Die Meldung im PC-Fenster bestätigt das Speichern. Mit **Strg+V** die Kurzdiagnose in den Chat einfügen. Für die komplette Zeitreihe zusätzlich die CSV-Datei anhängen.
5. Das Skript empfängt jeweils eine Messreihe. Für eine Kopie das Skript neu starten und am Ergebnisbildschirm **B1** drücken. Der Drehknopf führt zurück ins Menü.

Die Daten liegen unter `BALi\Messdaten\LearnDist_Datum_Uhrzeit_Millisekunden`. Die TXT-Datei enthält Diagnose und Parametersätze, die CSV-Datei enthält die Zeitreihe mit Semikolon und Dezimalkomma. Die Versuchsnummer verbindet beide Dateien. Die automatische Zwischenablage lässt sich mit `-NoClipboard` abschalten.

## MPU-Vorprüfung und Diagnosefahrt V3.14

Vor der ersten Probe zeichnet die Firmware alle Bedienhinweise als feste Legende. Während der MPU-Prüfung zeigt die LED die aktuelle Phase an. Die Textzeilen bleiben stehen. Erst nach der Prüfung erscheint die Startmeldung.

| LED | Bedeutung |
|---|---|
| Blau | Fahrzeug aufrecht ruhig halten |
| Gelb | Langsam um etwa 7° neigen und halten |
| Hellblau (Cyan) | Zurück in die Ausgangslage und ruhig halten |
| Grün | Gyro-Prüfung bestanden. Fahrzeug vor dem Start aufrecht halten und Ziel ausrichten. |
| Rot | Fehler oder Abbruch. Ursache auf dem TFT und in der TXT-Datei prüfen. |

### TFT-Laufzeiten

Ab V3.13 schreibt das Skript bei jedem Export zusätzlich eine `_TFT.csv` mit Nummer, Ausgabe und Dauer in Millisekunden. Die TXT-Datei enthält dieselben Einzelwerte. Die Kurzdiagnose enthält Anzahl, Summe und Maximum. Die Messung umfasst die synchronen TFT-Aufrufe des Lernmodus vom ersten Bedienhinweis bis zur Ergebnisanzeige. Menüaufbau und USB-Übertragung zählen nicht dazu. Die Auflösung beträgt 1 ms. B1 sendet die ursprünglich gemessenen Zeiten erneut.

Die Aufnahme beginnt mit der ersten MPU-Probe und endet mit der erfolgreichen Rückkehr in die Ausgangslage oder beim Abbruch. Die Wartezeit bis zur Bestätigung am Drehknopf gehört nicht zur Aufnahme.

| Ergebnis | Gespeicherte Dateien |
|---|---|
| Keine Fahrdaten | TXT mit Fehlergrund und CSV mit der MPU-Vorprüfung |
| Fahrt mit Messwerten | TXT, CSV mit der Fahrt und zusätzliche `_MPU.csv` mit der Vorprüfung |

Die Angabe „Messwerte“ in der TXT-Datei zählt nur Fahrdaten. „MPU-Test“ nennt die Anzahl der Proben vor der Freigabe. Bei einem I²C-Fehler vor der ersten gültigen Probe gibt es nur die Kopfzeile und den Fehlergrund in der TXT-Datei.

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

In jeder der drei Lagen mindestens eine Sekunde ruhig halten und den LED-Wechsel abwarten. Die Firmware mittelt Winkel und Drehrate über die Ruhezeit. Bei erkannter Bewegung beginnt das Zeitfenster neu. Der Gyro-Nullpunkt gilt für die folgende Vergleichsbewegung. Die TXT-Zeile „Vergleich“ enthält beide Entscheidungswerte in Hundertstelgrad.

Es passen 4.000 MPU-Proben ins RAM, bei 7 ms etwa 28 s. Bei vollem Puffer stoppt die Prüfung und überträgt die vorhandenen Daten. B1 kann die Prüfung vorzeitig beenden. Am Ergebnisbildschirm sendet B1 die gleichen Daten erneut.

Nur der Lernmodus verwendet die direkte Gyro-Dämpfung. Die automatische
Optimierung und der Flash-Schreibzugriff bleiben pausiert. Das normale
DistCtrl verwendet weiter seine eigenen Parameter.

### Vor der Motorfreigabe

1. Fahrzeug sichern und mit einem festen Ziel in etwa 90 mm Entfernung
   aufrecht ruhig halten. Die Motoren erhalten noch keine Fahrbefehle.
2. Bei **Gelb** das Fahrzeug von Hand langsam um die Radachse
   nach vorne oder hinten kippen und kurz ruhig halten. Mindestens 5 Grad
   sind erforderlich. Auf Hellblau warten.
3. Bei **Hellblau** in die Ausgangslage zurückkehren und halten.
   Je Bewegung stehen 12 s zur Verfügung. Die Firmware vergleicht die
   integrierte Gyro-Z-Drehung mit der Winkeländerung aus AY und -AX.
   Beide Richtungen müssen das gleiche Vorzeichen wie die jeweilige
   Referenz und eine Abweichung von höchstens 45 Prozent haben.
4. Bei einem Fehler bleibt der Start gesperrt. TFT und TXT unterscheiden
   Vorzeichen, fehlende Drehung, Winkelabweichung über 45 %, Neigung über
   30°, Messpause über 60 ms, Zeitüberschreitung und Sensorfehler.
   Den Test nach der Rückkehr ins Menü wiederholen. Keine automatische Vorzeichenumkehr.
   Der Test prüft die Sensoren und die rechnerische Stellrichtung.
   Die mechanische Drehrichtung der Motoren kann er nicht nachweisen.
5. Bei **Grün** das Fahrzeug aufrecht halten und das Ziel auf 65 bis 115 mm ausrichten.
   Nach der Startmeldung drei stabile TOF-Messungen abwarten und den Drehknopf drücken.
   Ein vorzeitiger Tastendruck startet die Fahrt nicht. B1 bricht die Fahrt ab.

### Ablauf und Regler

Die Vorgaben 0, -0,5, 0, +0,5 und 0 Grad gelten jeweils 210 Takte
(1.470 ms). Die Rampe begrenzt den Winkelwechsel. Die Diagnose dauert
regulär 7,35 s und endet spätestens nach 8 s im laufenden Task.
Bei mehr als 0,14 rad Neigung, außerhalb von 60 bis 120 mm oder nach
zwei fehlenden TOF-Messungen in Folge wird abgebrochen.

Die Stellgröße in Mikroschritten ist
`510 * (0,75 * (Pitch - Sollpitch) + 0,003 * GyroZ)`.
Beide Winkel stehen in rad, GyroZ in rad/s. Die D-Komponente reagiert
direkt auf die Drehung. Der I-Anteil ist null. Der Integrationsweg
aus der Geschwindigkeit wird nur protokolliert.

### CSV mit 48 Spalten

V3.14 ergänzt die 36 bisherigen Spalten um zwölf Einzelradwerte. Alle 7 ms kommt abwechselnd ein Rad an die Reihe. Die Felder des anderen Rads bleiben leer. Die erste Probe je Rad enthält nur Position und Ziel. Das Skript verarbeitet auch ältere Protokolle mit ihrer bisherigen Spaltenzahl.

| Spalten je Rad | Bedeutung |
|---|---|
| Pos_L, Pos_R | Gelesener Treiberzähler vor dem neuen Befehl in Mikroschritten |
| Ziel_L, Ziel_R | Anschließend bestätigtes Positionsziel in Mikroschritten |
| dt_L_ms, dt_R_ms | Abstand der beiden letzten Taskstarts für dasselbe Rad, normalerweise 14 ms |
| Delta14_L, Delta14_R | Positionsänderung in Mikroschritten mit Korrektur des 16-Bit-Überlaufs |
| V14_L_mm_s, V14_R_mm_s | Geschwindigkeit aus Positionsänderung und Zeitintervall bei 375 mm Umfang und 3.200 Mikroschritten pro Umdrehung |
| Rest14_L, Rest14_R | Voriges Ziel desselben Rads minus aktueller Zähler in Mikroschritten |

Die Kurzdiagnose „Einzelrad L/R“ zeigt Probenzahl, längstes Intervall, Summe der absoluten Positionsänderungen und größten absoluten Restfehler. Die gemeinsame Radmessung im 49-ms-Takt bleibt zum Vergleich erhalten.

Ein voller Lauf hat 1.050 Zeilen. Die Ausgabe erfolgt nach dem Stopp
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
| Int_L/R | Rechnerischer Integrationsweg ohne Wirkung auf den Motorbefehl |
| Rad_dt_ms | Intervall der gemeinsamen Radmessung, etwa 49 ms. Leer ohne Abfrage, 0 beim ersten Positionswert. |
| IstDelta_L/R, VL_mm_s, VR_mm_s, tiltSpeed_mm_s | Zählerdifferenz in Mikroschritten, Radgeschwindigkeiten und Kippanteil nur bei zwei verwertbaren Positionswerten |
| Rest_L/R | Letztes Positionsziel minus Treiberzähler in Mikroschritten bei der Radmessung. Keine mechanischen Encoder. |
| TOF_mm | Nur bei frischer Messung. Leere Zwischenzeilen sind bei einem Pitch-Takt von 7 ms normal. |
| Soll_mm, VSoll_mm_s | Leer, da kein Abstands- oder Geschwindigkeitssollwert aktiv ist |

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
