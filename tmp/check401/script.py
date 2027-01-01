from reportlab.pdfgen import canvas
from reportlab.lib.colors import HexColor
from reportlab.pdfbase import pdfmetrics as fm
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.lib.utils import simpleSplit
from pathlib import Path
import math,csv
for f,n in [('A','arial'),('B','arialbd')]:fm.registerFont(TTFont(f,'C:/Windows/Fonts/'+n+'.ttf'))
C=canvas.Canvas('tmp/check401/pages.pdf',pagesize=(595,842))
C.setTitle('BALi V4.01 | Reifenhysterese und translatorische Bewegung')
navy='#16324A';gray='#455C70';teal='#00756D';red='#B64922';light='#EAF4F3';pale='#F0F4F7'
def rect(x,y,w,h,c):
 C.setFillColor(HexColor(c));C.rect(x,842-y-h,w,h,stroke=0,fill=1)
def line(x,y,a,b,c=gray,w=1):
 C.setStrokeColor(HexColor(c));C.setLineWidth(w);C.line(x,842-y,a,842-b)
def txt(x,y,s,size=11,f='A',col=navy):
 C.setFont(f,size);C.setFillColor(HexColor(col));C.drawString(x,842-y,s)
 if x+fm.stringWidth(s,f,size)>571:print('over',s)
def par(y,s,x=42,w=511,sz=11.2):
 for t in simpleSplit(s,'A',sz,w): txt(x,y,t,sz);y+=sz*1.41
 return y
def title(i,section,heading,lead):
 rect(0,0,595,8,teal);txt(42,40,'BALi   /   REGELUNGSTECHNIK                                    MECHATRONIK    •    4. SEMESTER',10,'B',teal)
 txt(42,78,section.upper(),10,'B',red);txt(42,113,heading,23,'B')
 par(143,lead)
 line(42,790,553,790,teal);txt(42,811,'Versuchsskript    /    STM32F401RE    /    BALi V4.01',9,'B',gray);txt(503,811,'%02d   /   06'%i,10,'B',teal)
def sub(y,s):txt(42,y,s,15,'B',teal)
def box(y,s,t,h=77):
 rect(42,y,511,h,light);rect(42,y,4,h,teal);txt(56,y+22,s,12,'B',teal);par(y+43,t,56,480,10.6)
def table(y,cols,rows,step=26):
 for i,row in enumerate(rows):
  rect(42,y,511,step,navy if not i else pale if i%2 else '#FAFBFC')
  for x,t in zip(cols,row):txt(x,y+step*.67,t,10,'B' if not i else 'A','#ffffff' if not i else navy)
  y+=step
def end():C.showPage()
rows=[['A', '0,00', '-0,021', '-0,030', '0,010', '152,18', '1,28'], ['A', '2,50', '2,450', '2,220', '0,230', '152,76', '1,61'], ['A', '5,00', '4,986', '4,470', '0,516', '153,75', '1,99'], ['A', '7,50', '7,548', '6,270', '1,278', '154,10', '1,5'], ['B', '0,00', '-0,037', '-0,100', '0,064', '153,16', '2,02'], ['B', '2,50', '2,514', '2,380', '0,134', '154,00', '1,53'], ['B', '5,00', '5,076', '4,630', '0,446', '154,11', '1,57'], ['B', '7,50', '7,565', '6,200', '1,365', '155,05', '1,43']]
def eq(y,*rows):
 rect(42,y,511,21+22*len(rows),pale)
 for i,r in enumerate(rows):txt(55,y+23+i*22,r,12,'B')
title(1,'01    Versuchsaufbau','Welchen Winkel misst der Balancer?', 'Bei feststehenden Rädern dreht der Motor das Chassis um die Radachse. Der Sensor misst die Neigung seiner Achsen. Die Richtung vom Boden zum Sensor beschreibt eine andere Größe.')
C.drawImage('tmp/check401/drawing.png',40,842-545,516,364,preserveAspectRatio=True)
txt(42,562,'Abb. A    T. Flaemig, Balancer 2026, Seitenansicht Rev. 1.6. Originalzeichnung im Anhang.',9,'A',gray)
sub(601,'Bezugspunkte der Zeichnung')
par(625,'A bezeichnet die Radachse, P die Mitte des Reifenaufstands direkt darunter, M den Sensor und S den Schwerpunkt (CoG). Die Vorwärtsrichtung zeigt nach rechts. Positiver Pitch dreht die Oberkante nach vorn. Die Drehachse bleibt bei dieser Kalibrierung ortsfest.')
box(694,'Achtung bei der Übernahme der Maße','MPU_Y und TOF_Y der Zeichnung entsprechen MPU_ARM_MM und TOF_ARM_MM im Code. Die Namen MPU_Y_MM und TOF_Y_MM enthalten dort zusätzlich die belastete Achshöhe.')
end()
title(2,'02    Kinematik','Drei Winkel am selben Chassis','Eine Drehung verändert die Orientierung aller starr montierten Bauteile gleich. Die Bahn eines Punktes hängt hingegen von seinem Abstand zur Achse ab. Im Folgenden sind Winkel in den trigonometrischen Funktionen im Bogenmaß angegeben.')
sub(208,'Motorposition relativ zur Startlage')
eq(223,'n_m = Mittelwert(curMotL, curMotR)','φ_IC = φ_ref − n_m · Δφ_Schritt','Δφ_Schritt = Φ_Umlauf / STEPS_PER_REV')
par(335,'Φ_Umlauf ist der Vollwinkel. φ_ref ist benchTest.origin nach dem Einschwingen unter Haltestrom. Die Software richtet die Vorzeichen der beiden Motoren gleich aus. Das Minuszeichen folgt aus der Gegenbewegung des Chassis bei festgesetzten Rädern. Der IC zählt Schritte und misst die Chassislage nicht direkt.')
sub(430,'Vom Aufstandspunkt zum Sensor und zum Schwerpunkt')
eq(446,'h_A = WHEEL_RADIUS_MM − vehicle->deflection','x_M = MPU_ARM_MM · sin(φ)       y_M = h_A + MPU_ARM_MM · cos(φ)','β_M = atan2(x_M, y_M)','x_S = CENTER_ABOVE_AXLE_MM · sin(φ)','y_S = h_A + CENTER_ABOVE_AXLE_MM · cos(φ)','β_S = atan2(x_S, y_S)')
par(630,'φ ist der Chassis-Pitch. β_M beschreibt die Richtung P–M und β_S die Richtung P–S relativ zur Vertikalen. Die Formeln setzen voraus, dass M und S in der aufrechten Lage über der Achse liegen. Ein horizontaler Montageversatz würde zusätzliche Terme erfordern.')
box(697,'Kontrollfrage','Darf man den MPU-Pitch mit einem Verhältnis von Montagehöhen skalieren? Nein. Damit würde man eine andere geometrische Größe berechnen und den Winkelvergleich verfälschen.')
end()
title(3,'03    Signalverarbeitung','Warum Beschleunigung wie Neigung wirkt','Eine Drehung um A erzeugt am Sensor eine tangentiale Beschleunigung. Kurzzeitig kann deshalb ein anderer Beschleunigungswinkel entstehen, obwohl der Sensor fest mit dem Chassis verbunden ist.')
sub(201,'Drehrate, Integration und Ableitung')
eq(217,'ω = gyro_Z − gyroOffset','φ_G = φ_G,alt + ω · Δt','α = α_alt + (ω − ω_alt − α_alt · Δt) / (τ_α + Δt)','a_t = MPU_ARM_MM · α_rad')
par(350,'gyro_Z ist der Z-Kanal der MPU. φ_G entspricht learnGyroAngle und startet mit dem fusionierten Pitch bei Motorfreigabe. Δt ist die gemessene MPU-Abtastzeit. τ_α entspricht TOF_ALPHA_TAU_S. Für a_t wird die Winkelbeschleunigung aus Grad pro Quadratsekunde ins Bogenmaß umgerechnet. Bei einer Zeitlücke wird die Ableitung neu gestartet.')
sub(450,'Kompensation im Sensorkoordinatensystem')
eq(467,'φ_Acc = atan2(a_L, a_U) − δ','k = F_Acc(a_t) / g','φ_K = atan2(a_L + k · cos(δ), a_U − k · sin(δ)) − δ')
par(579,'a_L und a_U sind die gefilterten MPU-Kanäle Y und −X in g. δ steht für pitchZero, g für TOF_GRAVITY_MM_S2. F_Acc nutzt den vorhandenen Filterkoeffizienten swLowPassFilt. Das Vorzeichen setzt voraus, dass eine positive Tangentialbeschleunigung die angezeigte Vorneigung verkleinert. Diese Annahme wird am Prüfstand überprüft.')
box(690,'Wie sich das Vorzeichen prüfen lässt','Vergleichen Sie die Effektivwerte der Differenzen von φ_Acc und φ_K zu φ_G in beiden Bewegungsrichtungen. Gyrodrift, Achsbewegung und Zentripetalbeschleunigung bleiben mögliche Fehlerquellen. φ_K ist nur eine Diagnose.',88)
end()
title(4,'04    Geometrie und Kontakt','Was der TOF-Abstand aussagt','Die Radachse und das senkrechte Ziel bleiben ortsfest. Trotzdem ändert sich die schräge Strahllänge beim Kippen. Erst die horizontale Projektion mit dem gedrehten Sensorversatz liefert den Abstand ab Achse.')
sub(200,'Strahl und Objekt')
eq(216,'γ = φ − TOF_MOUNT_DEG','h_T = h_A + TOF_ARM_MM · cos(φ) − TOF_X_MM · sin(φ)','s_Boden = h_T / sin(γ)','d_A = TOF_X_MM · cos(φ) + TOF_ARM_MM · sin(φ) + s · cos(γ)')
par(351,'γ ist der nach unten positive Strahlwinkel nach Umrechnung des Montagewinkels. s ist die gemessene Strahllänge. Bei abwärts gerichtetem Strahl akzeptiert LearnTof nur gültige Messungen vor dem rechnerischen Bodenschnitt. d_A entspricht axisMm. Ein Restfehler gegenüber der Nulllage kann auch durch Zielneigung oder Strahlaufweitung entstehen.')
sub(454,'Wie weit reicht die Aufstandsfläche?')
eq(470,'b = halbe Aufstandslänge aus vehicle->patch','Reserve = b − |x_S|','φ_Rand = arcsin(b / CENTER_ABOVE_AXLE_MM)')
par(582,'Die Reserve ist positiv, solange die Projektion des Schwerpunkts innerhalb der angenommenen Kontaktfläche liegt. Der reale Druckmittelpunkt kann sich verschieben. Reifenverformung, Motormoment und Beschleunigung bestimmen mit, ob das Rad tatsächlich anrollt.')
box(679,'Geometrie ist keine Abschaltbedingung','Mit den Projektmaßen beträgt der rechnerische Randwinkel rund 10,81°. Das ist weder eine experimentell bestätigte Umfallgrenze noch eine Freigabe zur Fahrt. Die Schutzfunktionen verwenden weiterhin den tatsächlichen MPU-Pitch.',93)
end()
title(5,'05    Messauswertung   /   TMC222','Was die beiden Läufe zeigen','Messungen vom 01.01.2027 mit V3.100. Lauf A begann um 16:05:37, Lauf B um 16:06:55. Der Versuch um 16:06:12 endete bereits bei der Startprüfung ohne Motorfreigabe.')
sub(198,'Mittelwerte aus jeweils zwanzig frischen Proben')
table(214,[51,95,160,231,304,378,471],[['Lauf','Soll [°]','MPU [°]','IC [°]','Δφ [°]','Achse [mm]','σ [mm]']]+rows,23)
txt(42,438,'Δφ bezeichnet MPU minus IC. Die Tabelle verwendet die gerundeten Mittelwerte der Messberichte.',9,'A',gray)
sub(477,'Die Abweichung wächst mit der Neigung')
par(502,'Bei +7,5° bleibt die Differenz über jeweils 931 ms bei 1,25 bis 1,29° (A) bzw. 1,35 bis 1,38° (B). Eine kurze Beschleunigungsspitze allein erklärt das schlecht. Die Achsdistanz steigt gegenüber der Nulllage um 1,92 bzw. 1,88 mm. Das beweist keine Achsbewegung, da der Pitch selbst in die TOF-Projektion eingeht.')
table(583,[50,101,178,256,326,400],[['Stopp','MPU [°]','IC [°]','Δφ [°]','L / R','letzter TOF [mm]'],['A','9,92','8,41','1,51','−78 / −78','156,531'],['B','10,07','8,56','1,51','−67 / −67','155,686']],23)
box(676,'Abbruch am Sollwert +10°','Der letzte TOF-Wert stammt aus einem früheren Takt, in A 21 ms und in B 42 ms vor dem Stopp. Das sind keine abgeschlossenen Messpunkte. Beide Reihen endeten mit TOF Fixierung. Für negative Winkel fehlen Daten aus diesen Läufen.',94)
end()
title(6,'06    Laborübung   /   V4.01','Die Ursache am Prüfstand eingrenzen','Ziel ist die Unterscheidung zwischen einer vorübergehenden Beschleunigungsstörung und einer bleibenden Abweichung zwischen Schrittzähler und Chassis. Die neuen Signale wirken ausschließlich auf die Aufzeichnung.')
sub(201,'Messablauf')
par(227,'A    Räder gegen Rollen und Verschieben sichern. Chassis unabhängig vom Haltestrom gegen Umfallen sichern. Senkrechtes Ziel etwa 75 mm vor dem Sensor positionieren. InitTest abschließen und TOF Geometrie starten.')
par(292,'B    Die Steuerung ermittelt den Bezug unter Haltestrom. Sie misst von der Mitte aus zuerst positive und nach Rückkehr zur Mitte negative Winkel. Die Fixierungswache bleibt bei 1,5° sofort wirksam. Die zusätzliche Warnzeit oberhalb 1,2° ist rein diagnostisch.')
par(360,'C    Je Stützstelle nach mindestens 300 ms Ruhe die zwanzig Messungen vergleichen. Prüfen Sie die Zeitstempel im TOF-CSV. Die Datei mit Endung _Winkel.csv enthält die letzten bis zu 180 MPU-Takte, auch bei einem Abbruch nach erfolgter Referenzbildung.')
sub(441,'Interpretation der Messsignale')
table(458,[51,275],[['Beobachtung','Nächste Prüfung'],['AccKorr folgt Gyro besser als Acc','Korrektur bei Gegenbewegung prüfen'],['MPU und Acc bleiben vom IC entfernt','Rad und Rotor extern markieren und filmen'],['Gyro läuft in Ruhe von Acc weg','Gyro-Nullpunkt und Temperatur prüfen'],['Achsdistanz driftet bei ruhiger Lage','Wand, Achsposition und TOF-Montage prüfen']],28)
par(628,'Eine Freigabe erfordert alle neun Winkel und die ruhige Rückkehr auf Null. Ein Abbruch liefert eine Diagnose, aber keine gültige Korrekturtabelle. Für einen unabhängigen Winkelvergleich eignet sich ein externer Neigungsmesser am Chassis.')
box(693,'Quellen im Projekt','Balancer2026_drawing.pdf, Rev. 1.6 · balancer_t.h · i2cMPU.c · learnBench.inc · learnExport.inc · Pruefstand.ps1. Messdateien LearnDist_20270101 mit den Kennungen 160537_738, 160612_780 und 160655_429.',85)
end()
C.save()
from pypdf import PdfWriter
w=PdfWriter()
w.append('tmp/check401/pages.pdf')
w.append('BALi/Balancer2026_drawing.pdf')
w.add_metadata({'/Title':'BALi V4.01 | Winkel, Beschleunigung und Reifenaufstand'})
w.write('BALi/BALi_V4.01_Winkelbetrachtung.pdf')
