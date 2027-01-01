from reportlab.pdfgen import canvas
from reportlab.lib.colors import HexColor
from reportlab.pdfbase import pdfmetrics as fm
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.lib.utils import simpleSplit
from pathlib import Path
import math,csv
for f,n in [('A','arial'),('B','arialbd')]:fm.registerFont(TTFont(f,'C:/Windows/Fonts/'+n+'.ttf'))
C=canvas.Canvas('BALi/BALi_V3.97_Reifenhysterese.pdf',pagesize=(595,842))
C.setTitle('BALi V3.97 | Reifenhysterese und translatorische Bewegung')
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
 line(42,790,553,790,teal);txt(42,811,'Versuchsskript    /    STM32F401RE    /    BALi V3.97',9,'B',gray);txt(503,811,'%02d   /   06'%i,10,'B',teal)
def sub(y,s):txt(42,y,s,15,'B',teal)
def box(y,s,t,h=77):
 rect(42,y,511,h,light);rect(42,y,4,h,teal);txt(56,y+22,s,12,'B',teal);par(y+43,t,56,480,10.6)
def table(y,cols,rows,step=26):
 for i,row in enumerate(rows):
  rect(42,y,511,step,navy if not i else pale if i%2 else '#FAFBFC')
  for x,t in zip(cols,row):txt(x,y+step*.67,t,10,'B' if not i else 'A','#ffffff' if not i else navy)
  y+=step
def end():C.showPage()
title(1,'01    Fragestellung','Wann rollt der Balancer wirklich?','Der Motor zählt Schritte, das Chassis kippt und der Abstand zur Wand ändert sich kaum. Wie lassen sich Raddrehung, Chassisbewegung und elastische Verformung messtechnisch unterscheiden?')
C.drawImage('tmp/skizze396.png',40,842-545,516,359,preserveAspectRatio=True)
txt(42,563,'Abb. 1    Balancer 2026, Seitenansicht Rev. 1.6, T. Flaemig. Maße in mm.',9,'A',gray)
sub(601,'Lernziele')
par(625,'Nach der Übung können Sie den Kippanteil aus einem Radweg herausrechnen, die Messunsicherheit des TOF beurteilen und eine Hystereseschleife von Messverzug unterscheiden. Sie können erläutern, weshalb der gemessene Pitch für die Sicherheitsabschaltung erhalten bleiben muss.')
box(693,'Leitfrage','Bleibt bei gleichem Pitch ein reproduzierbarer Wegunterschied zwischen zunehmender und abnehmender Neigung, wenn Zeitversatz und Geometrie korrigiert sind?')
end()
title(2,'02    Mechanik','Vom Aufstandspunkt zur Fläche','Das belastete Rad steht auf einem etwa 30 mm langen Kontaktbereich. Die resultierende Normalkraft kann innerhalb dieser Fläche angreifen. Die Lage ihres Angriffspunkts ist unbekannt.')
sub(203,'Eine geometrische Plausibilitätsrechnung')
par(228,'Mit Radius R = 55 mm und Eindrückung d = 2 mm ergibt die Kreissehne eine Länge von 2 √(2 R d − d²) = 29,39 mm. Die Zeichnungsangabe ist damit plausibel. Das Modell liefert weder die Druckverteilung noch die Rollkraft.')
box(289,'xS = h sin(φ)      ·      M = m g xS','Näherung mit h = 80 mm über der Achse, m = 1,489 kg und g = 9,81 m/s². Der Rechnung liegt ein gemeinsam mit dem Chassis kippender Gesamtschwerpunkt zugrunde.')
table(386,[55,151,296,420],[['Pitch','Versatz xS','Moment M','Anteil an 15 mm']]+[[str(a)+'°',('%.2f mm'%v).replace('.',','),('%.3f Nm'%(1.489*9.81*v/1000)).replace('.',','),str(round(v/15*100))+' %'] for a in [1,3,5,8,10,12] for v in [80*math.sin(math.radians(a))]])
sub(602,'Was bedeutet der Wert 10,81°?')
par(628,'Aus arcsin(15/80) folgt die geometrische Grenze dieser statischen Näherung. Bei 8° wären rund 11,1 mm Versatz erforderlich. Ob der Reifen dieses Gegenmoment erzeugt, ist offen. Die Massen von Rädern und Chassis bewegen sich verschieden. Motorreaktion, Profil und Belastungsgeschichte wirken ebenfalls mit.')
par(720,'Die 53 mm belastete Achshöhe bestimmen die Bodenprojektion. Der dynamische Abrollradius muss getrennt ermittelt werden. Die Software verwendet dafür vorläufig 55 mm.')
end()
title(3,'03    Messdaten   /   TMC222','Zwei Wege mit verschiedenem Vorzeichen','Die folgenden Kurven zeigen reale Daten aus V3.95. Profil C lief mit 1.120 ms je Rampe ohne Plateau. Bei Profil B waren es 700 ms je Rampe und 420 ms Plateau. Beide hatten 13,44 mm nominellen Sollweg je Richtung.')
data=[]
for id in ['090602','090722']:
 p=next(Path('BALi/Messdaten').glob('LearnDist_20270101_'+id+'*49ms.csv'))
 with p.open(encoding='utf-8-sig') as f:data.append([r for r in csv.DictReader(f,delimiter=';') if r['Phase']=='M1'])
def num(r,k):return float(r[k].replace(',','.'))
for j,(k,col,lab) in enumerate([('Rad_mm',navy,'Rad'),('Kippkorrektur_mm','#A1700B','Kippanteil'),('Achse_mm',teal,'Achse'),('TOF_mm',red,'TOF')]):
 x=70+j*116;line(x,204,x+21,204,col,2);txt(x+27,207,lab,10,'B',col)
 for a in (range(-10,11,5) if not j else []):
  y=330-8.8*a;line(76,y,540,y,'#CED8DF',.55)
  if not j:txt(50,y+3,str(a),9)
 last=None
 for r in data[1]:
  if not r[k]:last=None;continue
  pt=(76+464*num(r,'Profil_ms')/2500,330-8.8*num(r,k))
  if last:line(*last,*pt,col,1.45)
  last=pt
txt(42,228,'mm',9)
for a in range(0,2501,500):txt(72+a*464/2500,444,str(a),9)
txt(42,466,'Abb. 2    Profil C, M1. Zeit ab Freigabe in ms. Lücken im TOF wurden nicht interpoliert.',9,'A',gray)
table(485,[51,145,221,309,393,472],[['Bei 2.499 ms','Rad','Kippanteil','Achse','TOF','Differenz'],['B   /   mm','−7,34','+8,86','+1,52','−2,25','+3,77'],['C   /   mm','−8,53','+9,99','+1,46','−2,42','+3,88']])
sub(600,'Warum diese Daten noch keinen Reifenparameter liefern')
par(626,'Für Profil C beträgt die Pitchänderung 10,408°. Mit 55 mm Radius ergibt sich ein Kippweg von 9,99 mm. Dieser kompensiert den Radweg fast vollständig. Das Vorzeichen der kleinen Restbewegung ist zwischen den Messkanälen uneinheitlich.')
par(700,'Die TOF-Streuung vor Profil C lag bei 1,48 mm. Zwei unabhängige Einzelwerte hätten eine Differenzstreuung von rund 2,09 mm. Die Abweichung von 3,88 mm rechtfertigt weitere Messungen. Eine reproduzierbare Hysterese verlangt geschlossene Zyklen.')
end()
title(4,'04    Signalverarbeitung','Drei Messgrößen auf einer Zeitachse','Positiver Pitch bezeichnet die Neigung nach vorn. Ein positives Wegsignal zeigt eine Annäherung an die senkrechte Referenzfläche. In trigonometrischen Funktionen und im Kippweg ist der Winkel im Bogenmaß einzusetzen.')
sub(203,'1    Geometrie des Abstandssensors')
par(227,'Für den Rohabstand d gilt nach der Zeichnung bei nach vorn positivem Pitch die folgende horizontale Distanz D von der Radachse zum Ziel. Die Hebelarme sind in mm angegeben.')
box(273,'D = 80 cos(φ) + 60 sin(φ) + d cos(19° + φ)','Die Sensorhöhe ist 53 + 60 cos(φ) − 80 sin(φ). Liegt der gemessene Punkt auf oder hinter dem theoretischen Bodenschnitt, liefert er keine gültige Objektdistanz.')
sub(388,'2    Ruhende Achse als Kontrollversuch')
par(413,'Bei fixierter Achse sollte D konstant bleiben. Für neun Stützstellen bestimmen wir e(φ) als Differenz des mittleren D zum Mittel bei 0°. Dazwischen interpoliert die Firmware linear. D korrigiert = D − e(φ). Der Vorwärtsweg folgt aus Anfangsdistanz minus aktueller Distanz.')
sub(494,'3    Kinematische Kontrollrechnung')
par(520,'Ein Mikroschritt entspricht nominal π · 110 / 3.200 = 0,108 mm. Für den Radweg gilt der Mittelwert der beiden vorzeichenrichtig normierten Treiberzähler. Die Zähler sind kein unabhängiger Nachweis für eine tatsächliche mechanische Drehung.')
box(584,'sAchse = sRad + 55 Δφ       |       sRest = sAchse − sTOF','Der Restweg enthält mögliche Reifenverformung, Schlupf, Schrittverlust, Radiusfehler und Messfehler. Er darf nicht vollständig als Reifenverformung interpretiert werden.')
par(697,'Die MPU liefert alle 7 ms einen Wert. Pro Rad liegen innere Abfragen im 14-ms-Takt vor. Der 49-ms-Task liest TOF und beide Räder. Die Software projiziert die Proben auf das TOF-Leseende. Dieses ist später als der optische Messzeitpunkt. Ein Zeitfehler von 30 ms bewirkt bei 4°/s bereits 0,12° Winkelfehler.')
end()
title(5,'05    Laboranleitung','Versuchsreihe ReifenHyst','Fahrzeug gegen Umfallen sichern, ohne im normalen Messbereich Kraft einzuleiten. Untergrund, Last, Reifendruck, Profil und Fahrzeugkennung dokumentieren. Eine senkrechte, matte Zielfläche fest montieren.')
sub(202,'Inbetriebnahme')
par(228,'1. LearnDist.cmd vor der Messung starten. InitTest und Stand 15s prüfen. Bei instabilem Stand nicht mit den motorisierten Versuchen fortfahren.')
par(280,'2. Achse fixieren. Bei Pitch 0° etwa 75 mm horizontal ab TOF einstellen. TOF Geometrie starten. Die angezeigten Winkel von −10° bis +10° in 2,5°-Schritten anfahren. Die Anzeige verwendet Hundertstelgrad. Für jeden Punkt sind 20 frische Proben nötig.')
par(346,'3. Achsfixierung lösen, Sicherung beibehalten. Das gleiche Ziel verwenden. ReifenHyst öffnen und mit ±4° beginnen. B1 beendet die Bewegung. Vor jeder Steigerung die Messung prüfen.')
table(410,[52,185,396],[['Auswahl','Winkelverlauf','Prüfgröße'],['Stufen ±4, ±6, ±8°','0,5° je Stufe, 0,5°/s, 3 Zyklen','Zweigabstand'],['Halt 3/5/7','jeweils 0, +A, −A, 0 bei 0,5°/s','Drift über 3 s'],['H1 bis H4','±4° bei 0,5 / 1 / 2 / 4°/s','Geschwindigkeitseinfluss']],32)
sub(577,'Freigabe und Grenzen')
par(602,'Die Stufen wechseln je Zyklus die Anfangsrichtung. Die Firmware wartet auf Beruhigung. Im Reifenversuch gelten zusätzlich 9° absoluter Pitch, 1,5° maximaler Folgefehler und acht Minuten Gesamtzeit. Bestehende Weg-, Gyro-, Treiber- und Sensorwachen bleiben aktiv.')
box(683,'Achtung bei langen Läufen','Format 35 wird während der Messung gesendet. Es gibt keinen vollständigen Wiederholversand. Nach Reset, neuem InitTest oder geänderter MPU-Montage erneut kalibrieren.',83)
end()
title(6,'06    Auswertung und Transfer','Von der Schleife zum Regler','Die Auswertung vergleicht pro Zyklus ansteigende und abfallende Sollzweige in Klassen von 0,5° gemessenem Pitch. Ein Zweigabstand in mm ist keine Hysteresebreite in Grad und keine dissipierte Energie.')
sub(202,'Was zählt als Bewegung?')
par(226,'Pro Ast wird die TOF-Änderung relativ zum Astbeginn betrachtet. Die Schwelle beträgt mindestens 3 mm oder das Dreifache der geschätzten Differenzstreuung. Die erste Überschreitung bleibt ein Hinweis. Mindestens fünf gleichgerichtete frische Treffer über mindestens 180 ms und mindestens 1 mm Achsweg in gleicher Richtung bestätigen den Beginn.')
par(320,'Die Zeit des ersten bestätigten Treffers überschätzt meist die physikalische Losrollzeit. Auch bei einer Umkehr kann der Pitch beim Losrollen noch das vorige Vorzeichen haben. Ein offener Nachweis schließt kleinere Bewegungen nicht aus.')
sub(407,'Diagnosemodell mit Gedächtnis')
box(428,'y(k) = max[φ(k) − r, min(φ(k) + r, y(k−1))]','Play-Operator mit r = 1° als frei gewählter Vergleichswert und φ relativ zum Zyklusbeginn. Bei Umkehr verharrt y, bis der Eingang den Spielbereich durchlaufen hat. Es gibt keine Rückführung dieses Wertes auf die Motoren.',94)
par(553,'Aufgabe: Vergleichen Sie H1 und H4. Wird die Schleife bei langsamerer Bewegung kleiner? Prüfen Sie die verbleibende Schleife mit fixierter Achse und eine unabhängige Wegreferenz. Erst bei reproduzierbaren Ergebnissen lohnt sich die Anpassung von r. Ein späterer Translationsregler könnte diesen Wert nutzen. Die Abschaltung bleibt am realen Pitch.')
sub(664,'Datengrundlage und weiterführende Literatur')
par(687,'Zeichnung Rev. 1.6 und Messdaten vom 01.01.2027, TMC222, 090602_564 und 090722_540, jeweils Mechanik49ms.csv. Die neuen Versuche sind noch nicht am Fahrzeug validiert.',42,511,10)
for y,t,u in [(735,'J. Y. Wong, Mechanics of Pneumatic Tires, Kap. 1, Rollwiderstand','https://www.fs.isy.liu.se/Edu/Courses/TSFS02/Lectures/WongChapter1.pdf#page=7'),(756,'Michelin, The Tyre and Rolling Resistance, Druckverteilung','https://www.dimnp.unipi.it/guiggiani-m/Michelin_Tire_Rolling_Resistance.pdf#page=13')]:
 txt(42,y,t,10,'B',teal);C.linkURL(u,(42,842-y-3,500,842-y+10),relative=0)
end()
C.save()
