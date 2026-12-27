from reportlab.pdfgen.canvas import Canvas
from reportlab.pdfbase import pdfmetrics as fm
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.lib.utils import simpleSplit
from pypdf import PdfReader,PdfWriter
from pypdf.generic import DecodedStreamObject
from pathlib import Path
import csv,statistics
for n,s in [('A','arial'),('B','arialbd')]:fm.registerFont(TTFont(n,'C:/Windows/Fonts/'+s+'.ttf'))
c=Canvas('new.pdf',pagesize=(595,842))
N,T,G,L,O='#102D47','#00786F','#486074','#E8F3F4','#B44823'
def box(x,y,w,h,col=L):
 c.setFillColor(col);c.rect(x,y,w,h,fill=1,stroke=0)
def txt(x,y,s,z=11,f='A',col=N):
 assert x+fm.stringWidth(s,f,z)<564,(x,s)
 c.setFont(f,z);c.setFillColor(col);c.drawString(x,y,s)
def para(y,s,z=11,col=N):
 for l in simpleSplit(s,'A',z,507):
  txt(44,y,l,z,'A',col);y-=16
 return y
def h(y,s):txt(44,y,s,14,'B',T)
def head(i,title,sub):
 box(0,834,595,8,T);txt(44,802,'BALi    /    REGELUNGSTECHNIK                                      MECHATRONIK    •    4. SEMESTER',10,'B',T)
 txt(44,760,title,23,'B');txt(44,734,sub,12,'A',G)
 box(44,49,507,1,G);txt(44,27,'Versuchsträger NUCLEO-F401RE     /     LearnDist     /     V3.39   +   Nachtrag V3.43',9,'A',G);txt(511,27,str(i)+' / 15',10,'B',T)
def table(y,x,rows):
 for j,row in enumerate(rows):
  box(44,y-7,507,23,N if not j else L if j%2 else '#F6F9FA')
  for a,s in zip(x,row.split('|')):txt(a,y,s,10,'A' if j else 'B',N if j else '#FFFFFF')
  y-=23
def note(y,s):
 box(44,y-11,507,34);txt(54,y,s,11.5,'B')
def line(x,y,a,b,col,w=1):
 c.setLineWidth(w);c.setStrokeColor(col);c.line(x,y,a,b)
def data(t):
 p=next(Path('../../BALi/Messdaten').glob('*20261227_'+t+'_*_B.csv'))
 return list(csv.DictReader(p.open(encoding='utf-8-sig'),delimiter=';'))
def v(r,k):return float(r[k].replace(',','.'))
head(12,'Wie lange bleibt der Balancer ruhig?','V3.43   /   14 Versuche am 27.12.2026 von 19:12:45 bis 19:23:37 Uhr')
para(701,'Drei Läufe erreichten zehn Sekunden. Acht endeten wegen Pendelns, zwei beim Abfangen und einer an der Weggrenze. Nur zwei Läufe erfüllten das Standziel. Alle 14 Protokolle zeigen im Betrieb null Positionsresets und null I2C-Fehler.')
h(633,'Die drei vollständigen Versuche')
table(603,[53,125,203,309,422],['Beginn|Profil|Kp / Kd|σ letzte 2 s|Trend von σ','19:12:45|Stand|6.000 / 1.400|0,048°|+0,003°/s','19:13:34|Fahrt|6.000 / 1.400|0,031°|0,000°/s','19:19:36|Stand|4.000 / 1.100|0,135°|+0,143°/s'])
h(497,'Pitch-Streuung in den letzten vier 500-ms-Fenstern')
for j,(t,col) in enumerate([('191245',T),('191334',N),('191936',O)]):
 x=63+j*163;box(x,465,13,3,col);txt(x+20,462,t[:2]+':'+t[2:4]+':'+t[4:],10,'B',col)
 w=data(t)[-284:]
 for i in range(4):
  sd=statistics.pstdev(v(r,'Pitch_Grad') for r in w[i*71:i*71+71])
  box(78+i*123+j*31,318,27,sd*475,col)
  txt(79+i*123+j*31,323+sd*475,('%.3f'%sd).replace('.',','),8.8,'B',col)
  if not j:txt(98+i*123,298,['8,0 bis 8,5 s','8,5 bis 9,0 s','9,0 bis 9,5 s','9,5 bis 10 s'][i],9)
line(52,318,544,318,G)
para(274,'Abbildung 1   Standardabweichung in Grad aus je 71 aufeinanderfolgenden 7-ms-Werten. Die Balken zeigen die Streuung um den jeweiligen Fenstermittelwert.',9,G)
para(228,'Bei 4.000 / 1.100 wächst σ von 0,015° auf 0,236°. Das entspricht fast dem Faktor 16. Die Schwingung liegt bei etwa 2,25 Hz. Der kleine Anfangswert allein würde ein zu günstiges Bild vermitteln.')
para(163,'Bei 6.000 / 1.400 blieben zwei von vier Läufen ruhig. Beide Versuche mit 5.000 / 1.400 endeten durch Pendeln. Startwinkel und Kd variierten in der Messreihe. Ein isolierter Effekt von Kp lässt sich daraus noch nicht ableiten.')
note(84,'Zehn ruhige Sekunden belegen noch keine Langzeitstabilität.')
c.showPage()
head(13,'Wie weit fährt die Radachse?','V3.43   /   Vergleich der beiden gestarteten Fahrprofile')
para(701,'Von sieben Fahrversuchen erreichten zwei die Profilfreigabe. Negative Wege führen vom Objekt weg. Die Tabelle gibt die Änderung innerhalb jeder Fahrphase an. Alle Wege sind in Millimetern angegeben.')
table(637,[52,115,218,285,354,420,483],['Beginn|Richtung|Dauer|Soll|Rad|Achse|TOF','19:13:34|Rückwärts|2,002 s|−7,50|+0,22|+0,15|−1,00','19:13:34|Vorwärts|2,002 s|+7,50|−0,32|−0,17|−0,75','19:14:11|Rückwärts|2,002 s|−7,50|−1,30|−1,31|−0,75','19:14:11|Vorwärts*|0,700 s|+2,22|+4,81|+2,76|+3,00'])
txt(44,520,'* Abbruch wegen Pendelns. Der Sollweg bezieht sich nur auf den gefahrenen Profilabschnitt.',9,'A',G)
h(488,'Vollständiger Lauf um 19:13:34 Uhr')
txt(44,464,'Weg in mm',10,'B');txt(200,464,'Sollweg',10,'B',O);txt(311,464,'Achsweg ab Profilbeginn',10,'B',T)
for i in [0,-2,-4,-6,-8]:
 y=439+i*16;line(75,y,540,y,'#C6D9E1',.6);txt(51,y-3,str(i),9)
for i in range(5):txt(70+i*115,294,str(i)+' s',9)
w=[r for r in data('191334') if r['Fahrphase'] in ['Rueck','Vor']]
s=prev=0;last=(75,439);base=pt=None
for r in w:
 x=75+(v(r,'ms')-3042)*.115
 u=v(r,'VSoll_mm_s');s+=(prev+u)*v(r,'Regler_dt_ms')/2000;prev=u
 line(*last,x,439+16*s,O,2);last=(x,439+16*s)
 if r['WegAchse_mm']:
  a=v(r,'WegAchse_mm')
  if base is None:base=a
  y=439+16*(a-base)
  if pt:line(*pt,x,y,T,2)
  pt=x,y
para(269,'Abbildung 2   Sollweg aus dem Integral der Sollgeschwindigkeit und kippkorrigierter Achsweg. Die Umkehr nach zwei Sekunden macht die fehlende Bewegung sichtbar. Am Ende liegen beide Kurven wieder nahe null.',9,G)
h(214,'Was messen die vier Größen?')
para(191,'Der Sollweg folgt aus dem Fahrprofil. Der Radweg beruht auf den TMC222-Positionszählern. Sie liefern keine unabhängige Messung des Bodenkontakts. Der Achsweg berücksichtigt zusätzlich die Kippbewegung. Bei 55 mm Radius entspricht 1° bereits rund 0,96 mm.')
para(127,'Der TOF-Weg ist die Differenz der ersten und letzten vier gemittelten Schrägabstände je Phase. Die Einzelwerte streuen im ersten Lauf um 1,2 bis 1,4 mm. Pitch und verschiedene Messzeitpunkte erschweren den Vergleich. Die kleine TOF-Änderung bestätigt hier keine sichere Fahrtrichtung.')
c.showPage()
head(14,'Wo bleibt die Vorsteuerung?','V3.43   /   Beschleunigungsbilanz während der beiden Anfahrrampen')
para(701,'Die Sollgeschwindigkeit ändert sich in 0,5 s um 5 mm/s. Die Firmware addiert ihre zeitliche Änderung zum Pitch-PD. Die Winkel gehen im Bogenmaß ein. Im vollständigen Lauf griff keine Stellgrößenbegrenzung ein.')
note(628,'a = Kp · φ + Kd · ω + ΔvSoll / Δt                  |                  5 mm/s ÷ 0,5 s = 10 mm/s²')
h(582,'Mittelwerte der ersten 72 Reglerzyklen je Richtung')
table(551,[53,313,439],['Beschleunigung in mm/s²|Rückwärts|Vorwärts','Vorsteuerung, rekonstruiert|−9,81|+10,00','P-Anteil|+5,64|−9,83','D-Anteil|+2,19|+0,36','Resultierende Beschleunigung|−1,97|+0,53'])
para(431,'Quelle   LearnDist 19:13:34 Uhr. Vorsteuerung aus Gesamtwert minus P und D. Die Firmware rundet die einzelnen Beschleunigungen vor der Übertragung. Die Differenz ist daher eine Näherung.',9,G)
para(387,'Vorwärts wirken P und D zusammen mit −9,47 mm/s² der Rampe entgegen. Damit heben sie im Mittel rund 95 % der Vorsteuerung auf. Rückwärts beträgt der Anteil etwa 80 %. Die Bilanz erklärt, warum schon der Regler kaum eine Fahrbewegung anfordert.')
h(318,'Was geschieht bei konstanter Sollgeschwindigkeit?')
para(292,'Auf dem Plateau gilt ΔvSoll = 0. Die Vorsteuerung entfällt. Bei −5 bzw. +5 mm/s Sollgeschwindigkeit beträgt die mittlere intern integrierte Geschwindigkeit nur +0,134 bzw. −0,131 mm/s. In V3.43 fehlt die Rückführung des Geschwindigkeitsfehlers.')
h(223,'Gegenbeispiel aus dem Standversuch um 19:23:02 Uhr')
para(197,'Bei Kp = 4.000 und Kd = 800 erreicht der berechnete Achsweg nach 2,552 s bereits +20,21 mm. Die Wegwache beendet den Versuch. Der Pitch beträgt zuletzt nur −0,136°, die integrierte Geschwindigkeit noch +12,89 mm/s. Der Sollweg war durchgehend null.')
note(114,'Ein kleiner Neigungswinkel allein garantiert keinen Stillstand.')
txt(44,74,'Quellcode   BALO/Src/balancer_t.c, LearnAdvance und Berechnung von feed   •   BALi/LearnDist.ps1',9,'A',G)
c.showPage()
head(15,'Kp halbieren oder die Geschwindigkeit regeln?','V3.44   /   Versuchsvorschlag auf Grundlage von V3.43')
h(700,'Rechenbeispiel für den P-Anteil')
para(675,'Bei ruhendem Gyro genügt für eine Gegenbeschleunigung von 10 mm/s² der Winkelbetrag |φ| = 10 / Kp in rad. Die Umrechnung in Grad liefert folgende Werte.')
table(624,[54,206,293,379,465],['Kp|6.000|5.000|4.000|3.000','Winkelbetrag|0,095°|0,115°|0,143°|0,191°'])
para(562,'Mit halbem Kp verdoppelt sich der benötigte Winkel. Der D-Anteil bleibt gleich. Bei Kd = 1.400 genügen bereits 0,409°/s für denselben Beschleunigungsbetrag. Ob 3.000 stabiler ist, bleibt offen. Dieser Wert lag unter der bisherigen Einstellgrenze von 4.000.')
h(493,'Vorschlag für eine Kaskade')
for x,w,t in [(44,91,'vSoll − vAchse'),(155,113,'äußerer Regler'),(288,133,'Pitch-PD + Vorst.'),(441,110,'Antrieb')]:
 box(x,440,w,28);txt(x+7,450,t,10,'B')
 if x!=441:txt(x+w+3,449,'→',13,'B',T)
line(496,440,496,421,T);line(496,421,89,421,T);line(89,421,89,440,T);txt(84,427,'↑',12,'B',T)
txt(149,403,'Rückführung der geschätzten Achsgeschwindigkeit',10,'B',T)
para(377,'Der äußere Regler gibt einen begrenzten Sollwinkel vor. Der innere Regler stabilisiert den Aufbau. Die vorhandene Beschleunigungsvorsteuerung bleibt für die Rampen aktiv.')
h(324,'Versuchsplan in acht Schritten')
for i,s in enumerate(['Kp = 6.000 als Referenz messen, danach 4.000 und 3.000 vergleichen.','Den Einstellbereich für diese Versuche auf 2.000 bis 22.000 erweitern.','Kd zunächst bei 1.400 belassen. Erst danach 1.200 separat prüfen.','Je Einstellung drei gesicherte Standtests über 20 s mit ähnlichen Startwinkeln durchführen.','Erst bei stabiler Balance die Wirkrichtung prüfen und den Sollwinkel auf ±0,25° begrenzen.','Zunächst nur rückwärts mit −5 mm/s und −10 mm Sollweg testen. Schutzgrenzen beibehalten.','Sollweg, integrierten Stellweg, Radweg, Achsweg und TOF zeitgleich vergleichen.','Schwingungswachstum, Geschwindigkeitsfehler und Kompensation je Rampe auswerten.']):
 txt(45,296-i*24,str(i+1),11,'B',T);txt(65,296-i*24,s,10.3)
note(83,'Prüffrage   Wie lässt sich eine ruhige Balance von erfolgreicher Fahrt unterscheiden?')
c.showPage();c.save()
d=PdfReader('orig.pdf');out=PdfWriter()
for i,p in enumerate(d.pages,1):
 b=p.get_contents().get_data().replace(('(%02d / 11)'%i).encode(),('(%02d / 15)'%i).encode()).replace(b'Noch keine Fahrzeugmessung dieser Version',b'Messergebnisse auf den Seiten 12 bis 14')
 st=DecodedStreamObject();st.set_data(b);p.replace_contents(st);out.add_page(p)
out.append('new.pdf')
for i,t in [(0,'V3.39 | Reglerstruktur'),(10,'V3.43 | Fahrprofil'),(11,'Stabilität'),(12,'Wegvergleich'),(13,'Vorsteuerung'),(14,'V3.44 | Versuchsplan')]:out.add_outline_item(t,i)
out.add_metadata({'/Title':'BALi V3.39 | Beschleunigungsregelung und Messungen V3.43'})
out.write('result.pdf')
for i,p in enumerate(PdfReader('result.pdf').pages,1):
 t=p.extract_text();assert '%02d / 15'%i in t and 'Noch keine Fahrzeugmessung' not in t
