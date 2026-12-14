from html import escape
O='/mnt/user-data/outputs/Media/'
BLUE,GREEN,AMBER,GREY,INK,MUTE='#58a6ff','#3fb950','#d29922','#8b949e','#e6edf3','#9da7b3'
def head(w,h,title):
    m=''.join(f'<marker id="{n}" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse"><path d="M0 0L10 5L0 10z" fill="{c}"/></marker>' for n,c in [('b',BLUE),('g',GREEN),('a',AMBER),('n',GREY)])
    return [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" width="{w}" font-family="Segoe UI, Helvetica, Arial, sans-serif" role="img" aria-label="{title}">',f'<title>{title}</title><defs>{m}</defs>',f'<rect width="{w}" height="{h}" rx="16" fill="#0d1117"/>']
def rect(x,y,w,h,stroke,fill='#161b22',dash=''):
    d=f' stroke-dasharray="{dash}"' if dash else ''
    return f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="10" fill="{fill}" stroke="{stroke}" stroke-width="1.5"{d}/>'
def text(x,y,s,size=13,fill=INK,a='middle',b=400):
    return f'<text x="{x}" y="{y}" font-size="{size}" fill="{fill}" text-anchor="{a}" font-weight="{b}">{escape(s)}</text>'
def line(d,m,c,both=False,dash=''):
    s=f' marker-start="url(#{m})"' if both else ''
    da=f' stroke-dasharray="{dash}"' if dash else ''
    return f'<path d="{d}" fill="none" stroke="{c}" stroke-width="2" marker-end="url(#{m})"{s}{da}/>'

# Architecture
a=head(1000,710,'Decentralized UAV swarm system architecture')
a.append(text(500,38,'System architecture',22,b=700))
a+=[rect(330,60,340,66,BLUE),text(500,89,'Ground Control Station',17,b=700),text(500,111,'Map, HUD dials, SWARM NAV, failsafes',12,MUTE)]
cx=[180,500,820]
for i,x in enumerate(cx,1):
    a+=[rect(x-135,220,270,310,'#30363d','#10151d'),text(x-119,514,f'Drone {i}  (SYSID {i})',12,MUTE,'start')]
# GCS <-> agents
for sx,x in zip([380,500,620],cx):
    a.append(line(f'M{sx} 126 C{sx} 190 {x} 180 {x} 246','b',BLUE,True))
a.append('<rect x="372" y="150" width="256" height="20" fill="#0d1117"/>'); a.append(text(500,164,'UDP :15000  mission, RTL, abort, status',12,BLUE))
# peer 1-3
a.append(line('M225 246 C300 182 700 182 775 246','g',GREEN,True,'7 5'))
for i,x in enumerate(cx,1):
    a+=[rect(x-110,248,220,66,GREEN),text(x,276,f'Swarm agent {i}',15,b=700),text(x,298,f'Agent logic, UDP :1500{i}',12,MUTE)]
    a+=[line(f'M{x+40} 314 L{x+40} 410','a',AMBER,True),text(x+30,366,'MAVLink',12,AMBER,'end')]
    a+=[rect(x-110,412,220,66,AMBER),text(x,440,f'ArduCopter {i}',15,b=700),text(x,462,'SITL now, Pixhawk later',12,MUTE)]
for l,r in [(290,390),(610,710)]:
    a+=[line(f'M{l} 281 L{r} 281','g',GREEN,True),text((l+r)/2,272,'peer UDP',11,GREEN)]
# telemetry bus, GCS <-> SITL
a.append(f'<path d="M330 93 H24 V556 H770" fill="none" stroke="{GREY}" stroke-width="1.5" stroke-dasharray="4 4"/>')
for x in cx:
    a.append(line(f'M{x-50} 556 L{x-50} 480','n',GREY,False,'4 4'))
# SITL <-> Gazebo (hop over telemetry bus)
for x in cx:
    a.append(line(f'M{x+50} 480 V549 a7 7 0 0 1 0 14 V598','a',AMBER,True))
a+=[rect(45,600,910,54,AMBER,dash='6 4'),text(500,633,'Gazebo: simulated vehicles and environment',15,b=700)]
for x,c,s,d in [(60,BLUE,'GCS link',''),(230,GREEN,'Agent to agent (all pairs)',''),(500,AMBER,'Vehicle and simulation',''),(750,GREY,'Direct MAVLink telemetry','4 4')]:
    a+=[f'<path d="M{x} 685h28" stroke="{c}" stroke-width="3" stroke-dasharray="{d}"/>',text(x+36,689,s,12,MUTE,'start')]
open(O+'system_architecture.svg','w').write('\n'.join(a+['</svg>']))

# Bring-up
s=head(1000,660,'Hardware bring-up and field testing sequence')
s.append(text(500,40,'Hardware bring-up and field testing',22,b=700))
steps=[('Bench test','Propellers removed',BLUE,['Power all 3 Raspberry Pis and flight controllers','Verify UART MAVLink; ping 10.0.0.1 to 10.0.0.3'],['3/3 drones online','in SWARM NAV']),
('Ground dry run','Outdoors, drones 6–10 m apart',GREEN,['Wait for 3D GPS fix (HDOP < 1.5) and healthy EKF','Test RC override (BRAKE / LOITER / RTL) per drone'],['GPS, EKF and override','good on all 3']),
('First swarm flight','Short 2-waypoint route',AMBER,['Altitude 8–10 m, spacing 8–10 m','Speed 2–3 m/s'],['Formation holds','on the route']),
('Full mission test','Waypoints and recovery','#bc8cff',['Trigger ABORT MISSION mid-flight','Then RTL with sequential landing'],['Each drone lands','on its own home'])]
for i,(t,sub,c,body,gate) in enumerate(steps):
    y=68+i*146
    s+=[rect(30,y,940,116,'#30363d'),f'<rect x="30" y="{y+12}" width="5" height="92" rx="2" fill="{c}"/>',
        f'<circle cx="78" cy="{y+58}" r="22" fill="{c}"/>',text(78,y+65,str(i+1),19,'#0d1117',b=700),
        text(118,y+52,t,18,a='start',b=700),text(118,y+76,sub,12,MUTE,'start')]
    s+=[text(370,y+52+j*26,v,14,a='start') for j,v in enumerate(body)]
    s+=[rect(745,y+18,205,80,c,'#0d1117'),text(847,y+40,'Pass before moving on' if i<3 else 'Mission passed when',11,c,b=700)]
    s+=[text(847,y+64+j*19,v,13) for j,v in enumerate(gate)]
    if i<3: s.append(line(f'M78 {y+118} V{y+144}','n',GREY))
open(O+'bringup_sequence.svg','w').write('\n'.join(s+['</svg>']))
