"""PWS PID-analyse. Plaats naast simulation.py, autopilot.py en routes.json.
Geen vervangend vliegmodel: alle bewegingen komen uit simulation.step(dt).
"""
from __future__ import annotations

import csv
import hashlib
import importlib
import itertools
import json
import math
import sys
import threading
import traceback
from dataclasses import dataclass, asdict
from datetime import datetime
from pathlib import Path

DT = 0.025
LOOKAHEAD_TIME = 19.1
MIN_LOOKAHEAD_TIME = 5.0
MAX_LOOKAHEAD_TIME = 40.0
ANGLE_FIELD = "lookahead_angle_correction"
MAX_TURN_RATE = 3.0
OPT_SPEED = 100.0
VALIDATION_SPEEDS = (50.0, 150.0)
ARRIVAL_RADIUS = 100.0  # m; expliciete operationele definitie van aankomst
TOP_N = 3
# Controleer de namen in jullie simulation.py. Alleen bestaande velden wijzigen.
TURN_RATE_FIELDS = ('max_turn_rate', 'max_heading_rate', 'MAX_TURN_RATE', 'MAX_HEADING_RATE')
# 'north_cw': 0 = noord, 90 = oost; 'east_ccw': 0 = oost, 90 = noord.
HEADING_CONVENTION = 'north_cw'
# Pas deze namen aan als de actuele broncode andere variabelen gebruikt.
LOOKAHEAD_TIME_FIELD = 'lookahead_time'
LOOKAHEAD_DISTANCE_FIELD = 'lookahead_distance'
SEGMENT_FIELD = 'route_segment_index'

@dataclass(frozen=True)
class Config:
    id: str
    kp: float
    ki: float
    kd: float

CONFIGS = [Config(f'{i:02d}', *p) for i, p in enumerate(itertools.product(
    (0.25, 0.75, 1.50), (0.0, 0.01, 0.10), (0.0, 0.05)), 1)]
CONFIGS.append(Config('19', 0.50, 0.10, 0.05))

@dataclass(frozen=True)
class Route:
    id: str
    name: str
    points: tuple


def load_routes(path):
    data = json.loads(Path(path).read_text(encoding='utf-8-sig'))
    routes = []
    for i, entry in enumerate(data['routes'], 1):
        pts = tuple((float(x)*1000, float(y)*1000) for x, y in entry['waypoints'])
        if len(pts) < 2 or not all(math.isfinite(v) for p in pts for v in p):
            raise ValueError(f'Ongeldige route: {entry["name"]}')
        if any(a == b for a,b in zip(pts, pts[1:])):
            raise ValueError(f'Dubbele opeenvolgende waypoints: {entry["name"]}')
        routes.append(Route(f'R{i:02d}', str(entry['name']), pts))
    if not routes:
        raise ValueError('routes.json bevat geen routes.')
    return routes


def segments(points):
    return [(ax, ay, bx-ax, by-ay, (bx-ax)**2+(by-ay)**2)
            for (ax,ay),(bx,by) in zip(points, points[1:])]


def xte(x, y, segs):
    """Kleinste Euclidische afstand tot een eindig routesegment, in m."""
    best = math.inf
    for ax,ay,dx,dy,l2 in segs:
        u = max(0., min(1., ((x-ax)*dx+(y-ay)*dy)/l2)) if l2 else 0.
        best = min(best, (x-ax-u*dx)**2+(y-ay-u*dy)**2)
    return math.sqrt(best)


def angle_diff(a, b):
    return (a-b+180.) % 360. - 180.


def initial_heading(points):
    (ax,ay),(bx,by) = points[:2]
    if HEADING_CONVENTION == 'north_cw':
        return math.degrees(math.atan2(bx-ax, by-ay)) % 360
    if HEADING_CONVENTION == 'east_ccw':
        return math.degrees(math.atan2(by-ay, bx-ax)) % 360
    raise ValueError('Onbekende HEADING_CONVENTION')


def numeric(value):
    try:
        return math.isfinite(float(value)) and not isinstance(value, bool)
    except (ValueError, TypeError, OverflowError):
        return False


def fresh_simulation(project):
    # Nieuwe module per vlucht voorkomt achterblijvende integralen/regeltoestanden.
    project = Path(project).resolve()
    if str(project) in sys.path:
        sys.path.remove(str(project))
    sys.path.insert(0, str(project))
    for name in ('simulation', 'autopilot'):
        sys.modules.pop(name, None)
    sim = importlib.import_module('simulation')
    if Path(sim.__file__).resolve() != project / 'simulation.py':
        raise RuntimeError(f'Verkeerde simulation.py geladen: {sim.__file__}')
    sim.reset()
    return sim


def expected_lookahead(points, i, speed, angle_correction):
    """Onafhankelijke controle van de afgesproken look-ahead-formule."""
    if not angle_correction:
        return speed * LOOKAHEAD_TIME
    effective = MIN_LOOKAHEAD_TIME
    if 0 <= i < len(points)-2:
        a,b,c = points[i:i+3]
        u = (b[0]-a[0], b[1]-a[1]); v = (c[0]-b[0], c[1]-b[1])
        angle = math.degrees(math.atan2(abs(u[0]*v[1]-u[1]*v[0]), u[0]*v[0]+u[1]*v[1]))
        effective = max(MIN_LOOKAHEAD_TIME, min(MAX_LOOKAHEAD_TIME,
            LOOKAHEAD_TIME * math.tan(math.radians(min(angle,179.0)/2))))
    return speed * effective


def prepare(sim, route, cfg, speed, angle_correction):
    needed = ('x','y','heading','airspeed','target_speed','altitude',
              'target_altitude','target_heading','heading_pid','step',SEGMENT_FIELD,
              'route_waypoints','route_following','current_waypoint_index')
    missing = [k for k in needed if not hasattr(sim,k)]
    if missing:
        raise RuntimeError('Onbekende simulatie-interface, ontbreekt: '+', '.join(missing))
    pid = sim.heading_pid
    for field, val in zip(('Kp','Ki','Kd'), (cfg.kp,cfg.ki,cfg.kd)):
        if not hasattr(pid,field):
            raise RuntimeError(f'heading_pid.{field} ontbreekt.')
        setattr(pid,field,val)
    # Zelfde begincondities voor alle configuraties op een route.
    sim.x, sim.y = route.points[0]
    sim.heading = sim.target_heading = initial_heading(route.points)
    sim.airspeed = sim.target_speed = speed
    sim.altitude = sim.target_altitude = 1000.0
    if hasattr(sim,'vertical_speed'):
        sim.vertical_speed = 0.0
    sim.selected_route = route.name
    sim.route_waypoints = list(route.points)
    sim.current_waypoint_index = 0
    sim.route_following = True
    setattr(sim,SEGMENT_FIELD,0)
    # Wind is geen onderdeel van het simulatiemodel.
    turn_fields = []
    for field in TURN_RATE_FIELDS:
        if hasattr(sim,field) and numeric(getattr(sim,field)):
            setattr(sim,field,MAX_TURN_RATE); turn_fields.append(field)
    # Alleen parameters instellen, niet de door step() berekende afstand overschrijven.
    for field in (LOOKAHEAD_TIME_FIELD, LOOKAHEAD_DISTANCE_FIELD, ANGLE_FIELD,
                  'min_lookahead_time', 'max_lookahead_time'):
        if not hasattr(sim,field):
            raise RuntimeError(f'simulation.py mist {field}; volg de integratiestappen.')
    if not callable(getattr(sim,'calculate_lookahead',None)):
        raise RuntimeError('simulation.py mist calculate_lookahead(speed).')
    setattr(sim, ANGLE_FIELD, angle_correction)
    setattr(sim, LOOKAHEAD_TIME_FIELD, LOOKAHEAD_TIME)
    sim.min_lookahead_time = MIN_LOOKAHEAD_TIME
    sim.max_lookahead_time = MAX_LOOKAHEAD_TIME
    if hasattr(sim,'anticipation_factor'):
        sim.anticipation_factor = 1.0
    expected = expected_lookahead(route.points, 0, speed, angle_correction)
    actual = sim.calculate_lookahead(speed)
    if not numeric(actual) or not math.isclose(actual, expected, rel_tol=0.001, abs_tol=0.001):
        raise RuntimeError(f'calculate_lookahead wijkt af: {actual}, verwacht {expected}.')
    setattr(sim, LOOKAHEAD_DISTANCE_FIELD, float(actual))
    return turn_fields



def write_csv(path, rows, fields=None):
    path = Path(path)
    if fields is None:
        fields = list(rows[0]) if rows else []
    with path.open('w', encoding='utf-8-sig', newline='') as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader(); w.writerows(rows)


def save_graph(path, times, errors, title):
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    fig = Figure(figsize=(8,4.2), facecolor='white', layout='constrained')
    FigureCanvasAgg(fig)
    ax = fig.add_subplot()
    ax.plot(times, errors, color='#2563eb', linewidth=1.2)
    ax.set(title=title, xlabel='Simulatietijd (s)', ylabel='Absolute XTE (m)', ylim=(0,None))
    ax.grid(alpha=.22)
    fig.savefig(path, dpi=300)
    fig.savefig(Path(path).with_suffix('.svg'))


def run_flight(project, out, route, cfg, speed, phase, stop, export=True, angle_correction=True):
    sim = fresh_simulation(project)
    turn_fields = prepare(sim,route,cfg,speed,angle_correction)
    segs = segments(route.points)
    length = sum(math.sqrt(s[-1]) for s in segs)
    max_steps = math.ceil((3*length/speed+120)/DT)
    errors, times, distances = [], [], []
    max_rate, max_speed_error, max_look_error = 0., 0., 0.
    status = 'timeout'
    previous_heading = float(sim.heading)
    final_distance = math.dist((sim.x,sim.y),route.points[-1])
    for i in range(1,max_steps+1):
        if stop.is_set():
            status = 'afgebroken'; break
        previous_segment = int(getattr(sim,SEGMENT_FIELD))
        previous_speed = float(sim.airspeed)
        sim.step(DT)
        if not all(numeric(getattr(sim,k)) for k in ('x','y','heading','airspeed')):
            status = 'ongeldige toestand'; break
        heading = float(sim.heading)
        max_rate = max(max_rate, abs(angle_diff(heading,previous_heading))/DT)
        previous_heading = heading
        max_speed_error = max(max_speed_error,abs(float(sim.airspeed)-speed))
        actual = getattr(sim,LOOKAHEAD_DISTANCE_FIELD)
        if not numeric(actual):
            raise RuntimeError('Ongeldige look-ahead distance.')
        # Het actieve segment kan tijdens step() veranderen. Accepteer beide
        # opeenvolgende toestanden op de overgangstijdstap.
        expected = [expected_lookahead(route.points,j,v,angle_correction)
                    for j in (previous_segment,int(getattr(sim,SEGMENT_FIELD)))
                    for v in (previous_speed,float(sim.airspeed))]
        err = min(abs(float(actual)-d)/max(1.,abs(d)) for d in expected)
        max_look_error = max(max_look_error,err)
        if (not numeric(getattr(sim,LOOKAHEAD_TIME_FIELD)) or
            abs(float(getattr(sim,LOOKAHEAD_TIME_FIELD))-LOOKAHEAD_TIME)>1e-8 or
            getattr(sim,ANGLE_FIELD)!=angle_correction or
            sim.min_lookahead_time!=MIN_LOOKAHEAD_TIME or sim.max_lookahead_time!=MAX_LOOKAHEAD_TIME):
            raise RuntimeError('Look-aheadinstellingen veranderen tijdens de vlucht.')
        distances.append(float(actual))
        x,y = float(sim.x),float(sim.y)
        errors.append(xte(x,y,segs)); times.append(i*DT)
        final_distance = math.dist((x,y),route.points[-1])
        if int(getattr(sim,SEGMENT_FIELD)) >= len(route.points)-2 and final_distance <= ARRIVAL_RADIUS:
            status = 'voltooid'; break
    # Een vlucht buiten de afgesproken randvoorwaarden telt niet mee in de rangschikking.
    reasons = []
    if max_rate > MAX_TURN_RATE+.01: reasons.append('draaisnelheid > 3°/s')
    if max_speed_error > .1: reasons.append('snelheid wijkt > 0,1 m/s af')
    if max_look_error > .001: reasons.append('look-ahead wijkt > 0,1% af')
    if reasons and status == 'voltooid': status = 'ongeldige randvoorwaarden'
    total = math.fsum(errors)
    n = len(errors)
    folder = Path(out)/phase/route.id/f'{speed:g}ms'/f'test_{cfg.id}'
    folder.mkdir(parents=True,exist_ok=True)
    graph = folder/'xte.png'
    raw = folder/'xte.csv'
    if export:
        write_csv(raw, ({'time_s': t, 'absolute_xte_m':e,'lookahead_distance_m':d} for t,e,d in zip(times,errors,distances)), ['time_s','absolute_xte_m','lookahead_distance_m'])
        save_graph(graph,times,errors,f'{route.name} | test {cfg.id} | {speed:g} m/s\nKp={cfg.kp:g}, Ki={cfg.ki:g}, Kd={cfg.kd:g} | {status}')
    row = {'phase':phase,'route_id':route.id,'route':route.name,'test':cfg.id,
           'kp':cfg.kp,'ki':cfg.ki,'kd':cfg.kd,'speed_m_s':speed,'lookahead_s':LOOKAHEAD_TIME,
           'status':status,'notes':'; '.join(reasons),'samples':n,'duration_s':n*DT,
           'mean_xte_m':total/n if n else None,'sum_xte_m':total if n else None,
           'iae_m_s':total*DT if n else None,'max_xte_m':max(errors) if n else None,
           'final_distance_m':final_distance,'max_turn_deg_s':max_rate,
           'max_speed_error_m_s':max_speed_error,'max_lookahead_relative_error':max_look_error,
           'wind_model':'niet gemodelleerd','turn_rate_fields':','.join(turn_fields),
           'lookahead_model':'snelheid_hoek' if angle_correction else 'snelheid',
           'min_effective_distance_m':min(distances) if distances else None,
           'max_effective_distance_m':max(distances) if distances else None,
           'data_file':str(raw.relative_to(out)),'graph_file':str(graph.relative_to(out))}
    return row


def rank_results(rows,routes):
    ranking = []
    for cfg in CONFIGS:
        group = [r for r in rows if r['phase']=='optimalisatie' and r['test']==cfg.id]
        ok = [r for r in group if r['status']=='voltooid' and r['mean_xte_m'] is not None]
        complete = len(ok)==len(routes) and {r['route_id'] for r in ok}=={r.id for r in routes}
        ranking.append({'test':cfg.id,'kp':cfg.kp,'ki':cfg.ki,'kd':cfg.kd,
                        'completed_routes':len(ok),'required_routes':len(routes),
                        'eligible':complete,
                        'mean_route_mae_m':math.fsum(r['mean_xte_m'] for r in ok)/len(ok) if complete else None,
                        'sum_xte_m':math.fsum(r['sum_xte_m'] for r in ok) if complete else None,
                        'pooled_mae_m':math.fsum(r['sum_xte_m'] for r in ok)/sum(r['samples'] for r in ok) if complete else None})
    ranking.sort(key=lambda r:(not r['eligible'],r['mean_route_mae_m'] if r['eligible'] else math.inf,r['test']))
    for i,r in enumerate(ranking,1): r['rank'] = i if r['eligible'] else None
    return ranking


def execute(project, out, stop, notify=lambda *a:None, angle_correction=True):
    project, out = Path(project).resolve(), Path(out).resolve()
    for name in ('simulation.py','autopilot.py','routes.json'):
        if not (project/name).is_file(): raise FileNotFoundError(f'Ontbreekt: {project/name}')
    routes = load_routes(project/'routes.json')
    out.mkdir(parents=True,exist_ok=False)
    manifest = {'dt_s':DT,'lookahead_s':LOOKAHEAD_TIME,'max_turn_deg_s':MAX_TURN_RATE,
                'lookahead_model':'snelheid_hoek' if angle_correction else 'snelheid',
                'min_lookahead_s':MIN_LOOKAHEAD_TIME,'max_lookahead_s':MAX_LOOKAHEAD_TIME,
                'opt_speed_m_s':OPT_SPEED,'validation_speeds_m_s':VALIDATION_SPEEDS,
                'arrival_radius_m':ARRIVAL_RADIUS,'timeout':'3 * routelengte / snelheid + 120 s',
                'wind_model':'niet gemodelleerd','altitude_m':1000,'heading_convention':HEADING_CONVENTION,
                'xte_definition':'Minimumafstand tot eindige segmenten van de volledige geplande route',
                'ranking':'Ongewogen gemiddelde van route-MAE; alleen volledig geldige configuraties',
                'sources_sha256':{n:hashlib.sha256((project/n).read_bytes()).hexdigest() for n in ('simulation.py','autopilot.py','routes.json','flight_logger.py') if (project/n).is_file()},
                'analysis_sha256':hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                'routes':[asdict(r) for r in routes],'configs':[asdict(c) for c in CONFIGS],
                'status':'bezig'}
    def save_manifest(): (out/'manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2),encoding='utf-8')
    save_manifest()
    rows=[]; ranking=[]
    def do_jobs(jobs,phase):
        for idx,(route,cfg,speed) in enumerate(jobs,1):
            if stop.is_set(): break
            notify('progress',phase,idx,len(jobs),f'{route.name} · test {cfg.id} · {speed:g} m/s')
            row=run_flight(project,out,route,cfg,speed,phase,stop,angle_correction=angle_correction)
            rows.append(row); write_csv(out/'summary.csv',rows)
            notify('flight',row)
    try:
        do_jobs([(r,c,OPT_SPEED) for c in CONFIGS for r in routes],'optimalisatie')
        ranking=rank_results(rows,routes)
        write_csv(out/'ranking.csv',ranking); notify('ranking',ranking)
        if not stop.is_set():
            ids=[r['test'] for r in ranking if r['eligible']][:TOP_N]
            if ids:
                if '19' not in ids: ids.append('19')
                manifest['validation_tests']=ids; save_manifest()
                do_jobs([(r,c,s) for s in VALIDATION_SPEEDS for c in CONFIGS if c.id in ids for r in routes],'validatie')
            else: manifest['validation_note']='Geen configuratie voltooide alle routes onder geldige randvoorwaarden.'
        manifest['status']='afgebroken' if stop.is_set() else 'gereed'
    except Exception:
        manifest['status']='fout'; manifest['error']=traceback.format_exc(); raise
    finally:
        save_manifest()
    return rows,ranking


def main():
    try:
        from PySide6.QtCore import QThread, Signal, Qt
        from PySide6.QtWidgets import (QApplication,QMainWindow,QWidget,QVBoxLayout,QHBoxLayout,
            QLabel,QPushButton,QLineEdit,QFileDialog,QProgressBar,QTableWidget,QTableWidgetItem,
            QTabWidget,QSplitter,QMessageBox,QHeaderView,QComboBox)
        import pyqtgraph as pg
        import matplotlib
    except ImportError as e:
        raise SystemExit(f'Ontbrekende bibliotheek: {e}\nInstalleer: python -m pip install PySide6 pyqtgraph matplotlib')

    class Worker(QThread):
        event = Signal(object)
        done = Signal(str)
        failed = Signal(str)
        def __init__(self, project, out, angle_correction):
            super().__init__(); self.project=project; self.out=out; self.stop=threading.Event(); self.angle_correction=angle_correction
        def run(self):
            try:
                execute(self.project,self.out,self.stop,lambda *a:self.event.emit(a),self.angle_correction)
                self.done.emit('Afgebroken' if self.stop.is_set() else 'Analyse afgerond')
            except Exception:
                self.failed.emit(traceback.format_exc())

    class Window(QMainWindow):
        def __init__(self):
            super().__init__(); self.setWindowTitle('PWS Flight Simulator | PID-analyse'); self.resize(1250,800)
            self.worker=None; self.rows=[]; self.out=None
            root=QWidget(); self.setCentralWidget(root); layout=QVBoxLayout(root)
            title=QLabel('PID-analyse'); title.setStyleSheet('font-size: 24px; font-weight: bold;'); layout.addWidget(title)
            layout.addWidget(QLabel('19 configuraties  |  referentie-look-ahead 19,1 s  |  100 m/s optimalisatie  |  50 en 150 m/s validatie  |  zonder windmodel'))
            mode_line=QHBoxLayout(); layout.addLayout(mode_line)
            mode_line.addWidget(QLabel('Look-aheadmodel:'))
            self.mode=QComboBox(); self.mode.addItem('Snelheid + bochthoek',True); self.mode.addItem('Alleen snelheid',False); mode_line.addWidget(self.mode,1)
            line=QHBoxLayout(); layout.addLayout(line)
            line.addWidget(QLabel('Projectmap:'))
            self.project=QLineEdit(str(Path(__file__).resolve().parent)); line.addWidget(self.project,1)
            browse=QPushButton('Kiezen…'); browse.clicked.connect(self.browse); line.addWidget(browse)
            self.start=QPushButton('Start analyse'); self.start.clicked.connect(self.run_analysis); line.addWidget(self.start)
            self.cancel=QPushButton('Stop'); self.cancel.setEnabled(False); self.cancel.clicked.connect(self.cancel_run); line.addWidget(self.cancel)
            self.open=QPushButton('Resultatenmap'); self.open.setEnabled(False); self.open.clicked.connect(self.open_folder); line.addWidget(self.open)
            self.progress=QProgressBar(); layout.addWidget(self.progress)
            self.status=QLabel('Gereed. Kies de map met simulation.py, autopilot.py en routes.json.'); self.status.setWordWrap(True); layout.addWidget(self.status)
            split=QSplitter(Qt.Orientation.Vertical); layout.addWidget(split,1)
            tabs=QTabWidget(); split.addWidget(tabs)
            self.flights=QTableWidget(0,10); self.flights.setHorizontalHeaderLabels(['Fase','Route','Test','Kp','Ki','Kd','m/s','Gem. XTE (m)','Som XTE (m)','Status']); tabs.addTab(self.flights,'Vluchten')
            self.ranks=QTableWidget(0,8); self.ranks.setHorizontalHeaderLabels(['Rang','Test','Kp','Ki','Kd','Routes voltooid','Gem. route-XTE (m)','Som XTE (m)']); tabs.addTab(self.ranks,'Rangschikking')
            for table in (self.flights,self.ranks):
                table.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
                table.setSelectionBehavior(QTableWidget.SelectionBehavior.SelectRows)
                table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.ResizeToContents)
                table.horizontalHeader().setStretchLastSection(True)
            self.flights.currentCellChanged.connect(self.show_flight)
            self.plot=pg.PlotWidget(background='#10151e'); self.plot.setLabel('left','Absolute XTE',units='m'); self.plot.setLabel('bottom','Simulatietijd',units='s'); self.plot.showGrid(x=True,y=True,alpha=.2); self.plot.setTitle('Selecteer een vlucht in de tabel'); split.addWidget(self.plot); split.setSizes([350,400])
            self.setStyleSheet('QWidget {background:#151922;color:#e5e7eb;font-size:13px;} QLineEdit,QTableWidget {background:#10151e;border:1px solid #394150;} QPushButton {background:#26364b;border:1px solid #41516a;padding:8px;border-radius:4px;} QPushButton:disabled {color:#687386;} QHeaderView::section {background:#263244;color:#e5e7eb;padding:6px;border:0;} QProgressBar {border:1px solid #394150;text-align:center;} QProgressBar::chunk {background:#2563eb;}')
        def browse(self):
            path=QFileDialog.getExistingDirectory(self,'Kies projectmap',self.project.text())
            if path: self.project.setText(path)
        def run_analysis(self):
            project=Path(self.project.text()).expanduser().resolve()
            missing=[n for n in ('simulation.py','autopilot.py','routes.json') if not (project/n).is_file()]
            if missing:
                QMessageBox.warning(self,'Bestanden ontbreken',', '.join(missing)); return
            self.rows=[]; self.flights.setRowCount(0); self.ranks.setRowCount(0); self.plot.clear()
            angle_correction=bool(self.mode.currentData())
            tag='snelheid_hoek' if angle_correction else 'snelheid'
            self.out=project/'analysis_results'/(datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'_'+tag)
            self.worker=Worker(project,self.out,angle_correction); self.worker.event.connect(self.on_event); self.worker.done.connect(self.on_done); self.worker.failed.connect(self.on_failure)
            self.worker.finished.connect(self.on_finished)
            self.mode.setEnabled(False); self.start.setEnabled(False); self.cancel.setEnabled(True); self.open.setEnabled(False); self.progress.setRange(0,0)
            self.status.setText('Analyse wordt uitgevoerd…'); self.worker.start()
        def cancel_run(self):
            if self.worker: self.worker.stop.set(); self.cancel.setEnabled(False); self.status.setText('Stopverzoek ontvangen…')
        def open_folder(self):
            from PySide6.QtGui import QDesktopServices
            from PySide6.QtCore import QUrl
            if self.out and self.out.exists(): QDesktopServices.openUrl(QUrl.fromLocalFile(str(self.out)))
        @staticmethod
        def fill(table,row,vals):
            for col,val in enumerate(vals):
                if val is None: val='—'
                elif isinstance(val,float): val=f'{val:.3f}'.rstrip('0').rstrip('.')
                table.setItem(row,col,QTableWidgetItem(str(val)))
        def on_event(self,event):
            kind,*data=event
            if kind=='progress':
                phase,i,n,label=data; self.progress.setRange(0,n); self.progress.setValue(i-1); self.status.setText(f'{phase.capitalize()} {i}/{n}: {label}')
            elif kind=='flight':
                r=data[0]; i=len(self.rows); self.rows.append(r); self.flights.insertRow(i)
                self.fill(self.flights,i,[r[k] for k in ('phase','route','test','kp','ki','kd','speed_m_s','mean_xte_m','sum_xte_m','status')]); self.progress.setValue(self.progress.value()+1)
                if i==0: self.flights.selectRow(i); self.show_flight(i,0,-1,-1)
            elif kind=='ranking':
                ranks=data[0]; self.ranks.setRowCount(len(ranks))
                for i,r in enumerate(ranks): self.fill(self.ranks,i,[r['rank'],r['test'],r['kp'],r['ki'],r['kd'],f"{r['completed_routes']}/{r['required_routes']}",r['mean_route_mae_m'],r['sum_xte_m']])
        def show_flight(self,row,*_):
            if row<0 or row>=len(self.rows): return
            r=self.rows[row]; ts=[]; xs=[]
            with (self.out/r['data_file']).open(encoding='utf-8-sig',newline='') as f:
                for p in csv.DictReader(f): ts.append(float(p['time_s'])); xs.append(float(p['absolute_xte_m']))
            self.plot.clear(); self.plot.plot(ts,xs,pen=pg.mkPen('#3b82f6',width=2)); self.plot.setTitle(f"{r['route']} | test {r['test']} | {r['speed_m_s']:g} m/s | {r['status']}"); self.plot.enableAutoRange()
        def on_done(self,message): self.status.setText(f'{message}. Resultaten: {self.out}')
        def on_failure(self,message):
            self.status.setText('Analyse gestopt door een fout. Eventuele gedeeltelijke resultaten blijven opgeslagen.'); QMessageBox.critical(self,'Analysefout',message)
        def on_finished(self):
            self.mode.setEnabled(True); self.start.setEnabled(True); self.cancel.setEnabled(False); self.open.setEnabled(bool(self.out and self.out.exists()))
            if self.progress.maximum()==0: self.progress.setRange(0,1)
        def closeEvent(self,event):
            if self.worker and self.worker.isRunning():
                self.cancel_run(); event.ignore(); self.status.setText('Analyse stopt; sluit het venster opnieuw zodra de test is beëindigd.')
            else: event.accept()

    app=QApplication(sys.argv); window=Window(); window.show(); sys.exit(app.exec())

if __name__=='__main__':
    main()
