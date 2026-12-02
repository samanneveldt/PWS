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
MAX_TEST_DURATION = 1800.0  # s; extra absolute grens bovenop route-afhankelijke timeout
SCAN_VALUES = {
    'kp': tuple(round(i/10, 4) for i in range(1,16)),
    'ki': tuple(round(i/100, 4) for i in range(15)),
    'kd': tuple(round(i/100, 4) for i in range(15)),
}
# Voorgestelde testinstellingen voor hoofdstuk 10 (aanpasbaar).
BASE_ALTITUDE = 1000.0
BASE_HEADING = 90.0
STATE_DURATION = 60.0
STEP_TIME = 10.0
CORRECTION_DURATION = 180.0  # totale duur inclusief 10 s vóór de stap
ALTITUDE_STEP = 500.0
HEADING_STEP = 90.0
ALT_TOL = 5.0  # m
HEADING_TOL = 1.0  # graden
SETTLE_HOLD = 10.0  # minimaal 10 s binnen tolerantie, daarna tot meeteinde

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


def build_configs(search_mode, baseline):
    """19-grid en/of 15 waarden per parameter, overige parameters constant.
    Hergebruik identieke combinaties; bewaar welke scanwaarden erbij horen.
    """
    if search_mode not in ('grid','scan','both'):
        raise ValueError('Onbekende zoekmethode')
    configs = list(CONFIGS) if search_mode in ('grid','both') else []
    known = {(c.kp,c.ki,c.kd):c for c in configs}
    membership = []
    if search_mode in ('scan','both'):
        base = (baseline.kp,baseline.ki,baseline.kd)
        for j,(param,values) in enumerate(SCAN_VALUES.items()):
            values = list(values)
            if base[j] not in values:
                # Houd 15 unieke waarden inclusief de gekozen referentie.
                values[min(range(len(values)),key=lambda i:abs(values[i]-base[j]))] = base[j]
            for i,value in enumerate(sorted(values),1):
                gains = list(base); gains[j]=value; gains=tuple(gains)
                if gains not in known:
                    cfg=Config(f'{param.upper()}{i:02d}',*gains)
                    configs.append(cfg); known[gains]=cfg
                membership.append({'parameter':param,'value':value,'test':known[gains].id})
    return configs,membership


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


def active_xte(x, y, segs, index):
    """Getekende afstand tot de oneindige drager van het actieve segment."""
    if not 0 <= index < len(segs):
        return None
    ax, ay, dx, dy, l2 = segs[index]
    return (dx*(y-ay)-dy*(x-ax))/math.sqrt(l2)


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


def save_graph(path, times, errors, title, ylabel="Absolute XTE (m)", signed=False, target=None):
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    fig = Figure(figsize=(8,4.2), facecolor='white', layout='constrained')
    FigureCanvasAgg(fig)
    ax = fig.add_subplot()
    ax.plot(times, errors, color='#2563eb', linewidth=1.2)
    ax.set(title=title, xlabel='Simulatietijd (s)', ylabel=ylabel)
    if not signed: ax.set_ylim(bottom=0)
    if target is not None: ax.plot(times,target,'--',color='#15803d',label='Gewenst'); ax.legend()
    if signed: ax.axhline(0,color='#777777',linewidth=.7)
    ax.grid(alpha=.22)
    fig.savefig(path, dpi=300)
    fig.savefig(Path(path).with_suffix('.svg'))


def save_route_graph(path, planned, flown, title):
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    fig = Figure(figsize=(8,4.2), facecolor='white', layout='constrained')
    FigureCanvasAgg(fig)
    ax = fig.add_subplot()
    ax.plot([x/1000 for x,y in planned],[y/1000 for x,y in planned], '--', color='#15803d', linewidth=1.2, marker='o', markersize=3, label='Geplande route')
    ax.plot([x/1000 for x,y in flown],[y/1000 for x,y in flown],color='#2563eb',linewidth=1.2,label='Gevlogen route')
    ax.set(title=title,xlabel='Oost-West (km)',ylabel='Zuid-Noord (km)')
    ax.set_aspect('equal', adjustable='datalim')
    ax.grid(alpha=.22); ax.legend()
    fig.savefig(path,dpi=300); fig.savefig(Path(path).with_suffix('.svg'))


def run_flight(project, out, route, cfg, speed, phase, stop, export=True, angle_correction=True, max_duration=MAX_TEST_DURATION):
    sim = fresh_simulation(project)
    turn_fields = prepare(sim,route,cfg,speed,angle_correction)
    segs = segments(route.points)
    length = sum(math.sqrt(s[-1]) for s in segs)
    max_steps = max(1, math.floor(min(3*length/speed+120, max_duration)/DT + 1e-9))
    positions = []
    errors, times, distances, signed_errors, segment_indices = [], [], [], [], []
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
        positions.append((x,y))
        errors.append(xte(x,y,segs)); times.append(i*DT)
        idx = int(getattr(sim,SEGMENT_FIELD))
        # Na voltooiing kan de index één voorbij het laatste segment staan.
        if idx == len(segs) and not sim.route_following: idx = len(segs)-1
        segment_indices.append(idx)
        signed_errors.append(active_xte(x,y,segs,idx))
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
        write_csv(raw, ({'time_s': t, 'absolute_xte_m':e,'lookahead_distance_m':d,
                         'active_segment_index':idx,'signed_active_xte_m':a,
                         'absolute_active_xte_m':abs(a) if a is not None else None,'x_m':pos[0],'y_m':pos[1]}
                         for t,e,d,idx,a,pos in zip(times,errors,distances,segment_indices,signed_errors,positions)),
                  ['time_s','absolute_xte_m','lookahead_distance_m','active_segment_index','signed_active_xte_m','absolute_active_xte_m','x_m','y_m'])
        save_graph(graph,times,errors,f'{route.name} | test {cfg.id} | {speed:g} m/s\nKp={cfg.kp:g}, Ki={cfg.ki:g}, Kd={cfg.kd:g} | {status}')
        save_graph(folder/'xte_active.png', times, [a if a is not None else math.nan for a in signed_errors],
                   f'{route.name} | test {cfg.id} | {speed:g} m/s | actief segment', 'Getekende XTE (m)', True)
        save_graph(folder/'xte_active_abs.png',times,[abs(a) if a is not None else math.nan for a in signed_errors],f'{route.name} | test {cfg.id} | {speed:g} m/s | actief segment','Absolute XTE actief segment (m)')
        save_route_graph(folder/'route.png',route.points,[route.points[0],*positions],f'{route.name} | test {cfg.id} | {speed:g} m/s\nKp={cfg.kp:g}, Ki={cfg.ki:g}, Kd={cfg.kd:g} | {status}')
    active_valid = [a for a in signed_errors if a is not None]
    active_n = len(active_valid)
    row = {'phase':phase,'route_id':route.id,'route':route.name,'test':cfg.id,
           'kp':cfg.kp,'ki':cfg.ki,'kd':cfg.kd,'speed_m_s':speed,'lookahead_s':LOOKAHEAD_TIME,
           'status':status,'notes':'; '.join(reasons),'samples':n,'duration_s':n*DT,
           'mean_xte_m':total/n if n else None,'sum_xte_m':total if n else None,
           'iae_m_s':total*DT if n else None,'max_xte_m':max(errors) if n else None,
           'active_samples':active_n,'mean_active_xte_m':math.fsum(abs(a) for a in active_valid)/active_n if active_n else None,
           'sum_active_xte_m':math.fsum(abs(a) for a in active_valid) if active_n else None,
           'iae_active_m_s':math.fsum(abs(a) for a in active_valid)*DT if active_n else None,
           'max_active_xte_m':max(map(abs,active_valid)) if active_n else None,
           'final_distance_m':final_distance,'max_turn_deg_s':max_rate,
           'max_speed_error_m_s':max_speed_error,'max_lookahead_relative_error':max_look_error,
           'wind_model':'niet gemodelleerd','turn_rate_fields':','.join(turn_fields),
           'lookahead_model':'snelheid_hoek' if angle_correction else 'snelheid',
           'min_effective_distance_m':min(distances) if distances else None,
           'max_effective_distance_m':max(distances) if distances else None,
           'max_test_duration_s':max_steps*DT,'data_file':str(raw.relative_to(out)),'graph_file':str(graph.relative_to(out)),'route_graph_file':str((folder/'route.png').relative_to(out))}
    return row


def rank_results(rows,routes, metric='mean_active_xte_m', configs=CONFIGS):
    ranking = []
    for cfg in configs:
        group = [r for r in rows if r['phase']=='optimalisatie' and r['test']==cfg.id]
        ok = [r for r in group if r['status']=='voltooid' and r.get(metric) is not None and (metric != 'mean_active_xte_m' or r['active_samples']==r['samples'])]
        complete = len(ok)==len(routes) and {r['route_id'] for r in ok}=={r.id for r in routes}
        ranking.append({'test':cfg.id,'kp':cfg.kp,'ki':cfg.ki,'kd':cfg.kd,
                        'completed_routes':len(ok),'required_routes':len(routes),
                        'eligible':complete,
                        'mean_route_mae_m':math.fsum(r[metric] for r in ok)/len(ok) if complete else None,
                        'sum_xte_m':math.fsum(r['sum_active_xte_m' if metric=='mean_active_xte_m' else 'sum_xte_m'] for r in ok) if complete else None,
                        'pooled_mae_m':math.fsum(r['sum_active_xte_m' if metric=='mean_active_xte_m' else 'sum_xte_m'] for r in ok)/sum(r['samples'] for r in ok) if complete else None})
    ranking.sort(key=lambda r:(not r['eligible'],r['mean_route_mae_m'] if r['eligible'] else math.inf,r['test']))
    for i,r in enumerate(ranking,1): r['rank'] = i if r['eligible'] else None
    return ranking


def metrics(values):
    n=len(values)
    return {'mae':math.fsum(map(abs,values))/n if n else None,
            'max_abs':max(map(abs,values)) if n else None,
            'sum_abs':math.fsum(map(abs,values)) if n else None}


def step_metrics(times, errors, step, tol, hold=SETTLE_HOLD):
    """Fout = gewenst - actueel; step heeft het teken van de gewenste verandering."""
    after=[(t,e) for t,e in zip(times,errors) if t>=STEP_TIME]
    if not after or step==0: return None,None
    sign=1 if step>0 else -1
    overshoot=max(0.0,max(-sign*e for _,e in after))
    # Eerste tijd waarna alle resterende samples binnen tolerantie liggen.
    last_bad=max((i for i,(_,e) in enumerate(after) if abs(e)>tol),default=-1)
    start=last_bad+1
    settling=None
    if start<len(after) and after[-1][0]-after[start][0]>=hold-1e-8:
        settling=max(0.0,after[start][0]-STEP_TIME)
    return overshoot,settling


def run_state_test(project,out,scenario,cfg,stop):
    sim=fresh_simulation(project)
    needed=('x','y','heading','target_heading','altitude','target_altitude','airspeed','target_speed','heading_pid','route_following','step')
    missing=[k for k in needed if not hasattr(sim,k)]
    if missing: raise RuntimeError('10.2/10.3: ontbreekt in simulation.py: '+', '.join(missing))
    sim.route_following=False
    if hasattr(sim,'route_waypoints'): sim.route_waypoints=[]
    if hasattr(sim,'route_segment_index'): sim.route_segment_index=0
    if hasattr(sim,'current_waypoint_index'): sim.current_waypoint_index=0
    if hasattr(sim,'selected_route'): sim.selected_route=None
    sim.x=sim.y=0.0
    sim.airspeed=sim.target_speed=OPT_SPEED
    sim.altitude=sim.target_altitude=BASE_ALTITUDE
    if hasattr(sim,'vertical_speed'): sim.vertical_speed=0.0
    heading0=350.0 if scenario=='koers_360' else BASE_HEADING
    sim.heading=sim.target_heading=heading0
    for k,v in zip(('Kp','Ki','Kd'),(cfg.kp,cfg.ki,cfg.kd)):
        if not hasattr(sim.heading_pid,k): raise RuntimeError('heading_pid mist '+k)
        setattr(sim.heading_pid,k,v)
    altitude_gains={k:getattr(sim.altitude_pid,k,None) for k in ('Kp','Ki','Kd')} if hasattr(sim,'altitude_pid') else {}
    turn_fields=[]
    for k in TURN_RATE_FIELDS:
        if hasattr(sim,k) and numeric(getattr(sim,k)): setattr(sim,k,MAX_TURN_RATE); turn_fields.append(k)
    duration=STATE_DURATION if scenario=='behoud' else CORRECTION_DURATION
    samples=[]; status='voltooid'; rate=0.0
    last_heading=heading0
    for i in range(1,round(duration/DT)+1):
        if stop.is_set(): status='afgebroken'; break
        t=(i-1)*DT
        if t>=STEP_TIME-1e-9:
            if scenario=='hoogte_stap': sim.target_altitude=BASE_ALTITUDE+ALTITUDE_STEP
            if scenario=='koers_stap': sim.target_heading=(heading0+HEADING_STEP)%360
            if scenario=='koers_360': sim.target_heading=10.0
        expected_h=float(sim.target_altitude); expected_p=float(sim.target_heading)
        sim.step(DT)
        if not all(numeric(getattr(sim,k)) for k in ('heading','altitude','airspeed','target_heading','target_altitude')):
            status='ongeldige toestand'; break
        if sim.route_following or abs(sim.target_altitude-expected_h)>1e-6 or abs(angle_diff(sim.target_heading,expected_p))>1e-6:
            status='setpoint/route gewijzigd'; break
        rate=max(rate,abs(angle_diff(sim.heading,last_heading))/DT); last_heading=sim.heading
        samples.append({'time_s':i*DT,'altitude_m':float(sim.altitude),'target_altitude_m':expected_h,'altitude_error_m':expected_h-float(sim.altitude),
                        'heading_deg':float(sim.heading),'target_heading_deg':expected_p,'heading_error_deg':angle_diff(expected_p,float(sim.heading)),
                        'speed_m_s':float(sim.airspeed),'speed_error_m_s':OPT_SPEED-float(sim.airspeed)})
    folder=Path(out)/('10_2' if scenario=='behoud' else '10_3')/scenario
    folder.mkdir(parents=True,exist_ok=True)
    raw=folder/'data.csv'
    fields=['time_s','altitude_m','target_altitude_m','altitude_error_m','heading_deg','target_heading_deg','heading_error_deg','speed_m_s','speed_error_m_s']
    write_csv(raw,samples,fields)
    times=[r['time_s'] for r in samples]
    errors_h=[r['altitude_error_m'] for r in samples]; errors_p=[r['heading_error_deg'] for r in samples]
    # Post-step only for response metrics; pre-step included in exported time series.
    mask=[i for i,t in enumerate(times) if t>STEP_TIME+1e-9] if scenario!='behoud' else list(range(len(times)))
    h=metrics([errors_h[i] for i in mask]); p=metrics([errors_p[i] for i in mask]); speed_stats=metrics([samples[i]['speed_error_m_s'] for i in mask])
    h_o,h_s=step_metrics([times[i] for i in mask],[errors_h[i] for i in mask],ALTITUDE_STEP,ALT_TOL) if scenario=='hoogte_stap' else (None,None)
    p_o,p_s=step_metrics([times[i] for i in mask],[errors_p[i] for i in mask],20.0 if scenario=='koers_360' else HEADING_STEP,HEADING_TOL) if scenario.startswith('koers_') else (None,None)
    if status=='voltooid' and (rate>MAX_TURN_RATE+.01 or any(abs(r['speed_error_m_s'])>.1 for r in samples)): status='ongeldige randvoorwaarden'
    if status!='voltooid': h_s=p_s=None
    save_graph(folder/'hoogtefout.png',times,errors_h,scenario+' | hoogtefout','Hoogtefout (m)',True)
    save_graph(folder/'koersfout.png',times,errors_p,scenario+' | koersfout','Koersfout (°)',True)
    save_graph(folder/'hoogte.png',times,[r['altitude_m'] for r in samples],scenario+' | hoogte','Hoogte (m)',True,[r['target_altitude_m'] for r in samples])
    # Ontvouw de heading om een kunstmatige sprong bij 360° te voorkomen.
    def unwrap(values,initial):
        result=[]; prev=initial; accum=initial
        for v in values: accum+=angle_diff(v,prev); result.append(accum); prev=v
        return result
    save_graph(folder/'koers.png',times,unwrap([r['heading_deg'] for r in samples],heading0),scenario+' | koers','Koers (°; doorlopend)',True,unwrap([r['target_heading_deg'] for r in samples],heading0))
    return {'scenario':scenario,'chapter':'10.2' if scenario=='behoud' else '10.3','status':status,'samples':len(samples),'duration_s':len(samples)*DT,
            'heading_kp':cfg.kp,'heading_ki':cfg.ki,'heading_kd':cfg.kd,'altitude_pid':json.dumps(altitude_gains),
            'height_mae_m':h['mae'],'height_max_m':h['max_abs'],'heading_mae_deg':p['mae'],'heading_max_deg':p['max_abs'],
            'height_overshoot_m':h_o,'height_settling_s':h_s,'heading_overshoot_deg':p_o,'heading_settling_s':p_s,'speed_mae_m_s':speed_stats['mae'],'speed_max_m_s':speed_stats['max_abs'],
            'max_turn_deg_s':rate,'data_file':str(raw.relative_to(out))}


def execute(project, out, stop, notify=lambda *a:None, angle_correction=True, suite='all', metric='mean_active_xte_m', fixed_cfg=None, search_mode='both', max_duration=MAX_TEST_DURATION):
    project, out = Path(project).resolve(), Path(out).resolve()
    for name in ('simulation.py','autopilot.py','routes.json'):
        if not (project/name).is_file(): raise FileNotFoundError(f'Ontbreekt: {project/name}')
    routes = load_routes(project/'routes.json')
    fixed_cfg = fixed_cfg or CONFIGS[-1]
    if not numeric(max_duration) or max_duration < DT: raise ValueError("Ongeldige maximale testduur")
    configs, membership = build_configs(search_mode,fixed_cfg)
    out.mkdir(parents=True,exist_ok=False)
    manifest = {'dt_s':DT,'lookahead_s':LOOKAHEAD_TIME,'max_turn_deg_s':MAX_TURN_RATE,
                'lookahead_model':'snelheid_hoek' if angle_correction else 'snelheid',
                'min_lookahead_s':MIN_LOOKAHEAD_TIME,'max_lookahead_s':MAX_LOOKAHEAD_TIME,
                'opt_speed_m_s':OPT_SPEED,'validation_speeds_m_s':VALIDATION_SPEEDS,
                'arrival_radius_m':ARRIVAL_RADIUS,'timeout':'min(3 * routelengte / snelheid + 120 s, max_test_duration_s)', 'max_test_duration_s':max_duration,
                'wind_model':'niet gemodelleerd','altitude_m':1000,'heading_convention':HEADING_CONVENTION,
                'suite':suite,'fixed_heading_pid':asdict(fixed_cfg),'ranking_metric':metric,
                'state_tests':{'initial_altitude_m':BASE_ALTITUDE,'initial_heading_deg':BASE_HEADING,'duration_s':STATE_DURATION,'step_time_s':STEP_TIME,'correction_duration_s':CORRECTION_DURATION,'altitude_step_m':ALTITUDE_STEP,'heading_step_deg':HEADING_STEP,'altitude_tolerance_m':ALT_TOL,'heading_tolerance_deg':HEADING_TOL,'settle_hold_s':SETTLE_HOLD},
                'xte_definition':'absolute_xte_m: minimumafstand tot eindige segmenten van volledige route; signed_active_xte_m: getekende afstand tot drager actief segment; absolute_active_xte_m: absolute waarde daarvan',
                'ranking':'Ongewogen gemiddelde van route-MAE; alleen volledig geldige configuraties',
                'sources_sha256':{n:hashlib.sha256((project/n).read_bytes()).hexdigest() for n in ('simulation.py','autopilot.py','routes.json','flight_logger.py') if (project/n).is_file()},
                'analysis_sha256':hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                'routes':[asdict(r) for r in routes],'configs':[asdict(c) for c in configs], 'search_mode':search_mode, 'scan_membership':membership,
                'status':'bezig'}
    def save_manifest(): (out/'manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2),encoding='utf-8')
    save_manifest()
    rows=[]; ranking=[]; state_rows=[]; comparison=[]
    def do_jobs(jobs,phase,model, destination=rows):
        for idx,(route,cfg,speed) in enumerate(jobs,1):
            if stop.is_set(): break
            notify('progress',phase,idx,len(jobs),f'{route.name} · test {cfg.id} · {speed:g} m/s')
            row=run_flight(project,out,route,cfg,speed,phase,stop,angle_correction=model,max_duration=max_duration)
            destination.append(row)
            write_csv(out/('summary.csv' if destination is rows else 'route_comparison.csv'),destination)
            notify('flight',row)
    try:
        if suite in ('all','state','correction'):
            scenarios = []
            if suite in ('all','state'): scenarios.append('behoud')
            if suite in ('all','correction'): scenarios.extend(['hoogte_stap','koers_stap','koers_360'])
            for i,scenario in enumerate(scenarios,1):
                if stop.is_set(): break
                notify('progress','vluchttoestand',i,len(scenarios),scenario)
                row=run_state_test(project,out,scenario,fixed_cfg,stop)
                state_rows.append(row); write_csv(out/'state_summary.csv',state_rows); notify('state',row)
        if suite in ('all','grid') and not stop.is_set():
            do_jobs([(r,c,OPT_SPEED) for c in configs for r in routes],'optimalisatie',angle_correction)
            ranking=rank_results(rows,routes,metric,configs)
            write_csv(out/'ranking.csv',ranking); notify('ranking',ranking)
            if membership:
                by_id={r['test']:r for r in ranking}
                write_csv(out/'parameter_scan.csv',[dict(m,**{k:v for k,v in by_id[m['test']].items() if k!='test'}) for m in membership])
            if not stop.is_set():
                ids=[r['test'] for r in ranking if r['eligible']][:TOP_N]
                if ids:
                    ref=next((c.id for c in configs if (c.kp,c.ki,c.kd)==(fixed_cfg.kp,fixed_cfg.ki,fixed_cfg.kd)),None) if search_mode=='scan' else '19'
                    if ref is not None and ref not in ids: ids.append(ref)
                    manifest['validation_tests']=ids; save_manifest()
                    do_jobs([(r,c,s) for s in VALIDATION_SPEEDS for c in configs if c.id in ids for r in routes],'validatie',angle_correction)
                else: manifest['validation_note']='Geen configuratie voltooide alle routes onder geldige randvoorwaarden.'
        if suite in ('all','route') and not stop.is_set():
            # Gepaarde vergelijking: beide modellen, dezelfde regelaar, route en snelheid.
            for model in (False,True):
                tag='10_5_snelheid_hoek' if model else '10_5_snelheid'
                do_jobs([(r,fixed_cfg,s) for s in (OPT_SPEED,*VALIDATION_SPEEDS) for r in routes],tag,model,comparison)
            pairs=[]
            for a in comparison:
                if a['lookahead_model']!='snelheid': continue
                b=next((b for b in comparison if b['lookahead_model']=='snelheid_hoek' and (b['route_id'],b['speed_m_s'])==(a['route_id'],a['speed_m_s'])),None)
                if not b: continue
                valid=a['status']==b['status']=='voltooid' and a.get(metric) is not None and b.get(metric) is not None
                if metric=='mean_active_xte_m': valid=valid and all(r['active_samples']==r['samples'] for r in (a,b))
                av,bv=a.get(metric),b.get(metric)
                pairs.append({'route':a['route'],'speed_m_s':a['speed_m_s'],'kp':fixed_cfg.kp,'ki':fixed_cfg.ki,'kd':fixed_cfg.kd,'metric':metric,'model_a_mae_m':av,'model_b_mae_m':bv,'model_a_status':a['status'],'model_b_status':b['status'],'valid_pair':valid,'improvement_pct':100*(av-bv)/av if valid and av>0 else None})
            if pairs: write_csv(out/'paired_comparison.csv',pairs)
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
            QTabWidget,QSplitter,QMessageBox,QHeaderView,QComboBox,QDoubleSpinBox)
        import pyqtgraph as pg
        import matplotlib
    except ImportError as e:
        raise SystemExit(f'Ontbrekende bibliotheek: {e}\nInstalleer: python -m pip install PySide6 pyqtgraph matplotlib')

    class Worker(QThread):
        event = Signal(object)
        done = Signal(str)
        failed = Signal(str)
        def __init__(self, project, out, angle_correction, suite, metric, fixed_cfg, search_mode, max_duration):
            super().__init__(); self.project=project; self.out=out; self.stop=threading.Event(); self.angle_correction=angle_correction; self.suite=suite; self.metric=metric; self.fixed_cfg=fixed_cfg; self.search_mode=search_mode; self.max_duration=max_duration
        def run(self):
            try:
                execute(self.project,self.out,self.stop,lambda *a:self.event.emit(a),self.angle_correction,self.suite,self.metric,self.fixed_cfg,self.search_mode,self.max_duration)
                self.done.emit('Afgebroken' if self.stop.is_set() else 'Analyse afgerond')
            except Exception:
                self.failed.emit(traceback.format_exc())

    class Window(QMainWindow):
        def __init__(self):
            super().__init__(); self.setWindowTitle('PWS Flight Simulator | Onderzoeksanalyse'); self.resize(1250,800)
            self.worker=None; self.rows=[]; self.state_rows=[]; self.out=None; self.metric_field="mean_active_xte_m"
            root=QWidget(); self.setCentralWidget(root); layout=QVBoxLayout(root)
            title=QLabel('PWS-analyse | hoofdstuk 10'); title.setStyleSheet('font-size: 24px; font-weight: bold;'); layout.addWidget(title)
            layout.addWidget(QLabel('Grid Search / parameterscan  |  referentie-look-ahead 19,1 s  |  100 m/s optimalisatie  |  50 en 150 m/s validatie  |  zonder windmodel'))
            mode_line=QHBoxLayout(); layout.addLayout(mode_line)
            mode_line.addWidget(QLabel('Look-aheadmodel:'))
            self.mode=QComboBox(); self.mode.addItem('Snelheid + bochthoek',True); self.mode.addItem('Alleen snelheid',False); mode_line.addWidget(self.mode,1)
            options=QHBoxLayout(); layout.addLayout(options)
            options.addWidget(QLabel('Test:'))
            self.suite=QComboBox()
            for label,value in [('Alle tests','all'),('10.2 – Behoud vluchttoestand','state'),('10.3 – Correcties','correction'),('10.4 – PID Grid Search','grid'),('10.5 – Routevolging A/B','route')]: self.suite.addItem(label,value)
            options.addWidget(self.suite,1)
            options.addWidget(QLabel('XTE-criterium:'))
            self.metric=QComboBox(); self.metric.addItem('Actief segment (verslag)','mean_active_xte_m'); self.metric.addItem('Volledige route (oorspronkelijk)','mean_xte_m'); options.addWidget(self.metric,1)
            search=QHBoxLayout(); layout.addLayout(search); search.addWidget(QLabel('PID-zoekmethode:'))
            self.search=QComboBox(); self.search.addItem('Beide (grid + parameterscan)','both'); self.search.addItem('Grid Search – 19 combinaties','grid'); self.search.addItem('Parameterscan – 15 waarden per parameter','scan'); search.addWidget(self.search,1)
            search.addWidget(QLabel('Max. vluchtduur (s):')); self.maxduration=QDoubleSpinBox(); self.maxduration.setRange(1,86400); self.maxduration.setDecimals(0); self.maxduration.setValue(MAX_TEST_DURATION); search.addWidget(self.maxduration)
            gains=QHBoxLayout(); layout.addLayout(gains); gains.addWidget(QLabel('Vaste koers-PID (scan, 10.2, 10.3, 10.5):'))
            self.gains=[]
            for name,val in zip(('Kp','Ki','Kd'),(.5,.1,.05)):
                gains.addWidget(QLabel(name)); field=QDoubleSpinBox(); field.setDecimals(4); field.setRange(0,100); field.setSingleStep(.01); field.setValue(val); gains.addWidget(field); self.gains.append(field)
            gains.addStretch()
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
            self.flights=QTableWidget(0,12); self.flights.setHorizontalHeaderLabels(['Fase','Route','Test','Kp','Ki','Kd','m/s','Gem. XTE (m)','Som XTE (m)','Max XTE (m)','Model','Status']); tabs.addTab(self.flights,'Vluchten')
            self.ranks=QTableWidget(0,8); self.ranks.setHorizontalHeaderLabels(['Rang','Test','Kp','Ki','Kd','Routes voltooid','Gem. route-XTE (m)','Som XTE (m)']); tabs.addTab(self.ranks,'Rangschikking')
            self.states=QTableWidget(0,12); self.states.setHorizontalHeaderLabels(['Test','Status','Duur (s)','Gem. hoogtefout (m)','Max hoogtefout (m)','Gem. koersfout (°)','Max koersfout (°)','Overshoot h (m)','Stabilisatie h (s)','Overshoot koers (°)','Stabilisatie koers (s)','Max snelheidsfout (m/s)']); tabs.addTab(self.states,'Vluchttoestand / correcties')
            self.tabs=tabs
            self.view=QComboBox(); self.view.addItem('XTE-grafiek','xte'); self.view.addItem('Werkelijke en geplande vliegroute','route'); layout.insertWidget(layout.indexOf(split),self.view); self.view.currentIndexChanged.connect(self.change_tab)
            for table in (self.flights,self.ranks,self.states):
                table.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
                table.setSelectionBehavior(QTableWidget.SelectionBehavior.SelectRows)
                table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.ResizeToContents)
                table.horizontalHeader().setStretchLastSection(True)
            self.flights.currentCellChanged.connect(self.show_flight)
            self.states.currentCellChanged.connect(self.show_state)
            tabs.currentChanged.connect(self.change_tab)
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
            try:
                self.route_points={r.id:r.points for r in load_routes(project/'routes.json')}
            except Exception as e:
                QMessageBox.warning(self,'Ongeldige routes',str(e)); return
            self.rows=[]; self.state_rows=[]; self.flights.setRowCount(0); self.ranks.setRowCount(0); self.states.setRowCount(0); self.plot.clear()
            angle_correction=bool(self.mode.currentData())
            tag='snelheid_hoek' if angle_correction else 'snelheid'
            self.out=project/'analysis_results_v5'/(datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'_'+tag)
            self.metric_field=self.metric.currentData(); suite=self.suite.currentData(); cfg=Config('vast',*(field.value() for field in self.gains))
            self.worker=Worker(project,self.out,angle_correction,suite,self.metric_field,cfg,self.search.currentData(),self.maxduration.value()); self.worker.event.connect(self.on_event); self.worker.done.connect(self.on_done); self.worker.failed.connect(self.on_failure)
            self.worker.finished.connect(self.on_finished)
            self.search.setEnabled(False); self.maxduration.setEnabled(False); self.mode.setEnabled(False); self.suite.setEnabled(False); self.metric.setEnabled(False); [f.setEnabled(False) for f in self.gains]; self.start.setEnabled(False); self.cancel.setEnabled(True); self.open.setEnabled(False); self.progress.setRange(0,0)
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
                active=self.metric_field=='mean_active_xte_m'
                fields=('mean_active_xte_m','sum_active_xte_m','max_active_xte_m') if active else ('mean_xte_m','sum_xte_m','max_xte_m')
                self.fill(self.flights,i,[r[k] for k in ('phase','route','test','kp','ki','kd','speed_m_s',*fields,'lookahead_model','status')]); self.progress.setValue(self.progress.value()+1)
                if i==0: self.tabs.setCurrentWidget(self.flights); self.flights.selectRow(i); self.show_flight(i,0,-1,-1)
            elif kind=='state':
                r=data[0]; i=len(self.state_rows); self.state_rows.append(r); self.states.insertRow(i)
                self.fill(self.states,i,[r[k] for k in ('scenario','status','duration_s','height_mae_m','height_max_m','heading_mae_deg','heading_max_deg','height_overshoot_m','height_settling_s','heading_overshoot_deg','heading_settling_s','speed_max_m_s')]); self.progress.setValue(self.progress.value()+1)
                if i==0: self.tabs.setCurrentWidget(self.states); self.states.selectRow(i); self.show_state(i)
            elif kind=='ranking':
                ranks=data[0]; self.ranks.setRowCount(len(ranks))
                for i,r in enumerate(ranks): self.fill(self.ranks,i,[r['rank'],r['test'],r['kp'],r['ki'],r['kd'],f"{r['completed_routes']}/{r['required_routes']}",r['mean_route_mae_m'],r['sum_xte_m']])
        def show_flight(self,row,*_):
            if row<0 or row>=len(self.rows): return
            r=self.rows[row]; ts=[]; xs=[]; px=[]; py=[]
            with (self.out/r['data_file']).open(encoding='utf-8-sig',newline='') as f:
                for p in csv.DictReader(f):
                    ts.append(float(p['time_s'])); val=p['absolute_active_xte_m' if self.metric_field=='mean_active_xte_m' else 'absolute_xte_m']; xs.append(float(val) if val else math.nan)
                    px.append(float(p['x_m'])/1000); py.append(float(p['y_m'])/1000)
            self.plot.clear()
            if self.view.currentData()=='route':
                pts=self.route_points[r['route_id']]
                rx=[x/1000 for x,y in pts]; ry=[y/1000 for x,y in pts]
                self.plot.setLabel('left','Zuid-Noord',units='km'); self.plot.setLabel('bottom','Oost-West',units='km'); self.plot.setAspectLocked(True)
                self.plot.plot(rx,ry,pen=pg.mkPen('#15803d',width=2,style=Qt.PenStyle.DashLine),symbol='o',symbolSize=5)
                self.plot.plot([rx[0],*px],[ry[0],*py],pen=pg.mkPen('#3b82f6',width=2)); self.plot.setTitle(f"{r['route']} | test {r['test']} | {r['speed_m_s']:g} m/s | {r['status']}"); self.plot.enableAutoRange(); return
            self.plot.setAspectLocked(False); self.plot.setLabel('bottom','Simulatietijd',units='s'); self.plot.setLabel('left','Absolute XTE',units='m'); self.plot.plot(ts,xs,pen=pg.mkPen('#3b82f6',width=2)); self.plot.setTitle(f"{r['route']} | test {r['test']} | {r['speed_m_s']:g} m/s | {r['status']}"); self.plot.enableAutoRange()
        def show_state(self,row,*_):
            if row<0 or row>=len(self.state_rows): return
            r=self.state_rows[row]; ts=[]; xs=[]
            is_heading=r['scenario'].startswith('koers_')
            if r['scenario']=='behoud': is_heading=False
            with (self.out/r['data_file']).open(encoding='utf-8-sig',newline='') as f:
                for p in csv.DictReader(f): ts.append(float(p['time_s'])); xs.append(float(p['heading_error_deg' if is_heading else 'altitude_error_m']))
            self.plot.clear(); self.plot.setAspectLocked(False); self.plot.setLabel('bottom','Simulatietijd',units='s'); self.plot.setLabel('left','Koersfout' if is_heading else 'Hoogtefout',units='°' if is_heading else 'm'); self.plot.plot(ts,xs,pen=pg.mkPen('#3b82f6',width=2)); self.plot.setTitle(r['scenario']+' | '+r['status']); self.plot.enableAutoRange()
        def change_tab(self,*_):
            if self.tabs.currentWidget() is self.states: self.show_state(self.states.currentRow())
            elif self.tabs.currentWidget() is self.flights: self.show_flight(self.flights.currentRow())
        def on_done(self,message): self.status.setText(f'{message}. Resultaten: {self.out}')
        def on_failure(self,message):
            self.status.setText('Analyse gestopt door een fout. Eventuele gedeeltelijke resultaten blijven opgeslagen.'); QMessageBox.critical(self,'Analysefout',message)
        def on_finished(self):
            self.search.setEnabled(True); self.maxduration.setEnabled(True); self.mode.setEnabled(True); self.suite.setEnabled(True); self.metric.setEnabled(True); [f.setEnabled(True) for f in self.gains]; self.start.setEnabled(True); self.cancel.setEnabled(False); self.open.setEnabled(bool(self.out and self.out.exists()))
            if self.progress.maximum()==0: self.progress.setRange(0,1)
        def closeEvent(self,event):
            if self.worker and self.worker.isRunning():
                self.cancel_run(); event.ignore(); self.status.setText('Analyse stopt; sluit het venster opnieuw zodra de test is beëindigd.')
            else: event.accept()

    app=QApplication(sys.argv); window=Window(); window.show(); sys.exit(app.exec())

if __name__=='__main__':
    main()
