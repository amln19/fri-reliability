"""Simple pass-then-GO advisory logic. No arrival prediction or actuation."""
from dataclasses import dataclass
import math

from state import Order, health


class LoopRoute:
    def __init__(self, points):
        self.points = [tuple(map(float, p)) for p in points]
        if len(self.points) < 3 or any(len(p) != 2 or not all(map(math.isfinite,p)) for p in self.points):
            raise ValueError('route requires at least three finite x/y points')
        self.segments = []
        length = 0.
        for p,q in zip(self.points,self.points[1:]+self.points[:1]):
            dx,dy = q[0]-p[0],q[1]-p[1]
            size = math.hypot(dx,dy)
            if size < 1e-6:
                raise ValueError('duplicate adjacent route points')
            self.segments.append((p,dx/size,dy/size,size,length))
            length += size
        self.length = length

    def project(self,x,y,heading=None):
        candidates = []
        for p,ux,uy,length,start in self.segments:
            along = max(0.,min(length,(x-p[0])*ux+(y-p[1])*uy))
            distance = math.hypot(x-p[0]-along*ux,y-p[1]-along*uy)
            candidates.append((distance,(start+along)%self.length,ux,uy))
        nearest=min(candidates)
        if heading is None:
            return nearest
        # At a waypoint, both adjacent segments can project to the same
        # point/progress. Select the tangent matching the reported heading.
        tied=[c for c in candidates if c[0]<=nearest[0]+1e-6]
        return max(tied,key=lambda c:c[2]*math.cos(heading)+c[3]*math.sin(heading))


@dataclass(frozen=True)
class GateConfig:
    approach_s: float
    clear_s: float
    corridor_half_width_m: float
    approach_observe_m: float = .5
    max_speed_mps: float = .3
    min_forward_speed_mps: float = .02
    max_gap_s: float = .3
    stale_s: float = .5
    clear_delay_s: float = .3
    go_window_s: float = .8
    jump_allowance_m: float = .15
    vehicle_id: str = 'utav14'
    map_id: str = 'roundabout'
    route_id: str = 'roundabout_lap'
    jump_check_speed_mps: float | None = None


class PassDetector:
    def __init__(self, route, config, clocks_synced=False):
        self.route,self.config,self.clocks_synced = route,config,clocks_synced
        numeric = [getattr(config,k) for k in ('approach_s','clear_s','corridor_half_width_m',
                   'approach_observe_m','max_speed_mps','min_forward_speed_mps','max_gap_s',
                   'stale_s','clear_delay_s','go_window_s','jump_allowance_m')]
        if not all(map(math.isfinite,numeric)) or min(numeric[2:])<=0:
            raise ValueError('gate parameters must be finite; durations/distances/speeds positive')
        if not 0<=config.approach_s<route.length or not 0<=config.clear_s<route.length:
            raise ValueError('gate progress must be on the route')
        self.span = (config.clear_s-config.approach_s)%route.length
        if not 0<self.span<route.length/2 or config.approach_observe_m>=route.length/2:
            raise ValueError('gate must cover a short forward section of the loop')
        if config.min_forward_speed_mps>=config.max_speed_mps:
            raise ValueError('minimum speed must be below maximum')
        self.jump_check_speed_mps = config.max_speed_mps if config.jump_check_speed_mps is None else config.jump_check_speed_mps
        if not math.isfinite(self.jump_check_speed_mps) or self.jump_check_speed_mps <= 0:
            raise ValueError('jump check speed must be finite and positive')
        self.order = Order()
        self.message = None
        self.rx = None
        self.session = None
        self.reset('need a fresh observed approach')

    def reset(self,reason):
        self.phase = 'WAIT_APPROACH'
        self.reason = reason
        self.previous = None
        self.cleared_at = None

    def _validity(self,m,now,wall_ns):
        if m.get('vehicle_id')!=self.config.vehicle_id or m.get('map_id')!=self.config.map_id or m.get('route_id')!=self.config.route_id:
            return 'unexpected vehicle, map, or route'
        status = health(m,wall_ns,0. if self.rx is None else now-self.rx,
                        self.clocks_synced,self.config.stale_s)
        return None if status.startswith('FRESH STATE') else status

    def observe(self,m,now,wall_ns):
        c = self.config
        # A gap invalidates any partially observed pass, even if this new
        # packet is itself fresh. Never join a trajectory across an outage.
        if self.rx is not None and now-self.rx>c.max_gap_s:
            self.reset('message gap: require a new approach')
        if not self.order.accept(m):
            return self.decision(now,wall_ns)
        if self.session is not None and self.session!=m['session_id']:
            self.reset('sender restarted: require a new approach')
        self.session = m['session_id']
        self.message,self.rx = m,now
        problem = self._validity(m,now,wall_ns)
        if problem:
            self.reset(problem)
            return self.decision(now,wall_ns)
        distance,s,ux,uy = self.route.project(m['x'],m['y'],m['yaw'])
        r = ((s-c.approach_s+self.route.length/2)%self.route.length)-self.route.length/2
        forward = math.cos(m['yaw'])*ux+math.sin(m['yaw'])*uy
        if distance > c.corridor_half_width_m:
            self.reset(f'outside route corridor ({distance:.3f} m > {c.corridor_half_width_m:.3f} m)')
            return self.decision(now,wall_ns)
        if forward < .5 or m['speed_mps'] < 0:
            self.reset('moving or facing against the route')
            return self.decision(now,wall_ns)
        if m['speed_mps'] > c.max_speed_mps:
            self.reset(f'over speed limit ({m["speed_mps"]:.3f} m/s > {c.max_speed_mps:.3f} m/s)')
            return self.decision(now,wall_ns)
        if self.previous is not None:
            ps,pt = self.previous
            dt = (m['pose_at_ns']-pt)/1e9
            ds = ((s-ps+self.route.length/2)%self.route.length)-self.route.length/2
            if dt<=0 or abs(ds)>self.jump_check_speed_mps*dt+c.jump_allowance_m or ds<-.03:
                self.reset('position jump, reverse progress, or old measurement')
                return self.decision(now,wall_ns)
        self.previous = (s,m['pose_at_ns'])
        # Waypoint navigation may pause. Fresh stopped updates may preserve a
        # partial observation, but cannot advance it through a pass by themselves.
        if m['speed_mps']<c.min_forward_speed_mps and self.phase not in ('CLEARING','GO'):
            return self.decision(now,wall_ns)
        if self.phase=='WAIT_APPROACH' and -c.approach_observe_m<=r<=0:
            self.phase = 'APPROACH_SEEN'
            self.reason = 'approach seen; waiting for passage'
        elif self.phase=='APPROACH_SEEN':
            if 0<r<self.span:
                self.phase = 'PASSING'
                self.reason = 'car is passing the entry zone'
            elif r>=self.span or r < -c.approach_observe_m:
                self.reset('missed passage: require a new approach')
        elif self.phase=='PASSING':
            if r>=self.span:
                self.phase = 'CLEARING'
                self.cleared_at = now
                self.reason = 'clearance point passed; waiting fixed delay'
            elif r<=0:
                self.reset('returned before entry zone')
        elif self.phase in ('CLEARING','GO') and r<self.span:
            self.reset('car returned into entry zone')
        return self.decision(now,wall_ns)

    def decision(self,now,wall_ns):
        c = self.config
        if self.message is not None:
            problem = self._validity(self.message,now,wall_ns)
            if self.rx is not None and now-self.rx>c.max_gap_s:
                problem = 'updates stopped: require a new approach'
            if problem:
                self.reset(problem)
        if self.phase in ('CLEARING','GO'):
            opens = self.cleared_at+c.clear_delay_s
            if now>=opens+c.go_window_s:
                self.reset('GO window expired: require a new approach')
            elif now>=opens:
                self.phase = 'GO'
                self.reason = 'observed pass and configured clearance; short advisory window'
        return dict(decision='GO' if self.phase=='GO' else 'WAIT',phase=self.phase,
                    reason=self.reason,advisory_only=True)
