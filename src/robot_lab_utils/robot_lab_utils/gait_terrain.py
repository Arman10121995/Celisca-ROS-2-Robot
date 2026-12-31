"""Measured local support-ray adaptation; no simulator XY correction or pose writes."""
import math
import numpy as np


def sample_probes(probes, link_pose, sole_offset, ray, stamp):
    """SDK adapters supply link transforms, collision sole offsets and real rays."""
    result={};requests=[];rows=[]
    roots={probe['root']:link_pose(probe['root']) for probe in probes.values()}
    # One trunk height for every foot: a segmented trunk pitched by its own
    # foot offsets otherwise reads as a ramp, and the offsets grow it further
    # (centipede, 2026-12-26).
    trunk=float(np.mean([position[2] for position,_ in roots.values()]))
    for name,probe in probes.items():
        position,matrix=roots[probe['root']]
        nominal=np.asarray(position)+np.asarray(matrix)@np.asarray(probe['home'])
        # Differential relief is referenced to the level source stance.
        # Including measured trunk tilt here shortens the low-side legs,
        # amplifying pitch instead of describing the terrain. Native tilt
        # remains an independent body guard; XY places the range sensor only.
        sole=trunk+float(probe['home'][2])+sole_offset(probe['foot'])
        rows.append((name,sole))
        for dx,dy in ((0.,0.),(.05,0.),(-.05,0.),(0.,.05),(0.,-.05)):
            origin=nominal+np.array([dx,dy,.2])
            requests.append(origin)
    distances=ray.batch(requests,.6) if hasattr(ray,'batch') else [ray(origin,.6) for origin in requests]
    if len(distances)!=len(requests):raise ValueError('Incomplete terrain range frame')
    for i,(name,sole) in enumerate(rows):
        heights=[]
        for origin,distance in zip(requests[i*5:i*5+5],distances[i*5:i*5+5]):
            if distance is None or not math.isfinite(distance) or not 0<=distance<=.6:
                raise ValueError('Missing observed terrain support beneath '+name)
            heights.append(float(origin[2]-distance-sole))
        result[name]=dict(height_offset_m=heights[0],ahead_offset_m=max(heights),spread_m=max(heights)-min(heights))
    return dict(schema_version=1,clock_time=float(stamp),feet=result,
                source='Actual static-world downward collision rays at source nominal feet; native transforms place the sensor only')


class StaticTerrainRay:
    """Exact selected static SDF collision triangles; not a dynamic actor sensor."""
    def __init__(self, world):
        from robot_lab_utils.aerial_planning import StaticScene
        import trimesh
        self.surfaces=[]
        for shape in StaticScene(world).shapes:
            kind=shape['type']
            if kind in ('mesh','heightmap'):mesh=shape['surface']
            elif kind=='box':mesh=trimesh.creation.box(extents=shape['size'])
            elif kind=='plane':
                x,y=np.asarray(shape['size'])/2
                mesh=trimesh.Trimesh(vertices=[[-x,-y,0],[x,-y,0],[x,y,0],[-x,y,0]],faces=[[0,1,2],[0,2,3]],process=False)
            else:
                # Preserve analytic curved solids instead of approximating
                # their sensor surface by a polygonal cylinder/sphere.
                mesh=None
            if mesh is not None:_=mesh.triangles_tree
            self.surfaces.append((shape,mesh))

    def __call__(self,origin,length):
        distance=math.inf
        for shape,mesh in self.surfaces:
            p=(np.asarray(origin)-shape['position'])@shape['rotation']
            direction=np.array([0.,0.,-1.])@shape['rotation']
            if mesh is not None:
                hits,_,_=mesh.ray.intersects_location([p],[direction],multiple_hits=True)
                candidates=(np.asarray(hits).reshape(-1,3)-p)@direction
            elif shape['type']=='sphere':
                radius=shape['size'][0];b=float(p@direction);c=float(p@p)-radius**2
                disc=b*b-c
                candidates=[] if disc<0 else [-b-math.sqrt(disc),-b+math.sqrt(disc)]
            else:
                radius,height=shape['size'];candidates=[]
                a=float(direction[:2]@direction[:2]);b=float(p[:2]@direction[:2]);c=float(p[:2]@p[:2])-radius**2
                disc=b*b-a*c
                if a>1e-12 and disc>=0:
                    candidates=[v for v in ((-b-math.sqrt(disc))/a,(-b+math.sqrt(disc))/a) if abs(p[2]+v*direction[2])<=height/2]
                if abs(direction[2])>1e-12:
                    for z in (-height/2,height/2):
                        v=(z-p[2])/direction[2]
                        if np.linalg.norm(p[:2]+v*direction[:2])<=radius:candidates.append(v)
            for value in candidates:
                if 0<=value<=length:distance=min(distance,float(value))
        return distance if math.isfinite(distance) else None

    def batch(self,origins,length):
        origins=np.asarray(origins,dtype=float);distance=np.full(len(origins),math.inf)
        for shape,mesh in self.surfaces:
            if mesh is None:
                # Analytic curved primitives are uncommon in the support
                # scene; retain their exact intersection (no tessellation).
                probe=object.__new__(StaticTerrainRay);probe.surfaces=[(shape,mesh)]
                for i,origin in enumerate(origins):
                    value=probe(origin,length)
                    if value is not None:distance[i]=min(distance[i],value)
                continue
            p=(origins-np.asarray(shape['position']))@shape['rotation']
            direction=np.array([0.,0.,-1.])@shape['rotation']
            hits,index,_=mesh.ray.intersects_location(p,np.tile(direction,(len(p),1)),multiple_hits=True)
            if not len(hits):continue
            values=(np.asarray(hits)-p[index])@direction
            valid=(values>=0)&(values<=length)
            np.minimum.at(distance,np.asarray(index)[valid],values[valid])
        return [float(value) if math.isfinite(value) else None for value in distance]


class TerrainAdaptation:
    """Foot offsets within +-maximum about the middle of the observed relief, slewed at 2 cm/s.

    ``maximum`` is the model's ``terrain_relief_m``: with the feet centred on the
    middle of the relief, no accepted terrain asks a leg for more than a lift of
    step_height + 2*maximum or a drop of maximum. About the median (until
    2026-12-26) one foot alone on a rise could be asked for twice that offset.
    """
    def __init__(self,names,maximum=.02):
        self.names=tuple(names);self.maximum=float(maximum)
        self.offsets={name:0. for name in names}
        self.last_stamp=None

    def step(self,message,clock):
        stamp=float(message['clock_time']);feet=message['feet']
        if (not math.isfinite(stamp) or abs(clock-stamp)>.4 or set(feet)!=set(self.names)):
            raise ValueError('Fresh complete source terrain observations required')
        if self.last_stamp is not None and stamp<self.last_stamp:
            raise ValueError('Terrain clock reset requires explicit re-arm')
        heights=[feet[name]['height_offset_m'] for name in self.names]
        rises=[feet[name]['ahead_offset_m']-feet[name]['height_offset_m'] for name in self.names]
        spreads=[feet[name]['spread_m'] for name in self.names]
        if not np.isfinite([heights,rises,spreads]).all() or min(rises)<-1e-8 or min(spreads)<0:
            raise ValueError('Finite physical terrain ranges required')
        if max(heights)-min(heights)>2*self.maximum or max(spreads)>self.maximum:
            raise ValueError('Observed relief/step exceeds source gait reach envelope')
        dt=0. if self.last_stamp is None else max(0.,min(.1,stamp-self.last_stamp))
        self.last_stamp=stamp
        median=float(np.median(heights))
        if abs(median)>.04:
            raise ValueError('Observed common support gap exceeds 4 cm; hold before a drop or loss of standing height')
        middle=.5*(max(heights)+min(heights));result={}
        for name,rise in zip(self.names,rises):
            wanted=float(feet[name]['height_offset_m']-middle)
            self.offsets[name]+=max(-.02*dt,min(.02*dt,wanted-self.offsets[name]))
            result[name]=dict(offset=self.offsets[name],swing_extra=min(self.maximum,max(0.,float(rise))))
        return result


class TerrainStance:
    """Seat unloaded feet before arming, with no stride, swing or spine motion."""

    def __init__(self, names, maximum, clock):
        self.adaptation = TerrainAdaptation(names, maximum)
        self.started = self.last = clock
        self.drop = {name: 0. for name in names}
        self.supported_since = None
        self.underloaded_since = None

    def step(self, model, targets, observation, forces, clock):
        if not math.isfinite(clock) or not 0. <= clock - self.started <= 6. or clock < self.last:
            raise ValueError('Terrain stance clock reset or timeout')
        # Validate ray freshness, common drop, step height and local roughness
        # against the same source envelope as the walking controller.
        self.adaptation.step(observation, clock)
        if not all(math.isfinite(forces[n]) and forces[n] >= 0. for n in (*self.drop, 'body')):
            raise ValueError('Invalid stance contact measurements')
        if forces['body'] > 2.:
            raise ValueError('Body contact during stance adjustment')
        supported = {name for name in self.drop if forces[name] > .2}
        if len(supported) < 3:
            # A contact can unload between solver steps. Freeze every target
            # while support is missing and restart the stable-support timer.
            self.last = clock
            self.supported_since = None
            if self.underloaded_since is None:
                self.underloaded_since = clock
            if not supported or clock - self.underloaded_since >= .08:
                raise ValueError('Fewer than three feet supporting the stance')
            return targets.copy(), False
        self.underloaded_since = None
        dt = min(.04, clock - self.last)
        self.last = clock
        if 2 * len(supported) >= len(self.drop):
            if self.supported_since is None:
                self.supported_since = clock
            return targets.copy(), clock - self.supported_since >= .2
        self.supported_since = None
        # A centipede seating update at 5 mm/s over 20 ms is just
        # 0.1 mm. The walking IK tolerance would accumulate several
        # ticks before moving the foot, disturbing the other supports.
        precision = .00002 if model.config.get('robot_id') == 'lab_centipede' else .00015
        candidate = targets.copy()
        for name in self.drop:
            if name in supported:
                continue
            # Lower at most 5 mm/s. Each foot stops extending as soon as
            # measured force arrives, independently of its neighbours.
            self.drop[name] = min(self.adaptation.maximum, self.drop[name] + .005 * dt)
            xyz = model.home[name].copy()
            xyz[2] -= self.drop[name]
            indices = model.indices[name]
            joints, error = model.solve(name, xyz, targets[indices], precision_m=precision)
            if not math.isfinite(error) or error > .003 or not np.isfinite(joints).all():
                raise ValueError('Terrain stance exceeds the 3 mm IK limit')
            candidate[indices] = joints
        limit = model.velocity * dt
        return np.clip(targets + np.clip(candidate - targets, -limit, limit), model.lower, model.upper), False


def balance_stance(terrain, corrections, stance, forces, dt, reach):
    """Trim segmented stance heights using load sharing, within the ray envelope.

    A rigid segment can rock on two diagonal feet even when all of the
    nominal support points are on the terrain. Use the previous tick's
    stance mask so a swinging leg is never treated as missing support.
    """
    planted = [name for name in terrain if stance.get(name)]
    if not planted or dt <= 0.:
        return
    loads = [forces[name] for name in planted]
    if not all(math.isfinite(f) and f >= 0. for f in loads):
        raise ValueError('Invalid stance force')
    mean = sum(loads) / len(loads)
    stable = sum(f > .2 for f in loads) >= 3 and forces['body'] <= 2.
    limit = min(.004, reach)
    for name, adjustment in terrain.items():
        offset = adjustment['offset']
        trim = corrections.get(name, 0.)
        # Lower an unloaded foot, relieve a heavily loaded foot. Forget
        # corrections during swing to approach the next patch at ray height.
        if name not in planted:
            trim = math.copysign(max(0., abs(trim) - .025 * dt), trim)
        elif stable:
            error = max(-1., min(1., (forces[name] - mean) / mean))
            trim += error * .01 * min(.04, dt)
        trim = min(limit, reach-offset, max(-limit, -reach-offset, trim))
        corrections[name] = trim
        adjustment['offset'] = offset + trim
