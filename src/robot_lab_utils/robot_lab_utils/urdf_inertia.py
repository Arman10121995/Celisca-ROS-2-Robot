"""Mass and spatial inertia of the URDF component welded to its root."""
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation


def bullet_frame_inertials(urdf, root_mass=1e-6):
    """Avoid Bullet's default 1 kg for empty TF links, retaining link names.

    Fixed geometry-free frames get explicit zero inertia. An otherwise empty
    floating root needs a small positive inertia to remain dynamic in Bullet.
    An empty root named 'world' is the description's fixed anchor, which Bullet
    already loads static; it stays as it is (with a positive inertia the bench
    hands' base fell freely, 2026-12-21).
    Never synthesize inertia for geometry or a movable non-root link.
    """
    import math
    if not math.isfinite(root_mass) or root_mass <= 0:
        raise ValueError('Floating frame root mass must be positive')
    document = ET.fromstring(urdf)
    links = {link.get('name'): link for link in document.findall('link')}
    parents = {joint.find('child').get('link'): joint for joint in document.findall('joint')}
    roots = set(links) - set(parents)
    if len(roots) != 1:
        raise ValueError('Expected one URDF root')
    for name, link in links.items():
        if link.find('inertial') is not None:
            continue
        if link.find('visual') is not None or link.find('collision') is not None:
            raise ValueError('Missing source inertia on geometry link: ' + name)
        is_root = name in roots
        if is_root and name == 'world':
            continue
        if not is_root and parents[name].get('type') != 'fixed':
            raise ValueError('Missing source inertia on movable link: ' + name)
        inertial = ET.SubElement(link, 'inertial')
        ET.SubElement(inertial, 'mass', value=str(root_mass if is_root else 0.))
        diagonal = str(root_mass * 1e-3 if is_root else 0.)
        ET.SubElement(inertial, 'inertia', ixx=diagonal, iyy=diagonal, izz=diagonal,
                      ixy='0', ixz='0', iyz='0')
    # Bullet's tinyxml parser can reject this large generated URDF on one line.
    ET.indent(document)
    return ET.tostring(document, encoding='unicode')


def bullet_source_mass(urdf, root_mass=1e-6):
    """(URDF, links left alone): any description loaded in Bullet at the mass its source authors.

    The tolerant form of bullet_frame_inertials for descriptions nobody has
    reviewed. A fixed link without <inertial> is massless in URDF, with or
    without geometry, so it gets an explicit zero; so does an empty floating
    root, with a small positive inertia. Where zero mass cannot be simulated
    (a movable link, or a root welded to no authored mass) Bullet's default
    1 kg stays and the link is reported.
    """
    document = ET.fromstring(urdf)
    links = {link.get('name'): link for link in document.findall('link')}
    joints = document.findall('joint')
    parents = {joint.find('child').get('link'): joint for joint in joints}
    welded = {}
    for joint in joints:
        if joint.get('type') == 'fixed':
            welded.setdefault(joint.find('parent').get('link'), []).append(joint.find('child').get('link'))

    def authored(name):
        mass = links[name].find('inertial/mass')
        return mass is not None and float(mass.get('value')) > 0

    def supported(name):
        return authored(name) or any(supported(child) for child in welded.get(name, ()))

    kept = []
    changed = False
    for name, link in links.items():
        if link.find('inertial') is not None:
            continue
        is_root = name not in parents
        if is_root and name == 'world':
            continue
        if not supported(name) if is_root else parents[name].get('type') != 'fixed':
            kept.append(name)
            continue
        inertial = ET.SubElement(link, 'inertial')
        ET.SubElement(inertial, 'mass', value=str(root_mass if is_root else 0.))
        diagonal = str(root_mass * 1e-3 if is_root else 0.)
        ET.SubElement(inertial, 'inertia', ixx=diagonal, iyy=diagonal, izz=diagonal,
                      ixy='0', ixz='0', iyz='0')
        changed = True
    if not changed:
        return urdf, kept
    # Bullet's tinyxml parser can reject a large generated URDF on one line.
    ET.indent(document)
    return ET.tostring(document, encoding='unicode'), kept


def _weigh_fixed_shapes(urdf, mass, chosen):
    """The URDF with *mass* on every link with geometry but no <inertial> that chosen(name, welds, moving) accepts."""
    document = ET.fromstring(urdf)
    joints = document.findall('joint')
    welds = {joint.find('child').get('link'): joint.find('parent').get('link')
             for joint in joints if joint.get('type') == 'fixed'}
    moving = {joint.find('child').get('link') for joint in joints if joint.get('type') != 'fixed'}
    changed = False
    for link in document.findall('link'):
        if link.find('inertial') is not None or not chosen(link.get('name'), welds, moving):
            continue
        if link.find('visual') is None and link.find('collision') is None:
            continue
        inertial = ET.SubElement(link, 'inertial')
        ET.SubElement(inertial, 'mass', value=str(mass))
        diagonal = str(mass * 1e-4)
        ET.SubElement(inertial, 'inertia', ixx=diagonal, iyy=diagonal, izz=diagonal,
                      ixy='0', ixz='0', iyz='0')
        changed = True
    return ET.tostring(document, encoding='unicode') if changed else urdf


def mujoco_source_mass(urdf, mass=1e-4):
    """The URDF with every fixed link that has geometry but no <inertial> made practically massless.

    MuJoCo's importer infers a missing inertia from the link's shapes at 1000
    kg/m3 and fuses it into the moving parent. ``mass`` is the importer's own
    lower bound. The links welded to the root need nothing here: their inertia
    is dropped and restored from fixed_root_inertial.
    """
    def carried_by_a_moving_link(name, welds, moving):
        if name not in welds:
            return False
        while name in welds:
            name = welds[name]
        return name in moving
    return _weigh_fixed_shapes(urdf, mass, carried_by_a_moving_link)


def isaac_source_mass(urdf, mass=1e-4):
    """The URDF with every link Isaac would otherwise weigh by itself made practically massless.

    Isaac's importer makes a body of each link with geometry and writes no
    mass where the description has no <inertial>. PhysX then takes the
    colliders' volume at 1000 kg/m3, or 1 kg without a collider, and it reads
    an authored zero the same way, hence the small ``mass``. A movable link
    keeps PhysX's choice, and so does a root with nothing welded to it.
    """
    def fixed_or_carrying_root(name, welds, moving):
        return name in welds or (name not in moving and name in welds.values())
    return _weigh_fixed_shapes(urdf, mass, fixed_or_carrying_root)


def fixed_root_inertial(urdf):
    root=ET.fromstring(urdf)
    links={e.get('name'):e for e in root.findall('link')}
    children={j.find('child').get('link') for j in root.findall('joint')}
    roots=set(links)-children
    if len(roots)!=1:raise ValueError('Expected one URDF root for welded inertia')
    total=0.;moment=np.zeros(3);tensor=np.zeros((3,3));visited=set()
    def pose(origin):
        if origin is None:return np.zeros(3),Rotation.identity()
        xyz=np.array(list(map(float,origin.get('xyz','0 0 0').split())))
        angles=np.array(list(map(float,origin.get('rpy','0 0 0').split())))
        if xyz.shape!=(3,) or angles.shape!=(3,) or not np.all(np.isfinite([xyz,angles])):
            raise ValueError('Invalid URDF inertial transform')
        return xyz,Rotation.from_euler('xyz',angles)
    def shift(m,p):return m*(np.dot(p,p)*np.eye(3)-np.outer(p,p))
    def visit(name,xyz,rotation):
        nonlocal total,moment,tensor
        if name in visited:raise ValueError('Cycle in fixed URDF component')
        visited.add(name)
        inertial=links[name].find('inertial')
        if inertial is not None:
            mass=float(inertial.find('mass').get('value'))
            a=inertial.find('inertia').attrib
            local_tensor=np.array([[float(a['ixx']),float(a.get('ixy',0)),float(a.get('ixz',0))],
                [float(a.get('ixy',0)),float(a['iyy']),float(a.get('iyz',0))],
                [float(a.get('ixz',0)),float(a.get('iyz',0)),float(a['izz'])]])
            if not np.isfinite(mass) or mass<=0 or not np.all(np.isfinite(local_tensor)) or np.min(np.linalg.eigvalsh(local_tensor))<=0:
                raise ValueError('Invalid source inertia in fixed root: '+name)
            position,frame=pose(inertial.find('origin'))
            center=xyz+rotation.apply(position);frame=rotation*frame
            total+=mass;moment+=mass*center
            tensor+=frame.as_matrix()@local_tensor@frame.as_matrix().T+shift(mass,center)
        for joint in root.findall('joint'):
            if joint.get('type')!='fixed' or joint.find('parent').get('link')!=name:continue
            position,frame=pose(joint.find('origin'))
            visit(joint.find('child').get('link'),xyz+rotation.apply(position),rotation*frame)
    visit(next(iter(roots)),np.zeros(3),Rotation.identity())
    if total<=0:raise ValueError('The fixed root component has no authored mass')
    com=moment/total;inertia=tensor-shift(total,com)
    return dict(mass=format(total,'.16g'),pos=' '.join(format(v,'.16g') for v in com),
                fullinertia=' '.join(format(inertia[i,j],'.16g') for i,j in [(0,0),(1,1),(2,2),(0,1),(0,2),(1,2)]))
