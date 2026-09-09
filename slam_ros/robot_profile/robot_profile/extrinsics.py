"""Resolve static sensor calibration from a Robot Profile into provider parameters."""
import math
from .profile import ProfileError


def quaternion_from_rpy(roll, pitch, yaw):
    cr,sr=math.cos(roll/2),math.sin(roll/2)
    cp,sp=math.cos(pitch/2),math.sin(pitch/2)
    cy,sy=math.cos(yaw/2),math.sin(yaw/2)
    return [sr*cp*cy-cr*sp*sy,cr*sp*cy+sr*cp*sy,
            cr*cp*sy-sr*sp*cy,cr*cp*cy+sr*sp*sy]


def _multiply(a,b):
    x,y,z,w=a; X,Y,Z,W=b
    return [w*X+x*W+y*Z-z*Y,w*Y-x*Z+y*W+z*X,
            w*Z+x*Y-y*X+z*W,w*W-x*X-y*Y-z*Z]


def _rotate(q,v):
    x,y,z,w=q; X,Y,Z=v
    cross=[y*Z-z*Y,z*X-x*Z,x*Y-y*X]
    double=[y*cross[2]-z*cross[1],z*cross[0]-x*cross[2],x*cross[1]-y*cross[0]]
    return [v[i]+2*(w*cross[i]+double[i]) for i in range(3)]


def _compose(a,b):
    rotated=_rotate(a[3:],b[:3])
    return [a[i]+rotated[i] for i in range(3)]+_multiply(a[3:],b[3:])


def _inverse(pose):
    q=[-pose[3],-pose[4],-pose[5],pose[6]]
    return _rotate(q,[-v for v in pose[:3]])+q


def transform_between(profile,parent,child):
    """Return T_parent_child as x y z qx qy qz qw (roles, not vendor aliases)."""
    def resolve(role):
        if role in profile.frames: return profile.frames[role]
        if role in profile.sensors and profile.sensors[role].get("frame"):
            return profile.sensors[role]["frame"]
        raise ProfileError(f"unknown calibration frame role: {role}")

    identity=[0.,0.,0.,0.,0.,0.,1.]
    base=profile.frames["base"]
    edges={}
    for sensor in profile.sensors.values():
        if not sensor.get("available",False) or not sensor.get("frame"): continue
        target=sensor["frame"]
        values=sensor["extrinsics"]
        pose=list(values[:3])+quaternion_from_rpy(*values[3:])
        edge=(sensor["parent_frame"],pose)
        if target==base:
            if sensor["parent_frame"] != base:
                raise ProfileError("sensor calibration cannot give base a parent")
            if any(abs(v)>1e-9 for v in pose[:6]):
                raise ProfileError("base frame cannot have a nonidentity sensor calibration")
            continue
        if target in edges and edges[target]!=edge:
            raise ProfileError(f"conflicting sensor calibration for {target}")
        edges[target]=edge
    cache={base:identity}
    visiting=set()
    def to_base(frame):
        if frame in cache: return cache[frame]
        if frame in visiting: raise ProfileError(f"sensor calibration cycle at {frame}")
        if frame not in edges: raise ProfileError(f"disconnected sensor calibration frame {frame}")
        visiting.add(frame)
        ancestor,pose=edges[frame]
        cache[frame]=_compose(to_base(ancestor),pose)
        visiting.remove(frame)
        return cache[frame]
    return _compose(_inverse(to_base(resolve(parent))),to_base(resolve(child)))


def extrinsic_parameters(spec,profile):
    result={}
    for parameter,binding in spec.get("transform_bindings",{}).items():
        pose=transform_between(profile,binding["parent"],binding["child"])
        form=binding.get("format","pose")
        if form=="pose": value=pose
        elif form=="translation": value=pose[:3]
        elif form=="rotation_matrix":
            # Rotated basis vectors are matrix columns; serialize row-major.
            columns=[_rotate(pose[3:],basis) for basis in ([1,0,0],[0,1,0],[0,0,1])]
            value=[columns[col][row] for row in range(3) for col in range(3)]
        else: raise ProfileError(f"unsupported calibration format: {form}")
        result[parameter]=[float(v) for v in value]
    return result
