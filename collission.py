import math

from vector2d import Vector2D

PENETRATION_SLOP = 0.5 #Pixels
CORRECTION_PERCENT = 0.8 #Percentage of penetration to correct

def detect_collision(obj1, obj2):
    dx = obj2.position.x - obj1.position.x
    dy = obj2.position.y - obj1.position.y
    r = obj1.radius + obj2.radius
    return dx * dx + dy * dy <= r * r

def _positional_correction(obj1, obj2, normal, penetration):
    inv_mass_sum = obj1.inv_mass + obj2.inv_mass
    if inv_mass_sum == 0:
        return
    correction_mag = max(penetration - PENETRATION_SLOP, 0.0) / inv_mass_sum * CORRECTION_PERCENT
    correction = normal * correction_mag
    obj1.position -= correction * obj1.inv_mass
    obj2.position += correction * obj2.inv_mass

def _apply_contact_impulse(obj1, obj2, normal, contact_point):
    obj1.wake()
    obj2.wake()

    r1 = contact_point - obj1.position
    r2 = contact_point - obj2.position

    v1 = obj1.velocity + Vector2D(-obj1.angular_velocity * r1.y, obj1.angular_velocity * r1.x)
    v2 = obj2.velocity + Vector2D(-obj2.angular_velocity * r2.y, obj2.angular_velocity * r2.x)
    relative_velocity = v2 - v1
    vel_along_normal = relative_velocity.dot(normal)
    if vel_along_normal > 0:
        return
    
    inv_mass_sum = obj1.inv_mass + obj2.inv_mass
    if inv_mass_sum == 0.0:
        return
    
    restitution = min(obj1.restitution, obj2.restitution)

    r1n = r1.cross(normal)
    r2n = r2.cross(normal)
    denom_n = inv_mass_sum + (r1n ** 2) * obj1.inv_inertia + (r2n ** 2) * obj2.inv_inertia
    j = -(1 + restitution) * vel_along_normal / denom_n
    impulse_n = normal * j
    obj1.apply_impulse(impulse_n * -1, contact_point)
    obj2.apply_impulse(impulse_n, contact_point) 

    v1 = obj1.velocity + Vector2D(-obj1.angular_velocity * r1.y, obj1.angular_velocity * r1.x)
    v2 = obj2.velocity + Vector2D(-obj2.angular_velocity * r2.y, obj2.angular_velocity * r2.x)
    relative_velocity = v2 - v1
    tangent = relative_velocity - normal * relative_velocity.dot(normal)
    tangent_mag = tangent.magnitude()
    if tangent_mag < 1e-6:
        return
    tangent = tangent / tangent_mag

    r1t = r1.cross(tangent)
    r2t = r2.cross(tangent)
    denom_t = inv_mass_sum + (r1t ** 2) * obj1.inv_inertia + (r2t ** 2) * obj2.inv_inertia
    jt = -relative_velocity.dot(tangent) / denom_t

    mu = math.sqrt(obj1.friction ** 2 + obj2.friction ** 2)
    if abs(jt) < j * mu:
        jt = math.copysign(mu * j, jt)

    impulse_t = tangent * jt
    obj1.apply_impulse(impulse_t * -1, contact_point)
    obj2.apply_impulse(impulse_t, contact_point)


def resolve_collision(obj1, obj2):
    delta = obj2.position - obj1.position
    dist_squared = delta.magnitude_squared()
    radius_sum = obj1.radius + obj2.radius
    if dist_squared >= radius_sum * radius_sum:
        return
    
    distance = math.sqrt(dist_squared)
    if distance == 0.0:
        normal = Vector2D(1, 0)
        distance = 0.0
    else:
        normal = delta / distance

    penetration = radius_sum - distance
    _positional_correction(obj1, obj2, normal, penetration)

    contact_point = obj1.position + normal * obj1.radius
    _apply_contact_impulse(obj1, obj2, normal, contact_point)



class _StaticWall:
    __slots__ = ('position', 'velocity', 'angular_velocity', 'inv_mass', 'inv_inertia', 'restitution', 'friction')

    def __init__(self):
        self.position = Vector2D(0, 0)
        self.velocity = Vector2D(0, 0)
        self.angular_velocity = 0.0
        self.inv_mass = 0.0
        self.inv_inertia = 0.0
        self.restitution = 1.0
        self.friction = 0.6

    def apply_impulse(self, *args, **kwargs):
        pass

    def wake(self):
        pass


_WALL = _StaticWall()

def _resolve_wall_contact(obj, contact_point, normal, penetration):
    if penetration > PENETRATION_SLOP and obj.inv_mass > 0.0:
        correction_mag = (penetration - PENETRATION_SLOP) * CORRECTION_PERCENT
        obj.position += normal * correction_mag
    
    _apply_contact_impulse(_WALL, obj, normal, contact_point)

def check_boundary_collision(obj, width, height):
    
    pen = obj.radius - obj.position.x
    if pen > 0.0:
        contact = Vector2D(0.0, obj.position.y)
        _resolve_wall_contact(obj, contact, Vector2D(1.0, 0.0), pen)

    pen = obj.position.x + obj.radius - width
    if pen > 0.0:
        contact = Vector2D(width, obj.position.y)
        _resolve_wall_contact(obj, contact, Vector2D(-1.0, 0.0), pen)

    pen = obj.radius - obj.position.y
    if pen > 0.0:
        contact = Vector2D(obj.position.x, 0.0)
        _resolve_wall_contact(obj, contact, Vector2D(0.0, 1.0), pen)

    pen = obj.position.y + obj.radius - height
    if pen > 0.0:
        contact = Vector2D(obj.position.x, height)
        _resolve_wall_contact(obj, contact, Vector2D(0.0, -1.0), pen)