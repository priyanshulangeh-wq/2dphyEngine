import math

from vector2d import Vector2D

SLEEP_LINEAR_THRESHOLD = 8.0 #Pixels per second
SLEEP_ANGULAR_THRESHOLD = 0.5 #Radians per second
SLEEP_TIME_REQUIRED = 0.5 #Seconds

class PhysicsObject:
    def __init__(self, position=Vector2D(0, 0), mass=1.0, velocity=None, radius=10.0, angle=0.0):
        #linear properties
        self.position = position
        self.velocity = velocity.copy() if velocity else Vector2D(0, 0)
        self.mass = mass 
        #inverse mass is used for calculations, so we store it directly
        self.inv_mass = 0.0 if mass == 0 else 1.0 / mass
        self.radius = radius

        #force accumulator
        self.force = Vector2D(0, 0)

        #angular state
        self.angle = angle
        self.angular_velocity = 0.0
        self.angular_acceleration = 0.0
        self.torque = 0.0

        #solid disk
        self.moment_of_inertia = 0.5 * self.mass * (self.radius ** 2)
        self.inv_inertia = 0.0 if self.moment_of_inertia <= 0 else 1.0 / self.moment_of_inertia

        #damping
        self.linear_damping = 0.1
        self.angular_damping = 0.4

        self.drag_coefficient = 0.0005

        self.friction = 0.4

        self.restitution = 0.4

        #sleeping state
        self.is_sleeping = False
        self._rest_time = 0.0

    def apply_force(self, force, point=None):
        self.force += force
        if point is not None:
            r = point - self.position
            self.torque += r.cross(force)

        if force.x != 0 or force.y != 0:
            self.wake()

    def apply_impulse(self, impulse, point=None):
        if self.inv_mass == 0.0:
            return
        self.velocity += impulse * self.inv_mass
        if point is not None and self.inv_inertia > 0.0:
            r = point - self.position
            self.angular_velocity += r.cross(impulse) * self.inv_inertia
        self.wake()

    def apply_torque(self, torque):
        self.torque += torque

    def wake(self):
        self.is_sleeping = False
        self._rest_time = 0.0

    def _update_sleep_state(self, dt):
        if self.inv_mass == 0.0:
            return
        speed_sq= self.velocity.magnitude_squared()
        if speed_sq < SLEEP_LINEAR_THRESHOLD ** 2 and abs(self.angular_velocity) < SLEEP_ANGULAR_THRESHOLD:
            self._rest_time += dt
            if self._rest_time >= SLEEP_TIME_REQUIRED:
                self.is_sleeping = True
                self.velocity = Vector2D(0, 0)
                self.angular_velocity = 0.0
        else:
            self._rest_time = 0.0

    def update(self, dt):
        if self.is_sleeping or self.inv_mass == 0.0:
            self.force = Vector2D(0, 0)
            self.torque = 0.0
            return
        
        if self.drag_coefficient > 0:
            speed = self.velocity.magnitude()
            if speed > 0:
                self.force += -self.drag_coefficient * speed * self.velocity
        
        self.acceleration = self.force * self.inv_mass
        self.velocity += self.acceleration * dt

        if self.linear_damping > 0:
            self.velocity *= math.exp(-self.linear_damping * dt)
        self.position += self.velocity * dt

        self.angular_acceleration = self.torque * self.inv_inertia
        self.angular_velocity += self.angular_acceleration * dt

        if self.angular_damping > 0:
            self.angular_velocity *= math.exp(-self.angular_damping * dt)
        self.angle += self.angular_velocity * dt

        self.force = Vector2D(0, 0)
        self.torque = 0.0

        self._update_sleep_state(dt)

    def get_linear_kinetic_energy(self):
        return 0.5 * self.mass * self.velocity.magnitude_squared()
    
    def get_angular_kinetic_energy(self):
        return 0.5 * self.moment_of_inertia * (self.angular_velocity ** 2)
    
    def get_total_kinetic_energy(self):
        return self.get_linear_kinetic_energy() + self.get_angular_kinetic_energy()
    
    def __repr__(self):
        return (f"PhysicsObject(position={self.position}, velocity={self.velocity}, mass={self.mass}, sleeping={self.is_sleeping})")