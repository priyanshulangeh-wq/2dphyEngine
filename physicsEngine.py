from vector2d import Vector2D
from collision import detect_collision, resolve_collision, check_boundary_collision
from physicsObject import PhysicsObject

class PhysicsEngine:
    def __init__(self, width = 800, height = 600, sub_steps = 4, solver_iterations = 10):
        self.objects = []
        self.width = width
        self.height = height
        self.gravity = Vector2D(0, 980)  # Gravity in pixels per second squared
        self.dt = 1.0 / 60.0  # Time step in seconds
        self.sub_steps = sub_steps
        self.solver_iterations = max(1, solver_iterations)

    def add_object(self, obj):
        self.objects.append(obj)

    def remove_object(self, obj):
        if obj in self.objects:
            self.objects.remove(obj)
    
    def clear(self):
        self.objects.clear()

    
    def apply_gravity(self):
        for obj in self.objects:
            if obj.inv_mass == 0.0 or obj.is_sleeping:
                continue
            obj.apply_force(self.gravity * obj.mass)

    def _step(self, dt):
        self.apply_gravity()
                
        for obj in self.objects:
            obj.update(dt)

        n = len(self.objects)
        for _ in range(self.solver_iterations):
            for i in range(n):
                a = self.objects[i]
                check_boundary_collision(a, self.width, self.height)
                for j in range(i + 1, n):
                    b = self.objects[j]
                    if detect_collision(a, b):
                        resolve_collision(a, b)

    
    def update(self):
        if dt is None:
            dt = self.dt
        sub_dt = dt / self.sub_steps
        for _ in range(self.sub_steps):
            self._step(sub_dt)


    def get_total_energy(self):
        return sum(obj.get_total_energy() for obj in self.objects)
    
    