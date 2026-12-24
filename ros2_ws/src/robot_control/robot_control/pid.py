class PID:
    """Pengendali PID diskret dengan batas keluaran dan anti-windup."""

    def __init__(self, kp, ki=0.0, kd=0.0, output_limit=None):
        if output_limit is not None and output_limit <= 0:
            raise ValueError("output_limit harus positif")
        self.kp, self.ki, self.kd = kp, ki, kd
        self.output_limit = output_limit
        self.integral = 0.0
        self.prev_error = None

    def update(self, setpoint, measurement, dt):
        if dt <= 0:
            raise ValueError("dt harus lebih besar dari 0")
        error = setpoint - measurement
        derivative = 0.0
        if self.prev_error is not None:
            derivative = (error - self.prev_error) / dt
        self.prev_error = error

        integral = self.integral + error * dt
        output = self.kp * error + self.ki * integral + self.kd * derivative
        if self.output_limit is None:
            self.integral = integral
            return output

        limited = max(-self.output_limit, min(self.output_limit, output))
        # Anti-windup (conditional integration): integral dibekukan saat
        # keluaran jenuh dan error mendorong makin jauh ke arah jenuh.
        if output == limited or output * error < 0:
            self.integral = integral
        return limited

    def reset(self):
        """Kosongkan state, misalnya setelah emergency stop."""
        self.integral = 0.0
        self.prev_error = None
