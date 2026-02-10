from time import sleep
import math

RATE_LIMIT = 0.2  # deg/s
REACTION_WHEEL_MAX_RPM = 3500.0  # RPM
REACTIONWHEEL_I = 1e-4  # kg*m^2
SPACECRAFT_I = 0.1

DT = 1 / 10  # 10hz
K = 0.02  # N*m per (rad/s)


class ReactionWheel:
    def __init__(self, rpm: float):
        self.rpm: float = rpm
        self.mom_inertia: float = REACTIONWHEEL_I

    def apply_torque(self, tau: float, dt: float) -> float:
        if dt <= 0:
            return 0.0

        # Current wheel angular speed in rad/s
        w = self.rpm_in_rads()

        # Max wheel speed in rad/s
        w_max = REACTION_WHEEL_MAX_RPM * (2.0 * math.pi / 60.0)

        # Predict next wheel speed if we applied tau as-is
        # wheel accel: alpha_w = (-tau)/I_w
        w_pred = w + ((-tau) / self.mom_inertia) * dt

        tau_actual = tau

        # If applying tau would exceed speed limits, limit tau so w_next hits the limit exactly
        if w_pred > w_max:
            # want w_next = +w_max
            # w_next = w + (-tau_actual/Iw)*dt  => tau_actual = (w - w_next)*Iw/dt
            print("Wheel is saturated")
            tau_actual = (w - w_max) * self.mom_inertia / dt
        elif w_pred < -w_max:
            # want w_next = -w_max
            tau_actual = (w + w_max) * self.mom_inertia / dt

        # Now integrate using tau_actual (physically consistent)
        w_next = w + ((-tau_actual) / self.mom_inertia) * dt

        # Convert back to RPM for storage/display
        self.rpm = w_next * (60.0 / (2.0 * math.pi))

        return tau_actual

    def rpm_in_rads(self) -> float:
        return self.rpm * ((2.0 * math.pi) / 60.0)


class SpaceCraftBody:
    def __init__(self, rate: float):
        self.angular_rate = math.radians(rate)
        self.mom_inertia = SPACECRAFT_I

    def apply_torque(self, tau: float, dt: float):
        # tau is torque applied to spacecraft body (N·m)
        alpha = tau / self.mom_inertia  # rad/s^2
        self.angular_rate += alpha * dt  # rad/s


reaction_wheel = ReactionWheel(0)
spacecraft = SpaceCraftBody(6)


def control_loop():

    rate = spacecraft.angular_rate
    print(f"Sensor val (ω):   {math.degrees(rate):.3f} deg/s")

    if not abs(rate) > math.radians(RATE_LIMIT):
        print("Angular rate is within acceptable range pass")

    else:
        # 1) Controller: desired body torque
        tau_cmd = -K * rate

        # 2) Actuator: wheel enforces saturation and returns what it could actually apply
        tau_actual = reaction_wheel.apply_torque(tau=tau_cmd, dt=DT)

        # 3) Plant: apply the same actual torque to the spacecraft
        spacecraft.apply_torque(tau=tau_actual, dt=DT)
        saturation = reaction_wheel.rpm / REACTION_WHEEL_MAX_RPM * 100
        # 4) Telemetry
        print(f"Torque request (tau):   {tau_cmd:.6f} N*m")
        print(f"Torque actual:    {tau_actual:.6f} N*m")
        print(
            f"Wheel speed:      {reaction_wheel.rpm:.1f} rpm, {saturation:.2f} % Saturation)"
        )
        print("Angular rate is too high, applying counter measures")
        # buffer[]
    sleep(DT)


while True:
    if spacecraft.angular_rate < math.radians(RATE_LIMIT):
        print("Angular rate is within acceptable range,")
        break
    control_loop()
