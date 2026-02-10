from time import sleep, monotonic
from collections import deque
import random


def apply_random_noise(
    value: float, min_pct: float = 0.05, max_pct: float = 0.50
) -> float:
    """
    Adds signed noise whose magnitude is uniformly random between min_pct and max_pct
    of |value|. Returns the noisy value (value + signed_delta).
    """
    mag = abs(value) * random.uniform(min_pct, max_pct)
    sign = random.choice((-1.0, 1.0))
    return value + sign * mag


class TMChannel:
    def __init__(
        self,
        freq: float,
        upper_lim: float,
        lower_lim: float,
        rate_lim: list[float, int],
        name: str = "None",
        noise_pct: float = 0.5,  # e.g. 0.10 = +-10% of range
        start_value: float | None = None,  # if None, start at midpoint
    ):
        self.freq = float(freq)
        self.name = name
        self.upper_lim = float(upper_lim)
        self.lower_lim = float(lower_lim)
        self.rate_threshold = float(rate_lim[0])
        self.rate_window = int(rate_lim[1])

        self.noise_pct = float(noise_pct)

        if start_value is None:
            self.value = (self.upper_lim + self.lower_lim) / 2.0
        else:
            self.value = float(start_value)
        self.period = 1.0 / self.freq
        self.next_t = monotonic()
        self.history = deque(maxlen=self.rate_window + 1)

    def sample_value(self) -> float:
        window_range = self.upper_lim - self.lower_lim
        # use apply_random_noise unchanged, but make min=max so magnitude is fixed at pct*range
        noisy = apply_random_noise(window_range, 0, self.noise_pct)
        delta = noisy - window_range
        return self.value + delta


def telemetry_monitor_loop(channels: list[TMChannel], run_for_s: float = 10.0) -> None:

    RESET = "\033[0m"
    RED = "\033[31m"
    GREEN = "\033[32m"
    BLUE = "\033[34m"

    # Hard-coded base colors by channel order:
    # 1 -> normal (no color), 2 -> green, 3 -> blue
    base_colors = {
        0: "",  # channel 1
        1: GREEN,  # channel 2
        2: BLUE,  # channel 3
    }
    start = monotonic()
    end = start + run_for_s

    # init next sample times
    now = monotonic()
    for ch in channels:
        ch.next_t = now

    while monotonic() < end:
        now = monotonic()

        for idx, ch in enumerate(channels):
            if now >= ch.next_t:
                v = ch.sample_value()
                ch.history.append((now, v))

                fault_range = (v > ch.upper_lim) or (v < ch.lower_lim)

                fault_rate = False
                roc = None
                if len(ch.history) >= (ch.rate_window + 1):
                    t_old, v_old = ch.history[0]
                    dt = now - t_old
                    if dt > 0:
                        roc = abs((v - v_old) / dt)  # value/s
                        fault_rate = roc > ch.rate_threshold

                flags = []
                if fault_range:
                    flags.append("RANGE")
                if fault_rate:
                    flags.append("RATE")
                flags_s = ",".join(flags) if flags else "OK"

                color = RED if (fault_range or fault_rate) else base_colors.get(idx, "")

                roc_s = f"{roc:8.3f}" if roc is not None else "   n/a  "
                print(
                    f"{color}[{now - start:6.2f}s] {ch.name:>12s} "
                    f"v={v:8.3f} roc={roc_s} flags={flags_s}{RESET}"
                )

                ch.next_t += ch.period

        next_due = min(ch.next_t for ch in channels)
        sleep_time = max(0.0, next_due - monotonic())
        sleep(min(sleep_time, 0.01))


# Channel inits
channel_one = TMChannel(
    freq=1.0,
    upper_lim=80,
    lower_lim=-20,
    rate_lim=[5, 3],
    name="OBC Temp",
    noise_pct=0.4,
    start_value=79,
)
channel_two = TMChannel(
    freq=3.0,
    upper_lim=8.4,
    lower_lim=6.4,
    rate_lim=[0.3, 3],
    name="Battery pack",
    noise_pct=0.05,
)
channel_three = TMChannel(
    freq=10,
    upper_lim=15,
    lower_lim=-15,
    rate_lim=[2, 5],
    name="IMU rate",
    noise_pct=0.03,
)

telemetry_monitor_loop([channel_one, channel_two, channel_three], run_for_s=60.0)
