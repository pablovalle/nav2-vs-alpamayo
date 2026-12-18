"""Sensor range perturbation, IMU perturbation, and monotonic ordered delivery queues."""
from collections import deque
import math
import random
import numpy as np


def perturb_ranges(ranges, rng, std_m=0., noise_per_m=0., dropout=0., bias_m=0.):
    result = np.asarray(ranges).copy()
    hit = np.isfinite(result)
    result[hit] += rng.normal(0., 1., int(hit.sum())) * (std_m + noise_per_m * result[hit]) + bias_m
    result[hit & (rng.random(len(result)) < dropout)] = np.inf
    return result


class DeliveryQueue:
    def __init__(self, latency_s, jitter_s=0., distribution='exponential', rng=None):
        if not (math.isfinite(latency_s) and latency_s >= 0 and math.isfinite(jitter_s) and jitter_s >= 0):
            raise ValueError('Delivery delay and jitter must be finite and nonnegative')
        if distribution not in ('normal', 'exponential'):
            raise ValueError('Invalid jitter distribution')
        self.latency, self.jitter, self.distribution = latency_s, jitter_s, distribution
        self.rng = rng or random.Random(3)
        self.queue = deque()

    def push(self, stamp, payload):
        jitter = 0.
        if self.jitter:
            jitter = (self.rng.gauss(0., self.jitter) if self.distribution == 'normal'
                      else self.rng.expovariate(1. / self.jitter))
        at = max(stamp, stamp + self.latency + jitter)
        if self.queue:
            at = max(at, self.queue[-1][0])
        self.queue.append((at, stamp, payload))
        return at

    def due(self, now):
        while self.queue and self.queue[0][0] <= now + 1e-9:
            _, stamp, payload = self.queue.popleft()
            yield stamp, payload


class ImuErrors:
    """Per-run constant bias, per-sample white noise, and ordered transport delay."""

    def __init__(self, config, seed, scale=1.):
        for key in ('gyro_std_rad_s', 'accel_std_mps2', 'gyro_bias_std_rad_s',
                    'accel_bias_std_mps2', 'latency_s', 'jitter_s'):
            value = config[key]
            if type(value) not in (int, float) or not math.isfinite(value) or value < 0:
                raise ValueError('Invalid IMU error parameter: ' + key)
        if type(scale) not in (int, float) or not math.isfinite(scale) or scale < 0:
            raise ValueError('Invalid IMU noise scale')
        self.config = dict(config)
        self.scale = float(scale)
        self.rng = np.random.default_rng(seed + 71)
        self.gyro_bias = self.rng.normal(0., config['gyro_bias_std_rad_s'] * self.scale, 3)
        self.accel_bias = self.rng.normal(0., config['accel_bias_std_mps2'] * self.scale, 3)
        self.delivery = DeliveryQueue(
            config['latency_s'] * self.scale,
            config['jitter_s'] * self.scale,
            'normal',
            random.Random(seed + 73),
        )

    def measure(self, gyro, accel):
        c, s = self.config, self.scale
        return (
            np.asarray(gyro, dtype=float) + self.gyro_bias + self.rng.normal(0., c['gyro_std_rad_s'] * s, 3),
            np.asarray(accel, dtype=float) + self.accel_bias + self.rng.normal(0., c['accel_std_mps2'] * s, 3),
        )
