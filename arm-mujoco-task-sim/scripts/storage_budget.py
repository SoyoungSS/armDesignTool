"""Conservative recording/export disk estimate and runtime reserve check."""
import math
import shutil

RESERVE_BYTES = 256 * 1024 * 1024


def estimate(contract, joint_count, section_count, sensor_components, actuator_count, object_count, free_bytes):
    steps = math.ceil(contract['max_time_s'] / contract['dt_s']) + 1
    # CSV lengths vary; include duplicate per-module exports and report overhead.
    per_step = 1024 + 220*joint_count + 400*section_count + 80*sensor_components + 160*actuator_count + 400*object_count
    expected = steps * per_step * 2 + RESERVE_BYTES
    return dict(status='passed' if free_bytes >= expected else 'failed', available_bytes=free_bytes,
                estimated_required_bytes=expected, estimated_steps=steps, reserve_bytes=RESERVE_BYTES,
                scope='Conservative CSV and export estimate, not a storage guarantee')


def check_space(directory):
    free = shutil.disk_usage(directory).free
    if free < RESERVE_BYTES:
        raise OSError(f'STORAGE_RESERVE_LOW: only {free/1024**2:.1f} MiB free; preserving partial run before disk exhaustion')
