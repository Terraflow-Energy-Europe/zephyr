# Copyright (c) 2026 Terraflow Energy Europe
# SPDX-License-Identifier: Apache-2.0

"""
Checks the EVAL-AD74416H-ARDZ emulator's SPICE files with ngspice.

Export: the application drives channel B and GPIO_A, the emulator records them
and writes run.inc, and ngspice simulates a circuit that includes it. The
simulated node voltages must follow the steps the application drove.

Replay: ngspice simulates an RC charging curve and writes it with wrdata. The
emulator plays the file into I/OP_A, and channel A's readings through the
AD74416H driver must follow the curve.
"""

import math
import shutil
import subprocess
import tempfile
import time
from bisect import bisect_left
from pathlib import Path

import pytest
from twister_harness import Shell

NGSPICE = shutil.which('ngspice')
pytestmark = pytest.mark.skipif(NGSPICE is None, reason='ngspice is not installed')


def run(shell: Shell, command: str) -> list[str]:
    lines = shell.exec_command(command)
    assert not any('rror' in line or 'Failed' in line for line in lines), (command, lines)
    return lines


def ngspice(netlist: Path) -> None:
    result = subprocess.run(
        [NGSPICE, '-b', str(netlist)], capture_output=True, text=True, timeout=120
    )
    log = result.stdout + result.stderr
    assert result.returncode == 0, log
    assert 'Error' not in log and 'error' not in log, log


def read_columns(path: Path) -> tuple[list[float], list[float]]:
    """Time and value columns of a PWL or wrdata file."""
    times, values = [], []
    for line in path.read_text().splitlines():
        fields = line.split()
        try:
            t, v = float(fields[0]), float(fields[1])
        except (IndexError, ValueError):
            continue
        times.append(t)
        values.append(v)
    return times, values


def value_at(times: list[float], values: list[float], t: float) -> float:
    """Linear interpolation, holding the ends."""
    i = bisect_left(times, t)
    if i == 0:
        return values[0]
    if i == len(times):
        return values[-1]
    t0, t1 = times[i - 1], times[i]
    v0, v1 = values[i - 1], values[i]
    return v0 if t1 == t0 else v0 + (v1 - v0) * (t - t0) / (t1 - t0)


def steps(path: Path) -> list[tuple[float, float, float]]:
    """(time, value before, value after) of each step in a recorded PWL file."""
    times, values = read_columns(path)
    return [
        (times[i], values[i - 1], values[i])
        for i in range(1, len(times))
        if values[i] != values[i - 1]
    ]


@pytest.fixture
def workdir():
    """A short host directory: the shell echoes commands within one terminal line."""
    path = Path(tempfile.mkdtemp(prefix='es'))
    yield path
    shutil.rmtree(path, ignore_errors=True)


@pytest.fixture
def board(shell: Shell):
    run(shell, 'emul eval reset')
    run(shell, 'spice vout b 0')
    run(shell, 'spice gpio a 0')
    yield
    run(shell, 'emul eval reset')


def test_export(shell: Shell, board, workdir: Path):
    prefix = workdir / 'run'

    run(shell, 'emul eval rec add dac_b gpio_a')
    run(shell, 'emul eval rec start')
    for command in (
        'spice vout b 2000000',
        'spice gpio a 1',
        'spice vout b 5000000',
        'spice gpio a 0',
    ):
        time.sleep(0.05)
        run(shell, command)
    time.sleep(0.05)
    run(shell, 'emul eval rec stop')
    run(shell, f'emul eval rec write {prefix}')

    dac_steps = steps(workdir / 'run_dac_b.pwl')
    gpio_steps = steps(workdir / 'run_gpio_a.pwl')
    assert len(dac_steps) == 2, dac_steps
    assert len(gpio_steps) == 2, gpio_steps
    tstop = max(t for t, _, _ in dac_steps + gpio_steps) + 0.02

    out = workdir / 'out.data'
    netlist = workdir / 'export.cir'
    netlist.write_text(
        '* Outputs recorded by the EVAL-AD74416H-ARDZ emulator\n'
        f'.include {prefix}.inc\n'
        'RLOAD dac_b 0 1k\n'
        'RGPIO gpio_a 0 100k\n'
        '.control\n'
        'set wr_singlescale\n'
        f'tran 10u {tstop:.6f}\n'
        f'wrdata {out} v(dac_b) v(gpio_a)\n'
        '.endc\n'
        '.end\n'
    )
    ngspice(netlist)

    rows = [line.split() for line in out.read_text().splitlines() if line.strip()]
    times = [float(r[0]) for r in rows]
    dac = [float(r[1]) for r in rows]
    gpio = [float(r[2]) for r in rows]

    # The simulated nodes follow each step: the old value just before it, the
    # new value just after
    for t, before, after in dac_steps:
        assert value_at(times, dac, t - 1e-4) == pytest.approx(before, abs=1e-3)
        assert value_at(times, dac, t + 1e-4) == pytest.approx(after, abs=1e-3)
    assert dac_steps[-1][2] == pytest.approx(5.0, abs=1e-3)
    for t, before, after in gpio_steps:
        assert value_at(times, gpio, t - 1e-4) == pytest.approx(before, abs=1e-3)
        assert value_at(times, gpio, t + 1e-4) == pytest.approx(after, abs=1e-3)
    assert max(gpio) == pytest.approx(3.3, abs=1e-3)


def test_replay(shell: Shell, board, workdir: Path):
    data = workdir / 'rc.data'
    netlist = workdir / 'rc.cir'
    # 5 V into 10 kohm and 100 uF: a 1 s time constant
    netlist.write_text(
        '* RC charging curve\n'
        'V1 in 0 PWL(0 0 1m 5)\n'
        'R1 in out 10k\n'
        'C1 out 0 100u\n'
        '.control\n'
        'set wr_singlescale\n'
        'tran 5m 3\n'
        f'wrdata {data} v(out)\n'
        '.endc\n'
        '.end\n'
    )
    ngspice(netlist)
    sim_t, sim_v = read_columns(data)
    assert sim_v[-1] == pytest.approx(5 * (1 - math.exp(-3)), abs=0.01)

    run(shell, f'emul eval wave load a.op {data}')
    start_lo = time.monotonic()
    run(shell, 'emul eval wave start a.op')
    start_hi = time.monotonic()

    readings = 0
    while time.monotonic() - start_lo < 3.2:
        t_lo = time.monotonic()
        lines = run(shell, 'spice vin a')
        t_hi = time.monotonic()
        uv = next(int(line.split('=')[1]) for line in lines if line.startswith('uv='))

        # The reading was taken some time in this window after the start; the
        # curve rises, so it lies between its values at the window's ends
        lo = value_at(sim_t, sim_v, t_lo - start_hi)
        hi = value_at(sim_t, sim_v, t_hi - start_lo)
        assert lo - 0.005 <= uv / 1e6 <= hi + 0.005, (t_lo - start_lo, uv, lo, hi)
        readings += 1
        time.sleep(0.2)

    assert readings >= 10
