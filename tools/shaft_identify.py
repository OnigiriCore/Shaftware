"""Identify two locked-rotor virtual axes from uniform voltage/current samples."""
import argparse
import csv
import json
import math
from pathlib import Path

FIELDS = ["axis", "dq", "time_us", "voltage_v", "current_a"]
PERIOD = 25
DT = PERIOD * 1e-6
CHANNELS = [(axis, dq) for axis in ("0", "1") for dq in "dq"]


def demo():
    """Independent first-order plant, quantized 10 A full-scale acquisition."""
    for axis, dq in CHANNELS:
        r, ld, lq = [(0.32, 0.00024, 0.00031), (0.47, 0.00038, 0.00044)][int(axis)]
        decay = math.exp(-r * DT / (ld if dq == "d" else lq))
        current = 0.0
        for k in range(512):
            voltage = (0.65, -0.35, 0.2, -0.55)[(k // 32) % 4]
            yield axis, dq, k * PERIOD, voltage, round(current * 32768 / 10) * 10 / 32768
            current = decay * current + (1 - decay) * voltage / r


def fit(samples):
    # Regress i[k+1] = a*i[k] + b*v[k] + c. Reserve the last quarter
    # for an open-loop replay, so small biased one-step errors accumulate.
    if len(samples) < 128:
        raise ValueError("short channel")
    end = len(samples) * 3 // 4
    rows = [(i, v, nxt) for (i, v), (nxt, _) in zip(samples[:end], samples[1:])]
    mi, mv, mn = [math.fsum(col) / end for col in zip(*rows)]
    x, u, y = zip(*[(i-mi, v-mv, n-mn) for i, v, n in rows])

    def dot(p, q):
        return math.fsum(i*j for i, j in zip(p, q))

    xx, uu, xu = dot(x, x), dot(u, u), dot(x, u)
    det = xx*uu - xu*xu
    if det <= 1e-4*xx*uu or min(xx, uu) < end*1e-4:
        raise ValueError("insufficient excitation")
    a = (uu*dot(x, y) - xu*dot(u, y)) / det
    b = (xx*dot(u, y) - xu*dot(x, y)) / det
    c = mn - a*mi - b*mv
    if not (0 < a < 1 and b > 0 and abs(c) <= 0.05*b):
        raise ValueError("invalid pole, polarity or offset")
    r = (1-a)/b
    return r, -r*DT/math.log(a)


def replay(samples, r, inductance):
    # Use the exported common resistance and no hidden regression intercept.
    end = len(samples) * 3 // 4
    a = math.exp(-r*DT/inductance)
    b = -math.expm1(-r*DT/inductance)/r
    pred = samples[end][0]
    error = max(abs(a*i + b*v - n)
                for (i, v), (n, _) in zip(samples[:end], samples[1:]))
    for (_, v), (n, _) in zip(samples[end:], samples[end+1:]):
        pred = a*pred + b*v
        error = max(error, abs(pred - n))
    if error > 0.01 or max(i for i, _ in samples[end:])-min(i for i, _ in samples[end:]) < 0.05:
        raise ValueError("replay error or flat holdout")
    return error


def identify(rows):
    channels = {key: [] for key in CHANNELS}
    for axis, dq, time, voltage, current in rows:
        if (axis, dq) not in channels:
            raise ValueError("unknown channel")
        samples = channels[axis, dq]
        v, i = float(voltage), float(current)
        if isinstance(time, str):
            time = int(time)
        if time != PERIOD*len(samples) or not (abs(v) <= 12 and abs(i) < 9.99):
            raise ValueError("time, voltage or current outside lab envelope")
        samples.append((i, v))
    result = []
    for axis in ("0", "1"):
        rd, ld = fit(channels[axis, "d"])
        rq, lq = fit(channels[axis, "q"])
        r = (rd + rq) / 2
        if abs(rd-rq) > 0.05*r:
            raise ValueError("inconsistent d/q resistance")
        ed = replay(channels[axis, "d"], r, ld)
        eq = replay(channels[axis, "q"], r, lq)
        # Match the virtual PWM conversion in virtual_axes.c.
        scale = 32768 * 10 / (24 * (0.5 - 120/60400)) * 2 * math.pi * 350
        gains = [round(scale*x) for x in (ld, lq, r*DT)]
        if not all(0 < g <= 32767 for g in gains):
            raise ValueError("unrepresentable gains")
        result.append(dict(axis=int(axis), R=r, Ld=ld, Lq=lq, peak_error_a=max(ed, eq),
                           kp_d=gains[0], kp_q=gains[1], ki=gains[2]))
    return result


def prepare(source, out):
    with source.open(newline="", encoding="utf-8") as stream:
        rows = csv.reader(stream, strict=True)
        if next(rows, None) != FIELDS:
            raise ValueError("expected " + ",".join(FIELDS))
        result = identify(rows)
    out.mkdir(exist_ok=True, parents=True)
    header = "/* 40 kHz virtual axes only. Columns: Kpd, Kpq, Ki. */\n"
    header += "static const int16_t shaft_rl[2][3] = {\n"
    for m in result:
        header += "    {%d, %d, %d},\n" % (m["kp_d"], m["kp_q"], m["ki"])
    (out/"shaft_rl.h").write_text(header + "};\n")
    (out/"motors.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("samples", type=Path)
    parser.add_argument("--demo", action="store_true", help="create new synthetic samples")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    try:
        if args.demo:
            args.samples.parent.mkdir(exist_ok=True, parents=True)
            with args.samples.open("x", newline="") as stream:
                writer = csv.writer(stream)
                writer.writerow(FIELDS)
                writer.writerows(demo())
        print(json.dumps(prepare(args.samples, args.out), indent=2))
    except (OSError, ValueError, csv.Error) as exc:
        parser.error(str(exc))
