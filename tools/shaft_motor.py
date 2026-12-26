"""Offline motorBench 2.50 importer. No plugin, template evaluation or board access."""
import hashlib
import json
import math
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[1]
MOTORS = ('elra', 'linix')
PINS = {
    'foc.c': '16819bef6b8ea7c95bf3105b5bf9d50851fdf9f624f0253116abb661dd9f339e',
    'sat_PI.c': '134b8e3c50d59ede00958fa84f81e7e8f1334bb77df470f78b7e9decb08ab588',
    'sat_PI_types.h': '3adcebfd726b41dee12e5d8c53362318926ee08ed1eccc416f2c0ce6bc78f9a4',
    'LICENSE.txt': 'ffae2d3482e9e29acc105f3cd8bea4f4d9c42c586d042052f8a00556edf6020a',
}
UNITS = dict(R='ohms line-neutral', Ld='H line-neutral', Lq='H line-neutral',
             J='Nm/(rad/s^2)', B='Nm/(rad/s)', Tf='Nm', I1='A',
             Ke='V/(rad/s) line-neutral 0-pk', omega_m_max='rad/s')
GAINS = ('KIP', 'KII', 'KWP', 'KWI')


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def require(ok, msg):
    if not ok:
        raise ValueError(msg)


def read_motor(report, foc, timing):
    data = json.loads(report)
    meta = data['metadata']
    require((meta['version'], meta['commit']) == ('R8/RC38', '128946'), 'unknown generation')
    fields = {f['key']: f for f in data['motor']}
    require(len(fields) == len(data['motor']), 'duplicate motor field')
    values = dict(id=fields['id']['value'])
    require(isinstance(values['id'], str) and values['id'], 'missing motor ID')
    for key, unit in dict(UNITS, polePairs=None).items():
        v = fields[key]['value']
        require(fields[key].get('units') == unit and type(v) in (int, float)
                and math.isfinite(v) and (v >= 0 if key in ('Tf','B') else v > 0), key)
        values[key] = v
    require(values['polePairs'] % 1 == 0 and values['polePairs']*2 == fields['poleCount']['value'],
            'pole count')
    def macro(body, name):
        m = re.findall(r'^\s*#define[ \t]+' + name + r'[ \t]+([^\s]+)[ \t]*(?://.*)?$', body, re.M)
        require(len(m) == 1, name)
        return m[0]
    for name in (*GAINS, 'MCAF_CURRENT_CTRL_D_OUT_LIMIT', 'MCAF_CURRENT_CTRL_Q_OUT_LIMIT'):
        v = int(macro(foc, name))
        require(0 < v <= 32767, name)
        if name in GAINS:
            require(macro(foc, name+'_Q') == '15', 'only Q15 gains')
        values[name] = v
    require(float(macro(timing, 'LOOPTIMEINSEC')) == 50e-6 and
            int(macro(timing, 'VELOCITY_LOOP_FREQ_INTEGER')) == 1000, 'unexpected sample interval')
    return values


def project(root, name):
    return root.resolve() / f'zsmt-reference-{name}-lvmc.X'


def prepare(root, out):
    """Pin the two externally supplied motor projects. Only numbers pass into the generated profile."""
    out.mkdir(parents=True, exist_ok=True)
    files = {}
    motors = []
    for name, fh, rh, scale_hash in [
        ('elra','15872acbe76019efffc910e73af21d77f22be4b0dd207f1f27286be7931786cd',
         'c33673d3319a0f3590de056fffcbae3abf29658dad1e761bb9f7bf09dbb51f14',
         '60784160f87b821ff833f685377fb1760c95ffb041c6355bb1629eb68acbc166'),
        ('linix','3987144d4bc5852fa1e4dbe6de7bb41e5e56b920683361adfdad796aa2734ec5',
         '5cb7b0225e37290e74158a9b51068b279715b65b6fbb1e73c169d037c7d2482f',
         'cedfc2536109a675f688e6023c347ad251f28751efa2dc97304f06e6f40d9861')]:
        p = project(root,name) / 'mcc_generated_files/motorBench'
        pins = dict(PINS, **{'parameters/foc_params.h':fh, 'aux-files/report.json':rh,
                    'parameters/mcapi_params.h':scale_hash,
                    'parameters/timing_params.h':'0782ee6353de320cf3829a4ea32b2285baf5f7d40b8703822308548198dea59d'})
        for path, pin in pins.items():
            require(sha(p/path) == pin, f'changed motorBench input {name}/{path}')
            files[name+'/'+path] = pin
        motors.append(read_motor(*[(p/q).read_text() for q in
            ('aux-files/report.json','parameters/foc_params.h','parameters/timing_params.h')]))
        api = (p/'parameters/mcapi_params.h').read_text()
        for key in ('CURRENT','VOLTAGE'):
            scale, = re.findall(r'(?m)^#define\s+MCAPI_FULLSCALE_'+key+r'\s+([0-9.]+)',api)
            motors[-1]['fs_'+key] = float(scale)
    fits = [identify(m) for m in motors]
    (out/'motors.json').write_text(json.dumps(dict(inputs=files, motors=motors, fits=fits),indent=2)+'\n')
    hdr = '/* Virtual axes only. Current gains Q15 at 20 kHz. */\n'
    for key in ('KIP','KII','MCAF_CURRENT_CTRL_D_OUT_LIMIT','MCAF_CURRENT_CTRL_Q_OUT_LIMIT'):
        hdr += f'static const int16_t shaft_{key}[2] = {{%d,%d}};\n' % tuple(m[key] for m in motors)
    for j,key in enumerate(('kp','ki')):
        hdr += f'static const int16_t shaft_tuned_{key}[2] = {{%d,%d}};\n' % tuple(
            item['gains'][j] for item in fits)
    (out/'shaft_gains.h').write_text(hdr)
    return motors


def identify(m):
    """Two synthetic locked-rotor voltage steps, RK4 and Q15 ADC at 40 kHz."""
    dt, current_fs = 1 / 40000, 10.0
    result = []
    for inductance in (m["Ld"], m["Lq"]):
        def slope(i):
            return (0.25 - m["R"]*i) / inductance
        x, h, samples = 0.0, dt/2, []
        for _ in range(600):
            raw = max(-32768, min(32767, round(x/current_fs*32768)))
            samples.append(raw*current_fs/32768)
            for _ in range(2):
                k1 = slope(x)
                k2 = slope(x+h*k1/2)
                k3 = slope(x+h*k2/2)
                k4 = slope(x+h*k3)
                x += h*(k1+2*k2+2*k3+k4)/6
        xs, ys = samples[:-1], samples[1:]
        mx, my = sum(xs)/len(xs), sum(ys)/len(ys)
        a = sum((u-mx)*(v-my) for u,v in zip(xs,ys))/sum((u-mx)**2 for u in xs)
        require(0 < a < 1 and my > a*mx, "non-physical RL fit")
        r = .25*(1-a)/(my-a*mx)
        result.append((r,-r*dt/math.log(a)))
    r = sum(x[0] for x in result)/2
    ld,lq = (x[1] for x in result)
    err = max(abs(u/v-1) for u,v in zip((r,ld,lq),(m["R"],m["Ld"],m["Lq"])))
    require(err <= .02,"RL identification gate")
    scale = 32768*current_fs/(24*(.5-120/4000)) * (2*math.pi*350)
    gains = [round(scale*min(ld,lq)),round(scale*r*dt)]
    require(all(0 < g <= 32767 for g in gains),"gain out of Q15 range")
    return dict(R=r,Ld=ld,Lq=lq,max_relative_error=err,gains=gains)


def prepare_timer(root, out, hal):
    if root.resolve().is_relative_to(ROOT):
        raise ValueError("Supply motorBench from outside the checkout")
    prepare(root,out)
    build_wave(hal,out)


def build_wave(hal, out):
    # Preserve the existing piecewise-linear sine, not a new sine approximation.
    raw = (hal/"src/core/foc_core.c").read_text().split("s_sin_q15[65] = {",1)[1].split("}",1)[0]
    tab = [int(x) for x in raw.split(",") if x.strip()]
    if len(tab)!=65 or tab!=sorted(tab) or (tab[0],tab[-1])!=(0,32767):
        raise ValueError("unexpected quarter-wave reference")
    wave = [tab[k]+((tab[k+1]-tab[k])*j+128)//256
            for k in range(64) for j in range(0,256,4)]+[tab[-1]]
    (out/"shaft_wave.inc").write_text(",\n".join(
        ",".join(map(str,wave[i:i+16])) for i in range(0,len(wave),16))+"\n")
