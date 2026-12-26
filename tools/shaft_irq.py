"""Offline timer workload and matched AK builds. No connection to a board."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess
import sys

from shaft_motor import ROOT, require
from shaft_ak_pi import linked_pi, project
from ssc_lab_profile import lab_folder
from twincat_lab import DEVICE, KEYS, FIXTURE, hex_window

BUILD = ROOT/'build'
# Public source build, XC-DSC 4.00 on Linux. Only a fingerprint is stored.
REVIEWED_HEX_SET = "f9424ef6726482ee90e351be4c09837cf5d5c130888470b552fbe8ddc1806a1a"


def image_set(rows):
    sequence = ''.join(rows[str(rate)+mode][opt]['hex']
                       for rate in (40,100) for mode in ('free','dc') for opt in ('O1','O3'))
    return hashlib.sha256(sequence.encode('ascii')).hexdigest()


def run(tool,*args):
    subprocess.run([sys.executable,'tools/'+tool+'.py',*map(str,args)],
                   cwd=ROOT,timeout=300,check=True)


def digest(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def check(rate,sync):
    suffix = f'-multirate-r8-{rate}k'
    host = BUILD/('ssc-host-sanitized-virtual'+('-sync0' if sync else '')+suffix+'-direct-tuned-irq')
    h = json.loads((host/'evidence.json').read_text())
    require(h['timer_irq'] and h['sanitizers'] and h['rate_khz']==rate and h['direct_pdi']
            and h['tuned_csp'] and not any(x['returncode'] for x in h['results']), 'host')
    units = [cmd[cmd.index('-c')+1] for cmd in h['commands'] if '-c' in cmd]
    for path,item in zip(units,h['sources'],strict=True):
        require(digest(path)==item['sha256'],'host source changed')
    for item in h['generated_inputs']+[h['executable']]:
        require(digest(host/item['name'])==item['sha256'],'host product changed')
    rows = {}
    for opt in (1,3):
        name = lab_folder(DEVICE,sync,24)+('-O3' if opt==3 else '')+suffix+'-dma-direct-tuned-akpi-irq'
        target = BUILD/name
        meta = json.loads((target/'build-evidence.json').read_text())
        require(meta['device']==DEVICE and meta['spi_mhz']==24 and meta['direct_pdi']
                and meta['virtual_axes'] and meta['multirate'] and meta['tuned_csp']
                and meta['timer_irq'] and meta['spi_dma'] and meta['spi_clock']=='PLL2/CLKGEN9'
                and meta['sync0']==sync and meta['rate_khz']==rate and meta['requested_optimization']==f'O{opt}'
                and not meta['undefined_strong_symbols'] and meta['power_stage']=='NEVER_ENABLED'
                and meta['identity']==dict(zip(KEYS,FIXTURE)), 'target')
        for item in meta['sources']+meta['external_ssc_inputs']+meta['artifacts']:
            require(digest(item['path'])==item['sha256'],'target input or product changed')
        for file in ('motors.json','shaft_gains.h','shaft_wave.inc'):
            require(digest(target/file)==digest(host/file),'tuning mismatch')
        image=(target/'lab.hex').read_bytes()
        addr,body=linked_pi(target/'lab.elf',opt)
        require(hex_window(image,addr,len(body))==body,'R9 PI')
        require(int.from_bytes(hex_window(image,meta['spi_mhz_address'],4),'little')==24,'SPI tag')
        vector=int.from_bytes(hex_window(image,0x8000f0,4),'little')
        tag=int.from_bytes(hex_window(image,meta['pdi_address'],4),'little')
        require(tag==(rate<<16|0x782) and vector==meta['timer']['vector']!=0
                and meta['timer']['period_fp']*rate==96000,'timer or image tag')
        rows[f'O{opt}']=dict(elf=digest(target/'lab.elf'),hex=digest(target/'lab.hex'),
                              vector=vector,pi_bytes=len(body))
    cases={x['scenario'] for x in h['results']}
    if sync:
        require({'dc-125','dc-62','dc-loss','dc-wire'}<=cases,'DC coverage')
        for case,period in [('dc-125',125000),('dc-62',62500)]:
            log=(host/(case+'.log')).read_text()
            row=re.search(r'Sync0 stimulus (\d+) ns OP (\d+) updates, (\d+) inner steps/100ms, peak (\d+) B, wire\+wait model (\d+) ns',log)
            require(row and tuple(map(int,row.groups()[:4]))==(period,100000000//period,100*rate,133)
                    and 'PASS short DC age latch' in log and re.search(r'[1-9]\d* of \d+ IRQs inside SPI',log),'short DC')
            # Worst release count for a half-open window, nominal clocks,
            # reserving all wire time. Excludes SSC, setup, carry-in and jitter.
            count=(period*rate+999999)//1000000
            slack=period-int(row[5])
            rows[case]=dict(stimulus_ns=period,wire_wait_ns=int(row[5]),steps=int(row[3]),
                            irq_slots=count,serial_budget_cycles_per_pair=slack*192//(1000*count))
    else:
        require({'virtual','circle','circle-ff','clock-gap','pdi-failure'}<=cases,'motion coverage')
        rows['circle']=(host/'circle-ff.log').read_text().strip()
    return rows


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    for arg in ('ssc-root','motorbench','ak-pi'):
        ap.add_argument('--'+arg,type=Path)
    ap.add_argument('--check-only',action='store_true')
    ap.add_argument('--require-reviewed',action='store_true',
                    help='fail if the eight firmware images differ from the measured model inputs')
    a=ap.parse_args()
    BUILD.mkdir(exist_ok=True)
    dest=BUILD/'shaft-irq.json'
    dest.unlink(missing_ok=True)
    if not a.check_only:
        if not (a.ssc_root and a.motorbench and a.ak_pi):
            ap.error('supply --ssc-root, --motorbench and --ak-pi')
        project(a.ak_pi)
    result={'hardware':'NOT_RUN','timing':'wire model only; CPU timing not executed by this command'}
    ids=[v for key,n in zip(KEYS,FIXTURE) for v in ('--'+key.replace('_','-'),n)]
    for rate in (40,100):
        for sync in (False,True):
            if not a.check_only:
                flags=['--ssc-root',a.ssc_root.resolve(),'--motorbench',a.motorbench.resolve(),
                       '--virtual-axes','--rate-khz',rate,
                       '--timer-irq']+(['--sync0'] if sync else [])
                run('build_ssc_host',*flags,'--sanitizers')
                for opt in (1,3):
                    run('build_ak_ssc',*flags,*ids,'--device',DEVICE,'--spi-mhz',24,
                        '--communication-bringup','--ak-pi',a.ak_pi.resolve(),
                        *(['--lab-o3'] if opt==3 else []))
            result[str(rate)+('dc' if sync else 'free')]=check(rate,sync)
    result['image_set'] = image_set(result)
    result['matches_reviewed_images'] = result['image_set']==REVIEWED_HEX_SET
    if a.require_reviewed:
        require(result['matches_reviewed_images'], 'HEX set differs from the reviewed timer profiles')
    print("Matches reviewed HEX set:",result['matches_reviewed_images'])
    dest.write_text(json.dumps(result,indent=2)+'\n')
    print('Timer build and host checks passed. CPU timing and hardware NOT RUN.',dest)


if __name__=='__main__':
    main()
